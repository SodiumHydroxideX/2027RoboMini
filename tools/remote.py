import argparse
import asyncio
import ipaddress
import subprocess
from pathlib import Path
from urllib.parse import urlsplit
import webbrowser

from aiohttp import ClientError, ClientSession, WSMsgType, web
import ota


HOST = "127.0.0.1"
PORT = 18765
ORIGIN = f"http://{HOST}:{PORT}"
PAGE = Path(__file__).with_name("remote.html")


async def show_page(request):
    return web.FileResponse(PAGE, headers={"Cache-Control": "no-store",
                                         "X-Frame-Options": "DENY"})


def esp_ip(address):
    ip = ipaddress.IPv4Address(address)
    if not any(ip in ipaddress.ip_network(net) for net in
               ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")):
        raise ValueError()
    return ip


class Controller:
    """One ESP serial connection at a time, including across tabs and reloads."""
    def __init__(self):
        self.relay = False
        self.task = None
        self.state = {"phase": "idle", "running": False}

    async def bridge(self, request):
        if self.relay or self.state["running"]:
            raise web.HTTPConflict()
        self.relay = True
        try:
            return await bridge(request)
        finally:
            self.relay = False

    async def status(self, request):
        if request.host != f"{HOST}:{PORT}":
            raise web.HTTPForbidden()
        return web.json_response(self.state, headers={"Cache-Control": "no-store"})

    async def start(self, request):
        if (request.host != f"{HOST}:{PORT}" or request.headers.get("Origin") != ORIGIN
                or request.content_type != "application/json"):
            raise web.HTTPForbidden()
        try:
            body = await request.json()
            if body["motorsOff"] is not True or not isinstance(body["ip"], str):
                raise ValueError()
            ip = esp_ip(body["ip"])
        except (KeyError, ValueError, TypeError):
            raise web.HTTPBadRequest() from None
        if self.state["running"]:
            raise web.HTTPConflict()
        self.state = {"ip": str(ip), "running": True, "phase": "prepare", "percent": 0}
        self.task = asyncio.create_task(self.upload(ip))
        return web.json_response(self.state, status=202)

    def report(self, phase, sent, size):
        percent = 95 if phase == "verify" else 10 + 80 * sent // size
        self.state.update(phase=phase, percent=percent, sent=sent, size=size)

    async def upload(self, ip):
        error = None
        try:
            for _ in range(40):
                if not self.relay:
                    break
                await asyncio.sleep(.1)
            if self.relay:
                raise ValueError("busy")
            key = ota.device_key()
            self.state.update(phase="build", percent=3)
            await asyncio.to_thread(ota.build)
            self.state.update(phase="connect", percent=8)
            async with ClientSession() as session:
                device = ota.Bridge(session, ip)
                status = await device.info()
                slot, generation, size = await ota.update(device, status, key, self.report)
            self.state.update(phase="done", percent=100, slot=slot,
                              generation=generation, size=size)
        except FileNotFoundError as exc:
            error = "未找到这块主控的升级密钥，请恢复原密钥。" if exc.filename == str(ota.KEY) else "找不到编译工具或固件文件，请检查本机开发环境。"
        except subprocess.SubprocessError:
            error = "编译未通过，未发送固件。请检查项目源码及编译工具。"
        except (ClientError, OSError):
            error = "无法确认主控状态。请检查 Wi-Fi、地址及串口占用，再检测固件。"
        except ValueError as exc:
            error = {
                "busy": "串口仍被占用，请断开其他遥控页面后重试。",
                "OTA ERR moving": "主控仍在运动，请停车后重试。",
                "OTA ERR auth": "主控拒绝升级，请核对设备和本机密钥。",
                "OTA ERR digest": "固件校验失败，未写入，请重试。",
                "OTA ERR flash": "备用区写入失败，请保持动力断开并检查供电。",
            }.get(str(exc), "固件或启动状态校验未通过，请重新检测。若仍在试运行，可复位回退。")
        except Exception:
            error = "升级异常，请保持动力断开并重新检测固件。"
        finally:
            if error:
                self.state.update(phase="error", message=error)
            self.state["running"] = False


async def forward(source, destination):
    async for message in source:
        if message.type == WSMsgType.TEXT:
            await destination.send_str(message.data)
        elif message.type == WSMsgType.BINARY:
            await destination.send_bytes(message.data)
        elif message.type == WSMsgType.ERROR:
            break


async def bridge(request):
    if request.host != f"{HOST}:{PORT}" or request.headers.get("Origin") != ORIGIN:
        raise web.HTTPForbidden()
    address = request.query.get("esp", "")
    try:
        url = urlsplit(address)
        esp_ip(url.hostname)
        if (url.scheme != "ws" or url.username is not None or url.port != 81
                or url.path not in ("", "/") or url.query or url.fragment):
            raise ValueError()
    except ValueError:
        raise web.HTTPBadRequest(text="ESP-01S address must be a private IPv4 ws:// URL") from None

    browser = web.WebSocketResponse(max_msg_size=512, compress=False, timeout=1)
    if not browser.can_prepare(request).ok:
        raise web.HTTPBadRequest()

    async with ClientSession() as session:
        try:
            esp = await asyncio.wait_for(session.ws_connect(address), timeout=5)
        except (ClientError, TimeoutError):
            raise web.HTTPBadGateway(text="ESP-01S WebSocket unavailable") from None

        async with esp:
            await browser.prepare(request)
            tasks = [asyncio.create_task(forward(browser, esp)),
                     asyncio.create_task(forward(esp, browser))]
            try:
                await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
                await browser.close()
    return browser


def create_app():
    controller = Controller()
    app = web.Application(client_max_size=1024)
    app.router.add_get("/", show_page)
    app.router.add_get("/bridge", controller.bridge)
    app.router.add_get("/ota", controller.status)
    app.router.add_post("/ota", controller.start)
    return app


async def serve(open_browser):
    app = create_app()
    runner = web.AppRunner(app, shutdown_timeout=2)
    await runner.setup()
    try:
        await web.TCPSite(runner, HOST, PORT).start()
        print(f"RoboMini: {ORIGIN}  (Ctrl+C to exit)", flush=True)
        if open_browser:
            await asyncio.to_thread(webbrowser.open, ORIGIN)
        await asyncio.Event().wait()
    finally:
        await runner.cleanup()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="RoboMini Wi-Fi remote control")
    parser.add_argument("--no-browser", action="store_true")
    try:
        asyncio.run(serve(not parser.parse_args().no_browser))
    except KeyboardInterrupt:
        pass
