"""Build and upload the normal RoboMini F407VE application via ESP-01S USART2."""
import argparse
import asyncio
import hashlib
import ipaddress
import os
from pathlib import Path
import secrets
import struct
import subprocess
import sys
import time

from aiohttp import ClientError, ClientSession, WSMsgType

ROOT = Path(__file__).resolve().parents[1]
HOME = Path(os.environ.get("LOCALAPPDATA", Path.home())) / "RoboMini" / "ota"
BASE = {"A": 0x08004000, "B": 0x08020000}
MAGIC = 0x314F4D52
LIMIT = 80 * 1024
KEY = HOME / "device.key"


def run(*args):
    result = subprocess.run(args, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0), timeout=180)
    if result.returncode:
        if sys.stderr:
            sys.stderr.buffer.write(result.stdout)
        result.check_returncode()
    for line in result.stdout.decode(errors="replace").splitlines():
        if "warning:" in line.lower():
            print(line)


def check_vector(data, addr):
    if not 392 <= len(data) <= LIMIT or len(data) % 4:
        raise ValueError("Invalid image length")
    sp, pc = struct.unpack_from("<II", data)
    if sp != 0x20020000 or not pc & 1 or not addr + 392 <= pc < addr + len(data):
        raise ValueError(f"Wrong image for 0x{addr:08x}")


def build():
    HOME.mkdir(parents=True, exist_ok=True)
    for slot in BASE:
        out = HOME / slot
        toolchain = ROOT / "cmake/gcc-arm-none-eabi.cmake"
        run("cmake", "-S", ROOT, "-B", out, "-G", "Ninja", "--toolchain", toolchain.as_posix(),
            "-DCMAKE_BUILD_TYPE=Release", f"-DROBOMINI_OTA_SLOT={slot}",
            "-DROBOMINI_AUTO_WHEEL_TEST=OFF", "-DROBOMINI_J4_TEST=OFF",
            "-DROBOMINI_J4_LOOP=OFF")
        run("cmake", "--build", out, "--target", "2027RoboMini")
        print(f"Release {slot}: {len(application(slot))} / {LIMIT} bytes", flush=True)


def application(slot):
    data = (HOME / slot / "2027RoboMini.bin").read_bytes()
    check_vector(data, BASE[slot] + 512)
    return data


def mac(key, data):
    return hashlib.blake2s(data, key=key).digest()


def manifest(key, slot, generation, data):
    header = struct.pack("<4I", MAGIC, BASE[slot], generation, len(data))
    return header + mac(key, header + mac(key, data))


def device_key():
    key = KEY.read_bytes()
    if len(key) != 32:
        raise ValueError("Invalid device.key")
    return key


def factory():
    build()
    elf, binary = HOME / "boot.elf", HOME / "boot.bin"
    run("arm-none-eabi-gcc", "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft", "-Os",
        "-Wall", "-Werror", "-ffunction-sections", "-fdata-sections", "-DSTM32F407xx",
        "-IDrivers/CMSIS/Device/ST/STM32F4xx/Include", "-IDrivers/CMSIS/Include",
        "-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs", "-Wl,--gc-sections",
        "-T", "Peripherals/OTA/boot.ld", "Peripherals/OTA/image.c", "Peripherals/OTA/boot.c",
        "-o", elf)
    run("arm-none-eabi-objcopy", "-O", "binary", elf, binary)
    loader = binary.read_bytes()
    sp, pc = struct.unpack_from("<II", loader)
    if (len(loader) > 0x3fe0 or sp != 0x20020000 or not pc & 1 or
            not 0x08000040 <= pc < 0x08000000 + len(loader)):
        raise ValueError("Invalid loader")
    if not KEY.exists():
        with KEY.open("xb") as f:
            f.write(secrets.token_bytes(32))
    key = device_key()
    data = application("A")
    header = manifest(key, "A", 1, data) + struct.pack("<3I", 0x52454144, 0x54524945, 0x474F4F44)
    image = loader.ljust(0x3fe0, b"\xff") + key + header.ljust(512, b"\xff") + data
    temp = HOME / "factory.tmp"
    temp.write_bytes(image.ljust(0x40000, b"\xff"))
    temp.replace(HOME / "factory.bin")
    print("SWD only:", HOME / "factory.bin")


class Bridge:
    def __init__(self, session, address):
        self.session = session
        self.url = f"ws://{address}:81/"
        self.ws = None
        self.last_ping = 0

    async def send(self, line):
        if not self.ws or self.ws.closed:
            self.ws = await asyncio.wait_for(self.session.ws_connect(self.url), 5)
            self.last_ping = 0
            await asyncio.sleep(0.25)
        if time.monotonic() - self.last_ping > 2:
            await self.ws.send_str('{"cmd":"client_ping"}')
            self.last_ping = time.monotonic()
        await self.ws.send_str("ota " + line + ";\r\n")

    async def ask(self, line, prefix, tries=4, after=-1):
        for attempt in range(tries):
            try:
                await self.send(line)
                async with asyncio.timeout(2.5):
                    while True:
                        msg = await self.ws.receive()
                        if msg.type != WSMsgType.TEXT:
                            raise ConnectionError("ESP disconnected")
                        for reply in msg.data.splitlines():
                            reply = reply.strip()
                            if reply.startswith("OTA ERR "):
                                raise ValueError(reply[:64])
                            if reply.startswith("OTA " + prefix):
                                fields = reply.split()[2:]
                                if prefix == "NEXT " and (len(fields) != 1 or int(fields[0]) <= after):
                                    continue  # delayed ACK from a retransmission
                                return fields
            except (OSError, TimeoutError, ClientError):
                if attempt + 1 == tries:
                    raise TimeoutError("No valid OTA reply. Check Wi-Fi and disconnect remote control.")
                if self.ws is not None and self.ws.closed:
                    self.ws = None
                await asyncio.sleep(0.15)

    async def info(self):
        slot, generation, length, tag, state = await self.ask("info", "INFO ")
        if slot not in BASE or state not in ("TRIAL", "GOOD") or len(tag) != 64:
            raise ValueError("Unknown boot state")
        return slot, int(generation), int(length), tag, state


async def transfer(bridge, key, header, data, report=None):
    proof = mac(key, b"begin" + header).hex()
    if await bridge.ask(f"begin {len(data)} {header[16:].hex()} {proof}", "NEXT ") != ["0"]:
        raise ValueError("Invalid initial offset")
    offset, block, progress = 0, 384, 0
    while offset < len(data):
        chunk = data[offset:offset+block]
        try:
            reply = await bridge.ask(f"put {offset} {chunk.hex()}", "NEXT ", tries=3, after=offset)
        except TimeoutError:
            if block <= 96:
                raise
            block //= 2
            continue
        end = int(reply[0])
        if not 0 <= end <= len(data) or end > offset + 384:
            raise ValueError("Invalid UART offset")
        if end <= offset:
            raise ValueError("Offset did not advance, retry the update")
        offset = end
        if report:
            report("upload", offset, len(data))
        if offset * 10 // len(data) > progress:
            progress = offset * 10 // len(data)
            print(f"{progress*10}% ({offset}/{len(data)})", flush=True)
    if report:
        report("verify", offset, len(data))
    await bridge.send("finish")
    await asyncio.sleep(2)


async def update(bridge, status, key, report=None):
    slot, generation, _, _, state = status
    if state == "GOOD":
        slot = "B" if slot == "A" else "A"
        generation += 1
    data = application(slot)
    header = manifest(key, slot, generation, data)
    expected = (slot, generation, len(data), header[16:].hex())
    if state == "GOOD":
        await transfer(bridge, key, header, data, report)
        status = await bridge.info()
    if status[:4] != expected:
        raise ValueError("Unexpected firmware. No confirmation sent. Reset to return to previous image.")
    if status[4] == "TRIAL":
        proof = mac(key, b"confirm" + header).hex()
        await bridge.ask("confirm " + proof, "GOOD")
        status = await bridge.info()
    if status != (*expected, "GOOD"):
        raise ValueError("Confirmation not verified")
    print(f"Verified GOOD: {slot} generation {generation}, {len(data)} bytes")
    return slot, generation, len(data)


async def connect(args):
    ip = ipaddress.IPv4Address(args.address)
    if not ip.is_private or ip.is_loopback or ip.is_unspecified:
        raise ValueError("Use ESP-01S LAN IPv4 address")
    async with ClientSession() as session:
        bridge = Bridge(session, ip)
        status = await bridge.info()
        print("STM32:", *status[:3], status[4], flush=True)
        if args.action == "update":
            await update(bridge, status, device_key())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("build", "factory", "info", "update", "interactive"))
    parser.add_argument("address", nargs="?", default="172.20.10.4")
    parser.add_argument("--motors-off", action="store_true", help="Both 12 V motor supplies disconnected")
    args = parser.parse_args()
    if args.action == "interactive":
        print("RoboMini 全向麦轮正式版 · STM32 无线升级")
        print("请先在遥控页面点“断开”，关闭 ESP 自带网页。")
        print("断开两块驱动板的 12 V，主控和 ESP-01S 保持稳定供电。")
        args.address = input(f"ESP 地址（只填 IP，回车使用 {args.address}）> ").strip() or args.address
        if input("确认已断开两块 12 V 并开始升级？输入 Y 继续 > ").strip().upper() != "Y":
            print("已取消，未连接设备。")
            return
        args.action, args.motors_off = "update", True
    if args.action == "factory":
        factory()
    elif args.action == "build":
        build()
    else:
        if args.action == "update":
            if not args.motors_off:
                parser.error("Disconnect both 12 V supplies, then specify --motors-off")
            device_key()
            build()
        asyncio.run(connect(args))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, ClientError, subprocess.CalledProcessError, EOFError) as exc:
        sys.exit(f"OTA failed: {exc}")
