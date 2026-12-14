"""Web OTA contract checks. No device, keys or toolchain required."""
import asyncio
from pathlib import Path
import sys
from unittest.mock import patch

from aiohttp.test_utils import TestClient, TestServer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import remote


async def check_controller():
    headers = {"Host": f"{remote.HOST}:{remote.PORT}", "Origin": remote.ORIGIN}
    body = {"ip": "192.168.4.1", "motorsOff": True}
    release = asyncio.Event()

    class Device:
        def __init__(self, session, ip):
            assert str(ip) == body["ip"]

        async def info(self):
            return ("B", 2, 43108, "", "GOOD")

    async def simulate(device, status, key, report):
        assert status[0] == "B"
        report("upload", 500, 1000)
        await release.wait()
        report("verify", 1000, 1000)
        return "A", 3, 1000

    with patch.object(remote.ota, "device_key", return_value=bytes(32)), \
         patch.object(remote.ota, "build") as build, patch.object(remote.ota, "Bridge", Device), \
         patch.object(remote.ota, "update", simulate):
        async with TestClient(TestServer(remote.create_app())) as client:
            async def state():
                return await (await client.get("/ota", headers=headers)).json()

            async def post(payload=body, origin=remote.ORIGIN):
                return (await client.post("/ota", json=payload,
                                          headers={**headers, "Origin": origin})).status

            async def wait(phase):
                async with asyncio.timeout(3):
                    while (data := await state())["phase"] != phase:
                        await asyncio.sleep(.01)
                    return data

            assert await post(origin="https://example.org") == 403
            assert await post({**body, "motorsOff": False}) == 400
            assert await post({**body, "motorsOff": 1}) == 400
            for ip in ["127.0.0.1", "8.8.8.8", "example.org", "10.0.0.1:81/"]:
                assert await post({**body, "ip": ip}) == 400
            build.assert_not_called()
            assert await post() == 202
            assert (await wait("upload"))["percent"] == 50
            assert await post() == 409
            assert (await client.get("/bridge", headers=headers)).status == 409
            release.set()
            done = await wait("done")
            assert done["percent"] == 100 and done["generation"] == 3 and not done["running"]
            build.side_effect = remote.subprocess.CalledProcessError(1, "cmake")
            assert await post() == 202
            assert "编译未通过" in (await wait("error"))["message"]
            build.side_effect = None
            with patch.object(Device, "info", side_effect=ValueError("OTA ERR auth")):
                assert await post() == 202
                assert "拒绝" in (await wait("error"))["message"]
    print("Web OTA origin, IP, power, exclusive access, state, compile error and auth checks OK")


def test_controller():
    asyncio.run(check_controller())


if __name__ == "__main__":
    test_controller()
