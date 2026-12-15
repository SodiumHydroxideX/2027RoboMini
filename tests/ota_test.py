"""Run after tools/ota.py factory. Pass a host build of image.c as argv[1]."""
import ctypes as ct
from pathlib import Path
import sys
import struct
import asyncio

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import ota

class FakeBridge:
    def __init__(self, expected):
        self.expected = expected
        self.data = bytearray()
        self.fail = True

    async def ask(self, line, prefix, **kwargs):
        if line.startswith("begin "):
            return ["0"]
        _, off, text = line.split()
        if int(off) == len(self.data):
            self.data.extend(bytes.fromhex(text))
        if self.fail:
            self.fail = False
            raise TimeoutError  # lost ACK, retry with a smaller block
        return [str(len(self.data))]

    async def send(self, line):
        assert line == "finish" and self.data == self.expected


def main():
    lib = ct.CDLL(str(Path(sys.argv[1]).resolve()))
    lib.Image_Check.restype = lib.Image_Bootable.restype = ct.c_bool
    lib.Image_Mac.argtypes = [ct.c_char_p, ct.c_char_p, ct.c_size_t, ct.c_char_p]
    key = bytes(range(32))
    for n in (0, 1, 63, 64, 65, 128, 1024, 81920):
        data = bytes(i % 251 for i in range(n))
        result = ct.create_string_buffer(32)
        lib.Image_Mac(key, data, n, result)
        assert result.raw == ota.mac(key, data)

    factory = (ota.HOME / "factory.bin").read_bytes()
    assert len(factory) == 0x40000 and factory[0x3fe0:0x4000] == ota.device_key()
    assert factory[0x20000:] == b"\xff" * 0x20000
    assert lib.Image_Check(factory[0x4000:0x403c], ota.BASE["A"], factory[0x4200:], ota.device_key())
    assert lib.Image_Bootable(factory[0x4000:0x403c])
    for slot, addr in ota.BASE.items():
        data = ota.application(slot)
        header = ota.manifest(key, slot, 2, data)
        fresh = header + struct.pack("<I", 0x52454144) + b"\xff" * 8
        tried = fresh[:52] + struct.pack("<I", 0x54524945) + b"\xff" * 4
        good = tried[:56] + struct.pack("<I", 0x474f4f44)
        assert not lib.Image_Bootable(header + b"\xff" * 12)
        assert lib.Image_Bootable(fresh) and not lib.Image_Bootable(tried)
        assert lib.Image_Bootable(good)
        assert lib.Image_Check(good, addr, data, key)
        assert not lib.Image_Check(good, addr, data, bytes(32))
        assert not lib.Image_Check(good, addr, data[:-1] + bytes([data[-1]^1]), key)
        for i in (0, 4, 8, 12, 16, 47):
            damaged = good[:i] + bytes([good[i]^1]) + good[i+1:]
            assert not lib.Image_Check(damaged, addr, data, key)
    print("C/Python MAC, real A/B vectors, corrupt data/header, partial write and trial rollback OK")
    asyncio.run(ota.transfer(FakeBridge(data), key, header, data))
    print("Lost ACK and smaller block retry OK")


if __name__ == "__main__":
    main()
