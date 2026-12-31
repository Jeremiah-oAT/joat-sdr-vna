#!/usr/bin/env python3
"""Updater + main firmware -> one release .bin. GPL-3.0-or-later.
Usage: pack.py updater.elf firmware.elf out.bin 0.3.54"""
import hashlib, struct, sys, zlib
from pathlib import Path

def load(path, base, room, sp):
    p = Path(path).read_bytes()
    assert p[:6] == b'\x7fELF\x01\x01' and struct.unpack_from('<H', p, 18)[0] == 40
    entry, phoff = struct.unpack_from('<II', p, 24)
    size, count = struct.unpack_from('<HH', p, 42)
    parts = []
    for i in range(count):
        t, off, _, at, n, *_ = struct.unpack_from('<8I', p, phoff + i * size)
        if t == 1 and n:
            assert base <= at and at + n <= base + room, hex(at)
            parts.append((at - base, p[off:off + n]))
    assert min(a for a, _ in parts) == 0
    b = bytearray(b'\xff') * max(a + len(x) for a, x in parts)
    for a, x in parts:
        b[a:a + len(x)] = x
    stack, reset = struct.unpack_from('<II', b)
    assert stack == sp and reset == entry and reset & 1 and base + 1024 <= reset < base + len(b)
    return b

upd = load(sys.argv[1], 0x08000000, 0x20000, 0x24080000)
app = load(sys.argv[2], 0x08020000, 0xE0000, 0x20020000)
app += b'\xff' * (-len(app) % 32)
major, minor, patch = map(int, sys.argv[4].split('.'))
head = [0x4136564A, 1, major << 16 | minor << 8 | patch, 0x08020000, len(app), 0, 0, 0xBEC9A9B5]
assert struct.unpack_from('<8I', app, 0x3E0) == (0x4136564A, 1, 0, 0x08020000, 0, 0, 0, 0xBEC9A9B5)
struct.pack_into('<8I', app, 0x3E0, *head)
head[5] = zlib.crc32(app)
struct.pack_into('<8I', app, 0x3E0, *head)
out = upd + b'\xff' * (0x20000 - len(upd)) + app
Path(sys.argv[3]).write_bytes(out)
print(f"PASS: updater {len(upd)} bytes, firmware {len(app)} bytes, file {len(out)} bytes, crc {head[5]:08X}")
print("SHA256:", hashlib.sha256(out).hexdigest())
