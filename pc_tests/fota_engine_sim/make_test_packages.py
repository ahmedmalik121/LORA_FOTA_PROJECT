#!/usr/bin/env python3
"""
make_test_packages.py - builds the packages used by the FOTA engine PC tests.

Usage: python make_test_packages.py <lfota.py folder> <output folder> [slot_test_A.bin slot_test_B.bin]

Makes a test key pair (keys/, keys2/), the engine key header ota_public_key.h and:
  pkg_small.bin      75 units (4 full pages + 11 units), revision 1
  pkg_small_r2.bin   same size, other content, revision 2 (a different manifest)
  pkg_tiny.bin       2 units (200-byte image)
  pkg_full.bin       800 units (full 100 KiB)
  pkg_510.bin        the real slot_test_A/B.bin builds (if given), 510 units
  bad_image.bin, bad_manifest.bin, bad_unsigned.bin, bad_padding.bin, bad_slot.bin
  bad_hw.bin (hardware ID 2), bad_security.bin (security 0), bad_key.bin (other key)
"""
import os
import shutil
import struct
import sys
import hashlib

tool_dir, out = sys.argv[1], sys.argv[2]
sys.path.insert(0, tool_dir)
import lfota as L  # noqa: E402

os.makedirs(out, exist_ok=True)


class Args:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def image(slot, size, seed):
    addr = L.SLOTS[slot]["addr"]
    body = b"".join(hashlib.sha256(f"{seed}{i}".encode()).digest() for i in range(size // 32 + 1))
    return (struct.pack("<II", 0x20010000, (addr + 0xC1) | 1) + body)[:size]


def p(name):
    return os.path.join(out, name)


for k in ("keys", "keys2"):
    if os.path.exists(p(k)):
        shutil.rmtree(p(k))
    L.cmd_keygen(Args(out=p(k), force=True))
shutil.copy(p("keys/ota_public_key.h"), p("ota_public_key.h"))


def sign(name, a, b, hw="0x0001", rev="1", sec="1", key="keys"):
    L.write_file(p("a.bin"), a)
    L.write_file(p("b.bin"), b)
    L.cmd_sign(Args(key=p(f"{key}/signing_key.pem"), slot_a=p("a.bin"), slot_b=p("b.bin"),
                    hw_id=hw, revision=rev, security_version=sec, out=out, name=name))
    os.remove(p("fw_package.h"))


small = 75 * 128 - 40           # 9,560 bytes -> 75 units
sign("pkg_small", image("A", small, "sa"), image("B", small, "sb"))
sign("pkg_small_r2", image("A", small, "ra"), image("B", small, "rb"), rev="2")
sign("pkg_tiny", image("A", 200, "ta"), image("B", 200, "tb"))
sign("pkg_full", image("A", 102400, "fa"), image("B", 102400, "fb"))
if len(sys.argv) > 4:
    sign("pkg_510", L.read_file(sys.argv[3]), L.read_file(sys.argv[4]))

for mode in ("image", "manifest", "unsigned", "padding"):
    for slot in "AB":
        L.cmd_tamper(Args(input=p("pkg_small.bin"), mode=mode, slot=slot, out=p(f"bad_{mode}_{slot}.bin")))
L.cmd_tamper(Args(input=p("pkg_small.bin"), mode="swap-slots", slot="B", out=p("bad_slot.bin")))
sign("bad_hw", image("A", small, "sa"), image("B", small, "sb"), hw="0x0002")
sign("bad_security", image("A", small, "sa"), image("B", small, "sb"), sec="0")
sign("bad_key", image("A", small, "sa"), image("B", small, "sb"), key="keys2")
for f in ("a.bin", "b.bin"):
    os.remove(p(f))
print("test packages ready in", out)
