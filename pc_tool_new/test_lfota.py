#!/usr/bin/env python3
"""
test_lfota.py - self-test for lfota.py v2. Run: python test_lfota.py

Makes its own key and test images in a temporary folder, runs every lfota.py
command and checks the results against V1.19 (Section 4, Appendix B.1, B.5).
Prints PASS/FAIL per check and exits with 0 only if everything passed.
"""

import hashlib
import os
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "lfota.py")
sys.path.insert(0, HERE)
import lfota as L  # noqa: E402

results = []


def check(name, ok):
    results.append(ok)
    print(("PASS  " if ok else "FAIL  ") + name)


def run(*args):
    p = subprocess.run([sys.executable, TOOL] + list(args), capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr


def make_image(slot, size, seed):
    """Image shaped like a real build: SP in RAM, reset vector inside the slot."""
    addr = L.SLOTS[slot]["addr"]
    body = hashlib.sha256(seed.encode()).digest() * (size // 32 + 1)
    vectors = struct.pack("<II", 0x20010000, (addr + 0xC1) | 1)
    return (vectors + body)[:size]


def main():
    t = tempfile.mkdtemp(prefix="lfota_test_")
    p = lambda name: os.path.join(t, name)  # noqa: E731
    print(f"work folder: {t}\n")

    rc, _ = run("keygen", "--out", p("keys"))
    rc2, _ = run("keygen", "--out", p("keys2"))
    check("keygen makes two key pairs", rc == 0 and rc2 == 0)
    key, pub, pub2 = p("keys/signing_key.pem"), p("keys/public_key.pem"), p("keys2/public_key.pem")

    sizes = {"odd": 41123, "small": 200, "full": L.SLOT_SIZE_BYTES, "toobig": L.SLOT_SIZE_BYTES + 1}
    for tag, size in sizes.items():
        for slot in "AB":
            L.write_file(p(f"{tag}_{slot}.bin"), make_image(slot, size, tag + slot))

    def sign(tag, out, hw="0x0001", rev="5", sec="3", a=None, b=None):
        return run("sign", "--key", key, "--slot-a", a or p(f"{tag}_A.bin"),
                   "--slot-b", b or p(f"{tag}_B.bin"), "--hw-id", hw, "--revision", rev,
                   "--security-version", sec, "--out", p(out))

    # ---- good packages ----
    rc, out = sign("odd", "odd")
    pkg = p("odd/fota_package_r5.bin")
    check("sign odd-size image (41,123 B)", rc == 0 and os.path.exists(pkg))
    data = L.read_file(pkg)
    check("package is exactly 205,056 bytes", len(data) == 205056)
    check("block 0 = slot A manifest (format 0x02, exec 0x0800D000)",
          data[0] == 2 and struct.unpack_from("<I", data, 9)[0] == 0x0800D000)
    check("block 1602 (byte 102,528) = slot B manifest (exec 0x08026000)",
          data[1602 * 64] == 2 and struct.unpack_from("<I", data, 1602 * 64 + 9)[0] == 0x08026000)
    img_a = L.read_file(p("odd_A.bin"))
    img_b = L.read_file(p("odd_B.bin"))
    check("block 2 = first slot A firmware byte", data[2 * 64:2 * 64 + 64] == img_a[:64])
    check("block 1604 = first slot B firmware byte", data[1604 * 64:1604 * 64 + 64] == img_b[:64])
    count = struct.unpack_from("<H", data, 7)[0]
    check("count = ceil(41,123 / 128) = 322", count == 322)
    padded = data[128:128 + count * 128]
    check("image padding is zero and inside the hash",
          padded[41123:] == bytes(322 * 128 - 41123)
          and hashlib.sha256(padded).digest() == data[13:45])
    check("region filler after the image is zero", not any(data[128 + count * 128:102528]))
    check("manifest padding bytes 109..127 are zero", not any(data[109:128]))
    rc, out = run("verify", "--pub", pub, "--hw-id", "1", "--min-security", "3", pkg)
    check("verify accepts the good package", rc == 0)
    rc, _ = run("verify", "--pub", pub2, pkg)
    check("verify rejects with a different public key", rc == 1)

    rc, _ = sign("small", "small")
    d = L.read_file(p("small/fota_package_r5.bin"))
    check("small image (200 B) = 2 units = blocks 2..5 / 1604..1607",
          rc == 0 and struct.unpack_from("<H", d, 7)[0] == 2)
    rc, _ = sign("full", "full")
    d = L.read_file(p("full/fota_package_r5.bin"))
    check("full 100 KiB image = 800 units, no filler",
          rc == 0 and struct.unpack_from("<H", d, 7)[0] == 800
          and d[102528 - 64:102528] == L.read_file(p("full_A.bin"))[-64:])
    rc, _ = run("verify", "--pub", pub, p("full/fota_package_r5.bin"))
    check("verify accepts the full-size package", rc == 0)

    # ---- sign refuses bad input ----
    rc, out = sign("toobig", "x")
    check("sign refuses 102,401-byte image", rc == 2 and "slot holds" in out)
    rc, out = sign("odd", "x", a=p("odd_B.bin"))
    check("sign refuses slot B build given as slot A", rc == 2 and "linked for slot B" in out)
    rc, out = sign("odd", "x", hw="70000")
    check("sign refuses hardware ID above 65535", rc == 2)

    # ---- rejection packages (T-11) ----
    expect = {
        "image": "image SHA-256",
        "manifest": "signature INVALID",
        "unsigned": "signature INVALID",
        "padding": "padding bytes",
        "swap-slots": "execution address",
    }
    for mode, text in expect.items():
        bad = p(f"bad_{mode}.bin")
        run("tamper", "--in", pkg, "--mode", mode, "--out", bad)
        rc, out = run("verify", "--pub", pub, bad)
        check(f"tamper {mode}: rejected ({text})", rc == 1 and text in out)
    rc, out = run("verify", "--pub", pub, p("bad_image.bin"))
    check("tamper only breaks the chosen region (slot A still OK)", "slot A: OK" in out)

    rc, _ = sign("odd", "hw2", hw="0x0002")
    rc, out = run("verify", "--pub", pub, "--hw-id", "1", p("hw2/fota_package_r5.bin"))
    check("wrong hardware ID rejected", rc == 1 and "hardware ID" in out)
    rc, _ = sign("odd", "old", rev="4", sec="2")
    rc, out = run("verify", "--pub", pub, "--min-security", "3", p("old/fota_package_r4.bin"))
    check("security version below minimum rejected", rc == 1 and "below minimum" in out)
    L.write_file(p("short.bin"), data[:-1])
    rc, out = run("verify", "--pub", pub, p("short.bin"))
    check("wrong file length rejected", rc == 1 and "exactly 205056" in out)

    # ---- info and header ----
    rc, out = run("info", pkg)
    check("info prints both manifests", rc == 0 and "slot A" in out and "1604..2247" in out)
    hdr = L.read_file(p("odd/fw_package.h")).decode()
    check("fw_package.h holds 205,056 bytes",
          "FW_PACKAGE_SIZE 205056u" in hdr and hdr.split("{", 1)[1].count("0x") == 205056)

    print(f"\n{sum(results)}/{len(results)} checks passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
