#!/usr/bin/env python3
"""
lfota.py - LoRa FOTA PC tool, version 2 (manifest format 0x02, V1.19)

Makes the ONE combined firmware package (exactly 205,056 bytes) that Device B
stores and serves, from the slot A and slot B builds of one Device A release.

Commands
  keygen         create the ECDSA P-256 signing key pair and ota_public_key.h
  sign           build + sign the combined package from slot A and slot B .bin files
  verify         check a package exactly as Device A and the bootloader will
  info           print both manifests and the block addresses (no key needed)
  tamper         make a deliberately broken copy of a package (rejection tests)
  export-header  make fw_package.h for Device B from any package file

Package layout (V1.19 Appendix B.1)
  205,056 bytes = slot A region (bytes 0..102,527) + slot B region (102,528..205,055)
  region  = manifest (128 B) + image zero-padded to a multiple of 128 B
            + zero filler up to 102,528 bytes
  64-byte block numbers: slot A manifest 0-1, firmware from 2;
                         slot B manifest 1602-1603, firmware from 1604.

Manifest (128 bytes, little-endian, V1.19 Section 4.1)
  0  1  format version 0x02          13 32 SHA-256 of count x 128 image bytes
  1  2  hardware ID                   45 64 ECDSA P-256 signature r||s (big-endian)
  3  2  firmware revision                   over SHA-256(manifest bytes 0..44)
  5  2  security version             109 19 zero padding (not signed)
  7  2  fragment count (128-B units, 1..800)
  9  4  linked execution address 0x0800D000 (A) / 0x08026000 (B)

Requires: Python 3.8+, cryptography  (pip install cryptography)
"""

import argparse
import hashlib
import os
import struct
import sys

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import (
    Prehashed, decode_dss_signature, encode_dss_signature)

TOOL_VERSION = "2.0"

# ---- Device A flash map (V1.19 Section 7) ----
SLOT_A_START_ADDR = 0x0800D000
SLOT_B_START_ADDR = 0x08026000
SLOT_SIZE_BYTES = 100 * 1024                 # 102,400
RAM_START_ADDR = 0x20000000
RAM_SIZE_BYTES = 64 * 1024
RAM_END_ADDR = RAM_START_ADDR + RAM_SIZE_BYTES

# ---- Package (V1.19 Appendix B.1) ----
UNIT_BYTES = 128                             # one firmware unit / fragment
BLOCK_BYTES = 64                             # one addressing block
MANIFEST_BYTES = 128
REGION_BYTES = MANIFEST_BYTES + SLOT_SIZE_BYTES   # 102,528
PACKAGE_BYTES = 2 * REGION_BYTES                  # 205,056
MAX_UNITS = SLOT_SIZE_BYTES // UNIT_BYTES         # 800
BLOCKS_PER_REGION = REGION_BYTES // BLOCK_BYTES   # 1,602

SLOTS = {
    "A": {"addr": SLOT_A_START_ADDR, "offset": 0},
    "B": {"addr": SLOT_B_START_ADDR, "offset": REGION_BYTES},
}

# ---- Manifest v0x02 (V1.19 Section 4.1) ----
MANIFEST_FORMAT = 0x02
SIGNED_BYTES = 45
SIGNATURE_BYTES = 64
PADDING_BYTES = MANIFEST_BYTES - SIGNED_BYTES - SIGNATURE_BYTES   # 19
P256_COORD_BYTES = 32
# format, hardware ID, revision, security version, unit count, exec address, sha256
SIGNED_STRUCT = struct.Struct("<BHHHHI32s")
assert SIGNED_STRUCT.size == SIGNED_BYTES
assert PADDING_BYTES == 19

VECTOR_RESET_OFFSET = 4
THUMB_BIT = 0x1
U16_MAX = 0xFFFF


class ToolError(Exception):
    pass


# ---------------------------------------------------------------- helpers
def parse_u16(text, name):
    try:
        value = int(text, 0)          # accepts 5, 0x0005
    except ValueError:
        raise ToolError(f"{name} must be a number, got '{text}'")
    if not 0 <= value <= U16_MAX:
        raise ToolError(f"{name} must be 0..65535, got {value}")
    return value


def first_block(slot):
    return SLOTS[slot]["offset"] // BLOCK_BYTES


def pad_image(image):
    """Zero-pad to a multiple of 128 bytes (0..127 padding bytes)."""
    extra = (-len(image)) % UNIT_BYTES
    return image + bytes(extra)


def check_image_for_slot(image, slot):
    """Reject a .bin that is empty, too big, or not linked for this slot."""
    addr = SLOTS[slot]["addr"]
    if len(image) < 8:
        raise ToolError(f"slot {slot}: image too small ({len(image)} bytes)")
    if len(pad_image(image)) > SLOT_SIZE_BYTES:
        raise ToolError(f"slot {slot}: image is {len(image)} bytes, padded "
                        f"{len(pad_image(image))}; the slot holds {SLOT_SIZE_BYTES}")
    sp, reset = struct.unpack_from("<II", image, 0)
    if not (RAM_START_ADDR < sp <= RAM_END_ADDR):
        raise ToolError(f"slot {slot}: initial SP 0x{sp:08X} is not in RAM")
    if not reset & THUMB_BIT:
        raise ToolError(f"slot {slot}: reset vector 0x{reset:08X} has no Thumb bit")
    target = reset & ~THUMB_BIT
    if not (addr <= target < addr + len(image)):
        other = "B" if slot == "A" else "A"
        hint = ""
        o = SLOTS[other]["addr"]
        if o <= target < o + SLOT_SIZE_BYTES:
            hint = f" (this image is linked for slot {other})"
        raise ToolError(f"slot {slot}: reset vector 0x{reset:08X} is outside "
                        f"0x{addr:08X}..0x{addr + len(image) - 1:08X}{hint}")
    return sp, reset


def sign_bytes(private_key, data):
    """ECDSA P-256 over SHA-256(data) -> raw r||s, 64 bytes big-endian."""
    digest = hashlib.sha256(data).digest()
    der = private_key.sign(digest, ec.ECDSA(Prehashed(hashes.SHA256())))
    r, s = decode_dss_signature(der)
    return r.to_bytes(P256_COORD_BYTES, "big") + s.to_bytes(P256_COORD_BYTES, "big")


def signature_valid(public_key, data, signature):
    r = int.from_bytes(signature[:P256_COORD_BYTES], "big")
    s = int.from_bytes(signature[P256_COORD_BYTES:], "big")
    if r == 0 or s == 0:
        return False
    digest = hashlib.sha256(data).digest()
    try:
        public_key.verify(encode_dss_signature(r, s), digest,
                          ec.ECDSA(Prehashed(hashes.SHA256())))
        return True
    except InvalidSignature:
        return False


def build_manifest(private_key, slot, padded_image, hw_id, revision, security):
    signed = SIGNED_STRUCT.pack(MANIFEST_FORMAT, hw_id, revision, security,
                                len(padded_image) // UNIT_BYTES, SLOTS[slot]["addr"],
                                hashlib.sha256(padded_image).digest())
    return signed + sign_bytes(private_key, signed) + bytes(PADDING_BYTES)


def parse_manifest(m):
    fmt, hw, rev, sec, count, addr, sha = SIGNED_STRUCT.unpack(m[:SIGNED_BYTES])
    return {"format": fmt, "hw_id": hw, "revision": rev, "security": sec,
            "count": count, "exec_addr": addr, "sha256": sha,
            "signature": m[SIGNED_BYTES:SIGNED_BYTES + SIGNATURE_BYTES],
            "padding": m[SIGNED_BYTES + SIGNATURE_BYTES:]}


def build_region(manifest, padded_image):
    region = manifest + padded_image
    return region + bytes(REGION_BYTES - len(region))


def split_package(data):
    return {slot: data[s["offset"]:s["offset"] + REGION_BYTES] for slot, s in SLOTS.items()}


def check_region(public_key, slot, region, expect_hw=None, min_security=None):
    """Device A / bootloader checks for one region. Returns (problems, manifest)."""
    problems = []
    m = parse_manifest(region[:MANIFEST_BYTES])
    # -- checks before any image request (V1.19 Section 4.2) --
    if m["format"] != MANIFEST_FORMAT:
        problems.append(f"unsupported manifest version 0x{m['format']:02X}")
    if expect_hw is not None and m["hw_id"] != expect_hw:
        problems.append(f"hardware ID 0x{m['hw_id']:04X}, expected 0x{expect_hw:04X}")
    if m["exec_addr"] != SLOTS[slot]["addr"]:
        problems.append(f"execution address 0x{m['exec_addr']:08X} is wrong for slot {slot} "
                        f"(needs 0x{SLOTS[slot]['addr']:08X})")
    if not 1 <= m["count"] <= MAX_UNITS:
        problems.append(f"fragment count {m['count']} is outside 1..{MAX_UNITS}")
    if min_security is not None and m["security"] < min_security:
        problems.append(f"security version {m['security']} is below minimum {min_security}")
    if any(m["padding"]):
        problems.append("manifest padding bytes 109..127 are not all zero")
    if not signature_valid(public_key, region[:SIGNED_BYTES], m["signature"]):
        problems.append("signature INVALID (unsigned, wrong key or manifest modified)")
    # -- check before activation (AUTH-003) --
    count = min(max(m["count"], 0), MAX_UNITS)
    image = region[MANIFEST_BYTES:MANIFEST_BYTES + count * UNIT_BYTES]
    if hashlib.sha256(image).digest() != m["sha256"]:
        problems.append("image SHA-256 does not match manifest (image modified)")
    # -- packaging rule (not a security check; Device A never reads the filler) --
    if any(region[MANIFEST_BYTES + count * UNIT_BYTES:]):
        problems.append("region filler is not all zero (packaging error)")
    return problems, m


def check_package(public_key, data, expect_hw=None, min_security=None):
    """Returns {slot: (problems, manifest)} or raises on a wrong file length."""
    if len(data) != PACKAGE_BYTES:
        raise ToolError(f"package is {len(data)} bytes, must be exactly {PACKAGE_BYTES}")
    return {slot: check_region(public_key, slot, region, expect_hw, min_security)
            for slot, region in split_package(data).items()}


def describe(slot, m):
    fb = first_block(slot)
    fw_first = fb + MANIFEST_BYTES // BLOCK_BYTES
    count = m["count"]
    last = fw_first + 2 * count - 1
    return (f"slot {slot}: hw 0x{m['hw_id']:04X}, revision {m['revision']}, "
            f"security {m['security']}, exec 0x{m['exec_addr']:08X}\n"
            f"   {count} units = {count * UNIT_BYTES} bytes; blocks: manifest "
            f"{fb}-{fb + 1}, firmware {fw_first}..{last} "
            f"({2 * count} x 64 B or {count} x 128 B)\n"
            f"   SHA-256 {m['sha256'].hex()}")


def load_private_key(path):
    with open(path, "rb") as f:
        key = serialization.load_pem_private_key(f.read(), password=None)
    if not isinstance(key, ec.EllipticCurvePrivateKey) or key.curve.name != "secp256r1":
        raise ToolError(f"{path} is not a P-256 private key")
    return key


def load_public_key(path):
    with open(path, "rb") as f:
        data = f.read()
    try:
        key = serialization.load_pem_public_key(data)
    except ValueError:
        key = serialization.load_pem_private_key(data, password=None).public_key()
    if not isinstance(key, ec.EllipticCurvePublicKey) or key.curve.name != "secp256r1":
        raise ToolError(f"{path} is not a P-256 key")
    return key


def raw_public_key(public_key):
    """64 bytes X||Y, big-endian (the format micro-ecc uses)."""
    point = public_key.public_bytes(serialization.Encoding.X962,
                                    serialization.PublicFormat.UncompressedPoint)
    return point[1:]


def c_array(data, indent="  ", per_line=16):
    return "\n".join(indent + ", ".join(f"0x{b:02X}" for b in data[i:i + per_line]) + ","
                     for i in range(0, len(data), per_line))


def read_file(path):
    with open(path, "rb") as f:
        return f.read()


def write_file(path, data):
    with open(path, "wb") as f:
        f.write(data)


def write_device_b_header(path, data, note):
    """fw_package.h for Device B: the opaque 205,056-byte package (bench use)."""
    if len(data) != PACKAGE_BYTES:
        raise ToolError(f"package is {len(data)} bytes, must be {PACKAGE_BYTES}")
    text = ["// Generated by lfota.py " + TOOL_VERSION + " - do not edit.",
            "// " + note,
            "// Combined FOTA package (V1.19 Appendix B). Device B serves it as raw bytes:",
            "// file offset = 64 x block index. Device B does not parse it.",
            "#pragma once",
            "#include <stdint.h>",
            "",
            f"#define FW_PACKAGE_SIZE {PACKAGE_BYTES}u",
            f"static const uint8_t FW_PACKAGE[FW_PACKAGE_SIZE] = {{",
            c_array(data),
            "};",
            ""]
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(text))


# ---------------------------------------------------------------- commands
def cmd_keygen(args):
    os.makedirs(args.out, exist_ok=True)
    priv_path = os.path.join(args.out, "signing_key.pem")
    if os.path.exists(priv_path) and not args.force:
        raise ToolError(f"{priv_path} exists; use --force to replace it "
                        "(devices with the old public key will reject new packages)")
    key = ec.generate_private_key(ec.SECP256R1())
    write_file(priv_path, key.private_bytes(serialization.Encoding.PEM,
                                            serialization.PrivateFormat.PKCS8,
                                            serialization.NoEncryption()))
    pub = key.public_key()
    write_file(os.path.join(args.out, "public_key.pem"),
               pub.public_bytes(serialization.Encoding.PEM,
                                serialization.PublicFormat.SubjectPublicKeyInfo))
    raw = raw_public_key(pub)
    with open(os.path.join(args.out, "ota_public_key.h"), "w", newline="\n") as f:
        f.write("// Generated by lfota.py keygen - do not edit.\n"
                "// ECDSA P-256 public key, X||Y big-endian (micro-ecc format).\n"
                "#pragma once\n#include <stdint.h>\n\n"
                f"static const uint8_t OTA_PUBLIC_KEY[{len(raw)}] = {{\n{c_array(raw)}\n}};\n")
    print(f"private key : {priv_path}   (keep secret, never put on a device)")
    print(f"public key  : {os.path.join(args.out, 'public_key.pem')}")
    print(f"Device A    : {os.path.join(args.out, 'ota_public_key.h')}")


def cmd_sign(args):
    key = load_private_key(args.key)
    hw_id = parse_u16(args.hw_id, "--hw-id")
    revision = parse_u16(args.revision, "--revision")
    security = parse_u16(args.security_version, "--security-version")
    package = b""
    for slot, path in (("A", args.slot_a), ("B", args.slot_b)):
        image = read_file(path)
        sp, reset = check_image_for_slot(image, slot)
        padded = pad_image(image)
        manifest = build_manifest(key, slot, padded, hw_id, revision, security)
        package += build_region(manifest, padded)
        print(f"slot {slot}: {path}: {len(image)} bytes + {len(padded) - len(image)} "
              f"padding, SP 0x{sp:08X}, reset 0x{reset:08X}")
    # self-check: file length, region offsets, every Device A check
    results = check_package(key.public_key(), package, hw_id, security)
    for slot, (problems, m) in results.items():
        if problems:
            raise ToolError(f"slot {slot}: self-check failed: {problems}")
        print(describe(slot, m))
    os.makedirs(args.out, exist_ok=True)
    name = args.name or f"fota_package_r{revision}"
    bin_path = os.path.join(args.out, name + ".bin")
    write_file(bin_path, package)
    hdr_path = os.path.join(args.out, "fw_package.h")
    write_device_b_header(hdr_path, package,
                          f"{name}.bin: hw 0x{hw_id:04X}, revision {revision}, "
                          f"security {security}, valid signature")
    print(f"package     : {bin_path} ({len(package)} bytes)")
    print(f"Device B    : {hdr_path}")


def cmd_verify(args):
    pub = load_public_key(args.pub)
    hw = parse_u16(args.hw_id, "--hw-id") if args.hw_id else None
    min_sec = parse_u16(args.min_security, "--min-security") if args.min_security else None
    all_ok = True
    for path in args.packages:
        print(f"{path}:")
        try:
            results = check_package(pub, read_file(path), hw, min_sec)
        except ToolError as e:
            print(f"   REJECTED: {e}")
            all_ok = False
            continue
        for slot, (problems, m) in results.items():
            if problems:
                all_ok = False
                print(f"   slot {slot}: REJECTED")
                for p in problems:
                    print(f"      - {p}")
            else:
                print(f"   slot {slot}: OK (revision {m['revision']}, security "
                      f"{m['security']}, {m['count']} units, signature and hash valid)")
    return 0 if all_ok else 1


def cmd_info(args):
    data = read_file(args.input)
    print(f"{args.input}: {len(data)} bytes"
          + ("" if len(data) == PACKAGE_BYTES else f"  (WRONG: must be {PACKAGE_BYTES})"))
    if len(data) != PACKAGE_BYTES:
        return 1
    for slot, region in split_package(data).items():
        m = parse_manifest(region[:MANIFEST_BYTES])
        print(f"format 0x{m['format']:02X}, " + describe(slot, m))
    return 0


def cmd_tamper(args):
    data = bytearray(read_file(args.input))
    if len(data) != PACKAGE_BYTES:
        raise ToolError(f"{args.input} is not a {PACKAGE_BYTES}-byte package")
    base = SLOTS[args.slot]["offset"]
    m = parse_manifest(bytes(data[base:base + MANIFEST_BYTES]))
    if args.mode == "image":         # flip one byte in the middle of the signed image
        pos = base + MANIFEST_BYTES + (m["count"] * UNIT_BYTES) // 2
        data[pos] ^= 0xFF
    elif args.mode == "manifest":    # revision + 1, old signature kept
        struct.pack_into("<H", data, base + 3, (m["revision"] + 1) & U16_MAX)
    elif args.mode == "unsigned":    # signature removed (all zero)
        data[base + SIGNED_BYTES:base + SIGNED_BYTES + SIGNATURE_BYTES] = bytes(SIGNATURE_BYTES)
    elif args.mode == "padding":     # one non-zero manifest padding byte
        data[base + MANIFEST_BYTES - 1] = 0x55
    elif args.mode == "swap-slots":  # each region now holds the other slot's (valid) build
        regions = split_package(bytes(data))
        data = bytearray(regions["B"] + regions["A"])
    write_file(args.out, bytes(data))
    where = "both regions" if args.mode == "swap-slots" else f"slot {args.slot} region"
    print(f"{args.input} -> {args.out} ({args.mode} tampered, {where})")


def cmd_export_header(args):
    write_device_b_header(args.out, read_file(args.input), args.note)
    print(f"Device B header: {args.out}")


def main():
    p = argparse.ArgumentParser(description=f"LoRa FOTA PC tool {TOOL_VERSION} (manifest 0x02)")
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("keygen", help="create signing key pair")
    s.add_argument("--out", default="keys")
    s.add_argument("--force", action="store_true")
    s.set_defaults(func=cmd_keygen)

    s = sub.add_parser("sign", help="build and sign the combined package")
    s.add_argument("--key", required=True, help="signing_key.pem")
    s.add_argument("--slot-a", required=True, help=".bin linked at 0x0800D000")
    s.add_argument("--slot-b", required=True, help=".bin linked at 0x08026000")
    s.add_argument("--hw-id", required=True, help="hardware ID, 0..65535 (e.g. 0x0001)")
    s.add_argument("--revision", required=True, help="firmware revision, 0..65535")
    s.add_argument("--security-version", required=True, help="anti-rollback value, 0..65535")
    s.add_argument("--out", required=True, help="output folder")
    s.add_argument("--name", help="package file name without .bin")
    s.set_defaults(func=cmd_sign)

    s = sub.add_parser("verify", help="check packages as Device A will")
    s.add_argument("--pub", required=True, help="public_key.pem")
    s.add_argument("--hw-id", help="expected hardware ID")
    s.add_argument("--min-security", help="lowest allowed security version")
    s.add_argument("packages", nargs="+")
    s.set_defaults(func=cmd_verify)

    s = sub.add_parser("info", help="print manifests and block addresses")
    s.add_argument("input")
    s.set_defaults(func=cmd_info)

    s = sub.add_parser("tamper", help="make a broken test copy of a package")
    s.add_argument("--in", dest="input", required=True)
    s.add_argument("--mode", required=True,
                   choices=["image", "manifest", "unsigned", "padding", "swap-slots"])
    s.add_argument("--slot", choices=["A", "B"], default="B",
                   help="region to break (default B; ignored for swap-slots)")
    s.add_argument("--out", required=True)
    s.set_defaults(func=cmd_tamper)

    s = sub.add_parser("export-header", help="fw_package.h for Device B from a package")
    s.add_argument("--in", dest="input", required=True)
    s.add_argument("--note", default="custom package")
    s.add_argument("--out", required=True)
    s.set_defaults(func=cmd_export_header)

    args = p.parse_args()
    try:
        return args.func(args) or 0
    except (ToolError, OSError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
