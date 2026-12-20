# SPDX-License-Identifier: MPL-2.0
"""Build or verify CarlOSC's ZT703S OpenOSC Recovery image."""
import argparse
from pathlib import Path
import re
import struct
from zlib import crc32

VECTOR = 0x08040400
BOARD = 0x37303353
HEADER = 1024
APPLICATION = VECTOR - HEADER
FACTORY_BYTES = 0x20000
FORMAT = struct.Struct("<8s6I32s")
CRC_OFFSET = FORMAT.size


def check_payload(payload):
    if not 8 <= len(payload) <= 0x08200000 - VECTOR:
        raise ValueError("Payload does not fit the ZT703S application slot")
    stack, reset = struct.unpack_from("<II", payload)
    if stack % 8 or not 0x20000000 < stack <= 0x2001FF00:
        raise ValueError("Initial stack is outside the expected DTCM range")
    if not reset & 1 or not VECTOR + 8 <= (reset & ~1) < VECTOR + len(payload):
        raise ValueError("Reset vector is outside the Thumb application")


def firmware_label():
    header = (Path(__file__).resolve().parents[1] / "src" / "version.hpp").read_text()
    version = re.search(r'^#define CARLOSC_VERSION "([0-9.]+)"$', header, re.MULTILINE)
    build = re.search(r"FirmwareBuild = ([0-9]+);", header)
    if not version or not build:
        raise ValueError("Firmware version is missing from src/version.hpp")
    return f"CarlOSC {version[1]}-{build[1]}"


def package(payload, version=None):
    if version is None:
        version = firmware_label()
    if not 1 <= len(version) < 32 or not version.isascii() or not version.isprintable():
        raise ValueError("Version must contain 1–31 printable ASCII bytes")
    check_payload(payload)
    header = bytearray(HEADER)
    FORMAT.pack_into(header, 0, b"OPENOSC1", 1, HEADER, BOARD, VECTOR, len(payload), crc32(payload), version.encode("ascii"))
    struct.pack_into("<I", header, CRC_OFFSET, crc32(header))
    return header + payload


def check_image(image):
    if len(image) < HEADER + 8:
        raise ValueError("Truncated application image")
    magic, fmt, size, board, address, count, payload_crc, version = FORMAT.unpack_from(image)
    if magic != b"OPENOSC1" or fmt != 1 or size != HEADER or version[-1] != 0:
        raise ValueError("Invalid OpenOSC application header")
    if board != BOARD:
        raise ValueError("Application image is for a different board")
    if address != VECTOR or count != len(image) - HEADER:
        raise ValueError("Application image size or load address is invalid")
    header = bytearray(image[:HEADER])
    expected_crc, = struct.unpack_from("<I", header, CRC_OFFSET)
    struct.pack_into("<I", header, CRC_OFFSET, 0)
    if crc32(header) != expected_crc:
        raise ValueError("Application header CRC mismatch")
    payload = memoryview(image)[HEADER:]
    if crc32(payload) != payload_crc:
        raise ValueError("Application payload CRC mismatch")
    check_payload(payload)
    return version.split(b"\0", 1)[0].decode("ascii", errors="backslashreplace"), count


def check_readback(image, readback):
    if len(readback) < len(image):
        raise ValueError(f"Readback must contain at least {len(image)} bytes starting at 0x{APPLICATION:08X}")
    actual = memoryview(readback)[:len(image)]
    if actual != image:
        offset = next(i for i, (found, expected) in enumerate(zip(actual, image)) if found != expected)
        raise ValueError(f"Application readback differs at 0x{APPLICATION + offset:08X}")


def check_factory(before, after):
    if len(before) != FACTORY_BYTES or len(after) != FACTORY_BYTES:
        raise ValueError("Both factory backups must be 128 KiB")
    if before != after:
        raise ValueError("Factory block differs between backups")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="linked .bin, or format 1 .OSC with --check")
    parser.add_argument("output", nargs="?", type=Path, help="destination .OSC when packaging")
    label = parser.add_mutually_exclusive_group()
    label.add_argument("--version", help="override the firmware label")
    label.add_argument("--variant", help="append a bench variant to the firmware label")
    parser.add_argument("--check", action="store_true", help="verify a format 1 application package")
    parser.add_argument("--readback", type=Path, help="compare a flash dump from 0x08040000 with the package")
    parser.add_argument("--factory-before", type=Path, help="128 KiB factory backup taken before the update")
    parser.add_argument("--factory-after", type=Path, help="128 KiB factory backup taken after the update")
    args = parser.parse_args()
    if bool(args.factory_before) != bool(args.factory_after):
        parser.error("supply --factory-before and --factory-after together")
    try:
        if args.check:
            if args.output:
                parser.error("--check does not take an output path")
            image = args.input.read_bytes()
            version, size = check_image(image)
            if args.readback:
                check_readback(image, args.readback.read_bytes())
            if args.factory_before:
                check_factory(args.factory_before.read_bytes(), args.factory_after.read_bytes())
            print(f"Verified ZT703S application {version!r} ({size} payload bytes)")
            if args.readback:
                print("Application flash matches the package")
            if args.factory_before:
                print("Factory backups match byte for byte")
        else:
            if not args.output or args.readback or args.factory_before:
                parser.error("packaging requires an output path, and readback and backup checks require --check")
            version = f"{firmware_label()} {args.variant}" if args.variant else args.version
            args.output.write_bytes(package(args.input.read_bytes(), version))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
