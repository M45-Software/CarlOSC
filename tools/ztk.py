# SPDX-License-Identifier: MPL-2.0
"""Build and verify factory USB update packages for the ZOYI ZT703S."""

import argparse
import hashlib
from pathlib import Path
import struct
import tempfile

if __package__:
    from . import ztk_codec
else:
    import ztk_codec

HEADER = struct.Struct("<II8s")
MODEL = b"OSC7EF91"
MAX_PAYLOAD = 768 * 1024
STOCK_V1627_SHA256 = "cbe4780684a71b4482a103f3416ed22af57b9f6c7b5dc2ef25d10fbf582454a3"


def encode_header(encoded_size, header_word):
    if not 8 <= encoded_size <= MAX_PAYLOAD or encoded_size % 8:
        raise ValueError("expected 8-byte blocks up to the factory limit of 768 KiB")
    if not 0 <= header_word <= 0xffff:
        raise ValueError("checksum is outside the 16-bit range")
    return HEADER.pack(encoded_size, header_word, MODEL)


def inspect(container):
    if len(container) < HEADER.size:
        raise ValueError("truncated ZTK header")
    size, word, tag = HEADER.unpack_from(container)
    if tag != MODEL:
        raise ValueError("missing ZT703S model tag")
    if size != len(container) - HEADER.size:
        raise ValueError("declared payload length differs from file length")
    encode_header(size, word)
    return size, word


def pad_application(binary):
    if not 8 <= len(binary) <= MAX_PAYLOAD:
        raise ValueError("application must be between 8 bytes and 768 KiB")
    return binary + b'\xff' * (-len(binary) % 8)


def pack(binary):
    padded = pad_application(binary)
    header = encode_header(len(padded), ztk_codec.checksum(padded))
    return header + ztk_codec.transform(padded, MODEL, decode=False)


def unpack(container):
    _, expected = inspect(container)
    padded = ztk_codec.transform(container[HEADER.size:], MODEL, decode=True)
    if ztk_codec.checksum(padded) != expected:
        raise ValueError("factory payload checksum mismatch")
    return padded


def verify_binary(decoded, binary):
    if decoded != pad_application(binary):
        raise ValueError("decoded application differs from the supplied binary")


def write_result(source, destination, data):
    if source.resolve() == destination.resolve():
        raise ValueError("choose an output path distinct from the input")
    with tempfile.TemporaryDirectory(dir=destination.parent) as staging:
        pending = Path(staging) / "output"
        pending.write_bytes(data)
        pending.replace(destination)



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path, help="input .ZTK, or raw application with --pack")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--pack", metavar="OUTPUT.ZTK", type=Path,
                      help="encode the raw application and verify every byte before writing")
    mode.add_argument("--unpack", metavar="OUTPUT.BIN", type=Path,
                      help="write the checksum-verified application including its alignment padding")
    mode.add_argument("--compare-bin", metavar="APP.BIN", type=Path,
                      help="compare every decoded byte with a raw application and its expected padding")
    mode.add_argument("--verify-stock-v1627", action="store_true",
                      help="also require the SHA-256 of the manufacturer's v1.6.27 package")
    args = parser.parse_args()
    try:
        data = args.file.read_bytes()
        if args.pack:
            container = pack(data)
            verify_binary(unpack(container), data)
            write_result(args.file, args.pack, container)
        else:
            container = data
            if args.verify_stock_v1627 and hashlib.sha256(data).hexdigest() != STOCK_V1627_SHA256:
                raise ValueError("SHA-256 differs from the reference ZOYI v1.6.27 download")
            decoded = unpack(container)
            if args.compare_bin:
                verify_binary(decoded, args.compare_bin.read_bytes())
            if args.unpack:
                write_result(args.file, args.unpack, decoded)
        size, checksum = inspect(container)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{args.file}: {error}\n")
    print(f"Verified ZT703S package ({size} encoded bytes, factory checksum 0x{checksum:04x})")
    print(f"SHA-256 {hashlib.sha256(container).hexdigest()}")
    if args.pack or args.compare_bin:
        print("Full decoded payload matches the supplied application and its padding.")


if __name__ == "__main__":
    main()
