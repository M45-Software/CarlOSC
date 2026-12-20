# SPDX-License-Identifier: MPL-2.0
"""List and download CarlOSC files over its USB serial port."""

import argparse
import csv
from pathlib import Path
import tempfile

FOLDERS = ("SCREENSHOTS", "LOGS", "CAPTURES", "DECODE", "FRA")


def send(port, command):
    data = (command + "\n").encode("ascii")
    if port.write(data) != len(data):
        raise OSError("Incomplete USB command")


def query(port, command):
    send(port, command)
    data = port.read_until(b"\n", 8192)
    if not data.endswith(b"\n"):
        raise OSError(f"Incomplete reply to {command}")
    return data.decode("ascii").rstrip("\r\n")


def check_error(port):
    error = query(port, "SYST:ERR?")
    if error.split(",", 1)[0] != "0":
        raise ValueError(f"Instrument reported {error}")


def catalog(port, folder):
    offset = 0
    while True:
        line = query(port, f'MMEM:CAT? "{folder}",{offset}')
        check_error(port)
        fields = next(csv.reader([line], strict=True))
        total, count = map(int, fields[:2])
        if min(count, total) < 0 or len(fields) != 2 + 2 * count or offset + count > total:
            raise ValueError("Inconsistent file catalog, run the listing again")
        for name, size in zip(fields[2::2], fields[3::2]):
            yield name, int(size)
        offset += count
        if offset == total:
            return
        if not count:
            raise ValueError("Device did not return the next catalog page")


def read_exact(port, count):
    data = bytearray()
    while len(data) < count:
        chunk = port.read(count - len(data))
        if not chunk:
            raise OSError("USB file transfer timed out or disconnected")
        data.extend(chunk)
    return data


def download(port, remote, destination):
    folder, _, name = remote.partition("/")
    if (folder.upper() not in FOLDERS or not name or not name.isascii() or not name.isprintable()
            or any(c in name for c in '/\\:*?"<>|') or name.endswith((".", " "))):
        raise ValueError("Expected a folder and a single file name from the device catalog")
    send(port, f'MMEM:DATA? "{folder.upper()}/{name}"')
    prefix = read_exact(port, 2)
    if prefix == b"NA":
        if read_exact(port, 2) == b"N\n":
            check_error(port)
        raise ValueError("File is unavailable")
    if prefix[0] != ord("#") or not ord("1") <= prefix[1] <= ord("9"):
        raise ValueError("Invalid binary file header")
    digits = read_exact(port, prefix[1] - ord("0"))
    if not digits.isdigit():
        raise ValueError("Invalid binary file size")
    size = int(digits)
    remaining = size
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=destination.parent, delete=False) as output:
            temporary = Path(output.name)
            while remaining:
                chunk = read_exact(port, min(remaining, 32768))
                output.write(chunk)
                remaining -= len(chunk)
        if read_exact(port, 1) != b"\n":
            raise ValueError("Missing file terminator")
        # A device-side read failure can pad the remaining block and still return its advertised size.
        check_error(port)
        temporary.replace(destination)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return size


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="USB serial port, for example COM4 or /dev/ttyACM0")
    actions = parser.add_subparsers(dest="action", required=True)
    listing = actions.add_parser("list", help="list files and their sizes in bytes")
    listing.add_argument("folder", nargs="?", choices=FOLDERS, type=str.upper)
    get = actions.add_parser("get", help="download one file, replacing the destination on success")
    get.add_argument("remote", help="device path from the listing")
    get.add_argument("destination", type=Path)
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.exit(1, "Install pyserial with: python -m pip install pyserial\n")
    try:
        with serial.Serial(args.port, 115200, timeout=10, write_timeout=10) as port:
            identity = query(port, "*IDN?")
            if not identity.startswith("CarlOSC,"):
                raise ValueError(f"Unexpected instrument {identity!r}")
            if args.action == "get":
                size = download(port, args.remote, args.destination)
                print(f"Saved {size} bytes to {args.destination}")
            else:
                for folder in (args.folder,) if args.folder else FOLDERS:
                    for name, size in catalog(port, folder):
                        print(f"{size:>10}  {folder}/{name}")
    except (OSError, ValueError, csv.Error) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
