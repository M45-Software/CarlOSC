#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Render and refresh the firmware screenshots referenced by the README and manual."""

import argparse
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import zlib


ROOT = Path(__file__).resolve().parents[1]
SCREENSHOT = re.compile(r"!\[[^\]\n]*\]\(((?:docs/)?screenshots/([a-z0-9-]+)\.png)\)")


def png_chunk(kind, payload):
    return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", zlib.crc32(kind + payload))


def encode_preview(path):
    magic, dimensions, maximum, rgb = path.read_bytes().split(b"\n", 3)
    if (magic, dimensions, maximum) != (b"P6", b"320 240", b"255") or len(rgb) != 320 * 240 * 3:
        raise ValueError(f"expected a 320×240 CarlOSC preview in {path.name}")
    stride = 320 * 3
    scanlines = b"".join(b"\0" + rgb[start:start + stride] for start in range(0, len(rgb), stride))
    header = struct.pack(">IIBBBBB", 320, 240, 8, 2, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + png_chunk(b"IHDR", header) +
            png_chunk(b"IDAT", zlib.compress(scanlines, level=9)) + png_chunk(b"IEND", b""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="report stale or missing PNGs")
    args = parser.parse_args()
    targets = {}
    for page in (ROOT / "README.md", ROOT / "docs/manual.md"):
        images = SCREENSHOT.findall(page.read_text(encoding="utf-8"))
        if not images:
            parser.error(f"{page.name} references no screenshots")
        for path, source in images:
            image = page.parent / path
            if image.parent != ROOT / "docs/screenshots":
                parser.error(f"unexpected screenshot path in {page.name}: {path}")
            targets[image] = source
    with tempfile.TemporaryDirectory(prefix="carlosc-ui-") as folder:
        subprocess.run([str(ROOT / "build/preview"), folder], check=True)
        previews = {image: encode_preview(Path(folder) / f"{source}.ppm") for image, source in targets.items()}
    stale = [path for path, png in previews.items() if not path.exists() or path.read_bytes() != png]
    if args.check and stale:
        parser.exit(1, "Run make screenshots to refresh:\n" + "\n".join(str(path.relative_to(ROOT)) for path in stale) + "\n")
    for path in stale:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(previews[path])
    print(f"{len(previews)} screenshots checked, {len(stale)} updated")


if __name__ == "__main__":
    main()
