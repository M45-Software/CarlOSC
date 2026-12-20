# SPDX-License-Identifier: MPL-2.0
"""Rasterize the ZT703S text face into packed 4-bit coverage masks."""
from itertools import groupby
from pathlib import Path

import freetype as ft
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
FONT = ROOT / "vendor/fonts/IBMPlexMono-Medium.ttf"
OUTPUT = ROOT / "src/text_rom.inc"
# Space advances without ink. @ and u are the display's ohm and micro unit tokens.
LABELS = "".join(chr(code) for code in range(33, 127))
READINGS = "0123456789-.OL"
# Menus use capitals. Keep native two-cell lowercase masks for engineering units.
# Filenames are displayed in capitals. The small face can also display case-sensitive data.
UNIT_LOWERCASE = "dhikmnpusz"
LARGE_LABELS = "".join(c for c in LABELS if not c.islower() or c in UNIT_LOWERCASE)
SIZES = {1: LABELS, 2: LARGE_LABELS, 3: "VAmuFC^kM@np", 6: READINGS, 14: READINGS, 1.5: LARGE_LABELS}

# The small face has a six-pixel advance and a seven-pixel cap line.
# Each hexadecimal digit is the coverage of one LCD pixel, with f solid.
# The first number is the top row relative to the cap line.
SMALL_LABELS = {
    "0": (0, "3cec3 d000d f000f f000f f000f d000d 3cec3"),
    "1": (0, "08f00 6ef00 20f00 00f00 00f00 00f00 8fff8"),
    "2": (0, "5dfd5 b404e 0000e 002d8 02d80 1d800 fffff"),
    "3": (0, "4dfd4 b404e 0000e 02ed6 0000e b404e 4dfd4"),
    "4": (0, "002f0 00af0 069f0 3b0f0 c40f0 fffff 000f0"),
    "5": (0, "cfff8 f0000 f0000 dcfd5 0004f c404d 4dfd4"),
    "6": (0, "4dfd5 c404b e0000 fefd5 f000f e000e 4dfd4"),
    "7": (0, "fffff 0003e 000b6 004d0 00b60 03e00 0c500"),
    "8": (0, "4dfd4 e000e c000c 3efe3 e000e f000f 5dfd5"),
    "9": (0, "4dfd4 e000e f000f 5dfef 0000e b404c 5dfd4"),

    "A": (0, "04f40 09a90 0e0e0 4a0a4 8fff8 c303c f000f"),
    "B": (0, "fffd4 f000e f000c fffe4 f000e f000f fffd4"),
    "C": (0, "4dfd4 d404c f0000 f0000 f0000 d404c 4dfd4"),
    "D": (0, "fffb2 f003b f000e f000f f000e f003b fffb2"),
    "E": (0, "fffff f0000 f0000 ffff0 f0000 f0000 fffff"),
    "F": (0, "fffff f0000 f0000 fffe0 f0000 f0000 f0000"),
    "G": (0, "4dfd4 d404c f0000 f0cff f000f d404f 4dfce"),
    "H": (0, "f000f f000f f000f fffff f000f f000f f000f"),
    "I": (0, "bfffb 00f00 00f00 00f00 00f00 00f00 bfffb"),
    "J": (0, "0cfff 0000f 0000f 0000f 0000f e404e 4dfd4"),
    "K": (0, "f003e f02d5 f2d50 ffd00 f2d60 f02d8 f003e"),
    "L": (0, "f0000 f0000 f0000 f0000 f0000 f0000 fffff"),
    "M": (0, "f404f fe0ef f4f4f f090f f000f f000f f000f"),
    "N": (0, "f600f fd00f f8a0f f0f0f f0a8f f00df f006f"),
    "O": (0, "4dfd4 d303d f000f f000f f000f d303d 4dfd4"),
    "P": (0, "fffd4 f000e f000e fffd4 f0000 f0000 f0000"),
    "Q": (0, "4dfd4 d303d f000f f000f f000f d303d 4dfd4 003b0 0008d"),
    "R": (0, "fffd4 f000e f000e fffd4 f0b30 f03b0 f006e"),
    "S": (0, "5dfd5 e404b e0000 5dfd5 0000e b404e 5dfd5"),
    "T": (0, "fffff 00f00 00f00 00f00 00f00 00f00 00f00"),
    "U": (0, "f000f f000f f000f f000f f000f e000e 4dfd4"),
    "V": (0, "f000f d303d 9a0a9 4d0d4 0e0e0 09a90 04f40"),
    "W": (0, "f000f f000f e040e d2c2d c888c b93ab 9b0b9"),
    "X": (0, "e000e 8a0a8 0c6c0 04f40 0c6c0 8a0a8 e000e"),
    "Y": (0, "e000e 8a0a8 0c6c0 04f40 00f00 00f00 00f00"),
    "Z": (0, "fffff 0004d 003d5 02d50 1d600 d6000 fffff"),

    "a": (2, "4dfd4 b404e 4dfef e000f 4dfcf"),
    "b": (0, "f0000 f0000 fefd4 f000e f000f f000e fefd4"),
    "c": (2, "4dfd4 d404b f0000 d404b 4dfd4"),
    "d": (0, "0000f 0000f 4dfef e000f f000f e000f 4dfef"),
    "e": (2, "4dfd4 e000e ffffd e0000 4dfd5"),
    "f": (0, "004df 00e04 8fffd 00f00 00f00 00f00 00f00"),
    "g": (2, "4dfef e000f e000f 4dfef 0000e d404c 5dfd4"),
    "h": (0, "f0000 f0000 fefd4 f000f f000f f000f f000f"),
    "i": (0, "00f00 00000 8ff00 00f00 00f00 00f00 bfffb"),
    "j": (0, "000f0 00000 08ff0 000f0 000f0 000f0 000f0 900e0 4df50"),
    "k": (0, "f0000 f0000 f02d8 f2d80 ffd00 f2d80 f02d8"),
    "l": (0, "8ff00 00f00 00f00 00f00 00f00 00f00 bfffb"),
    "m": (2, "fcfcf f0f0f f0f0f f0f0f f0f0f"),
    "n": (2, "fefd4 f000f f000f f000f f000f"),
    "o": (2, "4dfd4 e000e f000f e000e 4dfd4"),
    "p": (2, "fefd4 f000e f000f f000e fefd4 f0000 f0000"),
    "q": (2, "4dfef e000f f000f e000f 4dfef 0000f 0000f"),
    "r": (2, "0fce8 0f004 0f000 0f000 0f000"),
    "s": (2, "5dfd4 e0000 5dfd5 0000e 4dfd5"),
    "t": (0, "00e00 00f00 8fffd 00f00 00f00 00e04 004df"),
    "u": (2, "f000f f000f f000f e000f fdfcf f0000 f0000"),
    "v": (2, "e000e 9a0a9 4c0c4 0b6b0 03f30"),
    "w": (2, "f000f e060e d2c2d b8a8b 9b0b9"),
    "x": (2, "e000e 7a0a7 04f40 7a0a7 e000e"),
    "y": (2, "e000e 9a0a9 4c0c4 0b6b0 03f30 08a00 bd300"),
    "z": (2, "fffff 003d6 03d60 3d600 fffff"),

    "!": (0, "00f00 00f00 00f00 00e00 00800 00000 00f00"),
    '"': (0, "0f0f0 0f0f0 0c0c0"),
    "#": (0, "00e0c 00c0b 0ffff 0b0b0 ffff0 c0b00 b0a00"),
    "$": (-1, "00900 5dfd5 e0f0a e0f00 5dfd5 00f0e a0f0e 5dfd5 00900"),
    "%": (0, "cb04d bb0a5 ca390 01d10 093ac a50bb d40bc"),
    "&": (0, "5dfd4 d000c b4049 4ee40 e067e e03c4 5de6d"),
    "'": (0, "00f00 00f00 00c00"),
    "(": (0, "004d0 00b40 04c00 08a00 08a00 04c00 00b40 004d0"),
    ")": (0, "0d400 04b00 00c40 00a80 00a80 00c40 04b00 0d400"),
    "*": (1, "00c00 b4f4b 4dcd4 09a90 4b0b4"),
    "+": (2, "00f00 fffff 00f00 00f00"),
    ",": (5, "000c0 006d0 00b40"),
    "-": (3, "fffff"),
    ".": (6, "ee"),
    "/": (-1, "0004b 000b4 003d0 00970 01d10 07a00 0c300 4b000 b4000"),
    ":": (2, "00ee0 00000 00000 00000 00ee0"),
    ";": (2, "00ee0 00000 00000 000c0 006d0 00b40"),
    "<": (1, "0004c 004c4 4c400 c4000 4c400 004c4"),
    "=": (3, "fffff 00000 fffff"),
    ">": (1, "c4000 4c400 004c4 0004c 004c4 4c400"),
    "?": (0, "4dfd4 c404e 0000e 00bd4 00b00 00000 00f00"),
    "@": (0, "4dfd4 e000e f000f d000d 93039 4a0a4 fd0df"),
    "[": (0, "0fff0 0f000 0f000 0f000 0f000 0f000 0f000 0f000 0fff0"),
    "\\": (-1, "b4000 4b000 0d300 07900 01d10 00970 003c0 000b4 0004b"),
    "]": (0, "0fff0 000f0 000f0 000f0 000f0 000f0 000f0 000f0 0fff0"),
    "^": (0, "03f30 0b6b0 4b0b4 c303c"),
    "_": (7, "fffff"),
    "`": (-1, "0e400 04c00 00180"),
    "{": (0, "00adf 00e04 00e00 04b00 0e900 04b00 00e00 00e04 00adf"),
    "|": (0, "00f00 00f00 00f00 00f00 00f00 00f00 00f00 00f00 00f00"),
    "}": (0, "fda00 40e00 00e00 00b40 009e0 00b40 00e00 40e00 fda00"),
    "~": (3, "5e206 603e5"),
}

# Hand-fit the larger H and M in their existing monospaced cells.
HINTED_LABELS = {
    (2, "H"): ("ff000000ff",) * 6 + ("ffffffffff",) * 2 + ("ff000000ff",) * 6,
    (2, "M"): (
        "ff900009ff",
        "fff2002fff",
        "fffa00afff",
        "ff8f22f8ff",
        "ff1faaf1ff",
        "ff09ff90ff",
        "ff02ff20ff",
        "ff009900ff",
    ) + ("ff000000ff",) * 6,
}


# Five digits, the decimal point and the sign fit beside the meter's unit column.
LARGE_DIGIT, LARGE_POINT, LARGE_MINUS = 39, 14, 22


def small_label(char):
    y, grid = SMALL_LABELS[char]
    rows = grid.split()
    width = len(rows[0])
    assert all(len(row) == width for row in rows)
    mask = Image.frombytes("L", (width, len(rows)),
                           bytes(int(value, 16) for row in rows for value in row))
    left, top, right, bottom = mask.getbbox()
    return (left, y + top, right - left, bottom - top), mask.crop((left, top, right, bottom)).tobytes()


def glyph(face, char, scale):
    if scale == 1:
        return small_label(char)
    rows = HINTED_LABELS.get((scale, char))
    if rows:
        width = len(rows[0])
        assert all(len(row) == width for row in rows)
        x = (6 * scale - width) // 2
        return (x, 0, width, len(rows)), bytes(int(value, 16) for row in rows for value in row)
    symbol = "°" if scale == 3 and char == "^" else {"@": "Ω", "-": "−", "u": "µ"}.get(char, char)
    if not face.get_char_index(ord(symbol)):
        raise ValueError(f"Font lacks {symbol!r}")

    cell = int((3 if char == "." else 6) * scale)
    if scale == 14:
        cell = {".": LARGE_POINT, "-": LARGE_MINUS}.get(char, LARGE_DIGIT)
    ppem = int(10 * scale)
    baseline = int(7 * scale)
    horizontal_ppem = 72 if scale == 14 else ppem
    if char == "0":
        # Keep menu and larger-label zeros narrower than the letter O.
        horizontal_ppem = {1.5: 13, 2: 16}.get(scale, horizontal_ppem)
    # Request grid fitting on both axes, then rasterize the fitted outline in
    # grayscale. Keep a gutter even on wide glyphs such as W and the ohm sign.
    for horizontal in range(horizontal_ppem, 0, -1):
        face.set_pixel_sizes(horizontal, ppem)
        face.load_char(symbol, ft.FT_LOAD_FORCE_AUTOHINT | ft.FT_LOAD_TARGET_MONO)
        face.glyph.render(ft.FT_RENDER_MODE_NORMAL)
        bitmap = face.glyph.bitmap
        image = Image.frombytes("L", (bitmap.width, bitmap.rows), bytes(bitmap.buffer),
                                "raw", "L", bitmap.pitch)
        image = image.point(lambda value: (value * 15 + 127) // 255)
        bounds = image.getbbox()
        if bounds is None:
            raise ValueError(f"Empty glyph for {symbol!r} at scale {scale}")
        image = image.crop(bounds)
        if image.width < cell:
            if char == "0":
                # Keep the original antialiased outer stroke of zero, dropping its isolated dot.
                ring = image.point(lambda value: 255 if value else 0)
                start = next(i for i, value in enumerate(ring.tobytes()) if value)
                ImageDraw.floodfill(ring, (start % ring.width, start // ring.width), 128)
                image.paste(0, mask=ring.point(lambda value: 0 if value == 128 else 255))
            x = (cell - image.width) // 2
            y = baseline - face.glyph.bitmap_top + bounds[1]
            # Center division slashes on the capitals in compact scale readouts.
            if char in "/\\":
                y = (baseline - image.height) // 2
            return (x, y, image.width, image.height), image.tobytes()
    raise ValueError(f"{symbol!r} does not fit its cell at scale {scale}")


def pack(alpha):
    return bytes(value | (following << 4) for value, following in zip(alpha[::2], (alpha + b"\0")[1::2]))


def pack_rows(alpha, width):
    # Each run carries 4-bit grayscale coverage and a length of 1 to 16 pixels.
    for row in range(0, len(alpha), width):
        for value, samples in groupby(alpha[row:row + width]):
            count = sum(1 for _ in samples)
            for start in range(0, count, 16):
                yield (value << 4) | (min(count - start, 16) - 1)


def emit():
    lines = [
        "// Generated by tools/generate_text_rom.py from IBM Plex Mono Medium (SIL OFL).",
        "// See vendor/fonts/OFL.txt. Small masks are nibble-packed; large masks use row runs.",
        "",
    ]
    lines.append(f"constexpr int LargeDigitAdvance = {LARGE_DIGIT}, LargePointAdvance = {LARGE_POINT}, LargeMinusAdvance = {LARGE_MINUS};")
    assert set(SMALL_LABELS) == set(LABELS)
    for scale, characters in SIZES.items():
        face = ft.Face(str(FONT))
        values = bytearray()
        entries = []
        for char in characters:
            (x, y, width, height), alpha = glyph(face, char, scale)
            literal = char.replace("\\", "\\\\").replace("'", "\\'")
            entries.append(f"    {{'{literal}', {x}, {y}, {width}, {height}, {len(values)}}},")
            values.extend(pack_rows(alpha, width) if scale >= 6 else pack(alpha))
        if len(values) > 65535:
            raise ValueError(f"Scale {scale} exceeds the glyph offset field")
        name = "Menu" if scale == 1.5 else scale
        lines.append(f"constexpr MaskGlyph Glyphs{name}[] = {{")
        lines.extend(entries)
        lines.extend(["};", f"constexpr uint8_t Pixels{name}[] = {{"])
        for i in range(0, len(values), 16):
            lines.append("    " + ", ".join(f"0x{v:02x}" for v in values[i:i + 16]) + ",")
        lines.extend(["};", f"constexpr FontRom Rom{name}{{Glyphs{name}, Pixels{name}}};", ""])
    return "\n".join(lines)


if __name__ == "__main__":
    OUTPUT.write_text(emit(), encoding="ascii")
