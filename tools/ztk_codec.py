# SPDX-License-Identifier: MPL-2.0
"""ZT703S factory block encoding. Format sources are in docs/technical-reference.md."""

from functools import lru_cache

# FIPS 46-3, Appendix 1. Each string is one DES substitution box in row order.
DES_BOXES = (
    "e4d12fb83a6c59070f74e2d1a6cb953841e8d62bfc973a50fc8249175b3ea06d",
    "f18e6b34972dc05a3d47f28ec01a69b50e7ba4d158c6932fd8a13f42b67c05e9",
    "a09e63f51dc7b428d709346a285ecbf1d6498f30b12c5ae71ad069874fe3b52c",
    "7de3069a1285bc4fd8b56f03472c1ae9a690cb7df13e52843f06a1d8945bc72e",
    "2c417ab6853fd0e9eb2c47d150fa3986421bad78f9c5630eb8c71e2d6f09a453",
    "c1af92680d34e75baf427c9561de0b389ef528c3704a1db6432c95fabe17608d",
    "4b2ef08d3c975a61d0b7491ae35c2f8614bdc37eaf6805926bd814a7950fe23c",
    "d2846fb1a93e50c71fd8a374c56b0e927b419ce206adf35821e74a8dfc90356b",
)

KEY_BITS = (
    57, 49, 41, 33, 25, 17, 9, 1,
    58, 50, 42, 34, 26, 18, 10, 2,
    59, 51, 43, 35, 27, 19, 11, 3,
    60, 52, 44, 36, 63, 55, 47, 39,
    31, 23, 15, 7, 62, 54, 46, 38,
    30, 22, 14, 6, 61, 53, 45, 37,
    29, 21, 13, 5, 28, 20, 12, 4,
)

ROUND_BITS = (
    14, 17, 11, 24, 1, 5, 3, 28,
    15, 6, 21, 10, 23, 19, 12, 4,
    26, 8, 16, 7, 27, 20, 13, 2,
    41, 52, 31, 37, 47, 55, 30, 40,
    51, 34, 33, 48, 44, 49, 39, 56,
    34, 53, 46, 42, 50, 36, 29, 32,
)

OUTPUT_BITS = (
    16, 7, 20, 21, 29, 12, 28, 17,
    1, 15, 23, 26, 5, 18, 31, 10,
    2, 8, 24, 14, 32, 27, 3, 9,
    19, 13, 30, 6, 22, 11, 4, 25,
)

# Final CRC input selected by the factory loader (file offset 0x10a94).
CRC_SUFFIX = bytes.fromhex(
    "32 7c 89 00 ed d9 68 77 00 00 00 59 00 00 00 00 "
    "00 00 00 00 d6 9f dc a8 18 17 aa 90 43 73 27 f6 "
    "b9 68 ed f4 de d4 09 fe e6 1c 1c 84 dd e8 0b 99 "
    "29 27 00 00 00 00 0f 03 00 e6 00 00 00 99 b7 33 "
    "52 76 94 15 00 f3 7c 00 00 26 14 9e 98 8f 00 00 "
    "00 6a 31 16 8f 8c 05 96 00 e7 b7 3f 36 00 00 00 "
    "00 00 00 00 af 66 9e d0 38 5d 8a 6c 20 b9 54 22 "
    "00 7c ed 04 4c 80 38 74 86 ed cb fa 57 cb dc 19 "
    "e2 2e 1d df 55 06 e5 cb 01 00 00 00 00 00 00 00 "
    "00 00 00 9a 31 00 86 db d0 bc 54 16 13 15 86 00 "
    "4e 44 bd 7f 9a 15 15 90 01 ea 49 b5 16 53 a7 8a "
    "ea f0 2f bd 34 00 00 00 00 00 00 00 00 00 00 00 "
    "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
    "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
    "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
    "00 00 00 00 00 00 00 00 00 cc 31 aa 2c 53 2e 00 "
)


def select_bits(number, width, positions):
    """Gather bits in the one-based, most-significant-first order used by DES."""
    result = 0
    for position in positions:
        result = 2 * result + ((number >> (width - position)) & 1)
    return result


# On the wire each octet is traversed least-significant bit first. Fold that
# convention into the initial permutation and derive its exact inverse.
WIRE_BITS = tuple((7 - column) * 8 + row for row in (7, 5, 3, 1, 8, 6, 4, 2)
                  for column in range(8))
INVERSE_WIRE_BITS = tuple(WIRE_BITS.index(i) + 1 for i in range(1, 65))


def round_tables(model):
    wire_key = sum(((byte >> bit) & 1) << (63 - 8 * index - bit)
                   for index, byte in enumerate(model) for bit in range(8))
    selected = select_bits(wire_key, 64, KEY_BITS)
    halves = [selected >> 28, selected & 0xfffffff]
    boxes = []
    for index, digits in enumerate(DES_BOXES):
        substitutions = []
        for address in range(64):
            row = 2 * (address >> 5) + (address & 1)
            column = (address >> 1) & 15
            digit = int(digits[16 * row + column], 16)
            if (index, row, column) in ((5, 1, 6), (6, 1, 5)):
                digit = 0
            # The device emits each four-bit substitution LSB first.
            placed = select_bits(digit, 4, (4, 3, 2, 1)) << (28 - 4 * index)
            substitutions.append(select_bits(placed, 32, OUTPUT_BITS))
        boxes.append(substitutions)

    rounds = []
    for shift in (1, 1, 2, 2, 2, 2, 2, 2, 1, 2, 2, 2, 2, 2, 2, 1):
        halves = [((h << shift) | (h >> (28 - shift))) & 0xfffffff for h in halves]
        subkey = select_bits((halves[0] << 28) | halves[1], 56, ROUND_BITS)
        tables = []
        for index, box in enumerate(boxes):
            six_bits = (subkey >> (42 - 6 * index)) & 63
            tables.append(tuple(box[value ^ six_bits] for value in range(64)))
        rounds.append(tables)
    return rounds


def transform(blocks, model, *, decode):
    if len(blocks) % 8:
        raise ValueError("incomplete factory block")
    rounds = round_tables(model)
    if decode:
        rounds.reverse()

    @lru_cache(maxsize=4096)
    def apply(block):
        state = select_bits(int.from_bytes(block, 'big'), 64, WIRE_BITS)
        left, right = state >> 32, state & 0xffffffff
        for tables in rounds:
            # Encoding updates the left half from six-bit windows of the right.
            # Decoding undoes the exchange before applying the same XOR.
            source = left if decode else right
            window = ((source & 1) << 33) | (source << 1) | (source >> 31)
            delta = 0
            for shift, table in zip(range(28, -1, -4), tables):
                delta |= table[(window >> shift) & 63]
            if decode:
                left, right = right ^ delta, left
            else:
                left, right = right, left ^ delta
        wire = select_bits((left << 32) | right, 64, INVERSE_WIRE_BITS)
        return wire.to_bytes(8, 'big')

    return b''.join(apply(blocks[i:i + 8]) for i in range(0, len(blocks), 8))


def checksum(padded):
    """Factory reflected CRC-16 (poly 0x8408) with a 16-bit byte count."""
    limit = len(padded) & 0xffff
    crc = 0xf00f
    trailer = bytes([CRC_SUFFIX[padded[5]]])
    for byte in padded[1:limit] + trailer:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc
