// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <cstring>

namespace carl {
namespace crc32 {
struct Table {
    uint32_t data[256]{};
    constexpr Table() {
        for (unsigned code = 0; code < 256; ++code) {
            uint32_t bits = code;
            for (unsigned i = 0; i < 8; ++i) bits = (bits >> 1) ^ (0xedb88320u & (0u - (bits & 1)));
            data[code] = bits;
        }
    }
};
inline constexpr Table table;

inline constexpr uint32_t byte(uint32_t crc, uint8_t value) {
    return (crc >> 8) ^ table.data[uint8_t(crc ^ value)];
}

struct WordTables {
    uint32_t shifted[3][256]{};
    constexpr WordTables() {
        for (unsigned code = 0; code < 256; ++code) {
            uint32_t crc = table.data[code];
            for (auto &row : shifted) row[code] = crc = byte(crc, 0);
        }
    }
};
inline constexpr WordTables wordTables;

// Update with four bytes, starting at the least significant byte of value.
inline uint32_t word(uint32_t crc, uint32_t value) {
    const uint32_t bits = crc ^ value;
    return wordTables.shifted[2][uint8_t(bits)] ^ wordTables.shifted[1][uint8_t(bits >> 8)] ^
           wordTables.shifted[0][uint8_t(bits >> 16)] ^ table.data[bits >> 24];
}

inline uint32_t update(uint32_t crc, const void *data, unsigned count) {
    auto *bytes = static_cast<const uint8_t *>(data);
    while (count >= 4) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        uint32_t value;
        std::memcpy(&value, bytes, sizeof value);
#else
        const uint32_t value = uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
                               (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
#endif
        crc = word(crc, value);
        bytes += 4;
        count -= 4;
    }
    while (count--) crc = byte(crc, *bytes++);
    return crc;
}
}
}
