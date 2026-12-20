// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <cstring>

namespace carl {
namespace detail {
#if defined(__ARM_ARCH_7EM__)
void copyAlignedAdcSamples(uint16_t *target, const uint16_t *source, unsigned count);
#if defined(__ARM_FEATURE_UNALIGNED)
void copyOffsetAdcSamples(uint16_t *target, const uint16_t *source, unsigned count);
#endif
#endif

template<class Word, class Byte, class Pack>
[[gnu::always_inline]] inline void visitAdcChannel(const uint16_t *samples, unsigned count, unsigned shift,
                                                   Word word, Byte byte, Pack pack) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    for (unsigned words = count / 4; words; --words) {
        uint32_t first, second;
        std::memcpy(&first, samples, sizeof first);
        std::memcpy(&second, samples + 2, sizeof second);
        word(pack(first, second));
        samples += 4;
    }
    count %= 4;
#else
    (void)pack;
    (void)word;
#endif
    for (; count; --count) byte(uint8_t(*samples++ >> shift));
}

#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
template<unsigned Shift>
[[gnu::always_inline]] inline uint32_t packAdcChannel(uint32_t first, uint32_t second) {
    // Take alternate bytes from each pair of words, then join the resulting halfwords.
    asm("uxtb16 %0, %0, ror #%c2\n\t"
        "uxtb16 %1, %1, ror #%c2\n\t"
        "orr %0, %0, %0, lsr #8\n\t"
        "orr %1, %1, %1, lsr #8\n\t"
        "pkhbt %0, %0, %1, lsl #16"
        : "+&r"(first), "+&r"(second) : "i"(Shift));
    return first;
}
#endif
}

// Copy packed sample pairs between nonoverlapping buffers.
template<bool WordAligned = false>
[[gnu::always_inline]] inline void copyAdcSamples(uint16_t *target, const uint16_t *source, unsigned count) {
#if defined(__ARM_ARCH_7EM__)
    if (count >= 32) {
        if constexpr (WordAligned) return detail::copyAlignedAdcSamples(target, source, count);
        const auto from = reinterpret_cast<uintptr_t>(source);
        const auto to = reinterpret_cast<uintptr_t>(target);
        if (!((from | to) & 3)) return detail::copyAlignedAdcSamples(target, source, count);
        if (!((from ^ to) & 3)) {
            if (count > 32) {
                // Both buffers start at the second halfword. Peel one pair to align them.
                *target++ = *source++;
                return detail::copyAlignedAdcSamples(target, source, count - 1);
            }
#if defined(__ARM_FEATURE_UNALIGNED)
        } else if (count >= 128) {
            if (to & 3) {
                *target++ = *source++;
                --count;
            }
            return detail::copyOffsetAdcSamples(target, source, count);
#endif
        }
    }
#endif
    if (count == 1) *target = *source;
    else if (count) std::memcpy(target, source, count * sizeof *source);
}

// Visit one channel in chronological order, four raw codes per word when possible.
// The first code in a word occupies its least significant byte.
template<class Word, class Byte>
[[gnu::always_inline]] inline void visitAdcChannel(const uint16_t *samples, unsigned count, unsigned shift,
                                                   Word word, Byte byte) {
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    if (shift == 0) return detail::visitAdcChannel(samples, count, 0, word, byte, detail::packAdcChannel<0>);
    if (shift == 8) return detail::visitAdcChannel(samples, count, 8, word, byte, detail::packAdcChannel<8>);
#endif
    detail::visitAdcChannel(samples, count, shift, word, byte, [shift](uint32_t first, uint32_t second) {
        first = (first >> shift) & 0x00ff00ffu;
        second = (second >> shift) & 0x00ff00ffu;
        return uint16_t(first | (first >> 8)) | ((second | (second >> 8)) << 16);
    });
}

namespace detail {
template<uint8_t Bias>
[[gnu::always_inline]] inline void copyAdcChannel(const uint16_t *samples, uint8_t *output,
                                                  unsigned count, unsigned shift) {
    carl::visitAdcChannel(samples, count, shift, [&](uint32_t word) __attribute__((always_inline)) {
        constexpr uint32_t Mask = uint32_t(Bias) * 0x01010101u;
        const uint32_t packed = word ^ Mask;
        std::memcpy(output, &packed, sizeof packed);
        output += 4;
    }, [&](uint8_t byte) __attribute__((always_inline)) { *output++ = byte ^ Bias; });
}
}

[[gnu::always_inline]] inline void copyRawAdcChannel(const uint16_t *samples, uint8_t *output,
                                                    unsigned count, unsigned shift) {
    detail::copyAdcChannel<0>(samples, output, count, shift);
}

// Extract one contiguous channel and map signed ADC codes to offset binary.
[[gnu::always_inline]] inline void copyOffsetBinaryChannel(const uint16_t *samples, uint8_t *output,
                                                          unsigned count, unsigned shift) {
    detail::copyAdcChannel<128>(samples, output, count, shift);
}

// A chronological view of packed CH1/CH2 ADC bytes, valid while the capture is unchanged.
struct PackedAdcRecord {
    struct Bounds { int32_t minimum, maximum, tail; };
    const uint16_t *head = nullptr, *wrap = nullptr;
    unsigned headCount = 0;
    const int32_t (*lookup)[256] = nullptr;
    explicit operator bool() const { return head != nullptr; }
    uint16_t raw(unsigned index) const { return index < headCount ? head[index] : wrap[index - headCount]; }
    // A nonempty range within this record, with its first segment at offset zero.
    PackedAdcRecord slice(unsigned first, unsigned length) const {
        if (first >= headCount) return {wrap + (first - headCount), nullptr, length, lookup};
        const unsigned available = headCount - first;
        return {head + first, length > available ? wrap : nullptr, length > available ? available : length, lookup};
    }
    // Scan a nonempty half-open interval. Each bit selects one ADC channel.
    // Without a calibration lookup, return signed ADC codes.
    void bounds(unsigned channels, unsigned first, unsigned end, Bounds (&result)[2]) const;
    void sums(unsigned channels, unsigned first, unsigned end, int64_t (&result)[2]) const;
    // Use when even a column of all minimum or all maximum values fits in int32_t.
    void sums(unsigned channels, unsigned first, unsigned end, int32_t (&result)[2]) const;
};
}
