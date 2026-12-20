// SPDX-License-Identifier: MPL-2.0
#include "serial_decode.hpp"
#include <algorithm>
#include <cstdlib>

namespace carl {
namespace {
constexpr unsigned CaptureCapacity = SerialInput::MaximumSamples, Fraction = 4096;
static_assert(uint64_t(2 * CaptureCapacity) * Fraction <= UINT32_MAX);
constexpr unsigned Bauds[SerialSettings::BaudCount] = {
    300, 600, 1200, 2400, 4800, 7200, 9600, 14400, 19200, 38400, 57600, 115200, 230400,
};

class BitLine {
public:
    explicit BitLine(uint32_t *words) : words_(words) {}
    bool operator[](unsigned index) const { return (words_[index / 32] >> (index % 32)) & 1; }

    void startAfterHigh(unsigned first) {
        const unsigned word = first / 32, shift = first % 32;
        if (word) words_[word - 1] = UINT32_MAX;
        if (shift) words_[word] = (uint32_t(1) << shift) - 1;
    }

    template<bool High>
    unsigned nextLevel(unsigned first, unsigned end) const {
        if (first >= end) return end;
        unsigned word = first / 32;
        uint32_t mask = UINT32_MAX << (first % 32);
        do {
            const uint32_t current = High ? words_[word] : ~words_[word];
            if (const uint32_t hits = current & mask)
                return std::min(end, word * 32 + unsigned(__builtin_ctz(hits)));
            mask = UINT32_MAX;
        } while (++word * 32 < end);
        return end;
    }

    unsigned nextFalling(unsigned first, unsigned end) const {
        if (first >= end) return end;
        unsigned word = first / 32;
        uint32_t previous = word ? words_[word - 1] >> 31 : 0;
        uint32_t mask = UINT32_MAX << (first % 32);
        do {
            const uint32_t current = words_[word];
            const uint32_t falling = ((current << 1) | previous) & ~current & mask;
            if (falling) return std::min(end, word * 32 + unsigned(__builtin_ctz(falling)));
            previous = current >> 31;
            mask = UINT32_MAX;
        } while (++word * 32 < end);
        return end;
    }

    template<class Visit>
    [[gnu::always_inline]] void forEachChange(unsigned count, Visit visit, const BitLine *second = nullptr,
                                              unsigned start = 0) const {
        const auto word = start / 32;
        uint32_t previous = word ? words_[word - 1] >> 31 : words_[0] & 1;
        uint32_t previousSecond = !second ? 0 : word ? second->words_[word - 1] >> 31 : second->words_[0] & 1;
        uint32_t mask = UINT32_MAX << (start % 32);
        for (unsigned first = word * 32; first < count; first += 32) {
            const uint32_t current = words_[first / 32];
            uint32_t changes = current ^ ((current << 1) | previous);
            previous = current >> 31;
            if (second) {
                const uint32_t other = second->words_[first / 32];
                changes |= other ^ ((other << 1) | previousSecond);
                previousSecond = other >> 31;
            }
            // Ignore padding in the final word, which may look like a falling edge.
            if (count - first < 32) changes &= UINT32_MAX >> (32 - (count - first));
            changes &= mask;
            mask = UINT32_MAX;
            while (changes) {
                const unsigned i = first + unsigned(__builtin_ctz(changes));
                changes &= changes - 1;
                visit(i);
            }
        }
    }

    template<class Level>
    void assign(unsigned count, Level level) {
        unsigned i = 0;
        for (unsigned word = 0; i < count; ++word) {
            uint32_t bits = 0;
            const auto length = std::min(32u, count - i);
            for (unsigned shift = 0; shift < length; ++shift) bits |= uint32_t(level(i++)) << shift;
            words_[word] = bits;
        }
    }

    template<class Level>
    void appendSpan(unsigned first, unsigned count, bool invert, Level level) {
        unsigned consumed = 0;
        while (consumed < count) {
            const unsigned at = first + consumed, shift = at % 32;
            const unsigned length = std::min(32 - shift, count - consumed);
            uint32_t bits = 0;
            if (!shift && length == 32) {
#pragma GCC unroll 4
                for (unsigned bit = 0; bit < 32; ++bit)
                    bits |= uint32_t(level(consumed++)) << bit;
                words_[at / 32] = invert ? ~bits : bits;
            } else {
                for (unsigned bit = 0; bit < length; ++bit)
                    bits |= uint32_t(level(consumed++)) << bit;
                if (invert) bits ^= UINT32_MAX >> (32 - length);
                const uint32_t earlier = shift ? words_[at / 32] : 0;
                words_[at / 32] = earlier | (bits << shift);
            }
        }
    }

    template<class Level>
    void appendPairSpan(BitLine &second, unsigned first, unsigned count, Level level) {
        unsigned consumed = 0;
        while (consumed < count) {
            const unsigned at = first + consumed, shift = at % 32;
            const unsigned length = std::min(32 - shift, count - consumed);
            uint32_t a = 0, b = 0;
            for (unsigned bit = 0; bit < length; ++bit) {
                unsigned low, high;
                level(consumed++, low, high);
                a |= low << bit;
                b |= high << bit;
            }
            const auto word = at / 32;
            if (shift) {
                a = words_[word] | (a << shift);
                b = second.words_[word] | (b << shift);
            }
            words_[word] = a;
            second.words_[word] = b;
        }
    }

    void fill(unsigned count, bool level) { std::fill_n(words_, (count + 31) / 32, level ? UINT32_MAX : 0); }

    unsigned rejectShortPulses(unsigned count, unsigned minimum) {
        if (minimum <= 1) return 0;
        unsigned glitches = 0;
        bool stable = (*this)[0];
        unsigned start = 0;
        const auto finishRun = [&](unsigned end) {
            const bool level = (*this)[start];
            if (level != stable) {
                if (end - start >= minimum) stable = level;
                else {
                    // An unfinished transition at the end is uncertain, not a confirmed glitch.
                    glitches += end < count;
                    for (unsigned position = start; position < end;) {
                        const unsigned shift = position % 32, span = std::min(32 - shift, end - position);
                        const uint32_t mask = (UINT32_MAX >> (32 - span)) << shift;
                        auto &word = words_[position / 32];
                        if (stable) word |= mask;
                        else word &= ~mask;
                        position += span;
                    }
                }
            }
            start = end;
        };
        forEachChange(count, finishRun);
        finishRun(count);
        return glitches;
    }

private:
    uint32_t *words_;
};

class LocalBitLine : public BitLine {
public:
    LocalBitLine() : BitLine(words_) {}
private:
    uint32_t words_[(CaptureCapacity + 31) / 32];
};

struct UartPageTrial {
    SerialEvents &events;
    const SerialSettings &settings;
    uint64_t bitTime;
    unsigned next, end, startLimit, recordCount;
    bool complete(const BitLine &line);
};

unsigned minimumPulsePoints(const SerialInput &in, const SerialSettings &settings) {
    if (!settings.minPulseNs || !in.period.hz || !in.period.ticks) return 0;
    const uint64_t numerator = uint64_t(settings.minPulseNs) * in.period.hz;
    const uint64_t denominator = uint64_t(in.period.ticks) * 1000000000;
    const uint64_t points = numerator / denominator + (numerator % denominator != 0);
    return unsigned(std::min<uint64_t>(points, in.count));
}

unsigned classificationLength(const SerialInput &in, unsigned limit, unsigned minimum) {
    const unsigned lookahead = minimum ? minimum - 1 : 0;
    return std::min(in.count, std::min(in.count, limit) + lookahead);
}

int manualHalfWidth(const SerialSettings &settings, int probe = 1) {
    const int divisor = 2 * probe;
    return (settings.hysteresisMv + divisor - 1) / divisor;
}

SerialLevels::Line signalLevels(int64_t threshold, uint64_t half, bool volts, int scale = 1) {
    using Unit = SerialLevels::Line::Unit;
    return {threshold * scale, 2 * half * scale, volts ? Unit::Millivolts : Unit::Counts};
}

template<class Sample, class Level>
void classify(BitLine &bits, unsigned count, Level threshold, Level hysteresis, bool invert, Sample sample,
              unsigned first = 0) {
    bool high = first ? !invert : sample(0) >= threshold;
    const auto follow = [&](unsigned i) {
        const auto value = sample(i);
        if (value <= threshold - hysteresis) high = false;
        else if (value >= threshold + hysteresis) high = true;
        return high;
    };
    if (first) bits.appendSpan(first, count - first, invert, [&](unsigned i) { return follow(first + i); });
    else bits.assign(count, [&](unsigned i) { return follow(i) != invert; });
}

unsigned adcTransitions(uint8_t (&transitions)[256], const int32_t *lookup, uint8_t initial,
                        int threshold, int hysteresis, int probe) {
    // Each entry gives the next Schmitt state for either previous state.
    for (unsigned code = 0; code < 256; ++code) {
        const int64_t value = int64_t(lookup[code]) * probe;
        transitions[code] = value <= threshold - hysteresis ? 0 : value >= threshold + hysteresis ? 3 : 2;
    }
    return int64_t(lookup[initial]) * probe >= threshold;
}

void classifyChannel(BitLine &bits, const SerialInput &in, unsigned channel, int threshold, int hysteresis,
                     bool invert, int probe, unsigned count, unsigned first, UartPageTrial *trial) {
    // A resume sample is a previously decoded falling edge. The preceding bit's
    // state is known even when the analog sample was inside the hysteresis band.
    if (first) bits.startAfterHigh(first);
    if (!in.packed) {
        const auto *samples = in.samples[channel];
        if (probe == 1) classify(bits, count, threshold, hysteresis, invert, [=](unsigned i) { return samples[i]; }, first);
        else classify(bits, count, threshold, hysteresis, invert, [=](unsigned i) { return int64_t(samples[i]) * probe; }, first);
        return;
    }

    const auto *lookup = in.packed.lookup[channel];
    uint8_t transition[256];
    unsigned high = adcTransitions(transition, lookup, uint8_t(in.packed.raw(first) >> (8 * channel)),
                                   threshold, hysteresis, probe);
    if (first) high = !invert;
    const auto append = [&](const uint16_t *pairs, unsigned first, unsigned count) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        const auto *codes = reinterpret_cast<const unsigned char *>(pairs) + channel;
        const auto code = [=](unsigned i) { return codes[2 * i]; };
#else
        const auto code = [=](unsigned i) { return uint8_t(pairs[i] >> (8 * channel)); };
#endif
        bits.appendSpan(first, count, invert, [&](unsigned i) {
            high = (transition[code(i)] >> high) & 1;
            return high;
        });
    };
    const auto appendRange = [&](unsigned from, unsigned end) {
        const auto head = std::min(end, in.packed.headCount);
        if (from < head) append(in.packed.head + from, from, head - from);
        const auto tail = std::max(head, from);
        if (tail < end) append(in.packed.wrap + (tail - head), tail, end - tail);
    };
    if (trial) {
        appendRange(first, trial->end);
        if (trial->complete(bits)) return;
        first = trial->end;
    }
    appendRange(first, count);
}

void logic(BitLine &bits, const SerialInput &in, unsigned channel, const SerialSettings &settings, bool invert,
           unsigned count, SerialLevels::Line &levels, unsigned first = 0, UartPageTrial *trial = nullptr) {
    const auto preset = settings.threshold[channel];
    const bool manual = settings.hysteresisMv >= 0;
    if (preset) {
        const bool volts = in.volts[channel];
        const int hysteresis = manual ? manualHalfWidth(settings) : volts ? 20 : 1;
        const int threshold = serialThreshold(preset, volts);
        levels = signalLevels(threshold, hysteresis, volts);
        classifyChannel(bits, in, channel, threshold, hysteresis, invert, in.probe[channel], count, first, trial);
        return;
    }
    int32_t low, high;
    if (in.packed) {
        PackedAdcRecord::Bounds bounds[2];
        in.packed.bounds(1u << channel, 0, in.count, bounds);
        low = bounds[channel].minimum;
        high = bounds[channel].maximum;
    } else {
        const auto *samples = in.samples[channel];
        const auto extrema = std::minmax_element(samples, samples + in.count);
        low = *extrema.first;
        high = *extrema.second;
    }
    const auto span = high - low;
    if (span < 4) {
        bits.fill(count, !invert);
        return;
    }
    const int hysteresis = manual ? manualHalfWidth(settings, in.probe[channel]) : std::max<int32_t>(1, span / 8);
    const int threshold = low + span / 2;
    levels = signalLevels(threshold, hysteresis, in.volts[channel], in.volts[channel] ? in.probe[channel] : 1);
    classifyChannel(bits, in, channel, threshold, hysteresis, invert, 1, count, first, trial);
}

void classifyPair(BitLine &first, BitLine &second, const SerialInput &in, unsigned channel,
                  const SerialSettings &settings, unsigned count, SerialLevels &levels) {
    const unsigned other = channel ^ 1;
    if (!in.packed) {
        logic(first, in, channel, settings, false, count, levels.line[channel]);
        logic(second, in, other, settings, false, count, levels.line[other]);
        return;
    }

    const auto &record = in.packed;
    const unsigned automatic = unsigned(!settings.threshold[0]) | (unsigned(!settings.threshold[1]) << 1);
    PackedAdcRecord::Bounds bounds[2];
    if (automatic) record.bounds(automatic, 0, in.count, bounds);
    uint8_t transitions[2][256];
    unsigned state[2]{};
    const auto initial = record.raw(0);
    for (unsigned ch = 0; ch < 2; ++ch) {
        const auto *lookup = record.lookup[ch];
        const auto preset = settings.threshold[ch];
        int threshold, hysteresis, probe;
        if (preset) {
            threshold = serialThreshold(preset, in.volts[ch]);
            hysteresis = in.volts[ch] ? 20 : 1;
            probe = in.probe[ch];
        } else {
            const int span = bounds[ch].maximum - bounds[ch].minimum;
            if (span < 4) {
                std::fill_n(transitions[ch], 256, 3);
                continue;
            }
            threshold = bounds[ch].minimum + span / 2;
            hysteresis = std::max(1, span / 8);
            probe = 1;
        }
        if (settings.hysteresisMv >= 0)
            hysteresis = manualHalfWidth(settings, preset ? 1 : in.probe[ch]);
        levels.line[ch] = signalLevels(threshold, hysteresis, in.volts[ch], in.volts[ch] && !preset ? in.probe[ch] : 1);
        state[ch] = adcTransitions(transitions[ch], lookup, uint8_t(initial >> (8 * ch)), threshold, hysteresis, probe);
    }
    // Append in ADC order and swap the output lines only once.
    BitLine &low = channel ? second : first;
    BitLine &high = channel ? first : second;
    const auto append = [&](const uint16_t *pairs, unsigned start, unsigned count) {
        low.appendPairSpan(high, start, count, [&](unsigned i, unsigned &firstLevel, unsigned &secondLevel) {
            const auto pair = pairs[i];
            firstLevel = state[0] = (transitions[0][uint8_t(pair)] >> state[0]) & 1;
            secondLevel = state[1] = (transitions[1][pair >> 8] >> state[1]) & 1;
        });
    };
    const auto head = std::min(count, record.headCount);
    append(record.head, 0, head);
    if (head < count) append(record.wrap, head, count - head);
}

void logicPair(BitLine &first, BitLine &second, const SerialInput &in, unsigned channel, const SerialSettings &settings,
               SerialLevels &levels, unsigned limit = UINT32_MAX) {
    const auto minimum = minimumPulsePoints(in, settings);
    const auto count = classificationLength(in, limit, minimum);
    classifyPair(first, second, in, channel, settings, count, levels);
    levels.glitches = first.rejectShortPulses(count, minimum) + second.rejectShortPulses(count, minimum);
}

enum class LineStatus { Ready, Missing, Uncalibrated, AcCoupled };

template<class Level>
Level differentialHysteresis(Level low, Level high) {
    const uint64_t span = uint64_t(high) - uint64_t(low);
    return Level(std::max<uint64_t>(20, span / 20));
}

template<class Sample>
int64_t differentialLine(BitLine &bits, unsigned total, unsigned count, int threshold, int manualWidth,
                         bool invert, Sample difference) {
    int64_t hysteresis = manualWidth;
    if (manualWidth < 0) {
        int64_t low = difference(0), high = low;
        for (unsigned i = 1; i < total; ++i) {
            const auto value = difference(i);
            low = std::min(low, value);
            high = std::max(high, value);
        }
        hysteresis = differentialHysteresis(low, high);
    }
    classify(bits, count, int64_t(threshold), hysteresis, invert, difference);
    return hysteresis;
}

template<class Level>
Level differentialPacked(BitLine &bits, const SerialInput &in, unsigned count, int thresholdMv, int manualWidth, bool invert) {
    Level volts[2][256];
    for (unsigned ch = 0; ch < 2; ++ch)
        for (unsigned code = 0; code < 256; ++code)
            volts[ch][code] = Level(in.packed.lookup[ch][code]) * in.probe[ch];
    const auto difference = [&](uint16_t pair) { return volts[0][pair & 255] - volts[1][pair >> 8]; };
    const auto initial = difference(in.packed.raw(0));
    const auto head = std::min(in.count, in.packed.headCount);
    Level hysteresis = manualWidth;
    if (manualWidth < 0) {
        Level low = initial, high = initial;
        const auto scan = [&](const uint16_t *pairs, unsigned count) {
            for (unsigned i = 0; i < count; ++i) {
                const auto value = difference(pairs[i]);
                low = std::min(low, value);
                high = std::max(high, value);
            }
        };
        scan(in.packed.head, head);
        if (head < in.count) scan(in.packed.wrap, in.count - head);
        hysteresis = differentialHysteresis(low, high);
    }
    const Level threshold = thresholdMv;
    bool state = initial >= threshold;
    const auto append = [&](const uint16_t *pairs, unsigned first, unsigned count) {
        bits.appendSpan(first, count, invert, [&](unsigned i) {
            const auto value = difference(pairs[i]);
            if (value <= threshold - hysteresis) state = false;
            else if (value >= threshold + hysteresis) state = true;
            return state;
        });
    };
    const unsigned prefix = std::min(count, head);
    append(in.packed.head, 0, prefix);
    if (prefix < count) append(in.packed.wrap, prefix, count - prefix);
    return hysteresis;
}

LineStatus classifySingle(BitLine &bits, const SerialInput &in, const SerialSettings &s, unsigned count,
                          SerialLevels &levels, unsigned first, UartPageTrial *trial) {
    const int manualWidth = s.hysteresisMv >= 0 ? manualHalfWidth(s) : -1;
    using Source = SerialSettings::Rs485Input;
    if (s.differentialInput()) {
        if (!in.hasChannel(0) || !in.hasChannel(1)) return LineStatus::Missing;
        if (in.ac[0] || in.ac[1]) return LineStatus::AcCoupled;
        if (!in.volts[0] || !in.volts[1]) return LineStatus::Uncalibrated;
        const bool can = s.protocol == SerialProtocol::Can;
        const int threshold = can ? s.canThresholdMv : s.rs485ThresholdMv;
        // CAN's high differential level is dominant. The frame reader expects recessive high.
        const bool invert = can ? !s.canInverted : s.rs485Inverted;
        int64_t halfWidth;
        if (in.packed) {
            // A packed ADC transfer is monotone in signed-code order. Its two rails
            // bound the probe-scaled values and their difference before either scan.
            uint64_t magnitude = 0;
            for (unsigned ch = 0; ch < 2; ++ch) {
                const auto *lookup = in.packed.lookup[ch];
                magnitude += std::max(std::abs(int64_t(lookup[128]) * in.probe[ch]),
                                      std::abs(int64_t(lookup[127]) * in.probe[ch]));
            }
            halfWidth = magnitude <= INT32_MAX ? differentialPacked<int32_t>(bits, in, count, threshold, manualWidth, invert) :
                                                differentialPacked<int64_t>(bits, in, count, threshold, manualWidth, invert);
        } else halfWidth = differentialLine(bits, in.count, count, threshold, manualWidth, invert, [&](unsigned i) {
            return int64_t(in.samples[0][i]) * in.probe[0] - int64_t(in.samples[1][i]) * in.probe[1];
        });
        levels.line[0] = signalLevels(threshold, halfWidth, true);
        return LineStatus::Ready;
    }
    const auto channel = rs485Line(s.protocol) ? unsigned(s.rs485Input == Source::Receiver2) : s.channel;
    if (channel >= 2 || !in.hasChannel(channel)) return LineStatus::Missing;
    if (s.protocol != SerialProtocol::Uart && in.ac[channel]) return LineStatus::AcCoupled;
    if (manualWidth >= 0 && !in.volts[channel]) return LineStatus::Uncalibrated;
    if (s.protocol == SerialProtocol::Rs232) {
        if (!in.volts[channel]) return LineStatus::Uncalibrated;
        const int midpoint = s.rs232ThresholdMv;
        const int hysteresis = manualWidth >= 0 ? manualWidth : std::max(20, (3000 - std::abs(midpoint)) / 2);
        levels.line[channel] = signalLevels(midpoint, hysteresis, true);
        classifyChannel(bits, in, channel, midpoint, hysteresis, true, in.probe[channel], count, first, trial);
    } else {
        const bool invert = rs485Line(s.protocol) ? s.rs485Inverted : s.protocol == SerialProtocol::Can ? s.canInverted : s.inverted;
        logic(bits, in, channel, s, invert, count, levels.line[channel], first, trial);
    }
    return LineStatus::Ready;
}

LineStatus uartLine(BitLine &bits, const SerialInput &in, const SerialSettings &settings, SerialLevels &levels,
                    unsigned limit = UINT32_MAX, unsigned first = 0, UartPageTrial *trial = nullptr) {
    const auto minimum = minimumPulsePoints(in, settings);
    const auto count = classificationLength(in, limit, minimum);
    const auto status = classifySingle(bits, in, settings, count, levels, first, trial);
    if (status == LineStatus::Ready) levels.glitches = bits.rejectShortPulses(count, minimum);
    return status;
}

uint64_t uartBitTime(SamplePeriod period, unsigned baud) {
    const uint64_t denominator = uint64_t(period.ticks) * baud;
    return (uint64_t(period.hz) * Fraction + denominator / 2) / denominator;
}

struct UartFrames { unsigned good = 0, bad = 0; };
struct UartWord { unsigned value = 0, flags = 0; };

template<class Sample>
UartWord uartWord(Sample sample, uint32_t bit, const SerialSettings &settings) {
    UartWord word;
    unsigned parity = 0;
    const bool hasParity = settings.parity != SerialParity::None;
    const uint32_t dataEnd = bit * (1 + settings.bits + hasParity);
    for (unsigned b = 0; b < settings.bits; ++b) {
        const bool level = sample(bit * (2 * b + 3) / 2);
        parity ^= level;
        word.value |= unsigned(level) << (settings.msb ? settings.bits - b - 1 : b);
    }
    if (hasParity) {
        const bool expected = settings.parity == SerialParity::Mark ? true : settings.parity == SerialParity::Space ? false :
                              bool(parity ^ unsigned(settings.parity == SerialParity::Odd));
        if (sample(dataEnd - bit / 2) != expected) word.flags |= ParityError;
    }
    if (!sample(dataEnd + bit / 2) ||
        (settings.stopHalves > 2 && !sample(dataEnd + bit * (settings.stopHalves - 1) / 2)))
        word.flags |= FrameError;
    return word;
}

template<bool Detect>
auto uartFrames(SerialEvents *out, const BitLine &line, unsigned count, uint64_t bitTime, const SerialSettings &settings,
                unsigned first = 1, unsigned startLimit = UINT32_MAX) {
    UartFrames evidence;
    const unsigned lastStart = Detect ? count : std::min(startLimit, std::min(count, out->endSample));
    if (bitTime >= uint64_t(count) * Fraction) {
        // A bit spans the record, so no complete character can fit.
        if constexpr (!Detect) {
            const auto i = line.nextFalling(first, lastStart);
            if (i < lastStart) {
                const auto midpoint = i + bitTime / (2 * Fraction);
                if (midpoint >= count || !line[unsigned(midpoint)]) {
                    out->add(i, SerialEvent::Cut);
                    if (out->truncated) out->uartResumeSample = i;
                }
            }
        }
        if constexpr (Detect) return evidence;
        else return lastStart;
    }
    const auto bit = uint32_t(bitTime);
    const bool hasParity = settings.parity != SerialParity::None;
    const unsigned dataBits = 1 + settings.bits + hasParity;
    const auto recordEnd = count * Fraction;
    // Any character longer than the capture takes the incomplete-frame path.
    const uint32_t frameEnd = uint32_t(std::min<uint64_t>(uint64_t(bit) * (2 * dataBits + settings.stopHalves) / 2,
                                                           uint64_t(recordEnd) + 1));
    const bool countOnly = !Detect && out->limit == SerialEvents::Limit::CountOnly;
    for (unsigned i = line.nextFalling(first, lastStart); i < lastStart; i = line.nextFalling(first, lastStart)) {
        // The threshold crossing lies between the last high and first low sample.
        const auto start = i * Fraction - Fraction / 2;
        const auto at = [start](uint32_t phase) { return (start + phase + Fraction / 2) / Fraction; };
        if (start + frameEnd > recordEnd) {
            if constexpr (!Detect) {
                if (at(bit / 2) >= count || !line[at(bit / 2)]) {
                    out->add(i, SerialEvent::Cut);
                    if (out->truncated) out->uartResumeSample = i;
                }
            }
            break;
        }
        if (line[at(bit / 2)]) {
            if constexpr (Detect) ++evidence.bad;
            first = i + 1;
            continue;
        }
        const uint32_t dataEnd = bit * dataBits; // This frame fits in the record.
        auto word = countOnly ? UartWord{} : uartWord([&](uint32_t phase) { return line[at(phase)]; }, bit, settings);
        if constexpr (Detect) {
            // Captures quantize transitions to sample boundaries. Check every edge in a
            // character against its start and allow a quarter-bit timing error.
            for (unsigned edge = i + 1; !word.flags && edge < at(frameEnd) && edge < count; ++edge) {
                if (line[edge] == line[edge - 1]) continue;
                const uint32_t offset = (edge - i) * Fraction;
                const uint32_t phase = offset % bit;
                if ((phase > bit / 4 && phase < bit - bit / 4) ||
                    (!line[edge] && offset > dataEnd + bit / 4 && offset < frameEnd - bit / 4))
                    word.flags |= TimingUncertain;
            }
            if (word.flags) ++evidence.bad;
            else ++evidence.good;
        } else {
            out->add(i, SerialEvent::Uart, word.value, word.flags);
            if (out->truncated) { out->uartResumeSample = i; break; }
        }
        first = at(dataEnd + bit * (settings.stopHalves - 1) / 2) + 1;
    }
    if constexpr (Detect) return evidence;
    else return std::max(lastStart, first);
}

bool UartPageTrial::complete(const BitLine &line) {
    // The prefix reserves a character of lookahead. A partial character at
    // the true end of the record is handled after classification continues.
    next = uartFrames<false>(&events, line, recordCount, bitTime, settings, next, startLimit);
    return events.truncated;
}

bool classifyUartLine(SerialEvents &out, BitLine &line, const SerialInput &in, const SerialSettings &settings,
                      unsigned limit = UINT32_MAX, unsigned first = 0, UartPageTrial *trial = nullptr) {
    const auto status = uartLine(line, in, settings, out.levels, limit, first, trial);
    if (status != LineStatus::Ready) {
        out.missingInput = status == LineStatus::Missing;
        out.needsCalibration = status == LineStatus::Uncalibrated;
        out.needsDc = status == LineStatus::AcCoupled;
    }
    return status == LineStatus::Ready;
}

void uart(SerialEvents &out, const SerialInput &in, const SerialSettings &settings, unsigned start) {
    LocalBitLine line;
    const auto bit = uartBitTime(in.period, serialBaud(settings));
    const unsigned halves = 2 * (1 + settings.bits + (settings.parity != SerialParity::None)) + settings.stopHalves;
    const uint64_t frameSamples = (bit * halves + 2 * Fraction - 1) / (2 * Fraction);
    unsigned classifyCount = in.count;
    if (bit < 4 * Fraction) classifyCount = 1;
    else if (out.endSample < in.count) {
        // A character can start at the end of the visible interval and finish off screen.
        // Threshold selection still uses the entire capture, and framing still starts at sample zero.
        classifyCount = unsigned(std::min<uint64_t>(in.count, out.endSample + frameSamples));
    }
    const unsigned classifyStart = start > 1 && start < classifyCount && !settings.minPulseNs &&
                                   !settings.differentialInput() ? start : 0;
    UartPageTrial trial{out, settings, bit, start, 0, 0, in.count};
    if (in.packed && bit >= 4 * Fraction && start < classifyCount && !settings.minPulseNs && !settings.differentialInput() &&
        out.limit == SerialEvents::Limit::Page && !out.eventsToSkip && out.firstSample <= start) {
        // Sized for a full page of back-to-back frames with room for inter-character gaps.
        constexpr unsigned TrialFrames = (SerialEvents::Capacity + 2) * 5 / 4;
        const uint64_t prefix = frameSamples * TrialFrames;
        if (prefix <= (classifyCount - classifyStart) / 8) {
            trial.end = classifyStart + unsigned(prefix);
            trial.startLimit = trial.end - unsigned(frameSamples);
        }
    }
    if (!classifyUartLine(out, line, in, settings, classifyCount, classifyStart, trial.end ? &trial : nullptr) ||
        out.truncated) return;
    if (bit < 4 * Fraction) { out.slow = true; return; }
    uartFrames<false>(&out, line, in.count, bit, settings, trial.next);
}

uint64_t minimumSamples(SamplePeriod period, uint32_t ns) {
    const uint64_t ticksNs = uint64_t(period.ticks) * 1000000000;
    // Each edge is located only to a sample interval. Keep the lower bound.
    return uint64_t(period.hz) * ns / ticksNs;
}

void dmxSlots(SerialEvents &out, const BitLine &line, unsigned begin, unsigned end, uint64_t bitTime, uint64_t minimumMark,
              bool atCaptureEnd) {
    SerialSettings framing;
    framing.stopHalves = 4; // DMX is always 250 kbaud, 8N2, LSB first.
    unsigned slot = 0;
    for (unsigned i = line.nextFalling(begin + 1, end); i < end;) {
        if (uint64_t(i) * Fraction - Fraction / 2 + 11 * bitTime > uint64_t(end) * Fraction) {
            out.add(i, SerialEvent::DmxCut, 0, Partial, slot);
            return;
        }
        // The bound above also puts the 11-bit word inside the 32-bit phase arithmetic.
        const auto bit = uint32_t(bitTime);
        const auto at = [&](uint32_t phase) { return i + phase / Fraction; };
        if (line[at(bit / 2)]) { i = line.nextFalling(i + 1, end); continue; }
        const auto word = uartWord([&](uint32_t phase) { return line[at(phase)]; }, bit, framing);
        const unsigned flags = word.flags | (!slot && i - begin < minimumMark ? unsigned(TimingUncertain) : 0);
        out.add(i, slot ? SerialEvent::DmxSlot : SerialEvent::DmxStartCode, word.value, flags, slot);
        if (word.flags || slot == 512 || out.truncated) return;
        ++slot;
        i = line.nextFalling(at(21 * bit / 2) + 1, end);
    }
    if (atCaptureEnd && !slot) out.add(begin, SerialEvent::DmxCut, 0, Partial);
}

void dmx(SerialEvents &out, const SerialInput &in, const SerialSettings &settings) {
    LocalBitLine line;
    if (!classifyUartLine(out, line, in, settings)) return;
    const auto bit = uartBitTime(in.period, 250000);
    if (bit < 4 * Fraction) { out.slow = true; return; }
    const auto minimumBreak = minimumSamples(in.period, 88000), minimumMark = minimumSamples(in.period, 8000);
    const auto minimumSpacing = minimumSamples(in.period, 1196000);
    unsigned frame = in.count, fragment = in.count, previousBreak = in.count;
    for (unsigned start = line.nextLevel<false>(0, in.count); start < in.count;) {
        const unsigned i = line.nextLevel<true>(start + 1, in.count);
        if (i - start < minimumBreak) {
            if (frame == in.count && previousBreak == in.count && fragment == in.count) fragment = start;
        } else {
            if (frame != in.count) dmxSlots(out, line, frame, start, bit, minimumMark, false);
            else if (fragment < start) out.add(fragment, SerialEvent::DmxFragment, 0, Partial);
            const unsigned flags = (!start || i == in.count ? unsigned(Partial) : 0) |
                (previousBreak != in.count && previousBreak && start - previousBreak < minimumSpacing ? unsigned(TimingUncertain) : 0);
            out.add(start, SerialEvent::DmxBreak, i - start, flags);
            frame = i;
            previousBreak = start;
            fragment = in.count;
        }
        if (out.truncated) return;
        start = line.nextLevel<false>(i, in.count);
    }
    if (frame != in.count) dmxSlots(out, line, frame, in.count, bit, minimumMark, true);
    else if (fragment != in.count) out.add(fragment, SerialEvent::DmxFragment, 0, Partial);
}

uint64_t distance(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }

unsigned linChecksumSum(unsigned sum, unsigned value) {
    sum += value;
    return sum > 255 ? sum - 255 : sum;
}

bool linPidValid(unsigned word) {
    const unsigned id = word & 63;
    const unsigned p0 = (id ^ (id >> 1) ^ (id >> 2) ^ (id >> 4)) & 1;
    const unsigned p1 = (~((id >> 1) ^ (id >> 3) ^ (id >> 4) ^ (id >> 5))) & 1;
    return word == (id | (p0 << 6) | (p1 << 7));
}

void linFrame(SerialEvents &out, const BitLine &line, unsigned begin, unsigned end, uint64_t nominal,
              const SerialSettings &settings) {
    const unsigned sync = line.nextFalling(begin + 1, end);
    if (sync == end) { out.add(begin, SerialEvent::LinCut, 0, Partial); return; }
    unsigned edges[10]{sync};
    for (unsigned i = 1; i < 10; ++i) {
        unsigned edge = edges[i - 1] + 1;
        while (edge < end && line[edge] == line[edge - 1]) ++edge;
        if (edge == end) { out.add(sync, SerialEvent::LinCut, 0, Partial); return; }
        edges[i] = edge;
    }
    // SYNC 0x55 alternates at every bit boundary from START to the stop bit.
    const uint32_t bit = (uint32_t(edges[8] - sync) * Fraction + 4) / 8;
    bool aligned = distance(bit, nominal) * 100 <= nominal * 15;
    const auto tolerance = std::max<uint32_t>(Fraction, bit / 4);
    for (unsigned i = 1; aligned && i < 10; ++i)
        aligned = distance((edges[i] - sync) * Fraction, i * bit) <= tolerance;
    const unsigned stop = sync + (19 * bit / 2) / Fraction;
    if (stop >= end) { out.add(sync, SerialEvent::LinCut, 0, Partial); return; }
    const auto firstByte = line.nextFalling(edges[9] + 1, end);
    aligned = aligned && firstByte > stop && line[stop];
    const bool shortDelimiter = uint64_t(sync - begin + 1) * Fraction <= bit;
    out.add(sync, SerialEvent::LinSync, aligned ? 0x55 : 0, aligned && !shortDelimiter ? 0 : TimingUncertain);
    if (!aligned || out.truncated) return;
    if (bit < 4 * Fraction) { out.slow = true; return; }

    const SerialSettings framing; // 8N1, least significant bit first.
    unsigned length = 0, bytes = 0, sum = 0;
    bool pid = false, trusted = !shortDelimiter;
    for (unsigned start = firstByte; start < end;) {
        if (start * Fraction - Fraction / 2 + 10 * bit > end * Fraction) {
            out.add(start, SerialEvent::LinCut, 0, Partial);
            return;
        }
        const auto at = [&](unsigned phase) { return start + phase / Fraction; };
        if (line[at(bit / 2)]) {
            start = line.nextFalling(start + 1, end);
            continue;
        }
        const auto word = uartWord([&](unsigned phase) { return line[at(phase)]; }, bit, framing);
        trusted = trusted && !(word.flags & FrameError);
        if (!pid) {
            const unsigned id = word.value & 63;
            const bool valid = linPidValid(word.value);
            if (valid && trusted) length = settings.linLengths[id];
            sum = settings.linEnhanced && id != 0x3c && id != 0x3d ? word.value : 0;
            const auto flags = word.flags | (valid ? 0u : unsigned(ParityError)) | (length ? 0u : unsigned(NotChecked));
            out.add(start, SerialEvent::LinPid, word.value, flags, id);
            pid = true;
        } else if (length && bytes == length) {
            const unsigned expected = sum ^ 255;
            const auto flags = word.flags | (!trusted ? unsigned(NotChecked) : word.value == expected ? 0u : unsigned(ChecksumError));
            out.add(start, SerialEvent::LinChecksum, word.value, flags, expected);
            return;
        } else {
            out.add(start, SerialEvent::LinData, word.value, word.flags, ++bytes);
            sum = linChecksumSum(sum, word.value);
        }
        if (out.truncated) return;
        start = line.nextFalling(at(19 * bit / 2) + 1, end);
    }
    if (!pid || length) out.add(end - 1, SerialEvent::LinCut, 0, Partial);
}

void lin(SerialEvents &out, const SerialInput &in, const SerialSettings &settings) {
    if (settings.linBaudIndex >= sizeof SerialSettings::LinRates / sizeof *SerialSettings::LinRates) return;
    LocalBitLine line;
    if (!classifyUartLine(out, line, in, settings)) return;
    const auto nominal = uartBitTime(in.period, SerialSettings::LinRates[settings.linBaudIndex]);
    if (nominal < 4 * Fraction) { out.slow = true; return; }
    const auto minimumBreak = 11 * nominal / Fraction;
    unsigned frame = in.count, fragment = in.count;
    for (unsigned start = line.nextLevel<false>(0, in.count); start < in.count;) {
        const unsigned i = line.nextLevel<true>(start + 1, in.count);
        if (i - start < minimumBreak) {
            if (frame == in.count && fragment == in.count) fragment = start;
        } else {
            if (frame != in.count) linFrame(out, line, frame, start, nominal, settings);
            else if (fragment != in.count) out.add(fragment, SerialEvent::LinFragment, 0, Partial);
            out.add(start, SerialEvent::LinBreak, i - start, !start || i == in.count ? Partial : 0);
            if (out.truncated) return;
            frame = i;
            fragment = in.count;
        }
        start = line.nextLevel<false>(i, in.count);
    }
    if (frame != in.count) linFrame(out, line, frame, in.count, nominal, settings);
    else if (fragment != in.count) out.add(fragment, SerialEvent::LinFragment, 0, Partial);
}

struct CanClock { uint32_t bit = 0, point = 0; };

CanClock canClock(uint64_t bit, unsigned permille) {
    permille = std::clamp(permille, 100u, 900u);
    return {uint32_t(bit), uint32_t((bit * permille + 500) / 1000)};
}

struct CanBits {
    const BitLine &line;
    unsigned count, edge;
    uint32_t phase;
    CanClock clock;
    unsigned sample, run = 0, previous = 1, crc = 0;
    unsigned fault = UINT32_MAX, overload = UINT32_MAX;
    bool cut = false, badStuff = false;
    enum class Format { Header, Classical, Fd } format = Format::Header;
    uint64_t header = 0;
    unsigned headerLength = 0, stuffCount = 0, crc17 = 1u << 16, crc21 = 1u << 20;

    void feedFd(unsigned level) {
        const bool carry17 = ((crc17 >> 16) ^ level) & 1;
        const bool carry21 = ((crc21 >> 20) ^ level) & 1;
        crc17 = ((crc17 << 1) & 0x1ffff) ^ (carry17 ? 0x1685b : 0);
        crc21 = ((crc21 << 1) & 0x1fffff) ^ (carry21 ? 0x102899 : 0);
    }

    void trackFd(unsigned level) {
        if (format == Format::Header) {
            header = (header << 1) | level;
            ++headerLength;
        } else if (format == Format::Fd) feedFd(level);
    }

    void beginFd() {
        format = Format::Fd;
        while (headerLength) feedFd(unsigned(header >> --headerLength) & 1);
    }

    void switchClock(CanClock next) {
        // BRS and the CRC delimiter switch clocks at their sample points.
        phase = phase - clock.bit + clock.point + next.bit - next.point;
        clock = next;
    }

    unsigned raw() {
        if (cut || badStuff) return 1;
        // Hard sync at SOF and adjust the clock at nearby recessive-to-dominant edges.
        const auto at = [&] { return unsigned((phase + clock.point) / Fraction); };
        unsigned next = at();
        while (edge < count && edge <= next) {
            const auto crossing = edge++;
            if (line[crossing - 1] && !line[crossing] &&
                distance(crossing * Fraction, phase) <= clock.bit / 4 + Fraction / 2) {
                phase = crossing * Fraction;
                next = at();
                break;
            }
        }
        if (next >= count) { cut = true; return 1; }
        sample = next;
        phase += clock.bit;
        return line[sample];
    }

    void markFault() { if (fault == UINT32_MAX) fault = sample; }

    bool recessive() {
        const bool value = raw();
        if (!value) markFault();
        return value;
    }

    bool finishEof(bool good) {
        for (unsigned i = 0; i < 6; ++i) good &= recessive();
        if (!raw() && good) overload = sample;
        return good;
    }

    void skipStuff() {
        if (run != 5 || cut || badStuff) return;
        const unsigned stuff = raw();
        badStuff = !cut && stuff == previous;
        if (badStuff) markFault();
        if (format != Format::Classical) { ++stuffCount; trackFd(stuff); }
        previous = stuff;
        run = 1;
    }

    unsigned word(unsigned bits, bool protectedField = true) {
        unsigned value = 0;
        while (bits-- && !cut && !badStuff) {
            skipStuff();
            const auto level = raw();
            value = (value << 1) | level;
            run = previous == level ? run + 1 : 1;
            previous = level;
            if (format != Format::Classical) trackFd(level);
            if (protectedField && format != Format::Fd) {
                const bool feedback = ((crc >> 14) ^ level) & 1;
                crc = ((crc << 1) & 0x7fff) ^ (feedback ? 0x4599 : 0);
            }
        }
        return value;
    }
};

bool canFdFrame(SerialEvents &out, CanBits &bits, unsigned start, unsigned id, bool extended, bool invalidHeader,
                CanClock dataClock) {
    bits.beginFd();
    bool badForm = bits.word(1) || invalidHeader; // Reserved bit.
    const bool brs = bits.word(1) && !bits.cut && !bits.badStuff;
    const auto kind = brs ? SerialEvent::CanFdBrs : SerialEvent::CanFd;
    const auto nominalClock = bits.clock;
    unsigned flags = extended ? unsigned(Read) : 0;
    if (brs && !dataClock.bit) {
        out.slow = true;
        out.add(start, kind, id & 0xffff, flags | NotChecked, id >> 16);
        return false;
    }
    if (brs) bits.switchClock(dataClock);
    const bool esi = bits.word(1) && !bits.cut && !bits.badStuff;
    const unsigned dlc = bits.word(4);
    constexpr uint8_t Length[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    uint16_t data[32]{};
    unsigned starts[32]{};
    unsigned received = 0;
    while (received < Length[dlc] && !bits.cut && !bits.badStuff) {
        const unsigned group = received / 2;
        if (!(received & 1)) starts[group] = bits.phase / Fraction;
        const auto byte = bits.word(8);
        if (bits.cut || bits.badStuff) break;
        data[group] = uint16_t((data[group] << 8) | byte);
        ++received;
    }

    const unsigned crcStart = bits.phase / Fraction;
    const unsigned crcLength = dlc > 10 ? 21 : 17;
    unsigned crc = 0, stuff = 0;
    bool reachedCrc = !bits.cut && !bits.badStuff;
    if (reachedCrc) {
        unsigned last = bits.previous;
        for (unsigned i = 0; i < 4 + crcLength && !bits.cut; ++i) {
            if (!(i % 4)) {
                const unsigned fixed = bits.raw();
                if (!bits.cut && fixed == last) { bits.markFault(); bits.badStuff = true; break; }
            }
            last = bits.raw();
            if (i < 4) {
                stuff = (stuff << 1) | last;
                bits.feedFd(last);
            } else crc = (crc << 1) | last;
        }
        reachedCrc = !bits.cut && !bits.badStuff;
    }

    if (reachedCrc) {
        const auto count = bits.stuffCount & 7;
        const auto gray = count ^ (count >> 1);
        if (stuff != ((gray << 1) | unsigned(__builtin_parity(gray)))) flags |= ParityError;
        if (crc != (crcLength == 21 ? bits.crc21 : bits.crc17)) flags |= ChecksumError;
        badForm |= !bits.recessive(); // CRC delimiter.
        if (brs && !bits.cut) bits.switchClock(nominalClock);
        // ISO FD allows an extra recessive delimiter bit and an extra dominant ACK bit.
        const bool first = bits.raw(), second = bits.raw();
        if (first && second) flags |= Nack;
        else if (!second) {
            const bool afterAck = bits.raw();
            if (!afterAck && (!first || !bits.raw())) { bits.markFault(); badForm = true; }
        }
        badForm = !bits.finishEof(!badForm);
    }
    if (badForm) flags |= FrameError;
    if (bits.badStuff) flags |= TimingUncertain;
    if (bits.cut) flags |= Partial;
    out.add(start, kind, id & 0xffff, flags, (id >> 16) | (esi ? CanFdEsi : 0));
    for (unsigned i = 0; i < received; i += 2)
        out.add(starts[i / 2], SerialEvent::CanData, data[i / 2], 0, i + 1 < received ? 2 : 1);
    if (reachedCrc) out.add(crcStart, SerialEvent::CanFdControl, crc & 0xffff, 0, dlc | ((crc >> 16) << 4));
    return (flags & (FrameError | TimingUncertain | Partial)) == 0;
}

bool canFrame(SerialEvents &out, CanBits &bits, unsigned start, CanClock dataClock) {
    if (bits.word(1) && !bits.cut) return false; // A pulse that ended before the SOF sample.
    unsigned id = bits.word(11);
    const bool request = bits.word(1);
    const bool extended = bits.word(1);
    bool remote = request;
    if (extended) {
        id = (id << 18) | bits.word(18);
        remote = bits.word(1);
    }
    const bool fd = bits.word(1);
    if (fd && !bits.cut && !bits.badStuff)
        return canFdFrame(out, bits, start, id, extended, remote || (extended && !request), dataClock);
    bits.format = CanBits::Format::Classical;
    bool badForm = extended && (bits.word(1) || !request);
    const unsigned dlc = bits.word(4);
    const unsigned length = remote ? 0 : std::min(8u, dlc);
    uint16_t data[4]{};
    unsigned starts[4]{};
    for (unsigned i = 0; i < length; i += 2) {
        starts[i / 2] = bits.phase / Fraction;
        data[i / 2] = uint16_t(bits.word(i + 1 < length ? 16 : 8));
    }
    const unsigned crcStart = bits.phase / Fraction;
    const unsigned crc = bits.word(15, false);
    bits.skipStuff(); // The stuff bit after the last CRC bit is still in the stuffed region.
    badForm |= !bits.recessive(); // CRC delimiter.
    const bool nack = bits.raw();
    badForm |= !bits.recessive(); // ACK delimiter.
    badForm = !bits.finishEof(!badForm);
    if (bits.cut || bits.badStuff) {
        out.add(start, bits.cut ? SerialEvent::CanCut : SerialEvent::CanStuff, 0,
                bits.cut ? unsigned(Partial) : unsigned(FrameError));
        return false;
    }
    const auto kind = extended ? (remote ? SerialEvent::CanRemoteExtended : SerialEvent::CanExtended) :
                                  (remote ? SerialEvent::CanRemote : SerialEvent::CanFrame);
    const unsigned flags = (nack ? unsigned(Nack) : 0) | (badForm ? unsigned(FrameError) : 0) |
                           (crc != bits.crc ? unsigned(ChecksumError) : 0);
    out.add(start, kind, id & 0xffff, flags, id >> 16);
    for (unsigned i = 0; i < length; i += 2)
        out.add(starts[i / 2], SerialEvent::CanData, data[i / 2], 0, i + 1 < length ? 2 : 1);
    out.add(crcStart, SerialEvent::CanControl, crc, 0, dlc);
    return !badForm;
}

void can(SerialEvents &out, const SerialInput &in, const SerialSettings &settings) {
    if (settings.canBaudIndex >= sizeof SerialSettings::CanRates / sizeof *SerialSettings::CanRates) return;
    const auto bit = uartBitTime(in.period, SerialSettings::CanRates[settings.canBaudIndex]);
    // The 20 us/div ADC plan gives about 3.76 samples/bit at 500 kbit/s.
    if (bit < 7 * Fraction / 2) { out.slow = true; return; }
    if (bit > in.count * Fraction) return;
    const auto clock = canClock(bit, settings.canSamplePermille);
    CanClock dataClock;
    if (settings.canDataBaudIndex < sizeof SerialSettings::CanDataRates / sizeof *SerialSettings::CanDataRates) {
        const auto candidate = uartBitTime(in.period, SerialSettings::CanDataRates[settings.canDataBaudIndex]);
        if (candidate >= 7 * Fraction / 2 && candidate <= bit) dataClock = canClock(candidate, settings.canDataSamplePermille);
    }
    LocalBitLine line;
    if (!classifyUartLine(out, line, in, settings)) return;
    // Accept a short idle prefix at the left edge of a triggered capture. After a
    // malformed frame, require an idle or error delimiter plus intermission.
    const auto flagRun = [&](unsigned sample, SerialEvent kind) {
        unsigned first = sample;
        while (first && !line[first - 1]) --first;
        const unsigned end = line.nextLevel<true>(sample + 1, in.count);
        const unsigned length = unsigned(((end - first) * Fraction + bit / 2) / bit);
        if (length >= 6)
            out.add(first, kind, length, (length > 12 ? unsigned(FrameError) : 0) |
                    (end == in.count ? unsigned(Partial) : 0));
        return end;
    };
    const unsigned idle = unsigned(11 * bit / Fraction);
    unsigned required = unsigned(3 * bit / Fraction);
    auto watched = SerialEvent::Count;
    unsigned seek = 0;
    while (seek < in.count && !out.truncated) {
        const unsigned i = line.nextLevel<false>(seek, in.count);
        if (i == in.count) break;
        unsigned next;
        if (i - seek >= required) {
            CanBits bits{line, in.count, i + 1, i * Fraction, clock, i};
            const bool good = canFrame(out, bits, i, dataClock);
            next = bits.sample;
            if (bits.overload != UINT32_MAX) {
                next = flagRun(bits.overload, SerialEvent::CanOverload);
                watched = SerialEvent::CanOverload;
                required = idle;
            } else if (good) {
                // The third intermission bit may start the next frame. The
                // last EOF sample is included in the recessive count below.
                watched = SerialEvent::CanOverload;
                required = unsigned(2 * bit / Fraction);
            } else {
                watched = bits.fault == UINT32_MAX ? SerialEvent::Count : SerialEvent::CanError;
                if (bits.fault != UINT32_MAX && !line[bits.fault])
                    next = std::max(next, flagRun(bits.fault, SerialEvent::CanError));
                required = idle;
            }
        } else if (watched != SerialEvent::Count) {
            next = flagRun(i, watched);
            required = idle;
        } else {
            next = line.nextLevel<true>(i + 1, in.count);
        }
        seek = std::max(next, i + 1);
    }
}

void i2c(SerialEvents &out, const SerialInput &in, const SerialSettings &settings) {
    if (!in.hasChannel(0) || !in.hasChannel(1)) { out.missingInput = true; return; }
    if (settings.hysteresisMv >= 0 && (!in.volts[0] || !in.volts[1])) { out.needsCalibration = true; return; }
    const unsigned data = settings.swap ? 1 : 0;
    LocalBitLine sda, scl;
    logicPair(sda, scl, in, data, settings, out.levels);
    bool active = false, address = false, pendingLow = false, hasFullAddress = false;
    unsigned word = 0, bits = 0, first = 0, timing = 0, lastClock = 0;
    unsigned upperAddress = 0, fullAddress = 0, highAck = 0;
    scl.forEachChange(in.count, [&](unsigned i) {
        const bool clockEdge = scl[i] != scl[i - 1];
        bool shortPulse = false;
        if (clockEdge) {
            shortPulse = lastClock && i - lastClock < 2;
            lastClock = i;
        }
        if (scl[i] && scl[i - 1] && sda[i] != sda[i - 1]) {
            // The SCL rise just before STOP or repeated START can look like the first bit of another byte.
            if (active && (bits > 1 || pendingLow)) out.add(first, SerialEvent::Cut);
            if (sda[i]) {
                if (active) out.add(i, SerialEvent::Stop);
                active = hasFullAddress = false;
            } else {
                out.add(i, active ? SerialEvent::Restart : SerialEvent::Start);
                active = address = true;
            }
            bits = word = timing = 0;
            pendingLow = false;
            return;
        }
        if (!active || !clockEdge) return;
        if (shortPulse) { out.slow = true; timing = TimingUncertain; }
        if (!scl[i]) return;
        if (sda[i] != sda[i - 1]) timing = TimingUncertain;
        if (!bits) first = i;
        if (bits < 8) {
            word = (word << 1) | unsigned(sda[i]);
            ++bits;
            return;
        }
        unsigned flags = timing | (sda[i] ? unsigned(Nack) : 0);
        if (address) {
            const bool reading = word & 1;
            if (reading) flags |= Read;
            if ((word & 0xf8) != 0xf0) out.add(first, SerialEvent::Address, word >> 1, flags);
            else {
                upperAddress = (word & 6) << 7;
                if (reading && hasFullAddress && (fullAddress & 0x300) == upperAddress)
                    out.add(first, SerialEvent::Address, fullAddress, flags);
                else out.add(first, SerialEvent::AddressPrefix, word >> 1, flags);
                pendingLow = !reading;
                highAck = flags & Nack;
            }
            address = false;
        } else if (pendingLow) {
            fullAddress = upperAddress | word;
            hasFullAddress = true;
            pendingLow = false;
            out.add(first, SerialEvent::Address, fullAddress, flags | highAck);
        } else out.add(first, SerialEvent::Data, word, flags);
        bits = word = timing = 0;
    }, &sda);
    if (active) out.add(in.count - 1, SerialEvent::Cut);
}

void spi(SerialEvents &out, const SerialInput &in, const SerialSettings &settings) {
    if (!in.hasChannel(0) || !in.hasChannel(1)) { out.missingInput = true; return; }
    if (settings.hysteresisMv >= 0 && (!in.volts[0] || !in.volts[1])) { out.needsCalibration = true; return; }
    if (settings.spiBits < 4 || settings.spiBits > 16 || settings.spiMode > 3) return;
    const auto gap = spiGapNs(settings);
    const uint64_t gapSamples = uint64_t(gap) * in.period.hz / (uint64_t(in.period.ticks) * 1000000000);
    if (gap && !gapSamples) { out.slow = true; return; }
    const unsigned clock = settings.spiSwap ? 1 : 0;
    // Keep a short lookahead for the clock edges of a word that starts on screen.
    constexpr unsigned Lookahead = 256;
    const auto end = std::min(in.count, std::min(in.count, out.endSample) + Lookahead);
    LocalBitLine scl, sda;
    logicPair(scl, sda, in, clock, settings, out.levels, end + 1); // Check the data level after the last edge, too.
    const bool idleHigh = settings.spiMode & 2;
    const bool sampleHigh = idleHigh == bool(settings.spiMode & 1);
    unsigned lastEdge = 0, firstBit = 0, bits = 0, word = 0, wordFlags = 0, alignmentFlags = 0;
    bool started = false;
    const auto partial = [&] {
        if (bits) out.add(firstBit, SerialEvent::SpiCut, bits, wordFlags);
        bits = word = wordFlags = 0;
    };
    const auto visit = [&](unsigned i) {
        if (settings.spiManual && i < settings.spiStart) return;
        const unsigned edgeDistance = i - lastEdge;
        const bool pause = gapSamples && edgeDistance > gapSamples;
        if (!started || pause) {
            partial();
            alignmentFlags = (pause || (!started && settings.spiManual)) ? 0 : TimingUncertain;
            if (scl[i - 1] != idleHigh) alignmentFlags |= FrameError;
            started = true;
        } else if (edgeDistance < 3) {
            out.slow = true;
            wordFlags |= TimingUncertain;
        }
        lastEdge = i;
        if (scl[i] != sampleHigh) return;
        if (!bits) firstBit = i;
        if (sda[i] != sda[i - 1] || (i > 1 && sda[i - 1] != sda[i - 2]) ||
            (i + 1 < in.count && sda[i + 1] != sda[i]))
            wordFlags |= TimingUncertain;
        word |= unsigned(sda[i]) << (settings.spiMsb ? settings.spiBits - 1 - bits : bits);
        wordFlags |= alignmentFlags;
        if (++bits == settings.spiBits) {
            out.add(firstBit, SerialEvent::SpiWord, word, wordFlags);
            bits = word = wordFlags = 0;
        }
    };
    scl.forEachChange(end, visit);
    if (end == in.count) {
        partial();
        return;
    }
    if (!bits || firstBit < out.firstSample || firstBit >= out.endSample || out.truncated) return;
    // Once a pause exceeds the configured gap, any later edge starts a new
    // word. With no gap, a slowly clocked visible word can finish much later.
    if (!gapSamples || end - lastEdge <= gapSamples) {
        logicPair(scl, sda, in, clock, settings, out.levels);
        scl.forEachChange(in.count, visit, nullptr, end);
    }
    partial();
}

void resetEvents(SerialEvents &out, unsigned firstSample, unsigned endSample, unsigned firstEvent,
                 SerialEvents::Limit limit) {
    out.count = 0;
    out.counted = 0;
    out.firstSample = firstSample;
    out.endSample = endSample;
    out.eventsToSkip = firstEvent;
    out.uartResumeSample = 0;
    out.limit = limit;
    out.slow = out.truncated = out.missingInput = out.needsCalibration = out.needsDc = false;
    out.levels = SerialLevels{};
}

}

const char *serialProtocolName(SerialProtocol protocol) {
    constexpr const char *Names[] = {"UART", "I2C", "SPI", "RS-232", "RS-485", "DMX512", "LIN", "CAN"};
    static_assert(sizeof Names / sizeof *Names == unsigned(SerialProtocol::Count));
    return Names[unsigned(protocol)];
}

unsigned serialBaud(const SerialSettings &settings) {
    return settings.customBaud ? settings.customBaud : Bauds[settings.baudIndex];
}

void stepSerialBaud(SerialSettings &settings, int direction) {
    const auto rate = serialBaud(settings);
    const auto begin = Bauds, end = Bauds + SerialSettings::BaudCount;
    const auto candidate = direction > 0 ? std::upper_bound(begin, end, rate) :
        std::max(begin + 1, std::lower_bound(begin, end, rate)) - 1;
    settings.baudIndex = uint8_t(std::min(candidate, end - 1) - begin);
    settings.customBaud = 0;
}

uint32_t detectUartBaud(const SerialInput &input, const SerialSettings &settings, BaudIssue *issue) {
    if (issue) *issue = BaudIssue::None;
    if (!uartFraming(settings.protocol) || input.count > CaptureCapacity || input.count < 2 ||
        !input.period.ticks || !input.period.hz || settings.bits < 5 || settings.bits > 9 ||
        settings.stopHalves < 2 || settings.stopHalves > 4) return 0;
    LocalBitLine line;
    SerialLevels levels;
    if (uartLine(line, input, settings, levels) != LineStatus::Ready) return 0;
    const auto intervals = [&](auto accept) {
        unsigned previous = 0;
        line.forEachChange(input.count, [&](unsigned i) {
            if (previous) accept(i - previous);
            previous = i;
        });
    };
    unsigned count = 0, shortest = input.count;
    intervals([&](unsigned gap) { ++count; shortest = std::min(shortest, gap); });
    if (count < 8 || shortest < 4) {
        if (issue && count && count < 8) *issue = BaudIssue::ShortCapture;
        return 0;
    }
    bool incomplete = false;
    unsigned confirmed = 0;
    for (unsigned harmonic = 1; harmonic <= 3 && shortest + 1 >= 4 * harmonic; ++harmonic) {
        // Start from the midpoint of the shortest quantized run and refine using
        // several intervals, including runs that span more than one bit.
        const unsigned seed = (2 * shortest + 1) * (Fraction / 2) / harmonic;
        unsigned points = 0, bits = 0, matches = 0;
        intervals([&](unsigned gap) {
            const unsigned distance = gap * Fraction;
            const unsigned run = (distance + seed / 2) / seed;
            const unsigned predicted = run * seed;
            const unsigned error = predicted > distance ? predicted - distance : distance - predicted;
            if (!run || run > 12 || error > seed / 4 + Fraction / 2) return;
            points += gap;
            bits += run;
            ++matches;
        });
        if (matches < 8) continue;
        const uint64_t bit = (uint64_t(points) * Fraction + bits / 2) / bits;
        if (bit < 4 * Fraction) continue;
        const uint64_t clock = uint64_t(input.period.hz) * Fraction;
        const uint64_t scaledBit = bit * input.period.ticks;
        const auto rate = unsigned((clock + scaledBit / 2) / scaledBit);
        if (!rate) continue;
        unsigned candidate = rate;
        for (const auto preset : Bauds) {
            const unsigned difference = preset > rate ? preset - rate : rate - preset;
            if (difference <= preset / 66) { candidate = preset; break; }
        }
        const bool slowerTrialIncomplete = incomplete;
        const auto validates = [&](unsigned baud) {
            const auto duration = uartBitTime(input.period, baud);
            if (duration < 4 * Fraction) return false;
            const auto frames = uartFrames<true>(nullptr, line, input.count, duration, settings);
            // A short train of alternating bits can look like several valid
            // frames at 3x baud. Keep a slower, clean but incomplete trial as
            // evidence against accepting a faster harmonic.
            if (frames.good && frames.good < 3 && !frames.bad) incomplete = true;
            return frames.good >= 3 && frames.bad * 8 <= frames.good;
        };
        if (!validates(candidate)) {
            if (candidate == rate || !validates(rate)) continue;
            candidate = rate;
        }
        if (confirmed && candidate != confirmed) {
            if (issue) *issue = BaudIssue::Ambiguous;
            return 0;
        }
        if (!confirmed && slowerTrialIncomplete) {
            if (issue) *issue = BaudIssue::ShortCapture;
            return 0;
        }
        confirmed = candidate;
    }
    if (!confirmed && incomplete && issue) *issue = BaudIssue::ShortCapture;
    return confirmed;
}

uint32_t spiGapNs(const SerialSettings &settings) {
    constexpr uint32_t Gaps[SerialSettings::SpiGapCount] = {
        0, 1000, 2000, 5000, 10000, 20000, 50000, 100000, 200000, 500000,
        1000000, 2000000, 5000000, 10000000, 20000000, 50000000, 100000000, 200000000, 500000000, 1000000000
    };
    const unsigned index = std::clamp<unsigned>(settings.spiGapIndex, settings.spiManual ? 0 : 1,
                                                SerialSettings::SpiGapCount - 1);
    return Gaps[index];
}

int serialThreshold(unsigned index, bool volts) {
    constexpr int Millivolts[SerialSettings::ThresholdCount] = {0, 0, 800, 1200, 1650, 2500, 3300, 5000};
    constexpr int Counts[SerialSettings::ThresholdCount] = {0, 0, 8, 16, 24, 32, 48, 64};
    return volts ? Millivolts[index] : Counts[index];
}

void SerialEvents::add(unsigned sample, SerialEvent kind, unsigned value, unsigned flags, unsigned detail) {
    if (sample < firstSample || sample >= endSample) return;
    if (eventsToSkip) {
        --eventsToSkip;
        return;
    }
    if (limit == Limit::CountOnly) { ++counted; return; }
    if (count == Capacity) { truncated = true; return; }
    auto &event = events[count++];
    event.sample = sample;
    event.kind = kind;
    event.flags = uint8_t(flags);
    event.value = uint16_t(value);
    event.detail = uint16_t(detail);
}

bool SerialUartPages::begin(const SerialInput &input, const SerialSettings &settings) {
    next_ = 0;
    if (!uartFraming(settings.protocol) || !input.count || input.count > MaximumSamples ||
        !input.period.hz || !input.period.ticks) return false;
    bitTime_ = uartBitTime(input.period, serialBaud(settings));
    if (bitTime_ < 4 * Fraction) return false;
    BitLine line(words_);
    levels_ = SerialLevels{};
    if (uartLine(line, input, settings, levels_) != LineStatus::Ready) return false;
    count_ = input.count;
    rewind();
    return true;
}

void SerialUartPages::read(SerialEvents &out, const SerialSettings &settings, SerialEvents::Limit limit) {
    resetEvents(out, 0, UINT32_MAX, 0, limit);
    if (!next_) return;
    out.levels = levels_;
    uartFrames<false>(&out, BitLine(words_), count_, bitTime_, settings, next_);
    next_ = out.uartResumeSample;
}

void decodeSerial(SerialEvents &out, const SerialInput &input, const SerialSettings &settings,
                  unsigned firstSample, unsigned endSample, unsigned firstEvent, SerialEvents::Limit limit,
                  unsigned uartStart) {
    resetEvents(out, firstSample, endSample, firstEvent, limit);
    if (!input.count || input.count > CaptureCapacity) return;
    switch (settings.protocol) {
    case SerialProtocol::Uart:
    case SerialProtocol::Rs232:
    case SerialProtocol::Rs485:
        if (input.period.hz && input.period.ticks) uart(out, input, settings, uartStart);
        break;
    case SerialProtocol::I2c: i2c(out, input, settings); break;
    case SerialProtocol::Spi:
        if (input.period.hz && input.period.ticks) spi(out, input, settings);
        break;
    case SerialProtocol::Dmx:
        if (input.period.hz && input.period.ticks) dmx(out, input, settings);
        break;
    case SerialProtocol::Lin:
        if (input.period.hz && input.period.ticks) lin(out, input, settings);
        break;
    case SerialProtocol::Can:
        if (input.period.hz && input.period.ticks) can(out, input, settings);
        break;
    case SerialProtocol::Count: break;
    }
}
}
