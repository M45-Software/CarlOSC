// SPDX-License-Identifier: MPL-2.0
#include "scope_measurements.hpp"
#include "scope.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <type_traits>

namespace carl {
namespace {
constexpr double TonePhaseScale = 4294967296.0;
constexpr int ToneUnitsPerQuarter = 90000;
template<int UnitsPerQuarter>
int vectorPhase(double real, double imag);
int32_t roundedRootParts(uint64_t whole, uint64_t remainder, uint64_t divisor);
int transferGainTenths(double powerRatio);
}

void InterleaveTone::Quadrature::add(int code, int cosine, int sine) {
    x += code;
    xx += code * code;
    c += cosine;
    s += sine;
    cc += cosine * cosine;
    ss += sine * sine;
    cs += cosine * sine;
    xc += code * cosine;
    xs += code * sine;
    clipped |= code <= -124 || code >= 123;
}

InterleaveTone::Fit InterleaveTone::Quadrature::fit(unsigned count) const {
    const double a = (double(cc) - double(c) * c / count) / (32768.0 * 32768);
    const double b = (double(ss) - double(s) * s / count) / (32768.0 * 32768);
    const double cross = (double(cs) - double(c) * s / count) / (32768.0 * 32768);
    const double i = (double(xc) - double(x) * c / count) / 32768;
    const double q = (double(xs) - double(x) * s / count) / 32768;
    const double det = a * b - cross * cross;
    if (det < .01 * count * count) return {};
    const double real = (b * i - cross * q) / det;
    const double sine = (a * q - cross * i) / det;
    return {real, -sine, real * real + sine * sine,
            std::max(0.0, (xx - double(x) * x / count - real * i - sine * q) / count)};
}

void InterleaveTone::begin(SamplePeriod period, unsigned frequencyHz, bool highFirst) {
    *this = {};
    period_ = period;
    nominal_ = period.hz ? double(frequencyHz) * period.ticks / period.hz : 0;
    if (nominal_ * Points < 8 || nominal_ >= 0.5) {
        state_ = State::Frequency;
        return;
    }
    highFirst_ = highFirst;
    turns_ = nominal_;
    phaseStep_ = uint32_t(turns_ * TonePhaseScale + 0.5);
    width_ = 128;
    state_ = State::Measuring;
}

void InterleaveTone::beginPreview() {
    static_assert(InterleaveFir::Radius % 2 == 0);
    index_ = InterleaveFir::Radius;
    phase_ = index_ * phaseStep_;
    lane_[0] = lane_[1] = {};
    state_ = State::Measuring;
}

void InterleaveTone::service(const PackedAdcRecord &record, const InterleaveFir *preview) {
    if (state_ != State::Measuring) return;
    // Keep keypad, USB and display service between short correlation slices.
    constexpr auto Radius = InterleaveFir::Radius;
    const unsigned stop = width_ == Points ? Points - Radius : (secondWindow_ ? 2 : 1) * width_;
    const unsigned end = std::min(index_ + 128, stop);
    const auto kernel = preview ? preview->kernel(0) : InterleaveFir::Kernel{};
    for (; index_ < end; ++index_, phase_ += phaseStep_) {
        const auto reference = sineCosineQ15(phase_);
        uint8_t code = uint8_t(record.raw(index_));
        if (preview && bool(index_ & 1) != highFirst_) {
            uint16_t window[Radius + 1];
            for (unsigned tap = 0; tap <= Radius; ++tap) {
                const unsigned at = index_ - Radius + 2 * tap;
                window[tap] = uint16_t(uint8_t(record.raw(at))) << 8;
                if (tap < Radius) window[tap] |= uint8_t(record.raw(at + 1));
            }
            code = kernel.apply(window);
        }
        lane_[index_ & 1].add(int8_t(code), reference.cosine, reference.sine);
    }
    if (index_ == stop) finishWindow();
}

void InterleaveTone::finishWindow() {
    const auto &high = lane_[!highFirst_];
    const auto &low = lane_[highFirst_];
    const unsigned laneCount = width_ == Points ? Points / 2 - InterleaveFir::Radius : width_ / 2;
    const auto lowFit = low.fit(laneCount);
    if (width_ < Points) {
        if (lowFit.amplitudeSquared < 36) {
            state_ = State::Level;
            return;
        }
        const double phase = vectorPhase<ToneUnitsPerQuarter>(lowFit.real, lowFit.imaginary) / double(4 * ToneUnitsPerQuarter);
        if (secondWindow_) {
            // Both windows use absolute sample indices, so only the frequency error drifts.
            double drift = phase - firstPhase_;
            if (drift > 0.5) drift -= 1;
            if (drift < -0.5) drift += 1;
            turns_ += drift / width_;
            if (turns_ < nominal_ * .995 || turns_ > nominal_ * 1.005 || turns_ >= .5) {
                state_ = State::Frequency;
                return;
            }
            width_ = width_ == 128 ? 1024 : Points;
            phaseStep_ = uint32_t(turns_ * TonePhaseScale + 0.5);
            index_ = width_ == Points ? InterleaveFir::Radius : 0;
            phase_ = index_ * phaseStep_;
        } else firstPhase_ = phase;
        secondWindow_ = !secondWindow_;
        lane_[0] = lane_[1] = {};
        return;
    }

    const auto highFit = high.fit(laneCount);
    if (high.clipped || low.clipped || std::min(highFit.amplitudeSquared, lowFit.amplitudeSquared) < 144) {
        state_ = State::Level;
        return;
    }
    constexpr double RelativeNoiseSquared = 0.08 * 0.08;
    if (highFit.residualSquared > RelativeNoiseSquared * highFit.amplitudeSquared ||
        lowFit.residualSquared > RelativeNoiseSquared * lowFit.amplitudeSquared) {
        state_ = State::Impure;
        return;
    }
    const double differenceReal = lowFit.real - highFit.real, differenceImag = lowFit.imaginary - highFit.imaginary;
    const double sumReal = lowFit.real + highFit.real, sumImag = lowFit.imaginary + highFit.imaginary;
    const double differencePower = differenceReal * differenceReal + differenceImag * differenceImag;
    const double fundamentalPower = sumReal * sumReal + sumImag * sumImag;
    imageTenthsDbc_ = int16_t(transferGainTenths(std::max(1e-18, differencePower / std::max(1e-18, fundamentalPower))));
    ratioReal_ = float((highFit.real * lowFit.real + highFit.imaginary * lowFit.imaginary) / lowFit.amplitudeSquared);
    ratioImaginary_ = float((highFit.imaginary * lowFit.real - highFit.real * lowFit.imaginary) / lowFit.amplitudeSquared);
    const int phase = vectorPhase<ToneUnitsPerQuarter>(lowFit.real * highFit.real + lowFit.imaginary * highFit.imaginary,
                                                     lowFit.imaginary * highFit.real - lowFit.real * highFit.imaginary);
    const double skew = phase * double(period_.ticks) * 1e12 / (4 * ToneUnitsPerQuarter * turns_ * period_.hz);
    const double gainSquared = lowFit.amplitudeSquared / highFit.amplitudeSquared;
    const int limit = InterleaveMatchPreferences::skewLimitPs(period_);
    if (gainSquared < .64 || gainSquared > 1.44 || skew < -limit || skew > limit) {
        state_ = State::Range;
        return;
    }
    gainPpm_ = unsigned(roundedRootParts(uint64_t(gainSquared * 1000000), 0, 1)) * 1000;
    skewPs_ = std::clamp(int(skew / 25 + (skew < 0 ? -0.5 : 0.5)) * 25, -limit, limit);
    state_ = State::Ready;
}

void InterleaveTrainer::reset() {
    static_assert(InterleaveFir::Taps == std::extent_v<decltype(equation_)>);
    pivot_ = 0;
    failed_ = false;
    for (unsigned i = 0; i < InterleaveFir::Taps; ++i) {
        for (unsigned j = 0; j < InterleaveFir::Taps; ++j)
            equation_[i][j] = ((i + j) & 1 ? -.1225f : .1225f) + (i == j ? .25f : 0);
        equation_[i][InterleaveFir::Taps] = 0;
    }
}

void InterleaveTrainer::add(InterleaveTone::Ratio ratio) {
    // The desired difference is HIGH minus LOW. Normalize to LOW and fit
    // the real taps against both quadratures of the measured difference.
    float real[InterleaveFir::Taps], imaginary[InterleaveFir::Taps];
    for (unsigned k = 0; k < InterleaveFir::Taps; ++k) {
        const auto reference = sineCosineQ15(ratio.phaseStep * (k - InterleaveFir::Radius));
        const float c = reference.cosine / 32768.0f, s = reference.sine / 32768.0f;
        real[k] = k & 1 ? c : ratio.real * c - ratio.imaginary * s;
        imaginary[k] = k & 1 ? s : ratio.imaginary * c + ratio.real * s;
    }
    for (unsigned i = 0; i < InterleaveFir::Taps; ++i) {
        for (unsigned j = 0; j < InterleaveFir::Taps; ++j)
            equation_[i][j] += real[i] * real[j] + imaginary[i] * imaginary[j];
        equation_[i][InterleaveFir::Taps] += real[i] * (ratio.real - 1) + imaginary[i] * ratio.imaginary;
    }
}

bool InterleaveTrainer::solveStep() {
    constexpr unsigned Taps = InterleaveFir::Taps;
    if (failed_ || pivot_ == Taps) return true;
    auto &row = equation_[pivot_];
    const float pivot = row[pivot_];
    if (!(pivot > 0)) { failed_ = true; return true; }
    for (unsigned j = pivot_; j <= Taps; ++j) row[j] /= pivot;
    for (unsigned i = 0; i < Taps; ++i) {
        if (i == pivot_) continue;
        auto &other = equation_[i];
        const float scale = other[pivot_];
        for (unsigned j = pivot_; j <= Taps; ++j) other[j] -= row[j] * scale;
    }
    return ++pivot_ == Taps;
}

bool InterleaveTrainer::coefficients(InterleaveFir &filter, int16_t zeroQ8) const {
    constexpr unsigned Taps = InterleaveFir::Taps;
    if (failed_ || pivot_ != Taps) return false;
    for (unsigned i = 0; i < Taps; ++i) {
        const float q15 = equation_[i][Taps] * InterleaveFir::Unity;
        if (!(q15 >= -InterleaveFir::MaximumNorm && q15 <= InterleaveFir::MaximumNorm)) return false;
        filter.taps[i] = int16_t(q15 + (q15 < 0 ? -.5f : .5f));
    }
    filter.zeroQ8 = zeroQ8;
    return filter.valid();
}

namespace {
constexpr unsigned Fraction = 256;
constexpr auto Arithmetic = measurementBit(Measurement::Mean) | measurementBit(Measurement::Rms) | measurementBit(Measurement::AcRms);
constexpr auto Squares = measurementBit(Measurement::Rms) | measurementBit(Measurement::AcRms);
constexpr auto Timing = measurementBit(Measurement::Frequency) | measurementBit(Measurement::Period) |
                        measurementBit(Measurement::Duty) | measurementBit(Measurement::Pulses);
constexpr auto Band = measurementBit(Measurement::Top) | measurementBit(Measurement::Bottom) | measurementBit(Measurement::Amplitude);
constexpr auto VoltageExtrema = measurementBit(Measurement::PeakToPeak) | measurementBit(Measurement::Minimum) |
                                measurementBit(Measurement::Maximum);

struct RailEvidence {
    unsigned run = 0, groups = 0, lastGroup = UINT32_MAX, lastHit = UINT32_MAX;
    bool hit(unsigned index) {
        // A flat clipped pulse can lie inside one group. Sparse hits must recur
        // across the record to separate clipping from single-sample ADC spikes.
        run = index == lastHit + 1 ? run + 1 : 1;
        lastHit = index;
        if (run == 4) return true;
        const unsigned group = index / 64;
        if (group == lastGroup) return false;
        lastGroup = group;
        return ++groups == 3;
    }
};

template<class Sample>
bool confirmedRail(unsigned first, unsigned end, int32_t rail, const Sample &sample) {
    RailEvidence evidence;
    for (unsigned i = first; i < end; ++i)
        if (sample(i) == rail && evidence.hit(i - first)) return true;
    return false;
}

template<class Compare>
void keepExtremes(int32_t (&extremes)[3], int32_t value, Compare before) {
    if (!before(value, extremes[2])) return;
    if (before(value, extremes[1])) {
        extremes[2] = extremes[1];
        if (before(value, extremes[0])) {
            extremes[1] = extremes[0];
            extremes[0] = value;
        } else extremes[1] = value;
    } else extremes[2] = value;
}

struct LevelBands {
    static constexpr unsigned Group = 64;
    int32_t lows[3]{INT32_MAX, INT32_MAX, INT32_MAX};
    int32_t highs[3]{INT32_MIN, INT32_MIN, INT32_MIN};

    void add(int32_t low, int32_t high) {
        keepExtremes(lows, low, [](int32_t a, int32_t b) { return a < b; });
        keepExtremes(highs, high, [](int32_t a, int32_t b) { return a > b; });
    }

    void finish(WaveformMeasurements &result, unsigned count, unsigned minimumBandSpan,
                const int32_t *lookup = nullptr) const {
        const auto calibrated = [&](int32_t value) { return lookup ? lookup[uint8_t(value)] : value; };
        result.bottom = result.minimum = calibrated(lows[0]);
        result.top = result.maximum = calibrated(highs[0]);
        if (count > 2 * Group) {
            const auto bottom = calibrated(lows[2]), top = calibrated(highs[2]);
            const int64_t span = std::max(1u, minimumBandSpan);
            const bool rarePulse = int64_t(top) - bottom < span && int64_t(result.maximum) - result.minimum >= span;
            if (!rarePulse) {
                result.bottom = bottom;
                result.top = top;
            }
        }
        result.band = true;
    }
};

uint64_t roundDivide(uint64_t numerator, uint64_t divisor) {
    return numerator / divisor + (numerator % divisor >= divisor / 2 + divisor % 2);
}

int32_t roundedRootParts(uint64_t whole, uint64_t remainder, uint64_t divisor) {
    uint64_t rest = whole, root = 0;
    uint64_t bit = uint64_t(1) << 62;
    while (bit > rest) bit >>= 2;
    for (; bit; bit >>= 2) {
        if (rest >= root + bit) {
            rest -= root + bit;
            root = (root >> 1) + bit;
        } else root >>= 1;
    }
    // (root + 1/2)^2 = root * (root + 1) + 1/4. Compare without scaling the numerator.
    const auto middle = root * (root + 1);
    return int32_t(root + (whole > middle || (whole == middle && remainder >= (divisor + 3) / 4)));
}

int32_t roundedRoot(uint64_t numerator, uint64_t divisor) {
    return roundedRootParts(numerator / divisor, numerator % divisor, divisor);
}

int32_t acRoot(int64_t sum, uint64_t squares, uint64_t count) {
    const uint64_t magnitude = sum < 0 ? uint64_t(-sum) : uint64_t(sum);
    const uint64_t denominator = count * count;
    if (squares <= UINT64_MAX / count)
        return roundedRoot(squares * count - magnitude * magnitude, denominator);

    // Expand (wholeMean + fractionMean/count)^2 and subtract with a
    // common fractional denominator. A long record needn't form squares*count.
    const uint64_t wholeMean = magnitude / count, fractionMean = magnitude % count;
    const uint64_t cross = 2 * wholeMean * fractionMean;
    uint64_t whole = squares / count - wholeMean * wholeMean - cross / count;
    const uint64_t fraction = (cross % count) * count + fractionMean * fractionMean;
    whole -= fraction / denominator;
    const uint64_t meanRemainder = fraction % denominator;
    const uint64_t squareRemainder = (squares % count) * count;
    const bool borrow = squareRemainder < meanRemainder;
    return roundedRootParts(whole - borrow, squareRemainder + (borrow ? denominator : 0) - meanRemainder, denominator);
}

void finishArithmetic(WaveformMeasurements &result, unsigned count, uint16_t requested, int64_t sum, uint64_t squares) {
    if (requested & Arithmetic)
        result.mean = int32_t((sum + (sum < 0 ? -int64_t(count) / 2 : int64_t(count) / 2)) / count);
    if (requested & measurementBit(Measurement::Rms)) result.rms = roundedRoot(squares, count);
    if (requested & measurementBit(Measurement::AcRms))
        result.acRms = acRoot(sum, squares, count);
}

template<bool WithSquares>
void shortPackedArithmetic(const Scope::PackedRecord &record, unsigned channel, unsigned count,
                           uint16_t requested, WaveformMeasurements &result) {
    const auto *lookup = record.lookup[channel];
    const unsigned shift = channel * 8;
    int32_t minimum = INT32_MAX, maximum = INT32_MIN;
    int64_t sum = 0;
    uint64_t squares = 0;
    const auto scan = [&](const uint16_t *raw, unsigned length) {
        for (unsigned i = 0; i < length; ++i) {
            const int32_t level = lookup[uint8_t(raw[i] >> shift)];
            minimum = std::min(minimum, level);
            maximum = std::max(maximum, level);
            sum += level;
            if constexpr (WithSquares) squares += uint64_t(int64_t(level) * level);
        }
    };
    scan(record.head, record.headCount);
    if (count > record.headCount) scan(record.wrap, count - record.headCount);
    result.minimum = minimum;
    result.maximum = maximum;
    finishArithmetic(result, count, requested, sum, squares);
}

// Keep the histogram bases independent so ARM can address either bin directly
// with a scaled register index.
[[gnu::noinline]] void tallyDualSpan(const uint16_t *raw, unsigned length, uint32_t *low, uint32_t *high, int delta) {
    const auto tally = [&](uint16_t pair) __attribute__((always_inline)) {
        low[uint8_t(pair)] += delta;
        high[pair >> 8] += delta;
    };
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    // Each aligned word contains two CH1/CH2 pairs.
    if (length && (reinterpret_cast<uintptr_t>(raw) & 2)) {
        tally(*raw++);
        --length;
    }
    const auto *aligned = static_cast<const uint16_t *>(__builtin_assume_aligned(raw, 4));
    const auto *const end = aligned + (length & ~3u);
    while (aligned != end) {
        uint32_t first, second;
        std::memcpy(&first, aligned, sizeof first);
        std::memcpy(&second, aligned + 2, sizeof second);
        tally(uint16_t(first));
        tally(uint16_t(first >> 16));
        tally(uint16_t(second));
        tally(uint16_t(second >> 16));
        aligned += 4;
    }
    raw = end;
    length &= 3;
#endif
    for (unsigned i = 0; i < length; ++i) tally(raw[i]);
}

void tallyPackedHistogram(const Scope::PackedRecord &record, unsigned channels, unsigned count,
                          uint32_t (&bins)[2][256], int delta = 1) {
    const auto scan = [&](const uint16_t *raw, unsigned length) {
        if (channels == 3) {
            tallyDualSpan(raw, length, bins[0], bins[1], delta);
            return;
        }
        const unsigned channel = channels == 2;
        auto *counts = bins[channel];
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        const auto *bytes = reinterpret_cast<const uint8_t *>(raw) + channel;
#if defined(__ARM_FEATURE_DSP)
        for (; length >= 4; length -= 4, bytes += 8) {
            counts[bytes[0]] += delta;
            counts[bytes[2]] += delta;
            counts[bytes[4]] += delta;
            counts[bytes[6]] += delta;
        }
#endif
        for (unsigned i = 0; i < length; ++i) counts[bytes[2 * i]] += delta;
#else
        for (unsigned i = 0; i < length; ++i) counts[uint8_t(raw[i] >> (channel * 8))] += delta;
#endif
    };
    scan(record.head, record.headCount);
    if (count > record.headCount) scan(record.wrap, count - record.headCount);
}

[[gnu::noinline]] void packedHistogramArithmetic(const Scope::PackedRecord &record, unsigned channels, unsigned count,
                                                const uint16_t (&requested)[2], WaveformMeasurements (&values)[2],
                                                const uint32_t (*histogram)[256]) {
    uint32_t bins[2][256];
    if (!histogram) {
        std::memset(bins, 0, sizeof bins);
        tallyPackedHistogram(record, channels, count, bins);
        histogram = bins;
    }
    // Convert each populated code once, including rounding in the factory transfer.
    for (unsigned ch = 0; ch < 2; ++ch) {
        if (!(channels & (1u << ch))) continue;
        auto &result = values[ch];
        const bool withSquares = requested[ch] & Squares;
        int32_t minimum = INT32_MAX, maximum = INT32_MIN;
        int64_t sum = 0;
        uint64_t squares = 0;
        for (unsigned code = 0; code < 256; ++code) {
            const unsigned hits = histogram[ch][code];
            if (!hits) continue;
            const int32_t level = record.lookup[ch][code];
            minimum = std::min(minimum, level);
            maximum = std::max(maximum, level);
            const int64_t contribution = int64_t(level) * hits;
            sum += contribution;
            if (withSquares) squares += uint64_t(contribution * level);
        }
        result.minimum = minimum;
        result.maximum = maximum;
        finishArithmetic(result, count, requested[ch], sum, squares);
    }
}

void histogramExtrema(const int32_t *lookup, const uint32_t (&bins)[256], WaveformMeasurements &result) {
    // XOR with the sign bit visits the signed ADC codes in order.
    unsigned low = 0, high = 255;
    while (!bins[low ^ 128]) ++low;
    while (!bins[high ^ 128]) --high;
    result.minimum = lookup[low ^ 128];
    result.maximum = lookup[high ^ 128];
}

unsigned crossing(unsigned index, int32_t before, int32_t after, int32_t threshold) {
    // Samples are signed millivolts or ADC counts. Even the full analog range fits a 32-bit Q8 delta.
    return (index - 1) * Fraction + unsigned((threshold - before) * int32_t(Fraction) / (after - before));
}

enum class TimingSearch { Rising, Falling, Outside };

struct LinearTimingSamples {
    const int32_t *samples;
    int32_t code(unsigned index) const { return samples[index]; }
    template<TimingSearch Search>
    int32_t skip(unsigned &index, unsigned count, int32_t threshold, int32_t upper = 0) const {
        while (index < count) {
            const auto value = code(index);
            if constexpr (Search == TimingSearch::Outside) {
                if (value <= threshold || value >= upper) return value;
            } else if (Search == TimingSearch::Rising ? value >= threshold : value <= threshold) return value;
            ++index;
        }
        return 0;
    }
    int32_t value(int32_t code) const { return code; }
    int32_t atLeast(int32_t threshold) const { return threshold; }
    int32_t atMost(int32_t threshold) const { return threshold; }
};

template<unsigned Channel, bool Calibrated = true>
struct PackedTimingSamples {
    const Scope::PackedRecord &record;
    const int32_t *lookup;

    int32_t code(unsigned index) const {
        const auto *pair = index < record.headCount ? record.head + index : record.wrap + (index - record.headCount);
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        return int8_t(reinterpret_cast<const unsigned char *>(pair)[Channel]);
#else
        return int8_t(*pair >> (Channel * 8));
#endif
    }
    template<TimingSearch Search>
    int32_t skip(unsigned &index, unsigned count, int32_t threshold, int32_t upper = 0) const {
        // Search one contiguous segment at a time.
        while (index < count) {
            const bool inHead = index < record.headCount;
            const unsigned limit = inHead ? std::min(count, record.headCount) : count;
            const auto *at = inHead ? record.head + index : record.wrap + (index - record.headCount);
            const auto *end = at + (limit - index);
            const auto *start = at;
            const auto before = [=](int8_t code) {
                if constexpr (Search == TimingSearch::Outside) return code > threshold && code < upper;
                return Search == TimingSearch::Rising ? code < threshold : code > threshold;
            };
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
            if (end - at >= 8) {
                // Short runs are common on fast signals. Try the first four samples
                // directly, then align the longer run for word loads.
#pragma GCC unroll 4
                for (unsigned i = 0; i < 4; ++i) {
                    const auto value = int8_t(reinterpret_cast<const unsigned char *>(at + i)[Channel]);
                    if (!before(value)) {
                        index += i;
                        return value;
                    }
                }
                at += 4;
                if (reinterpret_cast<uintptr_t>(at) & 2) {
                    const auto value = int8_t(reinterpret_cast<const unsigned char *>(at)[Channel]);
                    if (!before(value)) {
                        index += 4;
                        return value;
                    }
                    ++at;
                }
                constexpr bool Outside = Search == TimingSearch::Outside;
                const uint32_t thresholdBytes = uint32_t(uint8_t(threshold + Outside)) * 0x01010101u;
                const uint32_t widthBytes = uint32_t(uint8_t(upper - threshold - 1)) * 0x01010101u;
                const uint32_t lanes = 0x00010001u << (Channel * 8);
                const auto *aligned = static_cast<const uint16_t *>(__builtin_assume_aligned(at, 4));
                const auto *const wordEnd = end - ((end - aligned) & 1);
                for (; aligned != wordEnd; aligned += 2) {
                    uint32_t values, hits;
                    std::memcpy(&values, aligned, sizeof values);
                    // SEL keeps the matching byte flags for the requested channel.
                    if constexpr (Outside)
                        // Subtract the lower bound in each byte. The codes inside
                        // the band now occupy the unsigned interval [0, width).
                        asm("usub8 %0, %1, %2\n\t"
                            "usub8 %0, %0, %3\n\t"
                            "sel %0, %4, %5"
                            : "=&r"(hits) : "r"(values), "r"(thresholdBytes), "r"(widthBytes),
                              "r"(lanes), "r"(0) : "cc");
                    else if constexpr (Search == TimingSearch::Rising)
                        asm("ssub8 %0, %1, %2\n\t"
                            "sel %0, %3, %4"
                            : "=&r"(hits) : "r"(values), "r"(thresholdBytes), "r"(lanes), "r"(0) : "cc");
                    else
                        asm("ssub8 %0, %2, %1\n\t"
                            "sel %0, %3, %4"
                            : "=&r"(hits) : "r"(values), "r"(thresholdBytes), "r"(lanes), "r"(0) : "cc");
                    if (hits) {
                        const auto second = unsigned((hits & 0xffff) == 0);
                        index += unsigned(aligned - start) + second;
                        return int8_t(values >> (Channel * 8 + 16 * second));
                    }
                }
                at = aligned;
            }
#endif
            for (; at < end; ++at) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
                const auto value = int8_t(reinterpret_cast<const unsigned char *>(at)[Channel]);
#else
                const auto value = int8_t(*at >> (Channel * 8));
#endif
                if (!before(value)) {
                    index += unsigned(at - start);
                    return value;
                }
            }
            index += unsigned(at - start);
        }
        return 0;
    }
    int32_t value(int32_t code) const {
        if constexpr (Calibrated) return lookup[uint8_t(code)];
        return code;
    }
    int32_t atLeast(int32_t threshold) const {
        if constexpr (!Calibrated) return threshold;
        int first = -128, end = 128;
        while (first < end) {
            const int mid = first + (end - first) / 2;
            if (value(mid) < threshold) first = mid + 1;
            else end = mid;
        }
        return first;
    }
    int32_t atMost(int32_t threshold) const { return atLeast(threshold + 1) - 1; }
};

template<bool High, unsigned Channel>
bool confirmedPackedRail(const PackedTimingSamples<Channel> &samples, unsigned first, unsigned end) {
    RailEvidence evidence;
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    constexpr uint8_t Rail = High ? 127 : 128;
    constexpr uint32_t RailBytes = uint32_t(Rail) * 0x01010101u;
    constexpr uint32_t Lanes = 0x00010001u << (Channel * 8);
    const auto matching = [](uint32_t word) __attribute__((always_inline)) {
        uint32_t hits;
        // Per-byte saturation leaves a one only when the selected code equals
        // the rail. The other channel's lanes start at zero and cannot match.
        asm("uqsub8 %0, %1, %2" : "=r"(hits) : "r"(Lanes), "r"(word ^ RailBytes));
        return hits;
    };
    const auto scan = [&](const uint16_t *raw, unsigned position, unsigned limit) {
        const auto scalar = [&](unsigned code, unsigned index) {
            return uint8_t(code >> (Channel * 8)) == Rail && evidence.hit(index - first);
        };
        if (position < limit && (reinterpret_cast<uintptr_t>(raw) & 2)) {
            if (scalar(*raw, position)) return true;
            ++raw;
            ++position;
        }
        const auto *aligned = static_cast<const uint16_t *>(__builtin_assume_aligned(raw, 4));
        const auto visit = [&](uint32_t hits, unsigned index) {
            return ((hits & 0xffffu) && evidence.hit(index - first)) ||
                   ((hits >> 16) && evidence.hit(index + 1 - first));
        };
        for (; limit - position >= 4; aligned += 4, position += 4) {
            uint32_t a, b;
            std::memcpy(&a, aligned, sizeof a);
            std::memcpy(&b, aligned + 2, sizeof b);
            const auto firstHits = matching(a), secondHits = matching(b);
            if ((firstHits | secondHits) && (visit(firstHits, position) || visit(secondHits, position + 2))) return true;
        }
        for (; position < limit; ++position)
            if (scalar(*aligned++, position)) return true;
        return false;
    };
    const auto &record = samples.record;
    if (first < record.headCount && scan(record.head + first, first, std::min(end, record.headCount))) return true;
    if (end > record.headCount) {
        const auto start = std::max(first, record.headCount);
        return scan(record.wrap + (start - record.headCount), start, end);
    }
#else
    unsigned index = first;
    while (index < end) {
        // Reaching either signed-byte endpoint is equivalent to matching it.
        samples.template skip<High ? TimingSearch::Rising : TimingSearch::Falling>(index, end, High ? 127 : -128);
        if (index == end) break;
        if (evidence.hit(index - first)) return true;
        ++index;
    }
#endif
    return false;
}

template<class Samples>
unsigned interpolateCrossing(const Samples &samples, unsigned index, int32_t middle) {
    return crossing(index, samples.value(samples.code(index - 1)), samples.value(samples.code(index)), middle);
}

template<bool Rising, bool Interpolate, class Samples>
int nextCrossing(const Samples &samples, unsigned count, unsigned &i, int32_t middle, int32_t middleCode,
                 int32_t qualifyCode) {
    const auto beforeMiddle = [=](int32_t code) { return Rising ? code < middleCode : code > middleCode; };
    const auto notQualified = [=](int32_t code) { return Rising ? code < qualifyCode : code > qualifyCode; };
    while (i < count) {
        // The search already fetched the candidate. Reuse it for qualification.
        int32_t code = samples.template skip<Rising ? TimingSearch::Rising : TimingSearch::Falling>(i, count, middleCode);
        if (i == count) break;
        const unsigned crossingIndex = i;
        // Preserve the original midpoint across a slow crossing. A return to the
        // old side before reaching the Schmitt threshold cancels this candidate.
        while (notQualified(code) && !beforeMiddle(code)) {
            if (++i == count) return -1;
            code = samples.code(i);
        }
        if (!notQualified(code)) {
            ++i;
            if constexpr (Interpolate) return int(interpolateCrossing(samples, crossingIndex, middle));
            return int(crossingIndex);
        }
        ++i;
    }
    return -1;
}

template<bool Interpolate, class Samples>
void measureTiming(WaveformMeasurements &result, const Samples &samples, unsigned count, SamplePeriod period,
                   bool checkStability) {
    const auto span = result.maximum - result.minimum;
    if (span < 4 || !period.ticks || !period.hz) return;
    const auto middle = result.minimum + span / 2;
    const auto hysteresis = std::max<int32_t>(1, span / 8);
    // Compare packed samples with signed codes, preserving the different rules
    // for rising and falling crossings at an exact, possibly repeated value.
    const auto low = samples.atMost(middle - hysteresis), high = samples.atLeast(middle + hysteresis);
    const auto midRising = samples.atLeast(middle), midFalling = samples.atMost(middle);
    unsigned i = 0;
    const auto armLow = [&] {
        // A complete falling edge consumes through the first low threshold.
        // Only duty and stability need the earlier midpoint of that edge.
        samples.template skip<TimingSearch::Falling>(i, count, low);
        if (i == count) return false;
        ++i;
        return true;
    };
    const auto firstCode = samples.template skip<TimingSearch::Outside>(i, count, low, high);
    if (i == count) return;
    ++i;
    if (firstCode > low && !armLow()) return;

    const int first = nextCrossing<true, Interpolate>(samples, count, i, middle, midRising, high);
    if (first < 0) return;
    unsigned rise = unsigned(first);
    unsigned cycles = 0;
    unsigned shortest = UINT32_MAX, longest = 0;
    uint64_t totalHigh = 0;
    while (i < count) {
        int fall = 0;
        if constexpr (Interpolate) {
            fall = nextCrossing<false, true>(samples, count, i, middle, midFalling, low);
            if (fall < 0) break;
        } else if (!armLow()) break;
        ++result.pulses;
        if constexpr (Interpolate) {
            const int next = nextCrossing<true, true>(samples, count, i, middle, midRising, high);
            if (next < 0) break;
            totalHigh += unsigned(fall - rise);
            if (checkStability) {
                const unsigned duration = next - rise;
                shortest = std::min(shortest, duration);
                longest = std::max(longest, duration);
            }
            rise = unsigned(next);
        } else {
            samples.template skip<TimingSearch::Rising>(i, count, high);
            if (i == count) break;
            rise = i++;
        }
        ++cycles;
    }
    if (!cycles) return;
    if constexpr (!Interpolate) {
        // The frequency average needs only the first and last qualified
        // midpoints. Recover the final midpoint from its high threshold.
        while (samples.code(rise - 1) >= midRising) --rise;
    }
    // Complete periods telescope between the first and last rising crossings.
    const uint64_t totalPeriod = Interpolate ? rise - unsigned(first) :
        interpolateCrossing(samples, rise, middle) - interpolateCrossing(samples, unsigned(first), middle);
    if (totalPeriod < uint64_t(cycles) * 4 * Fraction) return;

    // Keep fractional nanoseconds from the timer and quantize only the reported result.
    const auto numerator = uint64_t(period.ticks) * 1000000000;
    const auto sampleQ12 = (numerator / period.hz) * 4096 + roundDivide((numerator % period.hz) * 4096, period.hz);
    const auto periodQ8 = roundDivide(totalPeriod * sampleQ12, uint64_t(cycles) * 4096);
    if (!periodQ8) return;
    result.periodNs = roundDivide(periodQ8, Fraction);
    result.edgeSpanQ8 = uint32_t(totalPeriod);
    result.frequencyMilliHz = roundDivide(uint64_t(Fraction) * 1000000000000, periodQ8);
    if constexpr (Interpolate) result.dutyTenths = uint32_t(roundDivide(totalHigh * 1000, totalPeriod));
    result.timed = true;
    result.stablePeriod = checkStability && cycles >= 2 && longest - shortest <= std::max(Fraction, shortest / 5);
}

template<class Samples>
void measureTiming(WaveformMeasurements &result, const Samples &samples, unsigned count, SamplePeriod period,
                   bool checkStability, uint16_t requested) {
    if (checkStability || (requested & measurementBit(Measurement::Duty)))
        measureTiming<true>(result, samples, count, period, checkStability);
    else measureTiming<false>(result, samples, count, period, checkStability);
}

template<class Unsigned>
unsigned reversedNumber(char (&reversed)[22], Unsigned scaled, unsigned places) {
    unsigned digits = 0;
    while (places && scaled % 10 == 0) {
        scaled /= 10;
        --places;
    }
    for (unsigned i = 0; i < places; ++i) {
        reversed[digits++] = char('0' + scaled % 10);
        scaled /= 10;
    }
    if (places) reversed[digits++] = '.';
    do {
        reversed[digits++] = char('0' + scaled % 10);
        scaled /= 10;
    } while (scaled);
    return digits;
}

void printValue(char (&out)[12], int64_t value, uint32_t divisor, const char *suffix, char mark = 0) {
    const auto magnitude = value < 0 ? uint64_t(-(value + 1)) + 1 : uint64_t(value);
    unsigned places = divisor == 1 ? 0 : magnitude < uint64_t(divisor) * 10 ? 3 :
                      magnitude < uint64_t(divisor) * 100 ? 2 : magnitude < uint64_t(divisor) * 1000 ? 1 : 0;
    constexpr uint32_t factors[] = {1, 10, 100, 1000};
    while (factors[places] > divisor) --places;
    // Units and decimal precision both scale in powers of ten. Reduce the
    // divisor first so rounding works without multiplying a wide magnitude.
    const uint32_t scale = divisor / factors[places];
    uint64_t scaled = magnitude;
    if (scale != 1) {
        if (magnitude <= UINT32_MAX) {
            const auto narrow = uint32_t(magnitude);
            scaled = narrow / scale + (narrow % scale >= scale / 2);
        } else scaled = roundDivide(magnitude, scale);
    }
    char reversed[22];
    unsigned digits = scaled <= UINT32_MAX ? reversedNumber(reversed, uint32_t(scaled), places) :
                                             reversedNumber(reversed, scaled, places);
    if (value < 0 && magnitude) reversed[digits++] = '-';
    unsigned i = 0;
    if (mark) out[i++] = mark;
    while (digits && i < sizeof out - 1) out[i++] = reversed[--digits];
    while (*suffix && i < sizeof out - 1) out[i++] = *suffix++;
    out[i] = 0;
}

void printFrequency(char (&out)[12], uint64_t milliHz, char mark = 0) {
    printValue(out, int64_t(milliHz), milliHz >= 1000000000 ? 1000000000 : milliHz >= 1000000 ? 1000000 : 1000,
               milliHz >= 1000000000 ? "MHz" : milliHz >= 1000000 ? "kHz" : "Hz", mark);
}

void printCounterEstimate(char (&out)[12], const WaveformMeasurements &values) {
    if (!values.timed || !values.frequencyMilliHz) return;
    // The record's edge timing supports at most three displayed significant digits here.
    uint64_t step = 1;
    for (auto leading = values.frequencyMilliHz; leading >= 1000; leading /= 10) step *= 10;
    printFrequency(out, roundDivide(values.frequencyMilliHz, step) * step, '~');
}
}

WaveformMeasurements measureWaveform(const int32_t *samples, unsigned count, SamplePeriod period, uint16_t requested,
                                      bool checkStability, unsigned minimumBandSpan) {
    WaveformMeasurements result;
    if (!samples || !count || !requested) return result;
    result.minimum = result.maximum = samples[0];
    const bool arithmetic = requested & Arithmetic;
    const bool squares = requested & Squares;
    int64_t sum = 0;
    uint64_t sumSquares = 0;
    const auto accumulate = [&](int32_t value) {
        if (arithmetic) sum += value;
        if (squares) sumSquares += uint64_t(int64_t(value) * value);
    };
    if (!(requested & (Band | Arithmetic))) {
        for (unsigned i = 1; i < count; ++i) {
            result.minimum = std::min(result.minimum, samples[i]);
            result.maximum = std::max(result.maximum, samples[i]);
        }
    } else if (requested & Band) {
        // Use successive 64-sample groups so two isolated spikes can be ignored
        // while levels that recur across the record still contribute.
        LevelBands bands;
        for (unsigned begin = 0; begin < count;) {
            const unsigned end = begin + std::min(LevelBands::Group, count - begin);
            int32_t low = samples[begin++], high = low;
            accumulate(low);
            for (; begin < end; ++begin) {
                const auto value = samples[begin];
                low = std::min(low, value);
                high = std::max(high, value);
                accumulate(value);
            }
            bands.add(low, high);
        }
        bands.finish(result, count, minimumBandSpan);
    } else {
        for (unsigned i = 0; i < count; ++i) {
            const auto value = samples[i];
            result.minimum = std::min(result.minimum, value);
            result.maximum = std::max(result.maximum, value);
            accumulate(value);
        }
    }
    finishArithmetic(result, count, requested, sum, sumSquares);
    if (requested & Timing) measureTiming(result, LinearTimingSamples{samples}, count, period, checkStability, requested);
    result.valid = true;
    return result;
}

void measureAdcSurvey(const PackedAdcRecord &samples, unsigned channels, unsigned count, SamplePeriod period,
                      WaveformMeasurements (&results)[2]) {
    PackedAdcRecord::Bounds levels[2];
    samples.bounds(channels, 0, count, levels);
    for (unsigned ch = 0; ch < 2; ++ch) {
        if (!(channels & (1u << ch))) continue;
        auto &measured = results[ch];
        measured = {};
        measured.minimum = levels[ch].minimum;
        measured.maximum = levels[ch].maximum;
        measured.valid = true;
        if (ch) measureTiming<true>(measured, PackedTimingSamples<1, false>{samples, nullptr}, count, period, true);
        else measureTiming<true>(measured, PackedTimingSamples<0, false>{samples, nullptr}, count, period, true);
    }
}

namespace {
struct PackedCodeBounds { uint16_t low, high; };

[[gnu::always_inline]] inline PackedCodeBounds packedCodeBounds(const PackedAdcRecord &record, [[maybe_unused]] unsigned channels,
                                                               unsigned first, unsigned end) {
    const auto headCount = record.headCount;
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    uint32_t lowest = 0x7f7f7f7f, highest = 0x80808080;
    const auto scan = [&](const uint16_t *data, unsigned count) __attribute__((always_inline)) {
        // Keep the accumulators local to the loop and carry them across both ring segments.
        auto lowVector = lowest, highVector = highest;
        const auto collect = [&](uint32_t values) __attribute__((always_inline)) {
            uint32_t scratch;
            asm volatile("ssub8 %0, %3, %1\n\t"
                         "sel %1, %1, %3\n\t"
                         "ssub8 %0, %3, %2\n\t"
                         "sel %2, %3, %2"
                         : "=&r" (scratch), "+&r" (lowVector), "+&r" (highVector)
                         : "r" (values) : "cc");
        };
        const auto collectPair = [&](uint32_t pair) __attribute__((always_inline)) { collect(pair | (pair << 16)); };
        if (reinterpret_cast<uintptr_t>(data) & 2) {
            collectPair(*data++);
            --count;
        }
        const auto *at = static_cast<const uint16_t *>(__builtin_assume_aligned(data, 4));
        // Each word contains two CH1/CH2 pairs. Process two words per loop.
        const auto *const end = at + (count & ~3u);
        if (at != end) {
            // Their minimum and maximum share a comparison. LDRD also advances the aligned pointer.
            uint32_t first, second, minimum;
            asm volatile("1: ldrd %[first], %[second], [%[at]], #8\n\t"
                         "ssub8 %[min], %[first], %[second]\n\t"
                         "sel %[min], %[second], %[first]\n\t"
                         "sel %[second], %[first], %[second]\n\t"
                         "ssub8 %[first], %[min], %[lo]\n\t"
                         "sel %[lo], %[lo], %[min]\n\t"
                         "ssub8 %[first], %[second], %[hi]\n\t"
                         "sel %[hi], %[second], %[hi]\n\t"
                         "cmp %[at], %[end]\n\t"
                         "bne 1b"
                         : [at] "+&r" (at), [lo] "+&r" (lowVector), [hi] "+&r" (highVector),
                           [first] "=&r" (first), [second] "=&r" (second), [min] "=&r" (minimum)
                         : [end] "r" (end) : "cc", "memory");
        }
        if (count & 2) {
            uint32_t values;
            std::memcpy(&values, end, sizeof values);
            collect(values);
            at += 2;
        }
        if (count & 1) collectPair(*at);
        lowest = lowVector;
        highest = highVector;
    };
#else
    int low[] = {127, 127}, high[] = {-128, -128};
    const auto scan = [&](const uint16_t *data, unsigned count) {
        for (unsigned ch = 0; ch < 2; ++ch) {
            if (!(channels & (1u << ch))) continue;
            const unsigned shift = ch * 8;
            for (unsigned i = 0; i < count; ++i) {
                const int code = int8_t(data[i] >> shift);
                low[ch] = std::min(low[ch], code);
                high[ch] = std::max(high[ch], code);
            }
        }
    };
#endif
    if (first < headCount)
        scan(record.head + first, std::min(end, headCount) - first);
    if (end > headCount) {
        const auto start = std::max(first, headCount);
        scan(record.wrap + (start - headCount), end - start);
    }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    // Fold the extrema of the two sample-pair lanes only once, even if the
    // requested interval crossed the end of the capture ring.
    const uint32_t upperLow = (lowest >> 16) | (lowest << 16);
    const uint32_t upperHigh = (highest >> 16) | (highest << 16);
    uint32_t scratch;
    asm volatile("ssub8 %0, %1, %3\n\t"
                 "sel %1, %3, %1\n\t"
                 "ssub8 %0, %2, %4\n\t"
                 "sel %2, %2, %4"
                 : "=&r" (scratch), "+&r" (lowest), "+&r" (highest)
                 : "r" (upperLow), "r" (upperHigh) : "cc");
#else
    const uint32_t lowest = uint8_t(low[0]) | (uint32_t(uint8_t(low[1])) << 8);
    const uint32_t highest = uint8_t(high[0]) | (uint32_t(uint8_t(high[1])) << 8);
#endif
    return {uint16_t(lowest), uint16_t(highest)};
}

void measurePackedBands(const Scope &scope, const PackedAdcRecord &record, unsigned channels, unsigned count,
                        WaveformMeasurements (&values)[2]) {
    LevelBands bands[2];
    // Keep the group extrema in signed ADC codes. The calibration table is
    // monotone, so converting only the selected codes preserves their order.
    const unsigned group = count <= 2 * LevelBands::Group ? count : LevelBands::Group;
    for (unsigned first = 0; first < count; first += group) {
        const auto bounds = packedCodeBounds(record, channels, first, std::min(first + group, count));
        if (channels & 1) bands[0].add(int8_t(bounds.low), int8_t(bounds.high));
        if (channels & 2) bands[1].add(int8_t(bounds.low >> 8), int8_t(bounds.high >> 8));
    }
    for (unsigned ch = 0; ch < 2; ++ch)
        if (channels & (1u << ch)) bands[ch].finish(values[ch], count, scope.recordFourCodes(ch), record.lookup[ch]);
}
}

void PackedAdcRecord::bounds(unsigned channels, unsigned first, unsigned end, Bounds (&result)[2]) const {
    // The transfer is monotone in the signed code. Convert only the endpoints
    // and the tail needed to connect this column to the next one.
    const auto [lowest, highest] = packedCodeBounds(*this, channels, first, end);
    const uint16_t tail = end <= headCount ? head[end - 1] : wrap[end - headCount - 1];
    const auto convert = [](const int32_t *calibrate, uint8_t lo, uint8_t hi, uint8_t last) -> Bounds {
        if (calibrate) return {calibrate[lo], calibrate[hi], calibrate[last]};
        return {int8_t(lo), int8_t(hi), int8_t(last)};
    };
    if (channels & 1) result[0] = convert(lookup ? lookup[0] : nullptr, uint8_t(lowest), uint8_t(highest), uint8_t(tail));
    if (channels & 2) result[1] = convert(lookup ? lookup[1] : nullptr, uint8_t(lowest >> 8), uint8_t(highest >> 8), tail >> 8);
}

template<class Sum>
static void packedSums(const PackedAdcRecord &record, unsigned channels, unsigned first, unsigned end, Sum (&result)[2]) {
    Sum ch1 = 0, ch2 = 0;
    const auto scan = [&](const uint16_t *data, unsigned count) {
        const auto accumulate = [&](auto inputMask) {
            constexpr unsigned mask = decltype(inputMask)::value;
            const auto *low = record.lookup[0], *high = record.lookup[1];
            const auto sample = [&](uint16_t pair) __attribute__((always_inline)) {
                if constexpr (mask & 1) ch1 += low[uint8_t(pair)];
                if constexpr (mask & 2) ch2 += high[pair >> 8];
            };
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
            if (count >= 8) {
                // Align each ring span before loading two sample pairs per word.
                if (reinterpret_cast<uintptr_t>(data) & 2) {
                    sample(*data++);
                    --count;
                }
                const auto *aligned = static_cast<const uint16_t *>(__builtin_assume_aligned(data, 4));
                const auto *end = aligned + (count & ~3u);
                do {
                    uint32_t first, second;
                    std::memcpy(&first, aligned, sizeof first);
                    std::memcpy(&second, aligned + 2, sizeof second);
                    sample(uint16_t(first));
                    sample(uint16_t(first >> 16));
                    sample(uint16_t(second));
                    sample(uint16_t(second >> 16));
                    aligned += 4;
                } while (aligned != end);
                data = end;
                count &= 3;
            }
#endif
            for (unsigned i = 0; i < count; ++i) sample(data[i]);
        };
        if (channels == 3) accumulate(std::integral_constant<unsigned, 3>{});
        else if (channels == 1) accumulate(std::integral_constant<unsigned, 1>{});
        else accumulate(std::integral_constant<unsigned, 2>{});
    };
    if (first < record.headCount) scan(record.head + first, std::min(end, record.headCount) - first);
    if (end > record.headCount) {
        const auto start = std::max(first, record.headCount);
        scan(record.wrap + (start - record.headCount), end - start);
    }
    result[0] = ch1;
    result[1] = ch2;
}

void PackedAdcRecord::sums(unsigned channels, unsigned first, unsigned end, int64_t (&result)[2]) const {
    packedSums(*this, channels, first, end, result);
}

void PackedAdcRecord::sums(unsigned channels, unsigned first, unsigned end, int32_t (&result)[2]) const {
    packedSums(*this, channels, first, end, result);
}

WaveformMeasurements Scope::measureRecord(unsigned channel, uint16_t requested) const {
    if (channel >= 2) return {};
    uint16_t requests[2]{};
    WaveformMeasurements values[2]{};
    requests[channel] = requested;
    measureRecord(requests, values);
    return values[channel];
}

void Scope::measureRecord(const uint16_t (&requested)[2], WaveformMeasurements (&values)[2]) const {
    measureRecord(requested, values, 0, count_);
}

void Scope::measureRecord(const uint16_t (&requested)[2], WaveformMeasurements (&values)[2], unsigned first, unsigned end) const {
    measureRecord(requested, values, first, end, nullptr);
}

bool Scope::updateRollHistogram(ScopeMeasurementCache::RollHistogram &cache, const PackedRecord &record,
                                unsigned channels, unsigned first, unsigned end, bool arithmetic) const {
    const unsigned count = end - first;
    const uint64_t recordStart = rollSamples_ - count_;
    const uint64_t windowFirst = recordStart + first, windowEnd = recordStart + end;
    const uint64_t oldFirst = cache.end - cache.count;
    const auto sharedFirst = std::max(oldFirst, windowFirst), sharedEnd = std::min(cache.end, windowEnd);
    const bool related = cache.channels == channels && cache.stream == recordStream_ &&
                         sharedFirst < sharedEnd && cache.end <= rollSamples_ &&
                         rollSamples_ - oldFirst <= storage_.historyWords;
    const unsigned common = related ? unsigned(sharedEnd - sharedFirst) : 0;
    const unsigned budget = count / (arithmetic ? 2 : 8);
    if (related && cache.count + count - 2 * common <= budget) {
        // Remove expired samples before adding new ones. Held windows can move in either direction.
        const auto retally = [&](uint64_t firstSample, uint64_t endSample, int delta) {
            const unsigned length = unsigned(endSample - firstSample);
            if (!length) return;
            const unsigned start = storage_.retreat(write_, unsigned(rollSamples_ - firstSample));
            tallyPackedHistogram(storage_.packedHistory(start, length), channels, length, cache.bins, delta);
        };
        retally(oldFirst, sharedFirst, -1);
        retally(sharedEnd, cache.end, -1);
        retally(windowFirst, sharedFirst, 1);
        retally(sharedEnd, windowEnd, 1);
    } else {
        // A large held pan can use the packed extrema scan and keep the
        // histogram for the next nearby window.
        if (!arithmetic && !running_) return false;
        std::memset(cache.bins, 0, sizeof cache.bins);
        tallyPackedHistogram(record, channels, count, cache.bins);
    }
    cache.end = windowEnd;
    cache.stream = recordStream_;
    cache.count = count;
    cache.channels = channels;
    return true;
}

void Scope::measureRecord(const uint16_t (&requested)[2], WaveformMeasurements (&values)[2], unsigned first, unsigned end,
                          ScopeMeasurementCache::RollHistogram *roll) const {
    end = std::min(end, count_);
    if (first >= end) return;
    const unsigned length = end - first;
    auto packed = packedRecord();
    unsigned rawChannels = 0, statistics = 0, levels = 0;
    for (unsigned ch = 0; ch < 2; ++ch) {
        const unsigned bit = 1u << ch;
        if (packed && (recordChannels_ & bit) && requested[ch]) {
            rawChannels |= bit;
            if (requested[ch] & Arithmetic) statistics |= bit;
            if (requested[ch] & Band) levels |= bit;
            values[ch] = {};
        }
    }
    PackedRecord::Bounds bounds[2];
    const unsigned extrema = rawChannels & ~(statistics | levels);
    const bool histogram = statistics && length >= 2048;
    const uint32_t (*bins)[256] = nullptr;
    unsigned cachedExtrema = 0;
    if (rawChannels) {
        // Rebase the packed view so the measurement kernels start at index zero.
        if (first < packed.headCount) {
            packed.head += first;
            packed.headCount = std::min(packed.headCount - first, length);
        } else {
            packed.head = packed.wrap + (first - packed.headCount);
            packed.headCount = length;
        }
        if (roll && recordRolling_ && recordInHistory_ && recordStream_ == adcStreamGeneration_) {
            const unsigned channels = (histogram ? statistics : 0u) | (length >= 8192 ? extrema : 0u);
            if (channels && updateRollHistogram(*roll, packed, channels, first, end, histogram)) {
                bins = roll->bins;
                cachedExtrema = extrema & channels;
            }
        }
        if (const unsigned uncached = extrema & ~cachedExtrema) packed.bounds(uncached, 0, length, bounds);
    }
    // Amortize clearing and reducing the bins on longer records.
    if (histogram) packedHistogramArithmetic(packed, statistics, length, requested, values, bins);
    if (levels) measurePackedBands(*this, packed, levels, length, values);
    for (unsigned ch = 0; ch < 2; ++ch) {
        const unsigned bit = 1u << ch;
        if (!requested[ch] || !(recordChannels_ & bit)) continue;
        if (rawChannels & bit) {
            auto &measured = values[ch];
            if (cachedExtrema & bit) histogramExtrema(packed.lookup[ch], bins[ch], measured);
            else if (extrema & bit) {
                measured.minimum = bounds[ch].minimum;
                measured.maximum = bounds[ch].maximum;
            } else if ((statistics & bit) && !histogram) {
                if (requested[ch] & Squares) shortPackedArithmetic<true>(packed, ch, length, requested[ch], measured);
                else shortPackedArithmetic<false>(packed, ch, length, requested[ch], measured);
            }
            measured.valid = true;
            if (requested[ch] & Timing) {
                if (ch)
                    measureTiming(measured, PackedTimingSamples<1>{packed, packed.lookup[1]}, length,
                                  recordPeriod_, false, requested[ch]);
                else
                    measureTiming(measured, PackedTimingSamples<0>{packed, packed.lookup[0]}, length,
                                  recordPeriod_, false, requested[ch]);
            }
        } else {
            values[ch] = measureWaveform(channelSamples(ch, first, end) + first, length, recordPeriod_, requested[ch], false,
                                         recordFourCodes(ch));
        }
        auto &measured = values[ch];
        if (!recordFromAdc_ || !(requested[ch] & (VoltageExtrema | Arithmetic | Band))) continue;
        const auto low = recordClipMin_[ch], high = recordClipMax_[ch];
        const bool tally = bins && ((statistics | cachedExtrema) & bit);
        const bool atLow = measured.minimum == low && (!tally || bins[ch][128] >= 3);
        const bool atHigh = measured.maximum == high && (!tally || bins[ch][127] >= 3);
        if (!atLow && !atHigh) continue;
        if (const auto raw = rawAdcRecord()) {
            const auto confirm = [&](const auto &samples) {
                measured.clippedLow = atLow && confirmedPackedRail<false>(samples, first, end);
                measured.clippedHigh = atHigh && confirmedPackedRail<true>(samples, first, end);
            };
            if (ch) confirm(PackedTimingSamples<1>{raw, raw.lookup[1]});
            else confirm(PackedTimingSamples<0>{raw, raw.lookup[0]});
        } else {
            // At the narrowest ranges an adjacent code can round to the same mV.
            // A converted sample only establishes clipping if the rail is unique.
            const auto *samples = channelSamples(ch, first, end);
            const auto sample = [&](unsigned i) { return samples[i]; };
            measured.clippedLow = atLow && low != recordAdcLevel(ch, -127) && confirmedRail(first, end, low, sample);
            measured.clippedHigh = atHigh && high != recordAdcLevel(ch, 126) && confirmedRail(first, end, high, sample);
        }
    }
    if (!first && end == count_ && recordChannels_ == 3 && (requested[0] & Timing))
        fullRecordCh1_ = {values[0].frequencyMilliHz, recordRevision_, true};
}

const char *measurementName(Measurement measurement) {
    constexpr const char *Names[] = {
        "OFF", "FREQ", "PERIOD", "PK-PK", "RMS", "AC RMS", "MEAN", "MIN", "MAX", "DUTY", "PULSES", "AMPLITUDE", "TOP",
        "BOTTOM", "COUNTER FREQ"
    };
    static_assert(sizeof Names / sizeof *Names == unsigned(Measurement::Count));
    return unsigned(measurement) < unsigned(Measurement::Count) ? Names[unsigned(measurement)] : "";
}

static int64_t measurementValue(Measurement m, const WaveformMeasurements &v) {
    switch (m) {
    case Measurement::Frequency: return int64_t(v.frequencyMilliHz);
    case Measurement::Period: return int64_t(v.periodNs);
    case Measurement::PeakToPeak: return int64_t(v.maximum) - v.minimum;
    case Measurement::Rms: return v.rms;
    case Measurement::AcRms: return v.acRms;
    case Measurement::Mean: return v.mean;
    case Measurement::Minimum: return v.minimum;
    case Measurement::Maximum: return v.maximum;
    case Measurement::Duty: return v.dutyTenths;
    case Measurement::Pulses: return v.pulses;
    case Measurement::Amplitude: return int64_t(v.top) - v.bottom;
    case Measurement::Top: return v.top;
    case Measurement::Bottom: return v.bottom;
    default: return 0;
    }
}

static void formatMeasurementValue(Measurement m, const WaveformMeasurements &v, bool voltage, char (&out)[12],
                                   int probeRatio, int64_t value) {
    if (m == Measurement::Off || m == Measurement::Count) {
        out[0] = 0;
        return;
    }
    out[0] = out[1] = '-';
    out[2] = 0;
    if (!v.valid || m == Measurement::CounterFrequency) return;
    if ((measurementBit(m) & Band) && !v.band) return;
    switch (m) {
    case Measurement::Frequency:
        if (v.timed) printFrequency(out, uint64_t(value));
        return;
    case Measurement::Period:
        if (v.timed) printValue(out, value, value >= 1000000000 ? 1000000000 : value >= 1000000 ? 1000000 :
                                value >= 1000 ? 1000 : 1, value >= 1000000000 ? "S" : value >= 1000000 ? "MS" :
                                value >= 1000 ? "US" : "NS");
        return;
    case Measurement::Duty:
        if (v.timed) printValue(out, value, 10, " PCT");
        return;
    case Measurement::Pulses: printValue(out, value, 1, ""); return;
    default: break;
    }
    char mark = 0;
    const bool clipped = v.clippedLow || v.clippedHigh;
    const bool bandLow = v.clippedLow && v.bottom == v.minimum, bandHigh = v.clippedHigh && v.top == v.maximum;
    switch (m) {
    case Measurement::PeakToPeak: mark = clipped ? '>' : 0; break;
    case Measurement::Rms:
    case Measurement::AcRms:
    case Measurement::Mean:
        if (clipped) {
            std::strcpy(out, "CLIP");
            return;
        }
        break;
    case Measurement::Minimum: mark = v.clippedLow ? '<' : 0; break;
    case Measurement::Maximum: mark = v.clippedHigh ? '>' : 0; break;
    case Measurement::Amplitude: mark = bandLow || bandHigh ? '>' : 0; break;
    case Measurement::Top: mark = bandHigh ? '>' : 0; break;
    case Measurement::Bottom: mark = bandLow ? '<' : 0; break;
    default: break;
    }
    if (voltage && probeRatio != 1) value *= probeRatio;
    const auto magnitude = value < 0 ? -value : value;
    const bool useKilovolts = voltage && magnitude >= 1000000;
    const bool useVolts = voltage && magnitude >= 1000;
    printValue(out, value, useKilovolts ? 1000000 : useVolts ? 1000 : 1,
               useKilovolts ? "kV" : useVolts ? "V" : voltage ? "mV" : "CT", mark);
}

void formatMeasurement(Measurement m, const WaveformMeasurements &v, bool voltage, char (&out)[12], int probeRatio) {
    formatMeasurementValue(m, v, voltage, out, probeRatio, measurementValue(m, v));
}

void formatCounterFrequency(CounterReading reading, char (&out)[12]) {
    if (reading.hasFrequency()) printFrequency(out, reading.millihertz);
    else {
        out[0] = out[1] = '-';
        out[2] = 0;
    }
}

CounterReading shortWindowCounter(CounterReading reading, CounterWindow gate, uint32_t captureEndMs,
                                  SamplePeriod period, unsigned count, unsigned first, unsigned end) {
    if (!reading.hasFrequency() || reading.quality == CounterQuality::Changing ||
        reading.quality == CounterQuality::Uncertain || !gate.durationMs ||
        !period.hz || !period.ticks || first >= end || end > count) return {};
    const uint64_t ticks = uint64_t(end - first) * period.ticks;
    const uint64_t fourCycles = uint64_t(period.hz) * 4000;
    if (reading.millihertz > (fourCycles - 1) / ticks) return {};
    const auto lagMs = uint32_t(uint64_t(count - end) * period.ticks * 1000 / period.hz);
    const auto at = captureEndMs - lagMs;
    const auto age = int32_t(at - gate.endMs);
    if (age > 3000 || int32_t(gate.endMs - gate.durationMs - at) > 5) return {};
    if (age > 500 || reading.quality != CounterQuality::Clean) reading.status = CounterStatus::Approximate;
    return reading;
}

static bool counterDisagrees(CounterReading counter, CounterWindow gate, uint32_t at,
                             const WaveformMeasurements &trace) {
    if (!counter.hasFrequency() || gate.durationMs <= 1 || !trace.edgeSpanQ8 || !trace.frequencyMilliHz) return false;
    constexpr int32_t SlackMs = 500;
    if (int32_t(at - gate.endMs) > SlackMs || int32_t(gate.endMs - gate.durationMs - at) > SlackMs) return false;
    const auto frequency = trace.frequencyMilliHz;
    const auto difference = frequency > counter.millihertz ? frequency - counter.millihertz : counter.millihertz - frequency;
    // Allow 0.3% clock disagreement, two samples of edge timing, and two
    // counts of the counter gate. Use its shortest possible whole-ms duration.
    const auto tolerance = (3 * frequency + 999) / 1000 +
                           (2 * Fraction * frequency + trace.edgeSpanQ8 - 1) / trace.edgeSpanQ8 +
                           (2000000ull + gate.durationMs - 2) / (gate.durationMs - 1);
    return difference > tolerance;
}

void SnapshotMeasurements::begin(unsigned channel, unsigned first, unsigned end, bool screen) {
    *this = {};
    if (first >= end) return;
    static_assert(Scope::PlotColumns <= sizeof series_);
    channel_ = channel;
    first_ = at_ = first;
    end_ = end;
    screen_ = screen;
    columns_ = std::min<unsigned>(Scope::PlotColumns, end - first);
    aggregated_ = screen && end - first > columns_;
    groupEnd_ = first + (screen ? (end - first) / columns_ : std::min(64u, end - first));
}

void SnapshotMeasurements::finishGroup() {
    keepExtremes(lows_, groupLow_, [](int32_t a, int32_t b) { return a < b; });
    keepExtremes(highs_, groupHigh_, [](int32_t a, int32_t b) { return a > b; });
    groupLow_ = 127;
    groupHigh_ = -128;
    ++groups_;
    groupEnd_ = screen_ ? first_ + (groups_ + 1) * (end_ - first_) / columns_ : std::min(end_, groupEnd_ + 64);
}

void SnapshotMeasurements::timingSample(int code) {
    const auto i = timedAt_++;
    if (!armed_) {
        if (code <= middle_ - hysteresis_ || code >= middle_ + hysteresis_) {
            armed_ = true;
            rising_ = code <= middle_ - hysteresis_;
        }
    } else {
        const bool crossed = rising_ ? code >= middle_ : code <= middle_;
        if (!crossed) candidate_ = 0;
        else {
            if (!candidate_) candidate_ = crossing(i, previous_, code, middle_);
            if (rising_ ? code >= middle_ + hysteresis_ : code <= middle_ - hysteresis_) {
                if (rising_) {
                    if (!haveRise_) firstRise_ = candidate_;
                    else if (haveFall_) {
                        ++cycles_;
                        highTicks_ += lastFall_ - lastRise_;
                        const unsigned cycle = candidate_ - lastRise_;
                        shortest_ = std::min(shortest_, cycle);
                        longest_ = std::max(longest_, cycle);
                    }
                    haveRise_ = true;
                    haveFall_ = false;
                    lastRise_ = candidate_;
                } else if (haveRise_) {
                    lastFall_ = candidate_;
                    haveFall_ = true;
                    ++pulses_;
                }
                candidate_ = 0;
                rising_ = !rising_;
            }
        }
    }
    previous_ = code;
}

bool SnapshotMeasurements::step(const RawScopeRecord &record) {
    constexpr unsigned Slice = 512;
    const auto raw = record.packed();
    const bool measuring = at_ < end_;
    if (!measuring && timedAt_ >= used_) return true;
    const unsigned first = measuring ? at_ : first_ + timedAt_;
    const auto segment = raw.slice(first, measuring ? end_ - at_ : used_ - timedAt_);
    const unsigned length = std::min(Slice, segment.headCount);
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    const auto *codes = reinterpret_cast<const unsigned char *>(segment.head) + channel_;
    const auto sample = [&](unsigned i) { return int8_t(codes[2 * (i - first)]); };
#else
    const auto sample = [&](unsigned i) { return int8_t(segment.head[i - first] >> (channel_ * 8)); };
#endif
    if (measuring) {
        const unsigned stop = at_ + length;
        // At most 512 signed ADC bytes contribute to either partial sum.
        int sum = 0;
        unsigned squares = 0;
        const auto scan = [&](auto aggregate) {
            while (at_ < stop) {
                const unsigned groupStop = std::min(stop, groupEnd_);
                int low = groupLow_, high = groupHigh_;
                if constexpr (decltype(aggregate)::value) {
                    if (low > high) {
                        const int first = sample(at_);
                        series_[used_++] = int8_t(first);
                        sum += first;
                        squares += unsigned(first * first);
                    }
                } else used_ += groupStop - at_;
                for (; at_ < groupStop; ++at_) {
                    const int code = sample(at_);
                    low = std::min(low, code);
                    high = std::max(high, code);
                    if constexpr (!decltype(aggregate)::value) {
                        sum += code;
                        squares += unsigned(code * code);
                    }
                }
                minimum_ = std::min(minimum_, low);
                maximum_ = std::max(maximum_, high);
                groupLow_ = low;
                groupHigh_ = high;
                if (at_ == groupEnd_) finishGroup();
            }
        };
        if (aggregated_) scan(std::true_type{});
        else scan(std::false_type{});
        sum_ += sum;
        sumSquares_ += squares;
        if (at_ < end_) return false;
        int low = minimum_, high = maximum_;
        if (aggregated_) {
            const auto limits = std::minmax_element(series_, series_ + used_);
            low = *limits.first;
            high = *limits.second;
        }
        if (high - low < 4) {
            timedAt_ = used_;
            return true;
        }
        middle_ = low + (high - low) / 2;
        hysteresis_ = std::max(1, (high - low) / 8);
        return false;
    }
    const unsigned stop = timedAt_ + (aggregated_ ? std::min(Slice, used_ - timedAt_) : length);
    if (aggregated_) {
        while (timedAt_ < stop) timingSample(series_[timedAt_]);
    } else {
        // Dense crossings cost less to handle directly than as one-sample searches.
        const unsigned probeEnd = std::min(stop, timedAt_ + 16);
        unsigned crossings = 0;
        while (timedAt_ < probeEnd) {
            const int code = sample(first_ + timedAt_);
            crossings += (previous_ < middle_) != (code < middle_);
            timingSample(code);
        }
        if (crossings >= 3) {
            while (timedAt_ < stop) timingSample(sample(first_ + timedAt_));
            return timedAt_ == used_;
        }
        const auto packed = raw.slice(first_, used_);
        const auto scan = [&](auto channel) {
            const PackedTimingSamples<decltype(channel)::value> samples{packed, nullptr};
            while (timedAt_ < stop) {
                const unsigned start = timedAt_;
                int code;
                if (!armed_)
                    code = samples.template skip<TimingSearch::Outside>(timedAt_, stop, middle_ - hysteresis_,
                                                                        middle_ + hysteresis_);
                else if (candidate_)
                    code = samples.template skip<TimingSearch::Outside>(timedAt_, stop, rising_ ? middle_ - 1 : middle_ - hysteresis_,
                                                                        rising_ ? middle_ + hysteresis_ : middle_ + 1);
                else if (rising_) code = samples.template skip<TimingSearch::Rising>(timedAt_, stop, middle_);
                else code = samples.template skip<TimingSearch::Falling>(timedAt_, stop, middle_);
                // Interpolation still uses the sample immediately before the
                // midpoint crossing, including at a cooperative slice boundary.
                if (timedAt_ != start) previous_ = sample(first_ + timedAt_ - 1);
                if (timedAt_ < stop) timingSample(code);
            }
        };
        if (channel_) scan(std::integral_constant<unsigned, 1>{});
        else scan(std::integral_constant<unsigned, 0>{});
    }
    return timedAt_ == used_;
}

WaveformMeasurements SnapshotMeasurements::values(SamplePeriod period, int zero) const {
    WaveformMeasurements result;
    if (!used_ || timedAt_ != used_) return result;
    result.valid = result.band = true;
    result.minimum = minimum_ * int(Fraction);
    result.maximum = maximum_ * int(Fraction);
    const bool useExtrema = groups_ < 3 || (highs_[2] - lows_[2] < 4 && maximum_ - minimum_ >= 4);
    result.bottom = (useExtrema ? minimum_ : lows_[2]) * int(Fraction);
    result.top = (useExtrema ? maximum_ : highs_[2]) * int(Fraction);
    result.clippedLow = (screen_ ? minimum_ : result.bottom / int(Fraction)) == -128;
    result.clippedHigh = (screen_ ? maximum_ : result.top / int(Fraction)) == 127;
    const int64_t scale = Fraction;
    static_assert(Fraction == ScopeZeroProfile::Fraction);
    result.mean = int32_t((sum_ * scale + (sum_ < 0 ? -int64_t(used_) / 2 : int64_t(used_) / 2)) / used_);
    const int64_t squares = int64_t(sumSquares_) * scale * scale - 2 * zero * scale * sum_ + int64_t(used_) * zero * zero;
    result.rms = roundedRoot(uint64_t(squares), used_);
    result.acRms = roundedRoot((sumSquares_ * used_ - uint64_t(sum_ * sum_)) * scale * scale, uint64_t(used_) * used_);
    result.minimum -= zero;
    result.maximum -= zero;
    result.mean -= zero;
    result.bottom -= zero;
    result.top -= zero;
    result.pulses = pulses_;
    const uint64_t ticks = lastRise_ - firstRise_;
    const bool resolved = ticks >= uint64_t(cycles_) * 4 * Fraction;
    if (!resolved) result.pulses = 0;
    if (cycles_ && resolved && period.hz && period.ticks) {
        double seconds = double(ticks) * period.ticks / (double(period.hz) * Fraction * cycles_);
        if (aggregated_) seconds *= double(end_ - first_) / used_;
        result.periodNs = uint64_t(seconds * 1000000000 + .5);
        result.frequencyMilliHz = uint64_t(1000 / seconds + .5);
        result.dutyTenths = uint32_t(roundDivide(highTicks_ * 1000, ticks));
        result.timed = true;
        result.stablePeriod = cycles_ >= 2 && longest_ - shortest_ <= std::max(Fraction, shortest_ / 5);
    }
    return result;
}

namespace {
constexpr double Ln2 = 0.69314718055994530942;

template<bool Precise = false>
double positiveLog(double value) {
    int exponent = 0;
    while (value >= 2) { value *= .5; ++exponent; }
    while (value < 1) { value *= 2; --exponent; }
    // ln(m) = 2 * atanh((m - 1) / (m + 1)); the argument is at most 1/3.
    const double x = (value - 1) / (value + 1), square = x * x;
    double last = 1.0 / 11;
    if constexpr (Precise)
        last += square * (1.0 / 13 + square * (1.0 / 15 + square * (1.0 / 17 + square * (1.0 / 19 + square / 21))));
    return Ln2 * exponent + 2 * x *
        (1 + square * (1.0 / 3 + square * (1.0 / 5 + square * (1.0 / 7 + square * (1.0 / 9 + square * last)))));
}

int roundTenths(double value) { return int(value + (value < 0 ? -.5 : .5)); }

int transferGainTenths(double powerRatio) {
    return roundTenths(43.429448190325 * positiveLog(powerRatio));
}

template<class Point>
uint64_t bodeFrequencyAt(const Point &a, const Point &b, double fraction) {
    // Interpolate on the same logarithmic frequency axis used by the sweep plot.
    return bodeFrequencyFromLogRatio(a.frequencyMilliHz, positiveLog(double(b.frequencyMilliHz) / a.frequencyMilliHz) * fraction);
}

int wrapPhaseTenths(int phase) {
    while (phase <= -1800) phase += 3600;
    while (phase > 1800) phase -= 3600;
    return phase;
}

bool crossingFraction(int a, int b, int level, double &fraction) {
    if (a == b || level < std::min(a, b) || level > std::max(a, b)) return false;
    fraction = double(level - a) / (b - a);
    return true;
}

template<int UnitsPerQuarter>
int vectorPhase(double real, double imag) {
    const double x = real < 0 ? -real : real, y = imag < 0 ? -imag : imag;
    int first = 0, last = UnitsPerQuarter;
    while (first < last) {
        const int mid = first + (last - first) / 2;
        // Test the angle halfway between two adjacent output angles.
        const uint32_t phase = uint32_t((uint64_t(2 * mid + 1) << 32) / (8 * UnitsPerQuarter));
        const auto reference = sineCosineQ15(phase);
        if (y * reference.cosine > x * reference.sine) first = mid + 1;
        else last = mid;
    }
    const int angle = real < 0 ? 2 * UnitsPerQuarter - first : first;
    return imag < 0 && angle != 2 * UnitsPerQuarter ? -angle : angle;
}
}

uint64_t bodeFrequencyFromLogRatio(uint64_t baseMilliHz, double naturalLogRatio) {
    double scale = 1;
    while (naturalLogRatio >= Ln2) { naturalLogRatio -= Ln2; scale *= 2; }
    while (naturalLogRatio < 0) { naturalLogRatio += Ln2; scale *= .5; }
    double term = 1, fractionScale = 1;
    // After range reduction, 12 terms keep the error below a millihertz in the sweep's range.
    for (unsigned n = 1; n <= 12; ++n) {
        term *= naturalLogRatio / n;
        fractionScale += term;
    }
    return uint64_t(baseMilliHz * scale * fractionScale + .5);
}

double bodeLogRatio(uint32_t numerator, uint32_t denominator) {
    return positiveLog<true>(double(numerator) / denominator);
}

namespace {
template<class Point>
BodeDelta bodeDifference(const Point &a, const Point &b) {
    BodeDelta delta;
    delta.frequencyValid = a.frequencyMilliHz && b.frequencyMilliHz;
    if (!delta.frequencyValid) return delta;
    delta.frequencyMilliHz = int64_t(b.frequencyMilliHz) - int64_t(a.frequencyMilliHz);
    delta.gainValid = a.gainValid && b.gainValid;
    delta.phaseValid = a.status == TransferStatus::Ready && b.status == TransferStatus::Ready;
    if (delta.gainValid) delta.gainTenthsDb = b.gainTenthsDb - a.gainTenthsDb;
    if (delta.phaseValid) delta.phaseTenths = wrapPhaseTenths(b.phaseTenths - a.phaseTenths);
    return delta;
}

template<class Point>
BodeResults bodeResults(const Point *points, unsigned count) {
    BodeResults result;
    const auto validGain = [](const Point &p) { return p.frequencyMilliHz && p.gainValid; };
    unsigned peak = count, valley = count;
    for (unsigned i = 0; i < count; ++i) {
        if (!validGain(points[i])) continue;
        if (peak == count || points[i].gainTenthsDb > points[peak].gainTenthsDb) peak = i;
        if (valley == count || points[i].gainTenthsDb < points[valley].gainTenthsDb) valley = i;
    }
    if (peak == count) return result;
    const auto extreme = [&](unsigned index, int direction, bool highest) {
        int value = points[index].gainTenthsDb;
        for (int i = int(index) + direction; i >= 0 && i < int(count); i += direction) {
            if (!validGain(points[i])) continue;
            const int gain = points[i].gainTenthsDb;
            value = highest ? std::max(value, gain) : std::min(value, gain);
        }
        return value;
    };
    const int passLower = extreme(valley, -1, true), passUpper = extreme(valley, 1, true);
    const int rise = std::min(passLower, passUpper) - points[valley].gainTenthsDb;
    const int fall = points[peak].gainTenthsDb - std::max(extreme(peak, -1, false), extreme(peak, 1, false));
    result.notch = rise >= 60 && rise > fall;
    const unsigned center = result.notch ? valley : peak;
    result.center = {points[center].frequencyMilliHz, points[center].gainTenthsDb, center};
    const auto cutoff = [&](int direction, int level) -> BodeCrossing {
        for (int i = int(center); ; i += direction) {
            const int next = i + direction;
            if (next < 0 || next >= int(count) || !validGain(points[next])) return {};
            const auto &a = points[i], &b = points[next];
            const bool beyond = result.notch ? b.gainTenthsDb >= level : b.gainTenthsDb <= level;
            double fraction;
            if (beyond && crossingFraction(a.gainTenthsDb, b.gainTenthsDb, level, fraction))
                return {bodeFrequencyAt(a, b, fraction), level, unsigned(fraction < .5 ? i : next)};
        }
    };
    result.lower = cutoff(-1, (result.notch ? passLower : int(result.center.valueTenths)) - 30);
    result.upper = cutoff(1, (result.notch ? passUpper : int(result.center.valueTenths)) - 30);
    if (result.lower.frequencyMilliHz && result.upper.frequencyMilliHz > result.lower.frequencyMilliHz)
        result.bandwidthMilliHz = result.upper.frequencyMilliHz - result.lower.frequencyMilliHz;

    const auto keepWorst = [](BodeCrossing &saved, uint64_t frequency, int value) {
        if (!saved.frequencyMilliHz || value < saved.valueTenths ||
            (value == saved.valueTenths && frequency < saved.frequencyMilliHz)) saved = {frequency, value};
    };
    for (unsigned i = 1; i < count; ++i) {
        const auto &a = points[i - 1], &b = points[i];
        if (!validGain(a) || !validGain(b) || a.status != TransferStatus::Ready || b.status != TransferStatus::Ready)
            continue;
        const int phaseA = a.phaseTenths, phaseB = phaseA + wrapPhaseTenths(b.phaseTenths - phaseA);
        double fraction;
        if (!result.phaseZero.frequencyMilliHz && std::abs(b.phaseTenths - phaseA) < 1800 &&
            crossingFraction(phaseA, phaseB, 0, fraction))
            result.phaseZero = {bodeFrequencyAt(a, b, fraction), 0, fraction < .5 ? i - 1 : i};
        for (const int level : {-1800, 1800}) {
            if (crossingFraction(phaseA, phaseB, level, fraction)) {
                const int gainMargin = roundTenths(-a.gainTenthsDb - fraction * (b.gainTenthsDb - a.gainTenthsDb));
                const auto frequency = bodeFrequencyAt(a, b, fraction);
                keepWorst(result.gainMargin, frequency, gainMargin);
                if (!result.phaseWrap.frequencyMilliHz)
                    result.phaseWrap = {frequency, level, fraction < .5 ? i - 1 : i};
            }
        }
        if (crossingFraction(a.gainTenthsDb, b.gainTenthsDb, 0, fraction)) {
            const int phaseMargin = wrapPhaseTenths(1800 + roundTenths(phaseA + fraction * (phaseB - phaseA)));
            keepWorst(result.phaseMargin, bodeFrequencyAt(a, b, fraction), phaseMargin);
        }
    }
    return result;
}
}

BodeDelta bodeDelta(const TransferPoint &a, const TransferPoint &b) { return bodeDifference(a, b); }
BodeDelta bodeDelta(const BodePoint &a, const BodePoint &b) { return bodeDifference(a, b); }
BodeResults analyzeBode(const TransferPoint *points, unsigned count) { return bodeResults(points, count); }
BodeResults analyzeBode(const BodePoint *points, unsigned count) { return bodeResults(points, count); }

const BodeCrossing &BodeResults::marker(BodeMarker name) const {
    static constexpr BodeCrossing Missing{};
    switch (name) {
    case BodeMarker::Center: return center;
    case BodeMarker::Lower: return lower;
    case BodeMarker::Upper: return upper;
    case BodeMarker::PhaseZero: return phaseZero;
    case BodeMarker::PhaseWrap: return phaseWrap;
    default: return Missing;
    }
}

void TransferVector::apply(TransferPoint &point, unsigned records) const {
    const double power = real * real + imag * imag;
    if (!records || power <= 0) {
        point.gainValid = false;
        point.status = TransferStatus::WeakOutput;
        return;
    }
    point.gainValid = true;
    point.gainTenthsDb = transferGainTenths(power / (double(records) * records));
    point.phaseTenths = vectorPhase<900>(real, imag);
}

ImpedanceResult dividerImpedance(TransferVector response, uint64_t frequencyMilliHz, uint32_t referenceMilliohms) {
    // With H = Vpart / Vin, the series reference resistor sees (1 - H) * Vin.
    // Reject a reference drop below 2% of the input, where the division amplifies channel mismatch.
    constexpr double MinimumDropSquared = .02 * .02;
    const double realDrop = 1 - response.real;
    const double imagSquared = response.imag * response.imag;
    const double dropSquared = realDrop * realDrop + imagSquared;
    if (!frequencyMilliHz || !referenceMilliohms || !(dropSquared >= MinimumDropSquared && dropSquared <= std::numeric_limits<double>::max())) return {};
    const double factor = (referenceMilliohms / 1000.0) / dropSquared;
    constexpr double TwoPi = 6.2831853071795864769;
    return {(response.real * realDrop - imagSquared) * factor,
            response.imag * factor / (TwoPi * (frequencyMilliHz / 1000.0)), true};
}

TransferStatus TransferTone::begin(unsigned samples, SamplePeriod period, uint64_t frequencyMilliHz) {
    *this = {};
    if (!frequencyMilliHz || !period.ticks || !period.hz) return TransferStatus::NoReference;
    const double cyclesPerSample = double(frequencyMilliHz) * period.ticks / (double(period.hz) * 1000);
    if (cyclesPerSample > .25) return TransferStatus::Alias;
    if (samples < 64 || samples * cyclesPerSample < 3) return TransferStatus::FewCycles;
    count_ = samples;
    frequencyMilliHz_ = frequencyMilliHz;
    toneStep_ = uint32_t(cyclesPerSample * 4294967296.0 + .5);
    windowStep_ = UINT32_MAX / (samples - 1);
    return TransferStatus::Measuring;
}

template<class Sample>
void TransferTone::appendSamples(unsigned samples, const Sample &sample) {
    constexpr uint32_t QuarterTurn = 1u << 30;
    constexpr int Q15 = 32768;
    for (unsigned i = 0; i < samples; ++i) {
        const int weight = (Q15 - sineQ15(windowPhase_ + QuarterTurn)) / 2;
        const auto reference = sineCosineQ15(tonePhase_);
        const int real = weight * reference.cosine / Q15;
        const int imag = weight * reference.sine / Q15;
        weight_ += weight;
        cosine_ += real;
        sine_ += imag;
        const auto values = sample(i);
        for (unsigned ch = 0; ch < 2; ++ch) {
            auto &channel = channels_[ch];
            const auto value = values[ch];
            channel.dc += int64_t(value) * weight;
            channel.real += int64_t(value) * real;
            channel.imag += int64_t(value) * imag;
            channel.low = std::min(channel.low, value);
            channel.high = std::max(channel.high, value);
        }
        tonePhase_ += toneStep_;
        windowPhase_ += windowStep_;
    }
    processed_ += samples;
}

void TransferTone::append(const int32_t *ch1, const int32_t *ch2, unsigned samples) {
    appendSamples(std::min(samples, count_ - processed_), [&](unsigned i) {
        return std::array<int32_t, 2>{ch1[i], ch2[i]};
    });
}

void TransferTone::append(const PackedAdcRecord &record, unsigned samples) {
    samples = std::min(samples, count_ - processed_);
    const auto *lookup = record.lookup;
    const auto scan = [&](const uint16_t *pairs, unsigned length) {
        appendSamples(length, [&](unsigned i) {
            const auto pair = pairs[i];
            return std::array<int32_t, 2>{lookup[0][pair & 255], lookup[1][pair >> 8]};
        });
    };
    if (processed_ < record.headCount) {
        const auto head = std::min(samples, record.headCount - processed_);
        scan(record.head + processed_, head);
        samples -= head;
    }
    if (samples) scan(record.wrap + (processed_ - record.headCount), samples);
}

TransferPoint TransferTone::result(const int (&ratios)[2], const unsigned (&fourCodes)[2],
                                   const int32_t (&minimum)[2], const int32_t (&maximum)[2], TransferVector *vector,
                                   unsigned source, unsigned *usedSource) const {
    TransferPoint point;
    if (vector) *vector = {};
    point.frequencyMilliHz = frequencyMilliHz_;
    if (!weight_ || processed_ != count_) return point;
    if (ratios[0] <= 0 || ratios[1] <= 0) {
        point.status = TransferStatus::NeedsCalibration;
        return point;
    }
    double power[2], re[2], im[2];
    for (unsigned ch = 0; ch < 2; ++ch) {
        const auto &channel = channels_[ch];
        if (channel.low <= minimum[ch] || channel.high >= maximum[ch])
            point.clippedChannels |= uint8_t(1u << ch);
        const uint64_t headroom = std::max({int64_t(1), -int64_t(minimum[ch]), int64_t(maximum[ch])});
        const uint64_t peak = std::max(-int64_t(channel.low), int64_t(channel.high));
        point.peakPermille[ch] = uint16_t(std::min<uint64_t>(UINT16_MAX, (peak * 1000 + headroom / 2) / headroom));
        const double mean = double(channel.dc) / weight_;
        re[ch] = double(channel.real) - mean * cosine_;
        im[ch] = mean * sine_ - double(channel.imag);
        power[ch] = re[ch] * re[ch] + im[ch] * im[ch];
    }
    if (point.clippedChannels) {
        point.status = TransferStatus::Clipped;
        return point;
    }
    // Auto changes the direction when CH2 has at least 5% more tone amplitude.
    if (source >= 2) source = power[1] * ratios[1] * ratios[1] > 1.1025 * power[0] * ratios[0] * ratios[0];
    const unsigned part = source ^ 1;
    if (usedSource) *usedSource = source;
    const double referenceFloor = weight_ * .5 * std::max(1.0, 2.0 * fourCodes[source]);
    const double outputFloor = weight_ * .5 * std::max(1.0, fourCodes[part] / 2.0);
    if (power[source] < referenceFloor * referenceFloor) {
        point.status = TransferStatus::NoReference;
        return point;
    }
    if (power[part] <= 0) {
        point.status = TransferStatus::WeakOutput;
        return point;
    }
    const double ratio = double(ratios[part]) / ratios[source];
    if (power[part] < outputFloor * outputFloor) {
        point.gainValid = true;
        point.gainTenthsDb = transferGainTenths(power[part] / power[source] * ratio * ratio);
        point.status = TransferStatus::WeakOutput;
        return point;
    }
    const double scale = ratio / power[source];
    const TransferVector response{(re[part] * re[source] + im[part] * im[source]) * scale,
                                  (im[part] * re[source] - re[part] * im[source]) * scale};
    point.status = TransferStatus::Ready;
    response.apply(point, 1);
    if (vector) *vector = response;
    return point;
}

bool ScopeMeasurementCache::FooterContext::operator==(const FooterContext &other) const {
    return !(period != other.period) && timebase == other.timebase && stream == other.stream &&
           trigger == other.trigger && window == other.window && count == other.count && pan == other.pan &&
           zoom == other.zoom && viewport == other.viewport && anchor == other.anchor;
}

int64_t ScopeMeasurementCache::FooterAverage::add(const Scope &scope, const ScopeReadouts::Cell &cell,
                                                  int64_t value, uint32_t now, unsigned window) {
    const auto ch = cell.channel;
    const auto capture = scope.recordRevision();
    const auto scale = scope.probeScale(ch);
    const auto gain = scope.recordAdcMultiplier(ch), offset = scope.recordAdcZero(ch);
    const auto calibrated = scope.voltage(ch);
    const bool same = measurement == cell.measurement && channel == ch && ratio == scale &&
                      multiplier == gain && zero == offset && voltage == calibrated;
    const auto publish = [&] {
        const auto remainder = sum % samples;
        const auto half = int64_t(samples + 1) / 2;
        shown = sum / samples + (remainder >= half) - (remainder <= -half);
        sum = 0;
        samples = 0;
        started = now;
    };
    if (same && record == capture) {
        if (samples && now - started >= window) publish();
        return shown;
    }
    if (!same || now - lastAt >= 2 * window) {
        *this = {};
        measurement = cell.measurement;
        channel = ch;
        ratio = scale;
        multiplier = gain;
        zero = offset;
        voltage = calibrated;
        shown = value;
        started = now;
    }
    lastAt = now;
    record = capture;
    if ((value > 0 && sum > INT64_MAX - value) || (value < 0 && sum < INT64_MIN - value)) publish();
    sum += value;
    ++samples;
    // Only publish the completed window. Deduplicate capture revisions, even if the LCD redraws.
    if (now - started >= window || samples == UINT16_MAX) publish();
    return shown;
}

void ScopeMeasurementCache::resetFooterAverages() {
    if (!footerContext_.window) return;
    footerContext_ = {};
    for (auto &average : footerAverages_) average = {};
}

ScopeReadouts ScopeMeasurementCache::readouts(const Scope &scope, std::optional<uint32_t> now) {
    ScopeReadouts result;
    const bool menu = scope.measurementMenu();
    if (scope.triggerMenu() || scope.cursorMenu() || scope.decoderView() || scope.counterMenu() || scope.settingsPanel()) {
        resetFooterAverages();
        footerInterval_ = 0;
        return result;
    }
    const bool footer = menu || (!scope.spectrum() && scope.measurementsVisible() && !scope.annotationView() &&
                                 (scope.xy() || scope.cursorMode() == Scope::CursorMode::Off));
    const bool estimate = scope.counterEstimate();
    const auto headerChannel = scope.counterReferenceChannel();
    const bool headerEstimate = estimate && scope.counterHeaderVisible() &&
                                scope.counterEstimateEligible(headerChannel);
    if (!footer && !headerEstimate) {
        resetFooterAverages();
        footerInterval_ = 0;
        return result;
    }
    unsigned first = 0, end = scope.count();
    if (scope.measurementViewport() && scope.timeView() && end) {
        const int span = scope.viewSamples();
        const int start = scope.viewStart(span);
        first = unsigned(std::clamp(start, 0, int(end)));
        end = unsigned(std::clamp(start + span, int(first), int(end)));
    }
    if (record_ != scope.recordRevision() || first_ != first || end_ != end) {
        provided_[0] = provided_[1] = 0;
        values_[0] = values_[1] = {};
        record_ = scope.recordRevision();
        first_ = first;
        end_ = end;
    }
    const bool dual = scope.displayedChannels() == 3 && !menu;
    uint16_t needed[2]{};
    if (headerEstimate) needed[headerChannel] = measurementBit(Measurement::Frequency);
    unsigned footerEstimate = 0;
    static_assert(ScopeReadouts::MaxCells == 2 * Scope::MeasurementSlots);
    const bool stacked = dual && scope.twoReadingRows();
    const unsigned perChannel = dual && !stacked ? 2 : Scope::MeasurementSlots;
    const unsigned count = stacked ? ScopeReadouts::MaxCells : Scope::MeasurementSlots;
    const unsigned firstSlot = dual && !stacked ? scope.measurementPage() * 2 : 0;
    for (unsigned i = 0; footer && i < count; ++i) {
        auto &cell = result.cells[i];
        cell.channel = uint8_t(menu ? scope.measurementChannel() : dual ? scope.displayChannel(i / perChannel) : scope.firstDisplayedChannel());
        const unsigned slot = firstSlot + i % perChannel;
        cell.measurement = scope.measurement(cell.channel, slot);
        if (cell.measurement == Measurement::CounterFrequency) {
            if (estimate && scope.counterEstimateEligible(cell.channel)) {
                needed[cell.channel] |= measurementBit(Measurement::Frequency);
                footerEstimate |= 1u << cell.channel;
            }
        } else if (cell.measurement != Measurement::Off)
            needed[cell.channel] |= measurementBit(cell.measurement);
    }
    const auto window = ScopePreferences::Readouts::IntervalsMs[scope.readouts_.averaging];
    constexpr uint16_t continuous = (VoltageExtrema | Arithmetic | Band | Timing) & ~measurementBit(Measurement::Pulses);
    const bool averageFooter = now && window && footer && !menu && scope.running() && scope.count() &&
        ((needed[0] | needed[1]) & continuous);
    if (averageFooter) {
        const bool viewport = scope.measurementViewport() && scope.timeView();
        const FooterContext context{scope.recordPeriod(), scope.nanosecondsPerDiv(), scope.recordStream(),
                                    scope.triggerRevision(), window, scope.count(), viewport ? scope.pan() : 0,
                                    viewport ? scope.zoom_ : 0, viewport, viewport && scope.lockTrigger()};
        if (!(context == footerContext_)) {
            resetFooterAverages();
            footerContext_ = context;
        }
    } else resetFooterAverages();
    uint16_t calculate[2]{};
    for (unsigned ch = 0; ch < scope.channels(); ++ch) {
        if (!(needed[ch] & ~provided_[ch])) continue;
        provided_[ch] |= needed[ch];
        calculate[ch] = provided_[ch];
    }
    if (calculate[0] || calculate[1]) scope.measureRecord(calculate, values_, first, end, &histogram_);
    if (headerEstimate) printCounterEstimate(result.counterEstimate, values_[headerChannel]);
    CounterReading fallbackCounters[2];
    unsigned fallbackChecked = 0;
    for (unsigned i = 0; i < std::size(result.cells); ++i) {
        auto &cell = result.cells[i];
        auto &average = footerAverages_[i];
        if (cell.measurement == Measurement::CounterFrequency) {
            if (average.measurement != Measurement::Off) average = {};
            const auto reading = scope.counterReading(cell.channel);
            cell.counterStatus = reading.status;
            if (footerEstimate & (1u << cell.channel)) printCounterEstimate(cell.value, values_[cell.channel]);
            if (!cell.value[0]) {
                const unsigned ch = cell.channel;
                const auto period = scope.recordPeriod();
                const bool hasWaveformTiming = first < end && (needed[ch] & Timing) && values_[ch].edgeSpanQ8;
                bool suspect = false;
                if (hasWaveformTiming && scope.captureTimerStamped_ && period.hz && reading.hasFrequency()) {
                    const uint32_t lagMs = uint32_t(uint64_t(scope.count() - 1 - first) * period.ticks * 1000 / period.hz);
                    suspect = counterDisagrees(reading, scope.counterWindows_[ch], scope.counterCaptureMs_ - lagMs, values_[ch]);
                }
                if (suspect) printFrequency(cell.value, reading.millihertz, '?');
                else formatCounterFrequency(reading, cell.value);
            }
        } else if (cell.measurement != Measurement::Off) {
            const auto &values = values_[cell.channel];
            if (scope.counterFallback() && !values.timed &&
                (cell.measurement == Measurement::Frequency || cell.measurement == Measurement::Period)) {
                const unsigned ch = cell.channel;
                const unsigned bit = 1u << ch;
                if (!(fallbackChecked & bit)) {
                    fallbackChecked |= bit;
                    fallbackCounters[ch] = shortWindowCounter(correctCounterClock(scope.recordCounters_[ch], scope.counterPpm()),
                                                               scope.recordCounterWindows_[ch], scope.counterCaptureMs_,
                                                               scope.recordPeriod(), scope.count(), first, end);
                }
                const auto &counter = fallbackCounters[ch];
                if (counter.hasFrequency()) {
                    if (average.measurement != Measurement::Off) average = {};
                    cell.counterStatus = counter.status;
                    if (cell.measurement == Measurement::Frequency) printFrequency(cell.value, counter.millihertz);
                    else {
                        WaveformMeasurements fallback;
                        fallback.valid = fallback.timed = true;
                        fallback.periodNs = roundDivide(1000000000000ull, counter.millihertz);
                        formatMeasurement(Measurement::Period, fallback, false, cell.value);
                    }
                    continue;
                }
            }
            const auto bit = measurementBit(cell.measurement);
            const auto voltage = scope.voltage(cell.channel);
            const auto ratio = scope.probeScale(cell.channel);
            if (averageFooter && (bit & continuous) && values.valid && !values.clippedLow && !values.clippedHigh &&
                (!(bit & Timing) || values.timed) && (!(bit & Band) || values.band)) {
                const auto smoothed = average.add(scope, cell, measurementValue(cell.measurement, values), *now, window);
                formatMeasurementValue(cell.measurement, values, voltage, cell.value, ratio, smoothed);
            } else {
                if (average.measurement != Measurement::Off) average = {};
                formatMeasurement(cell.measurement, values, voltage, cell.value, ratio);
            }
        } else if (average.measurement != Measurement::Off) average = {};
    }
    const auto interval = ScopePreferences::Readouts::IntervalsMs[scope.readouts_.refresh];
    if (now && interval && footer && !menu && scope.running() && (scope.count() || footerInterval_)) {
        const auto sameSlot = [](const ScopeReadouts::Cell &a, const ScopeReadouts::Cell &b) {
            return a.measurement == b.measurement && a.channel == b.channel;
        };
        if (footerInterval_ != interval || footerRefreshDue(*now) ||
            !std::equal(std::begin(result.cells), std::end(result.cells), presentedFooter_, sameSlot)) {
            std::copy(std::begin(result.cells), std::end(result.cells), presentedFooter_);
            footerAt_ = *now;
            footerInterval_ = interval;
        } else std::copy(std::begin(presentedFooter_), std::end(presentedFooter_), result.cells);
    } else footerInterval_ = 0;
    return result;
}
}
