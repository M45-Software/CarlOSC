// SPDX-License-Identifier: MPL-2.0
#include "spectrum.hpp"
#include "adc_record.hpp"
#include <algorithm>

namespace carl {
namespace {
constexpr int Q15 = 32768, SampleScale = 64;
// Quarter wave. Entry i is round(32768 * sin(2 * pi * i / 2048)).
constexpr uint16_t QuarterSine[] = {
    0, 101, 201, 302, 402, 503, 603, 704, 804, 905, 1005, 1106,
    1206, 1307, 1407, 1507, 1608, 1708, 1809, 1909, 2009, 2110, 2210, 2310,
    2411, 2511, 2611, 2711, 2811, 2912, 3012, 3112, 3212, 3312, 3412, 3512,
    3612, 3712, 3812, 3911, 4011, 4111, 4211, 4310, 4410, 4510, 4609, 4709,
    4808, 4907, 5007, 5106, 5205, 5305, 5404, 5503, 5602, 5701, 5800, 5899,
    5998, 6097, 6195, 6294, 6393, 6491, 6590, 6688, 6787, 6885, 6983, 7081,
    7180, 7278, 7376, 7473, 7571, 7669, 7767, 7864, 7962, 8059, 8157, 8254,
    8351, 8449, 8546, 8643, 8740, 8836, 8933, 9030, 9127, 9223, 9319, 9416,
    9512, 9608, 9704, 9800, 9896, 9992, 10088, 10183, 10279, 10374, 10469, 10565,
    10660, 10755, 10850, 10945, 11039, 11134, 11228, 11323, 11417, 11511, 11605, 11699,
    11793, 11887, 11980, 12074, 12167, 12261, 12354, 12447, 12540, 12633, 12725, 12818,
    12910, 13003, 13095, 13187, 13279, 13371, 13463, 13554, 13646, 13737, 13828, 13919,
    14010, 14101, 14192, 14282, 14373, 14463, 14553, 14643, 14733, 14823, 14912, 15002,
    15091, 15180, 15269, 15358, 15447, 15535, 15624, 15712, 15800, 15888, 15976, 16064,
    16151, 16239, 16326, 16413, 16500, 16587, 16673, 16760, 16846, 16932, 17018, 17104,
    17190, 17275, 17361, 17446, 17531, 17616, 17700, 17785, 17869, 17953, 18037, 18121,
    18205, 18288, 18372, 18455, 18538, 18621, 18703, 18786, 18868, 18950, 19032, 19114,
    19195, 19277, 19358, 19439, 19520, 19601, 19681, 19761, 19841, 19921, 20001, 20081,
    20160, 20239, 20318, 20397, 20475, 20554, 20632, 20710, 20788, 20865, 20943, 21020,
    21097, 21174, 21251, 21327, 21403, 21479, 21555, 21631, 21706, 21781, 21856, 21931,
    22006, 22080, 22154, 22228, 22302, 22375, 22449, 22522, 22595, 22668, 22740, 22812,
    22884, 22956, 23028, 23099, 23170, 23241, 23312, 23383, 23453, 23523, 23593, 23663,
    23732, 23801, 23870, 23939, 24008, 24076, 24144, 24212, 24279, 24347, 24414, 24481,
    24548, 24614, 24680, 24746, 24812, 24878, 24943, 25008, 25073, 25138, 25202, 25266,
    25330, 25394, 25457, 25520, 25583, 25646, 25708, 25771, 25833, 25894, 25956, 26017,
    26078, 26139, 26199, 26259, 26320, 26379, 26439, 26498, 26557, 26616, 26674, 26733,
    26791, 26848, 26906, 26963, 27020, 27077, 27133, 27190, 27246, 27301, 27357, 27412,
    27467, 27522, 27576, 27630, 27684, 27738, 27791, 27844, 27897, 27950, 28002, 28054,
    28106, 28158, 28209, 28260, 28311, 28361, 28411, 28461, 28511, 28560, 28610, 28658,
    28707, 28755, 28803, 28851, 28899, 28946, 28993, 29040, 29086, 29132, 29178, 29224,
    29269, 29314, 29359, 29404, 29448, 29492, 29535, 29579, 29622, 29665, 29707, 29750,
    29792, 29833, 29875, 29916, 29957, 29997, 30038, 30078, 30118, 30157, 30196, 30235,
    30274, 30312, 30350, 30388, 30425, 30462, 30499, 30536, 30572, 30608, 30644, 30680,
    30715, 30750, 30784, 30819, 30853, 30886, 30920, 30953, 30986, 31018, 31050, 31082,
    31114, 31146, 31177, 31207, 31238, 31268, 31298, 31328, 31357, 31386, 31415, 31443,
    31471, 31499, 31527, 31554, 31581, 31608, 31634, 31660, 31686, 31711, 31737, 31761,
    31786, 31810, 31834, 31858, 31881, 31904, 31927, 31950, 31972, 31994, 32015, 32037,
    32058, 32078, 32099, 32119, 32138, 32158, 32177, 32196, 32214, 32233, 32251, 32268,
    32286, 32303, 32319, 32336, 32352, 32368, 32383, 32398, 32413, 32428, 32442, 32456,
    32470, 32483, 32496, 32509, 32522, 32534, 32546, 32557, 32568, 32579, 32590, 32600,
    32610, 32620, 32629, 32638, 32647, 32656, 32664, 32672, 32679, 32686, 32693, 32700,
    32706, 32712, 32718, 32723, 32729, 32733, 32738, 32742, 32746, 32749, 32753, 32756,
    32758, 32760, 32762, 32764, 32766, 32767, 32767, 32768, 32768,
};
static_assert(sizeof QuarterSine / sizeof *QuarterSine == Spectrum::Capacity / 4 + 1);

constexpr int sine(unsigned phase) {
    phase &= Spectrum::Capacity - 1;
    constexpr unsigned Quarter = Spectrum::Capacity / 4;
    const unsigned offset = phase & (Quarter - 1);
    const int sample = QuarterSine[phase & Quarter ? Quarter - offset : offset];
    return phase >= 2 * Quarter ? -sample : sample;
}

constexpr int weight(SpectrumWindow window, unsigned phase) {
    const int cosine = sine(phase + Spectrum::Capacity / 4);
    switch (window) {
    case SpectrumWindow::Hann: return (Q15 - cosine) / 2;
    case SpectrumWindow::Hamming: return 17695 - 15073 * cosine / Q15;
    case SpectrumWindow::Blackman:
        return 13763 - cosine / 2 + 2621 * sine(2 * phase + Spectrum::Capacity / 4) / Q15;
    default: return Q15;
    }
}

struct WindowRom {
    static constexpr unsigned Half = Spectrum::Capacity / 2;
    static constexpr unsigned Sizes = 1 + __builtin_ctz(Spectrum::Capacity / Spectrum::Minimum);
    uint16_t weights[Half + 1]{};
    uint32_t sums[Sizes]{};

    constexpr explicit WindowRom(SpectrumWindow window) {
        // The fixed-point Blackman formula reaches -1 near the ends and
        // every window can reach +32768. Bias the signed span into uint16_t.
        for (unsigned i = 0; i <= Half; ++i) weights[i] = uint16_t(weight(window, i) + 1);
        for (unsigned index = 0; index < Sizes; ++index) {
            const unsigned size = Spectrum::Minimum << index;
            const unsigned step = Spectrum::Capacity / size;
            for (unsigned i = 0; i < size; ++i) sums[index] += at(i * step);
        }
    }

    constexpr int at(unsigned phase) const {
        return int(weights[std::min(phase, Spectrum::Capacity - phase)]) - 1;
    }
};
constexpr WindowRom Windows[]{WindowRom(SpectrumWindow::Hann), WindowRom(SpectrumWindow::Hamming),
                              WindowRom(SpectrumWindow::Blackman)};
static_assert([] {
    for (unsigned w = 0; w < sizeof Windows / sizeof *Windows; ++w) {
        for (const auto sum : Windows[w].sums)
            if (sum < Q15) return false;
        for (unsigned phase = 0; phase < Spectrum::Capacity; ++phase)
            if (Windows[w].at(phase) != weight(SpectrumWindow(unsigned(SpectrumWindow::Hann) + w), phase)) return false;
    }
    return true;
}(), "Flash window coefficients must preserve signed rounding and symmetry");

struct RootSeeds {
    uint16_t upperMinusOne[192]{};
    constexpr RootSeeds() {
        // After normalization, the high byte is in [64, 255]. Store the ceiling
        // of the root of each interval's exclusive upper end, minus one.
        unsigned root = 32768;
        for (unsigned i = 0; i < 192; ++i) {
            const auto limit = uint64_t(i + 65) << 24;
            while (uint64_t(root) * root < limit) ++root;
            upperMinusOne[i] = uint16_t(root - 1);
        }
    }
};
constexpr RootSeeds Roots;

uint32_t root32(uint32_t power) {
    if (!power) return 0;
    const unsigned shift = __builtin_clz(power) & ~1u;
    const auto index = ((power << shift) >> 24) - 64;
    const unsigned upper = (Roots.upperMinusOne[index] >> (shift / 2)) + 1u;
    // The table intervals bound one Newton step's error by one, including rounding
    // the seed up when scaling it back. Check the square to get the integer floor.
    const auto next = (upper + power / upper) / 2;
    return next - (next * next > power);
}

uint32_t root(uint64_t power) {
    if (power <= UINT32_MAX) return root32(uint32_t(power));
    // Scale by a power of four so the first root uses the Cortex-M7's 32-bit divider.
    // Rounding that root up also covers the low bits removed by scaling.
    const unsigned shift = (33 - __builtin_clz(uint32_t(power >> 32))) & ~1u;
    const uint64_t upper = uint64_t(root32(uint32_t(power >> shift)) + 1u) << (shift / 2);
    // For k = shift/2, the seed error is at most 2^k and the root is at least 2^(15+k).
    // One Newton step leaves at most 2^(k-16) <= 1 of error. Check the square to round down.
    const auto next = (upper + power / upper) / 2;
    return uint32_t(next - (next * next > power));
}

struct LogMantissa {
    uint8_t q8[256]{};
    constexpr LogMantissa() {
        // Precompute the existing interpolation between sixteenth steps.
        constexpr int Fraction[] = {0, 22, 44, 63, 82, 100, 118, 134, 150, 165, 179, 193, 207, 220, 232, 244, 256};
        for (unsigned fraction = 0; fraction < 256; ++fraction) {
            const unsigned i = fraction >> 4;
            const int lo = Fraction[i], hi = Fraction[i + 1];
            q8[fraction] = uint8_t(lo + ((hi - lo) * int(fraction & 15) + 8) / 16);
        }
    }
};
constexpr LogMantissa LogFraction;

int log2Q8(uint32_t value) {
    const int leadingZeros = __builtin_clz(value);
    const unsigned fraction = ((value << leadingZeros) >> 23) & 255;
    return (31 - leadingZeros) * 256 + LogFraction.q8[fraction];
}

unsigned peakPositionQ8(const Spectrum &spectrum, unsigned k) {
    int bin = int(k * 256);
    if (k > 1 && k < spectrum.lastBin && spectrum.amplitude[k - 1] && spectrum.amplitude[k + 1]) {
        const auto left = log2Q8(spectrum.amplitude[k - 1]), peak = log2Q8(spectrum.amplitude[k]);
        const auto right = log2Q8(spectrum.amplitude[k + 1]);
        const int curvature = left - 2 * peak + right;
        if (curvature) bin += std::clamp(128 * (left - right) / curvature, -128, 128);
    }
    return unsigned(bin);
}

unsigned foldedHarmonicDistance(unsigned fundamental, unsigned other, unsigned full) {
    unsigned distance = full;
    for (unsigned order = 2; order <= 5; ++order) {
        const unsigned phase = (fundamental * order) % full;
        const unsigned folded = std::min(phase, full - phase);
        distance = std::min(distance, std::max(folded, other) - std::min(folded, other));
    }
    return distance;
}

struct Complex { int32_t real, imaginary; };

constexpr Complex twiddle(unsigned phase) {
    // The radix-2 butterflies and real-bin recombination use only the first half-turn.
    constexpr unsigned Quarter = Spectrum::Capacity / 4;
    if (phase <= Quarter) return {QuarterSine[Quarter - phase], -int(QuarterSine[phase])};
    return {-int(QuarterSine[phase - Quarter]), -int(QuarterSine[2 * Quarter - phase])};
}

static_assert([] {
    for (unsigned phase = 0; phase < Spectrum::Capacity / 2; ++phase) {
        const auto rotation = twiddle(phase);
        if (rotation.real != sine(phase + Spectrum::Capacity / 4) || rotation.imaginary != -sine(phase)) return false;
    }
    return true;
}(), "Half-turn FFT coefficients must match the full-circle lookup");

Complex rotate(Complex value, Complex rotation) {
    return {int32_t((int64_t(value.real) * rotation.real - int64_t(value.imaginary) * rotation.imaginary + Q15 / 2) >> 15),
            int32_t((int64_t(value.real) * rotation.imaginary + int64_t(value.imaginary) * rotation.real + Q15 / 2) >> 15)};
}

constexpr unsigned DecimationScale = 4096, FirstCorrectedBin = 16;
struct DecimationTable {
    unsigned size, step;
    uint16_t multipliers[Spectrum::Capacity * 3 / 8 + 1];
};

// FFTs run in the foreground. Keep the coefficient table in CPU-owned SRAM.
#if defined(__ARM_ARCH_7EM__)
__attribute__((section(".cpu_itcm"))) DecimationTable decimationTable;
#else
thread_local DecimationTable decimationTable;
#endif

[[gnu::noinline]] uint32_t decimationMultiplier(unsigned bin, unsigned count, unsigned step) {
    const auto phase = bin * (0x80000000u / count);
    const auto wideSine = [](uint32_t angle) {
        const unsigned index = angle >> 21;
        const int a = sine(index), b = sine(index + 1);
        return a * 256 + (b - a) * int((angle >> 13) & 255);
    };
    // Invert the four cascaded boxcar responses in the displayed passband.
    const auto numerator = (unsigned(wideSine(phase / step)) * step) >> 4;
    const auto response = unsigned(wideSine(phase)) >> 4;
    const auto gain = (numerator * DecimationScale + response / 2) / response;
    const auto squared = (gain * gain + DecimationScale / 2) / DecimationScale;
    return (squared * squared + DecimationScale / 2) / DecimationScale;
}
}

int sineQ15(uint32_t phase) {
    constexpr unsigned Quarter = Spectrum::Capacity / 4;
    const unsigned offset = (phase >> 21) & (Quarter - 1);
    const bool mirrored = phase & (1u << 30);
    const unsigned index = mirrored ? Quarter - offset : offset;
    const int fraction = int((phase >> 13) & 255);
    const int a = QuarterSine[index], b = QuarterSine[mirrored ? index - 1 : index + 1];
    const int value = a + ((b - a) * fraction) / 256;
    return phase & (1u << 31) ? -value : value;
}

SineCosineQ15 sineCosineQ15(uint32_t phase) {
    constexpr unsigned Quarter = Spectrum::Capacity / 4;
    const unsigned offset = (phase >> 21) & (Quarter - 1);
    const unsigned quadrant = phase >> 30;
    const int fraction = int((phase >> 13) & 255);
    const int a = QuarterSine[offset], b = QuarterSine[Quarter - offset];
    int sine = a + (int(QuarterSine[offset + 1]) - a) * fraction / 256;
    int cosine = b + (int(QuarterSine[Quarter - 1 - offset]) - b) * fraction / 256;
    // Signs commute with the original interpolation's truncation toward zero.
    if (quadrant & 1) std::swap(sine, cosine);
    return {quadrant & 2 ? -sine : sine, (quadrant + 1) & 2 ? -cosine : cosine};
}

uint64_t Spectrum::frequencyMilliHz(unsigned binQ8) const {
    if (!count || !period.ticks || !period.hz) return 0;
    const uint64_t denominator = uint64_t(period.ticks) * count * 256 * decimation;
    return (uint64_t(period.hz) * binQ8 * 1000 + denominator / 2) / denominator;
}

SpectrumDbfsScale::SpectrumDbfsScale(uint32_t fullScale) : fullScaleLog_(fullScale ? log2Q8(fullScale) : -1) {}

int SpectrumDbfsScale::tenths(uint32_t amplitude) const {
    if (!amplitude || fullScaleLog_ < 0) return -800;
    const int delta = (log2Q8(amplitude) - fullScaleLog_) * 602;
    return (delta + (delta < 0 ? -1280 : 1280)) / 2560;
}

int spectrumDbfs(uint32_t amplitude, uint32_t fullScale) {
    return SpectrumDbfsScale(fullScale).tenths(amplitude);
}

namespace {
void transformSpectrum(Spectrum &result, Complex *points, unsigned size, unsigned windowSum, unsigned decimation,
                       unsigned averageShift) {
    const unsigned pairs = size / 2;
    for (unsigned width = 2; width <= pairs; width <<= 1) {
        const unsigned half = width / 2, step = Spectrum::Capacity / width;
        const auto butterfly = [&](unsigned j, auto rotatePoint) {
            for (unsigned i = j; i < pairs; i += width) {
                const auto a = points[i], b = rotatePoint(points[i + half]);
                points[i] = {(a.real + b.real) / 2, (a.imaginary + b.imaginary) / 2};
                points[i + half] = {(a.real - b.real) / 2, (a.imaginary - b.imaginary) / 2};
            }
        };
        // Unity and minus a quarter turn are exact in Q15.
        butterfly(0, [](Complex point) { return point; });
        for (unsigned j = 1; j < half; ++j) {
            if (j == half / 2) butterfly(j, [](Complex point) { return Complex{point.imaginary, -point.real}; });
            else {
                const auto rotation = twiddle(j * step);
                butterfly(j, [&](Complex point) { return rotate(point, rotation); });
            }
        }
    }
    // The FFT divides by N. Correct the coherent window gain and fold the negative bins into positive bins.
    // Each window contributes at least one Q15-weighted sample. Folding the
    // gain before the per-bin multiply fits in 32 bits even at that minimum.
    static_assert(uint64_t(Spectrum::Capacity) * (256 / SampleScale) * 65536 * 2 <= UINT32_MAX);
    const auto correction = uint32_t((uint64_t(size) * Q15 * (256 / SampleScale) * 65536 + windowSum / 2) / windowSum);
    const uint32_t foldedCorrection = correction * 2;
    result.count = size;
    const unsigned lastBin = decimation > 1 ? size * 3 / 8 : pairs;
    result.lastBin = lastBin;
    if (decimation > 1 && (decimationTable.size != size || decimationTable.step != decimation)) {
        decimationTable.size = size;
        decimationTable.step = decimation;
        std::fill_n(decimationTable.multipliers, lastBin + 1, 0u);
    }
    const auto magnitudeBin = [&](unsigned k, Complex bin, uint32_t gain) {
        if (k > lastBin) return;
        const auto magnitude = root(uint64_t(int64_t(bin.real) * bin.real + int64_t(bin.imaginary) * bin.imaginary));
        auto amplitude = uint32_t((uint64_t(magnitude) * gain + 32768) >> 16);
        // Below bin 16 the loss is negligible and the interpolated sine is least precise.
        if (decimation > 1 && k >= FirstCorrectedBin && amplitude) {
            auto &cached = decimationTable.multipliers[k];
            uint32_t multiplier = cached;
            if (!multiplier) {
                multiplier = decimationMultiplier(k, size, decimation);
                // Keep full precision even if the correction ever exceeds the cache width.
                if (multiplier <= UINT16_MAX) cached = uint16_t(multiplier);
            }
            amplitude = uint32_t((uint64_t(amplitude) * multiplier + DecimationScale / 2) / DecimationScale);
        }
        if (averageShift) {
            // Blend against the previous spectrum before replacing this bin.
            const auto prior = result.amplitude[k];
            const auto difference = prior > amplitude ? prior - amplitude : amplitude - prior;
            const auto weight = 1u << averageShift;
            const auto change = (difference >> averageShift) + ((difference & (weight - 1)) >= weight / 2);
            amplitude = prior > amplitude ? prior - change : prior + change;
        }
        result.amplitude[k] = amplitude;
        if (!k || !amplitude) return;
        const auto peak = result.peakBin;
        if (!peak || amplitude > result.amplitude[peak] || (amplitude == result.amplitude[peak] && k < peak))
            result.peakBin = k;
    };
    // Recombine the even and odd spectra using the conjugate of the opposite bin.
    magnitudeBin(0, {(points[0].real + points[0].imaginary) / 2, 0}, correction);
    const unsigned binStep = Spectrum::Capacity / size;
    for (unsigned k = 1; k <= pairs / 2; ++k) {
        const auto a = points[k], b = points[pairs - k];
        const Complex even{(a.real + b.real) / 2, (a.imaginary - b.imaginary) / 2};
        const Complex odd{(a.imaginary + b.imaginary) / 2, (b.real - a.real) / 2};
        const auto shifted = rotate(odd, twiddle(k * binStep));
        magnitudeBin(k, {(even.real + shifted.real) / 2, (even.imaginary + shifted.imaginary) / 2}, foldedCorrection);
        // At the other bin the rotation is the negative conjugate, so one rotation serves both.
        if (k != pairs - k)
            magnitudeBin(pairs - k, {(even.real - shifted.real) / 2, (shifted.imaginary - even.imaginary) / 2}, foldedCorrection);
    }
    magnitudeBin(pairs, {(points[0].real - points[0].imaginary) / 2, 0}, correction);
    if (result.peakBin) result.peakMilliHz = result.frequencyMilliHz(peakPositionQ8(result, result.peakBin));
}

template<unsigned Maximum, class Sample>
void calculate(Spectrum &result, unsigned count, SamplePeriod period, SpectrumWindow window,
               bool removeDc, unsigned decimation, unsigned averageShift, Sample sample) {
    const auto previousCount = result.count;
    if (result.period != period || result.decimation != decimation) averageShift = 0;
    result.count = result.peakBin = result.lastBin = 0;
    result.peakMilliHz = 0;
    result.period = period;
    result.decimation = decimation;
    if (count < Spectrum::Minimum || !period.hz || !period.ticks) return;
    const unsigned size = std::min(Maximum, 1u << (31 - __builtin_clz(count)));
    if (size != previousCount || averageShift > 6) averageShift = 0;
    const unsigned first = count - size, pairs = size / 2;
    Complex points[Maximum / 2];
    const auto value = [&](unsigned i) {
        return std::clamp<int32_t>(sample(first + i), -1048576, 1048576);
    };
    int64_t sum = 0;
    if (removeDc)
        for (unsigned i = 0; i < size; ++i) sum += value(i);
    const int mean = int((sum * SampleScale) / size);
    const auto pack = [&](auto windowSample) {
#if defined(__ARM_ARCH_7EM__)
        const unsigned shift = 1 + __builtin_clz(pairs);
        for (unsigned i = 0; i < pairs; ++i) {
            unsigned reversed;
            asm("rbit %0, %1" : "=r"(reversed) : "r"(i));
            points[reversed >> shift] = {windowSample(i * 2), windowSample(i * 2 + 1)};
        }
#else
        unsigned reversed = 0;
        for (unsigned i = 0; i < pairs; ++i) {
            // Pack even and odd real samples into a half-length complex FFT.
            points[reversed] = {windowSample(i * 2), windowSample(i * 2 + 1)};
            unsigned bit = pairs >> 1;
            while (reversed & bit) { reversed ^= bit; bit >>= 1; }
            reversed ^= bit;
        }
#endif
    };
    unsigned windowSum = 0;
    const unsigned windowIndex = unsigned(window) - unsigned(SpectrumWindow::Hann);
    if (windowIndex >= sizeof Windows / sizeof *Windows) {
        windowSum = size * Q15;
        pack([&](unsigned i) { return value(i) * SampleScale - mean; });
    } else {
        const unsigned phaseStep = Spectrum::Capacity / size;
        const auto &rom = Windows[windowIndex];
        windowSum = rom.sums[__builtin_ctz(size / Spectrum::Minimum)];
        pack([&](unsigned i) {
            const int w = rom.at(i * phaseStep);
            return int32_t(int64_t(value(i) * SampleScale - mean) * w / Q15);
        });
    }
    transformSpectrum(result, points, size, windowSum, decimation, averageShift);
}
}

void calculateSpectrum(Spectrum &result, const int32_t *samples, unsigned count, SamplePeriod period,
                       SpectrumWindow window, bool removeDc, unsigned decimation, unsigned averageShift) {
    calculate<Spectrum::Capacity>(result, samples ? count : 0, period, window, removeDc, decimation, averageShift,
                                  [=](unsigned i) { return samples[i]; });
}

void calculatePackedSpectrum(Spectrum &result, const PackedAdcRecord &record, unsigned channel, unsigned first, unsigned count,
                             SamplePeriod period, SpectrumWindow window, bool removeDc, unsigned averageShift) {
    if (!record || channel >= 2) { calculateSpectrum(result, nullptr, 0, period, window, removeDc); return; }
    const auto *lookup = record.lookup[channel];
    const unsigned shift = channel * 8;
    const uint16_t *contiguous = nullptr;
    if (first < record.headCount) {
        if (count <= record.headCount - first) contiguous = record.head + first;
    } else if (record.wrap) contiguous = record.wrap + (first - record.headCount);
    if (contiguous)
        calculate<Spectrum::Capacity>(result, count, period, window, removeDc, 1, averageShift,
                                     [=](unsigned i) { return lookup[uint8_t(contiguous[i] >> shift)]; });
    else
        calculate<Spectrum::Capacity>(result, count, period, window, removeDc, 1, averageShift,
                                     [&](unsigned i) { return lookup[uint8_t(record.raw(first + i) >> shift)]; });
}

uint64_t estimateHighTone(const int8_t *codes, unsigned count, SamplePeriod period) {
    constexpr unsigned Maximum = Spectrum::ToneWindow;
    if (!codes || count < 64 || count > Maximum || (count & (count - 1)) || !period.hz || !period.ticks) return 0;
    int32_t samples[Maximum];
    int64_t sum = 0;
    uint64_t squares = 0;
    for (unsigned i = 0; i < count; ++i) {
        const int code = samples[i] = codes[i];
        sum += code;
        squares += unsigned(code * code);
    }
    const uint64_t variance = squares * count - uint64_t(sum * sum);
    if (variance < uint64_t(count) * count * 4) return 0; // Ignore signals below two ADC codes RMS.

    Spectrum spectrum;
    calculate<Maximum>(spectrum, count, period, SpectrumWindow::Hann, true, 1, 0,
                       [&](unsigned i) { return samples[i]; });
    const auto rate = uint64_t(period.hz) * 1000 / period.ticks;
    const unsigned peak = spectrum.peakBin;
    if (!peak) return 0;
    const auto amplitude = uint64_t(spectrum.amplitude[peak]);
    // A tone's RMS energy is half its squared amplitude. The FFT amplitudes are Q8.
    const auto enoughEnergy = [&](uint64_t amplitudeSquared) {
        return amplitudeSquared * count * count * 5 >= variance * 6 * 65536;
    };
    if (!enoughEnergy(2 * amplitude * amplitude)) return 0;
    unsigned rival = 0;
    for (unsigned bin = 1; bin <= spectrum.lastBin; ++bin) {
        if ((bin + 2 < peak || peak + 2 < bin) && spectrum.amplitude[bin] > spectrum.amplitude[rival]) rival = bin;
    }
    const uint64_t rivalAmplitude = rival ? spectrum.amplitude[rival] : 0;
    const auto eligible = [=](uint64_t frequency) { return frequency > rate / 8 && frequency <= rate * 45 / 100; };
    const auto single = rivalAmplitude * 3 <= amplitude * 2 && enoughEnergy(amplitude * amplitude) && eligible(spectrum.peakMilliHz)
        ? spectrum.peakMilliHz : 0;
    if (rivalAmplitude * 3 < amplitude || !enoughEnergy(amplitude * amplitude + rivalAmplitude * rivalAmplitude)) return single;
    const unsigned full = count * 256, a = peakPositionQ8(spectrum, peak), b = peakPositionQ8(spectrum, rival);
    const auto rivalFrequency = spectrum.frequencyMilliHz(b);
    const auto forward = foldedHarmonicDistance(a, b, full), backward = foldedHarmonicDistance(b, a, full);
    // Require a match within one bin and rule out the reverse interpretation within two.
    const bool aFundamental = eligible(spectrum.peakMilliHz) && forward <= 256 && (backward > 512 || !eligible(rivalFrequency));
    const bool bFundamental = eligible(rivalFrequency) && backward <= 256 && (forward > 512 || !eligible(spectrum.peakMilliHz));
    if (aFundamental == bFundamental) return forward <= 256 || backward <= 256 ? 0 : single;
    const unsigned fundamental = aFundamental ? a : b;
    for (unsigned bin = 1; bin <= spectrum.lastBin; ++bin) {
        if ((bin + 2 < peak || peak + 2 < bin) && (bin + 2 < rival || rival + 2 < bin) &&
            uint64_t(spectrum.amplitude[bin]) * 3 > amplitude * 2 &&
            foldedHarmonicDistance(fundamental, bin * 256, full) > 512) return 0;
    }
    return aFundamental ? spectrum.peakMilliHz : rivalFrequency;
}
}
