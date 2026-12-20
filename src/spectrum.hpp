// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "scope_trigger.hpp"

namespace carl {
struct PackedAdcRecord;
// Signed Q15 sine with one turn represented by the full uint32_t range.
int sineQ15(uint32_t phase);
struct SineCosineQ15 { int sine, cosine; };
SineCosineQ15 sineCosineQ15(uint32_t phase);

enum class SpectrumWindow : uint8_t { Rectangular, Hann, Hamming, Blackman };

struct Spectrum {
    static constexpr unsigned Capacity = 2048, Minimum = 32, ToneWindow = 256;
    uint32_t amplitude[Capacity / 2 + 1]{}; // Q8, in the same units as the input.
    SamplePeriod period;
    unsigned count = 0, peakBin = 0, lastBin = 0, decimation = 1;
    uint64_t peakMilliHz = 0;

    uint64_t frequencyMilliHz(unsigned binQ8) const;
};

void calculateSpectrum(Spectrum &result, const int32_t *samples, unsigned count, SamplePeriod period,
                       SpectrumWindow window, bool removeDc = true, unsigned decimation = 1, unsigned averageShift = 0);
// The selected interval is within the packed capture and may cross its wrap.
void calculatePackedSpectrum(Spectrum &result, const PackedAdcRecord &record, unsigned channel, unsigned first, unsigned count,
                             SamplePeriod period, SpectrumWindow window, bool removeDc, unsigned averageShift = 0);
// Detect a dominant single tone above Fs/8, below the unreliable Nyquist region.
uint64_t estimateHighTone(const int8_t *codes, unsigned count, SamplePeriod period);

class SpectrumDbfsScale {
public:
    explicit SpectrumDbfsScale(uint32_t fullScale);
    int tenths(uint32_t amplitude) const;

private:
    int fullScaleLog_;
};

int spectrumDbfs(uint32_t amplitude, uint32_t fullScale); // Tenths of a dB, both arguments in Q8.
}
