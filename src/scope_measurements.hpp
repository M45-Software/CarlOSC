// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "scope_trigger.hpp"
#include "frequency_counter.hpp"
#include <optional>

namespace carl {
class Scope;
struct PackedAdcRecord;
struct RawScopeRecord;
struct InterleaveFir;

class InterleaveTone {
public:
    enum class State : uint8_t { Idle, Measuring, Ready, Frequency, Level, Impure, Range };
    static constexpr unsigned Points = 4096;
    struct Ratio { uint32_t phaseStep; float real, imaginary; };
    void begin(SamplePeriod period, unsigned frequencyHz, bool highFirst);
    void beginPreview();
    void service(const PackedAdcRecord &record, const InterleaveFir *preview = nullptr);
    State state() const { return state_; }
    unsigned gainPpm() const { return gainPpm_; }
    int skewPs() const { return skewPs_; }
    int imageTenthsDbc() const { return imageTenthsDbc_; }
    Ratio ratio() const { return {phaseStep_, ratioReal_, ratioImaginary_}; }

private:
    struct Fit {
        double real = 0, imaginary = 0, amplitudeSquared = 0, residualSquared = 0;
    };
    struct Quadrature {
        int64_t cc = 0, ss = 0, cs = 0, xc = 0, xs = 0;
        int32_t x = 0, xx = 0, c = 0, s = 0;
        bool clipped = false;
        void add(int code, int cosine, int sine);
        Fit fit(unsigned count) const;
    };
    void finishWindow();

    Quadrature lane_[2];
    double nominal_ = 0, turns_ = 0, firstPhase_ = 0;
    float ratioReal_ = 0, ratioImaginary_ = 0;
    SamplePeriod period_;
    uint32_t phase_ = 0, phaseStep_ = 0;
    unsigned gainPpm_ = 0, index_ = 0, width_ = 0;
    int skewPs_ = 0;
    int16_t imageTenthsDbc_ = 0;
    bool highFirst_ = false, secondWindow_ = false;
    State state_ = State::Idle;
};

class InterleaveTrainer {
public:
    void reset();
    void add(InterleaveTone::Ratio ratio);
    bool solveStep();
    bool coefficients(InterleaveFir &filter, int16_t zeroQ8) const;

private:
    float equation_[9][10]{};
    unsigned pivot_ = 0;
    bool failed_ = false;
};

enum class Measurement : uint8_t {
    Off, Frequency, Period, PeakToPeak, Rms, AcRms, Mean, Minimum, Maximum, Duty, Pulses, Amplitude, Top, Bottom,
    CounterFrequency, Count
};
static_assert(unsigned(Measurement::Count) <= 16);

constexpr uint16_t measurementBit(Measurement m) { return uint16_t(1u << unsigned(m)); }

struct WaveformMeasurements {
    int32_t minimum = 0, maximum = 0, mean = 0, rms = 0, acRms = 0;
    int32_t bottom = 0, top = 0;
    uint32_t pulses = 0, dutyTenths = 0;
    uint32_t edgeSpanQ8 = 0;
    uint64_t periodNs = 0, frequencyMilliHz = 0;
    bool valid = false, timed = false, stablePeriod = false, band = false;
    bool clippedLow = false, clippedHigh = false;
};

WaveformMeasurements measureWaveform(const int32_t *samples, unsigned count, SamplePeriod period, uint16_t requested,
                                      bool checkStability = false, unsigned minimumBandSpan = 4);
// Survey an uncalibrated signed-code view, with no voltage lookup attached.
void measureAdcSurvey(const PackedAdcRecord &samples, unsigned channels, unsigned count, SamplePeriod period,
                      WaveformMeasurements (&results)[2]);
const char *measurementName(Measurement measurement);
void formatMeasurement(Measurement measurement, const WaveformMeasurements &values, bool voltage, char (&out)[12],
                       int probeRatio = 1);
void formatCounterFrequency(CounterReading reading, char (&out)[12]);
CounterReading shortWindowCounter(CounterReading reading, CounterWindow gate, uint32_t captureEndMs,
                                  SamplePeriod period, unsigned count, unsigned first, unsigned end);

class SnapshotMeasurements {
public:
    void begin(unsigned channel, unsigned first, unsigned end, bool screen);
    bool step(const RawScopeRecord &record);
    WaveformMeasurements values(SamplePeriod period, int zero = 0) const;

private:
    void timingSample(int code);
    void finishGroup();
    unsigned channel_ = 0, first_ = 0, end_ = 0, at_ = 0, groupEnd_ = 0, columns_ = 0;
    unsigned used_ = 0, groups_ = 0, timedAt_ = 0, cycles_ = 0, pulses_ = 0;
    unsigned firstRise_ = 0, lastRise_ = 0, lastFall_ = 0, candidate_ = 0;
    unsigned shortest_ = UINT32_MAX, longest_ = 0;
    uint64_t sumSquares_ = 0, highTicks_ = 0;
    int64_t sum_ = 0;
    int minimum_ = 127, maximum_ = -128, groupLow_ = 127, groupHigh_ = -128;
    int32_t lows_[3]{127, 127, 127}, highs_[3]{-128, -128, -128};
    int middle_ = 0, hysteresis_ = 0, previous_ = 0;
    bool screen_ = false, rising_ = false, armed_ = false, haveRise_ = false, haveFall_ = false, aggregated_ = false;
    int8_t series_[320];
};

enum class TransferStatus : uint8_t {
    NeedsHold, NeedsCalibration, Measuring, NoReference, FewCycles, Alias, Clipped, WeakOutput, Ready, NoFrame
};

struct TransferPoint {
    uint64_t frequencyMilliHz = 0;
    int32_t gainTenthsDb = 0, phaseTenths = 0;
    TransferStatus status = TransferStatus::NeedsHold;
    bool gainValid = false;
    uint8_t clippedChannels = 0;
    uint16_t peakPermille[2]{}, rangeMvPerDiv[2]{};
    uint8_t averagedRecords = 0;
};

struct BodePoint {
    uint32_t frequencyMilliHz = 0;
    int16_t gainTenthsDb = 0, phaseTenths = 0;
    uint16_t rangeMvPerDiv[2]{};
    TransferStatus status = TransferStatus::NeedsHold;
    bool gainValid = false;
    uint8_t averagedRecords = 0;
    uint8_t plotColumn = 0;
};
static_assert(sizeof(BodePoint) == 16);

struct BodeCrossing {
    uint64_t frequencyMilliHz = 0; // Zero means the sweep did not bracket this result.
    int32_t valueTenths = 0;
    unsigned pointIndex = 0;
};

enum class BodeMarker : uint8_t { None, Center, Lower, Upper, PhaseZero, PhaseWrap, Count };

struct BodeResults {
    BodeCrossing center, lower, upper, gainMargin, phaseMargin;
    BodeCrossing phaseZero, phaseWrap;
    uint64_t bandwidthMilliHz = 0;
    bool notch = false;

    const BodeCrossing &marker(BodeMarker name) const;
};

struct BodeDelta {
    int64_t frequencyMilliHz = 0;
    int32_t gainTenthsDb = 0, phaseTenths = 0;
    bool frequencyValid = false, gainValid = false, phaseValid = false;
};

BodeDelta bodeDelta(const TransferPoint &a, const TransferPoint &b);
BodeDelta bodeDelta(const BodePoint &a, const BodePoint &b);
BodeResults analyzeBode(const TransferPoint *points, unsigned count);
BodeResults analyzeBode(const BodePoint *points, unsigned count);
uint64_t bodeFrequencyFromLogRatio(uint64_t baseMilliHz, double naturalLogRatio);
double bodeLogRatio(uint32_t numerator, uint32_t denominator);

struct TransferVector {
    double real = 0, imag = 0;
    void accumulate(TransferVector sample) { real += sample.real; imag += sample.imag; }
    void apply(TransferPoint &point, unsigned records) const;
};

struct ImpedanceResult {
    double esrOhms = 0, inductanceHenries = 0;
    bool valid = false;
};

ImpedanceResult dividerImpedance(TransferVector response, uint64_t frequencyMilliHz, uint32_t referenceMilliohms);

class TransferTone {
public:
    TransferStatus begin(unsigned samples, SamplePeriod period, uint64_t frequencyMilliHz);
    void append(const int32_t *ch1, const int32_t *ch2, unsigned samples);
    void append(const PackedAdcRecord &record, unsigned samples);
    TransferPoint result(const int (&ratios)[2], const unsigned (&fourCodes)[2],
                         const int32_t (&minimum)[2], const int32_t (&maximum)[2], TransferVector *vector = nullptr,
                         unsigned source = 0, unsigned *usedSource = nullptr) const;
    unsigned processed() const { return processed_; }

private:
    template<class Sample>
    void appendSamples(unsigned samples, const Sample &sample);
    struct Channel {
        int64_t dc = 0, real = 0, imag = 0;
        int32_t low = INT32_MAX, high = INT32_MIN;
    };
    Channel channels_[2];
    int64_t weight_ = 0, cosine_ = 0, sine_ = 0;
    uint64_t frequencyMilliHz_ = 0;
    uint32_t tonePhase_ = 0, windowPhase_ = 0, toneStep_ = 0, windowStep_ = 0;
    unsigned count_ = 0, processed_ = 0;
};

struct ScopeReadouts {
    struct Cell {
        Measurement measurement = Measurement::Off;
        uint8_t channel = 0;
        CounterStatus counterStatus = CounterStatus::Waiting;
        char value[12]{};
    };
    static constexpr unsigned MaxCells = 8;
    Cell cells[MaxCells]{};
    char counterEstimate[12]{};
};

class ScopeMeasurementCache {
public:
    ScopeReadouts readouts(const Scope &scope, std::optional<uint32_t> now = std::nullopt);
    bool footerRefreshDue(uint32_t now) const { return footerInterval_ && now - footerAt_ >= footerInterval_; }

private:
    friend class Scope;
    struct FooterContext {
        SamplePeriod period;
        uint64_t timebase = 0;
        uint32_t stream = 0, trigger = 0;
        unsigned window = 0, count = 0;
        int pan = 0, zoom = 0;
        bool viewport = false, anchor = false;
        bool operator==(const FooterContext &other) const;
    } footerContext_;
    struct FooterAverage {
        int64_t sum = 0, shown = 0;
        uint32_t started = 0, lastAt = 0, record = 0;
        unsigned samples = 0;
        Measurement measurement = Measurement::Off;
        uint8_t channel = 0;
        int ratio = 0, multiplier = 0, zero = 0;
        bool voltage = false;
        int64_t add(const Scope &scope, const ScopeReadouts::Cell &cell, int64_t value, uint32_t now, unsigned window);
    } footerAverages_[ScopeReadouts::MaxCells];
    void resetFooterAverages();
    ScopeReadouts::Cell presentedFooter_[ScopeReadouts::MaxCells];
    uint32_t footerAt_ = 0;
    unsigned footerInterval_ = 0;
    struct RollHistogram {
        uint32_t bins[2][256];
        uint64_t end = 0;
        uint32_t stream = 0;
        unsigned count = 0, channels = 0;
    } histogram_;
    WaveformMeasurements values_[2]{};
    uint16_t provided_[2]{};
    uint32_t record_ = 0;
    unsigned first_ = 0, end_ = 0;
};
}
