// SPDX-License-Identifier: MPL-2.0
#include "scope.hpp"
#include "generator.hpp"
#include <algorithm>
#include <cstring>
#include <iterator>
#include <numeric>
#include <type_traits>

namespace carl {
#if defined(__ARM_ARCH_7EM__)
[[gnu::noinline]] void detail::copyAlignedAdcSamples(uint16_t *target, const uint16_t *source, unsigned count) {
    // The caller supplies word-aligned addresses and at least two full groups.
    unsigned chunks = count / 16;
    asm volatile("1: ldmia %[source]!, {r2-r9}\n\t"
                 "stmia %[target]!, {r2-r9}\n\t"
                 "subs %[chunks], %[chunks], #1\n\t"
                 "bne 1b"
                 : [source] "+&r"(source), [target] "+&r"(target), [chunks] "+&r"(chunks)
                 :
                 : "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "cc", "memory");
    const auto tail = count % 16;
    if (tail) std::memcpy(target, source, tail * sizeof *source);
}
#if defined(__ARM_FEATURE_UNALIGNED)
[[gnu::noinline]] void detail::copyOffsetAdcSamples(uint16_t *target, const uint16_t *source, unsigned count) {
    // Single loads allow the source to start at a halfword. The aligned destination
    // can still take a multiple store. Each iteration reads exactly 16 sample pairs.
    unsigned chunks = count / 16;
    asm volatile("1: ldr r2, [%[source], #0]\n\t"
                 "ldr r3, [%[source], #4]\n\t"
                 "ldr r4, [%[source], #8]\n\t"
                 "ldr r5, [%[source], #12]\n\t"
                 "ldr r6, [%[source], #16]\n\t"
                 "ldr r7, [%[source], #20]\n\t"
                 "ldr r8, [%[source], #24]\n\t"
                 "ldr r9, [%[source], #28]\n\t"
                 "adds %[source], #32\n\t"
                 "stmia %[target]!, {r2-r9}\n\t"
                 "subs %[chunks], #1\n\t"
                 "bne 1b"
                 : [source] "+&r"(source), [target] "+&r"(target), [chunks] "+&r"(chunks)
                 :
                 : "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "cc", "memory");
    const auto tail = count % 16;
    if (tail) std::memcpy(target, source, tail * sizeof *source);
}
#endif
#endif

namespace {
constexpr uint32_t NanosecondsPerSecond = 1000000000;
constexpr auto &Volts = ScopeVoltageRanges;
constexpr int Counts[] = {4, 8, 16, 32, 64, 96, 128};
constexpr int ProbeRatios[] = {1, 10, 50, 100, 500, 1000, 10000};
constexpr unsigned RecordDepths[] = {128, 256, Scope::Capacity, 1024, 2048, 4096, 8192, 16384,
                                     Scope::MaximumBurstDepth, Scope::MaximumDepth, Scope::MaximumUsbDepth,
                                     Scope::ExtendedStreamingDepth, Scope::MaximumSplitDepth, Scope::PreviousStreamingDepth,
                                     Scope::MaximumStreamingDepth, Scope::MaximumRollDepth};
constexpr unsigned FullRollDepthIndex = std::size(RecordDepths) - 1;
// Keep the on-disk codes stable as new depths are inserted into the list.
constexpr uint8_t DepthCodes[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 13, 10, 14, 11, 15, 12};
static_assert(std::size(DepthCodes) == std::size(RecordDepths) && std::size(DepthCodes) == 16);

// The new depth sorts between existing choices but uses the next unused preference value.
constexpr unsigned encodeDepth(unsigned index) {
    return DepthCodes[index];
}

unsigned decodeDepth(unsigned preference) {
    return unsigned(std::find(std::begin(DepthCodes), std::end(DepthCodes), preference) - DepthCodes);
}
constexpr uint64_t TimeNs[] = {10, 25, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000, 200000, 500000,
                              1000000, 2000000, 5000000, 10000000, 20000000, 50000000, 100000000, 200000000,
                              500000000, 1000000000, 2000000000, 5000000000, 10000000000, 20000000000};
constexpr int Burst100Timebase = 0, Burst50Timebase = 3, FastStreamingTimebase = 7, StandardTimebase = 9;
static_assert(TimeNs[Burst100Timebase] == 10 && TimeNs[Burst50Timebase] == 100 &&
              TimeNs[FastStreamingTimebase] == 2000 && TimeNs[StandardTimebase] == 10000);
static_assert(TimeNs[std::size(TimeNs) - 1] < (1ull << 36)); // Scope preferences store 36 timebase bits.
constexpr int SlowestSurvey = 200000;
using SweepPreferences = ScopePreferences::Sweep;
using MathOptions = ScopePreferences::MathOptions;
constexpr int MillivoltDivisor = 3200;
constexpr int FractionalMillivoltDivisor = MillivoltDivisor * ScopeZeroProfile::Fraction;
int32_t calibratedFraction(int code, int gain) {
    // Factory voltage transfer at analog Y=80. Gain is in hundredths and scale in mV/div.
    const int64_t scaled = int64_t(code) * gain;
    return int32_t((scaled + (scaled < 0 ? -FractionalMillivoltDivisor / 2 : FractionalMillivoltDivisor / 2)) /
                   FractionalMillivoltDivisor);
}

int32_t calibratedCode(int code, int gain, int zero = 0) {
    if (!gain) return code;
    return calibratedFraction(code * ScopeZeroProfile::Fraction - zero, gain);
}

void buildAdcLookup(int32_t (&lookup)[256], int gain, int zero) {
    if (!gain) {
        for (unsigned raw = 0; raw < 256; ++raw) lookup[raw] = int(raw ^ 128) - 128;
        return;
    }
    constexpr int Divisor = FractionalMillivoltDivisor, Fraction = ScopeZeroProfile::Fraction;
    // Start at code -128 with a half-millivolt bias, keeping a nonnegative remainder.
    const int64_t start = int64_t(-128 * Fraction - zero) * gain + Divisor / 2;
    int32_t value = int32_t(start / Divisor);
    int remainder = int(start % Divisor);
    if (remainder < 0) { --value; remainder += Divisor; }
    const int wholeStep = gain / MillivoltDivisor;
    const int remainderStep = (gain % MillivoltDivisor) * Fraction;
    for (unsigned code = 0; code < 256; ++code) {
        // At an exact negative half-millivolt, round away from zero.
        lookup[code ^ 128] = value - (remainder == 0 && value <= 0);
        value += wholeStep;
        remainder += remainderStep;
        if (remainder >= Divisor) { ++value; remainder -= Divisor; }
    }
}
using Field = Scope::TriggerField;
using Serial = Scope::SerialField;
constexpr Serial UartFields[] = {Serial::Protocol, Serial::Channel, Serial::Baud, Serial::DetectBaud, Serial::Bits, Serial::Parity,
                                 Serial::Stop, Serial::Polarity, Serial::Order, Serial::Threshold1, Serial::Threshold2};
constexpr Serial Rs232Fields[] = {Serial::Protocol, Serial::Channel, Serial::Baud, Serial::DetectBaud, Serial::Bits,
                                 Serial::Parity, Serial::Stop, Serial::Order, Serial::Rs232Level};
constexpr Serial Rs485Fields[] = {Serial::Protocol, Serial::Rs485Input, Serial::Baud, Serial::DetectBaud, Serial::Bits,
                                 Serial::Parity, Serial::Stop, Serial::Polarity, Serial::Order, Serial::Rs485Level};
constexpr Serial DmxFields[] = {Serial::Protocol, Serial::Rs485Input, Serial::Polarity, Serial::Rs485Level};
constexpr Serial LinFields[] = {Serial::Protocol, Serial::Channel, Serial::LinBaud, Serial::LinChecksum, Serial::LinId,
                                Serial::LinLength, Serial::Polarity, Serial::Threshold1, Serial::Threshold2};
constexpr Serial CanFields[] = {Serial::Protocol, Serial::CanInput, Serial::CanBaud, Serial::CanDataBaud, Serial::CanSample,
                                Serial::CanDataSample, Serial::Polarity, Serial::CanLevel,
                                Serial::Threshold1, Serial::Threshold2};
constexpr unsigned CanLevelRow = 7;
static_assert(CanFields[CanLevelRow] == Serial::CanLevel);
constexpr Serial I2cFields[] = {Serial::Protocol, Serial::Swap, Serial::Threshold1, Serial::Threshold2};
constexpr Serial SpiFields[] = {Serial::Protocol, Serial::SpiSwap, Serial::SpiMode, Serial::SpiBits, Serial::SpiOrder,
                                Serial::Threshold1, Serial::Threshold2, Serial::SpiAlign, Serial::SpiGap, Serial::SpiStart};
constexpr int DecoderWidthsMv[] = {
    -1, 0, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000,
};
constexpr Field EdgeFields[] = {Field::Type, Field::Source, Field::Slope, Field::Mode, Field::Level,
                               Field::Noise, Field::Pretrigger, Field::Center, Field::Midpoint};
constexpr Field PulseFields[] = {Field::Type, Field::Source, Field::Slope, Field::Mode, Field::Level,
                                Field::Condition, Field::MinTime, Field::MaxTime, Field::Noise, Field::Pretrigger,
                                Field::Center, Field::Midpoint};
constexpr Field BandFields[] = {Field::Type, Field::Source, Field::Slope, Field::Mode, Field::Low, Field::High,
                               Field::Condition, Field::MinTime, Field::MaxTime, Field::Noise, Field::Pretrigger,
                               Field::Center, Field::Midpoint};
constexpr uint32_t TriggerTimes[] = {
    1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000,
    100000, 200000, 500000, 1000000, 2000000, 5000000, 10000000, 20000000, 50000000,
    100000000, 200000000, 500000000, TriggerQualification::MaximumTimeNs,
};

bool validQualification(const TriggerQualification &settings) {
    return settings.type <= TriggerType::Transition && settings.condition <= TriggerCondition::Any &&
           (settings.condition != TriggerCondition::Any || settings.type == TriggerType::Runt) &&
           settings.minimumNs >= TriggerTimes[0] && settings.maximumNs <= TriggerTimes[std::size(TriggerTimes) - 1] &&
           settings.minimumNs <= settings.maximumNs;
}

Field decisionField(const TriggerQualification &trigger) {
    if (trigger.type == TriggerType::Runt) return trigger.rising ? Field::Low : Field::High;
    if (trigger.type == TriggerType::Transition) return trigger.rising ? Field::High : Field::Low;
    return Field::Level;
}

uint32_t adjustLimit(uint32_t ns, int step) {
    const auto *at = std::lower_bound(std::begin(TriggerTimes), std::end(TriggerTimes), ns);
    const auto index = std::clamp(int(at - TriggerTimes) + step, 0, int(std::size(TriggerTimes)) - 1);
    return TriggerTimes[index];
}
}

ScopePreferences ScopePreferences::factoryDefaults() {
    ScopePreferences settings;
    settings.depth = AutoDepth;
    return settings;
}

bool ScopePreferences::valid() const {
    if (std::find(std::begin(TimeNs), std::end(TimeNs), timebaseNs) == std::end(TimeNs) ||
        depth > AutoDepth || extraHistory >= std::size(ExtraHistoryPercent) || mode > uint8_t(Scope::TriggerMode::Single) ||
        source >= 2 || !channel[source].enabled || pretriggerPermille > 1000 || burst > ScopePreferences::AutoBurst ||
        averaging > 3 || !validQualification(trigger) || factoryPolicy > FactoryCalibration::Policy::Mkr ||
        !triggerLevels[0].valid() || !triggerLevels[1].valid() ||
        gridBrightness > 100 || gridBrightness % 10 || gridStyle >= GridStyle::Count ||
        plotColors >= PlotColors::Count || !plotOverrides.valid() || reduction >= Reduction::Count || (hiddenPlotLabels & ~HiddenPlotLabels) ||
        view >= View::Count || !viewport.valid() || fft.channel >= 2 || fft.window > SpectrumWindow::Blackman || fft.averaging > 3 ||
        !cursors.valid() || !readouts.valid() || !math.valid() ||
        !counter.valid() || !interleave.valid() ||
        !interleaveMatch.valid() || !interleaveFir.valid() ||
        layout >= FaceOrderCount || persistence >= Persistence::Count || !sweep.valid()) return false;
    for (const auto &input : channel)
        if (input.range >= std::size(Volts) || input.probe >= std::size(ProbeRatios) ||
            input.offset < -12 || input.offset > 12 || input.analogPosition > FactoryCalibration::MaximumPosition ||
            input.traceBrightness < 10 || input.traceBrightness > 100 || input.traceBrightness % 10 ||
            input.density >= Density::Count || input.densityColor >= DensityColors) return false;
    return true;
}

void Scope::configureWaveformAa(bool enabled) {
    if (enabled == waveformAa_) return;
    waveformAa_ = enabled;
    ++revision_;
    ++layoutRevision_;
}

ScopePreferences Scope::acquisitionPreferences() const {
    ScopePreferences settings;
    settings.timebaseNs = TimeNs[sweepOwnsCapture_ ? sweepSavedTime_ : time_];
    const auto depth = sweepOwnsCapture_ ? sweepSavedDepth_ : depthIndex_;
    settings.depth = depth == ScopePreferences::AutoDepth ? depth : uint8_t(encodeDepth(depth));
    settings.extraHistory = extraHistory_;
    settings.mode = uint8_t(sweepOwnsCapture_ ? sweepSavedMode_ : triggerMode_);
    settings.trigger = sweepOwnsCapture_ ? sweepSavedTrigger_ : trigger_;
    settings.roll = sweepOwnsCapture_ ? sweepSavedRoll_ : rollAuto_;
    settings.source = impedanceMode_ && sweepOwnsCapture_ ? sweepSavedTriggerChannel_ : triggerChannel_;
    settings.pretriggerPermille = uint16_t(pretriggerPermille_);
    settings.burst = burstAvailable() ? uint8_t(burstRate_) : ScopePreferences::AutoBurst;
    settings.averaging = traceAverageIndex_;
    settings.classicAuto = classicAuto_;
    settings.resetZoomOnly = resetZoomOnly_;
    settings.gridBrightness = gridBrightness_;
    settings.gridStyle = gridStyle_;
    settings.reduction = traceReduction_;
    settings.hiddenPlotLabels = hiddenPlotLabels_;
    settings.plotColors = plotColors_;
    settings.plotOverrides = plotOverrides_;
    settings.view = view_;
    settings.viewport = {heldView_.active ? heldView_.zoom : zoom_, heldView_.active ? heldView_.pan : pan_, lockTrigger_};
    settings.fft = fft_;
    settings.cursors = cursors_;
    settings.readouts = readouts_;
    settings.math = math_;
    if (heldView_.active) {
        settings.math.gain[0] = heldView_.mathGain[0];
        settings.math.gain[1] = heldView_.mathGain[1];
        settings.math.offset = heldView_.mathOffset;
    }
    for (unsigned ch = 0; ch < 2; ++ch) settings.triggerLevels[ch] = savedTriggerLevels_[ch];
    settings.peakHold = peakHold_;
    settings.counterEstimate = counterEstimate_;
    settings.counter = {counterPpm_[0], counterPpm_[1], uint8_t(counterSource_), uint8_t(counterAverage_),
                        counterTimed_, counterFallback_, topReadout_};
    settings.recordRate = recordRate_;
    settings.factoryPolicy = factoryPolicy_;
    settings.reversePan = reversePan_;
    settings.swapChannels = swapChannels_;
    settings.persistence = persistence_;
    settings.layout = faceLayoutOrder_;
    settings.sweep = sweep_;
    if (analogFactory_ && interleaveOffsets_.matches(*analogFactory_)) settings.interleave = interleaveOffsets_;
    if (analogFactory_ && interleaveMatch_.matches(*analogFactory_)) settings.interleaveMatch = interleaveMatch_;
    if (analogFactory_) {
        settings.interleaveFir = storage_.firProfiles;
        settings.interleaveFir.retain(*analogFactory_);
    }
    for (unsigned ch = 0; ch < 2; ++ch)
        settings.channel[ch] = {uint8_t(gain_[ch]), probe_[ch], int8_t(heldView_.active ? heldView_.offset[ch] : offset_[ch]),
                                bool(enabledChannels_ & (1u << ch)), ac_[ch], inverted_[ch], analogPosition_[ch], traceBrightness_[ch],
                                density_[ch], densityColor_[ch]};
    return settings;
}

bool Scope::restoreAcquisitionPreferences(const ScopePreferences &settings) {
    if (active_ || count_ || !settings.valid()) return false;
    if (!burstAvailable() || (settings.burst == ScopePreferences::AutoBurst && !autoBurstAvailable()))
        burstRate_ = BurstRate::Off;
    else
        burstRate_ = std::min(BurstRate(settings.burst), burstMenuMaximum());
    depthIndex_ = settings.depth == ScopePreferences::AutoDepth ? settings.depth :
                  uint8_t(std::min(decodeDepth(settings.depth), maximumDepthIndex(storage_.rollDepth)));
    extraHistory_ = settings.extraHistory;
    const int time = int(std::find(std::begin(TimeNs), std::end(TimeNs), settings.timebaseNs) - TimeNs);
    time_ = std::max(time, minimumTimeIndex());
    triggerMode_ = TriggerMode(settings.mode);
    trigger_ = settings.trigger;
    rollAuto_ = settings.roll;
    triggerChannel_ = settings.source;
    pretriggerPermille_ = settings.pretriggerPermille;
    traceAverageIndex_ = settings.averaging;
    classicAuto_ = settings.classicAuto;
    resetZoomOnly_ = settings.resetZoomOnly;
    gridBrightness_ = settings.gridBrightness;
    gridStyle_ = settings.gridStyle;
    traceReduction_ = settings.reduction;
    hiddenPlotLabels_ = settings.hiddenPlotLabels;
    plotColors_ = settings.plotColors;
    plotOverrides_ = settings.plotOverrides;
    fft_ = settings.fft;
    spectrumZoom_ = spectrumPan_ = 0;
    spectrumRangeEditing_ = false;
    cursors_ = settings.cursors;
    cursorsPinned_ = false;
    readouts_ = settings.readouts;
    math_ = settings.math;
    selectedCursor_ = cursors_.mode == CursorMode::Level ? 2 : 0;
    peakHold_ = settings.peakHold;
    counterEstimate_ = settings.counterEstimate;
    counterPpm_[0] = settings.counter.ppm;
    counterPpm_[1] = settings.counter.fastPpm;
    counterSource_ = settings.counter.source;
    counterAverage_ = settings.counter.average;
    counterTimed_ = settings.counter.timed;
    counterFallback_ = settings.counter.fallback;
    topReadout_ = settings.counter.readout;
    recordRate_ = settings.recordRate;
    factoryPolicy_ = settings.factoryPolicy;
    reversePan_ = settings.reversePan;
    swapChannels_ = settings.swapChannels;
    persistence_ = settings.persistence;
    faceLayoutOrder_ = uint8_t(ScopePreferences::fixedFooterOrder(settings.layout));
    sweep_ = settings.sweep;
    interleaveOffsets_ = !analogFactory_ || settings.interleave.matches(*analogFactory_) ? settings.interleave : InterleaveOffsets{};
    interleaveMatch_ = !analogFactory_ || settings.interleaveMatch.matches(*analogFactory_) ? settings.interleaveMatch :
                                                                                           InterleaveMatchPreferences{};
    storage_.firProfiles = settings.interleaveFir;
    if (analogFactory_) storage_.firProfiles.retain(*analogFactory_);
    if (interleaveMatch_.gainPpm != InterleaveUnityPpm) rebuildInterleaveGain();
    interleaveSkewQ15_ = InterleaveMatchPreferences::skewFraction(interleaveMatch_.skewSetup.period, interleaveMatch_.skewPs);
    enabledChannels_ = 0;
    for (unsigned ch = 0; ch < 2; ++ch) {
        const auto &input = settings.channel[ch];
        gain_[ch] = input.range;
        probe_[ch] = input.probe;
        offset_[ch] = input.offset;
        enabledChannels_ |= unsigned(input.enabled) << ch;
        ac_[ch] = input.ac;
        inverted_[ch] = input.inverted;
        traceBrightness_[ch] = input.traceBrightness;
        density_[ch] = input.density;
        densityColor_[ch] = input.densityColor;
        analogPosition_[ch] = !analogFactory_ || validAnalogPosition(ch, input.analogPosition) ?
                              input.analogPosition : FactoryCalibration::CenterPosition;
        savedTriggerLevels_[ch] = settings.triggerLevels[ch];
    }
    resetTriggerLevels();
    selectedChannel_ = enabledChannels_ & 1 ? 0 : 1;
    // The board restores settings before it configures the second ADC channel.
    view_ = settings.view == View::XY && enabledChannels_ != 3 ? View::Time : settings.view;
    zoom_ = settings.viewport.zoom;
    pan_ = settings.viewport.pan;
    lockTrigger_ = settings.viewport.lockTrigger;
    return true;
}

bool Scope::resetSettings() {
    auto defaults = ScopePreferences::factoryDefaults();
    defaults.factoryPolicy = factoryPolicy_;
    defaults.interleave = interleaveOffsets_;
    defaults.interleaveMatch = interleaveMatch_;
    defaults.interleaveFir = storage_.firProfiles;
    defaults.counter.ppm = counterPpm_[0];
    defaults.counter.fastPpm = counterPpm_[1];
    if (!defaults.valid() || interleaveCalibration_ == InterleaveCalibration::Running || !selectScreen(false)) return false;
    clearRecord();
    restoreDisplayPreferences(ScopePreferences::DefaultWaveformAa, TraceStyle::Vectors, DefaultTraceInterpolation, false);
    return restoreAcquisitionPreferences(defaults);
}

unsigned Scope::timeIndex(uint64_t microseconds) const {
    // Surveys and sweeps use the streaming acquisition timebases.
    const auto first = std::begin(TimeNs) + (fastTimebase_ ? FastStreamingTimebase : StandardTimebase);
    const uint64_t ns = std::min(microseconds, TimeNs[std::size(TimeNs) - 1] / 1000) * 1000;
    return unsigned(std::lower_bound(first, std::end(TimeNs), ns) - TimeNs);
}

bool Scope::burstDepthAvailable() const {
    if (autoRecordDepth()) return true;
    const auto depth = recordDepth();
    const bool splitSlow = splitBurst_ && selectedBurstRate() == BurstRate::Rate50;
    // Interleaved CH1 stores two points per word in both DMA layouts.
    if (interleaveMode_ == InterleaveMode::On && enabledChannels() == 1) {
        const unsigned splitDepth = 4 * BurstPlan::SplitLaneTransfers;
        return depth <= (splitSlow ? std::min(storage_.depth, splitDepth) : MaximumDepth);
    }
    return depth <= (splitSlow ? MaximumDepth : MaximumBurstDepth);
}

int Scope::minimumTimeIndex() const {
    if (!fastTimebase_) return StandardTimebase;
    if (!burstDepthAvailable()) return FastStreamingTimebase;
    const auto rate = selectedBurstRate();
    if (rate == BurstRate::Rate100 || (rate == BurstRate::Rate50 && burstTimerHz_ == 360000000))
        return Burst100Timebase;
    return rate == BurstRate::Rate50 ? Burst50Timebase : FastStreamingTimebase;
}

int Scope::unitsPerDiv(unsigned channel) const {
    if (channel == MathTrace) return voltage(0) ? MathOptions::VoltageScales[math_.gain[1]] : MathOptions::CountScales[math_.gain[0]];
    return voltage(channel) ? Volts[gain_[channel]] : Counts[rawGain_[channel]];
}

int Scope::probeRatio(unsigned channel) const { return ProbeRatios[probe_[channel]]; }
unsigned Scope::probeChoices() { return std::size(ProbeRatios); }
int Scope::probeChoiceRatio(unsigned index) { return ProbeRatios[index]; }

int Scope::tipUnitsPerDiv(unsigned channel) const {
    const int ratio = channel == MathTrace ? std::max(probeScale(0), probeScale(1)) : probeScale(channel);
    return unitsPerDiv(channel) * ratio;
}

unsigned Scope::depthForScreen(uint64_t screenSamples, unsigned capacity) const {
    const auto first = std::begin(RecordDepths);
    const auto end = std::upper_bound(first, std::end(RecordDepths), capacity);
    const auto maximum = screenSamples * (100 + ScopePreferences::ExtraHistoryPercent[extraHistory_]) / 100;
    const auto target = std::upper_bound(first, end, maximum);
    if (target != first && target[-1] >= screenSamples) return target[-1];
    // A complete screen takes precedence over the extra-history limit.
    const auto covering = std::lower_bound(first, end, screenSamples);
    return covering == end ? end[-1] : *covering;
}

uint64_t Scope::screenSamples(SamplePeriod period) const {
    const auto duration = acquisitionTimebaseNs() * 10;
    const auto wholeTicks = (duration / NanosecondsPerSecond) * period.hz;
    const auto tickNs = uint64_t(period.ticks) * NanosecondsPerSecond;
    const auto remainder = (wholeTicks % period.ticks) * NanosecondsPerSecond +
                           (duration % NanosecondsPerSecond) * period.hz;
    const auto exact = wholeTicks / period.ticks + (remainder + tickNs - 1) / tickNs;
    // The plot uses a rounded sample interval.
    const auto displayPeriod = std::max<uint32_t>(1, adcPeriodNs(period.hz, period.ticks));
    return std::max(exact, duration / displayPeriod);
}

uint64_t Scope::burstScreenSamples() const {
    if (!burstRequested()) return 0;
    return screenSamples({burstTicks() / (interleaveRequested() ? 2u : 1u), burstTimerHz_});
}

uint64_t Scope::heldStreamScreenSamples() const {
    return !running_ && count_ && recordFromAdc_ && !recordBurst_ &&
           recordTimebaseNs_ == nanosecondsPerDiv() && recordPeriod_.ticks && recordPeriod_.hz ?
           screenSamples(recordPeriod_) : 0;
}

unsigned Scope::recordDepth() const {
    if (autoRecordDepth()) {
        if (const auto screen = burstScreenSamples())
            return depthForScreen(screen, std::min(maximumRecordDepth(), MaximumBurstDepth));
        if (streamAutoDepth_) return streamAutoDepth_;
        const auto heldSamples = heldStreamScreenSamples();
        return depthForScreen(heldSamples ? heldSamples : streamingSampleTarget(), maximumRecordDepth());
    }
    if (depthIndex_ == FullRollDepthIndex && !rolling()) return MaximumStreamingDepth;
    return RecordDepths[depthIndex_];
}

bool Scope::autoDepthLimited() const {
    if (!autoRecordDepth()) return false;
    if (const auto samples = burstScreenSamples()) return samples > recordDepth();
    if (const auto samples = heldStreamScreenSamples()) return samples > recordDepth();
    return streamAutoDepthLimited_;
}

Scope::MathSamples Scope::mathSamples(unsigned first, unsigned end) const {
    if (!showsMath()) return {};
    MathSamples values;
    values.packed = packedRecord();
    if (!values.packed) {
        values.first = channelSamples(0);
        values.second = channelSamples(1);
    }
    values.firstFactor = probeScale(0);
    values.secondFactor = probeScale(1) * (math_.mode == Math::Add ? 1 : -1);
    end = std::min(end, count_);
    if (math_.removeDc && first < end) {
        const int64_t length = end - first;
        if (mathSumsRecord_ != recordRevision_ || mathSumsFirst_ != first || mathSumsEnd_ != end) {
            if (const auto &packed = values.packed; packed) {
                const auto fits = [&](unsigned channel) {
                    return int64_t(packed.lookup[channel][128]) * length >= INT32_MIN &&
                           int64_t(packed.lookup[channel][127]) * length <= INT32_MAX;
                };
                if (fits(0) && fits(1)) {
                    int32_t sums[2];
                    packed.sums(3, first, end, sums);
                    mathSums_[0] = sums[0];
                    mathSums_[1] = sums[1];
                } else packed.sums(3, first, end, mathSums_);
            } else {
                int64_t firstSum = 0, secondSum = 0;
                for (unsigned i = first; i < end; ++i) {
                    firstSum += values.first[i];
                    secondSum += values.second[i];
                }
                mathSums_[0] = firstSum;
                mathSums_[1] = secondSum;
            }
            mathSumsRecord_ = recordRevision_;
            mathSumsFirst_ = first;
            mathSumsEnd_ = end;
        }
        const auto sum = mathSums_[0] * values.firstFactor + mathSums_[1] * values.secondFactor;
        values.mean = (sum + (sum < 0 ? -length / 2 : length / 2)) / length;
    }
    // A bound on the absolute sum covers the intermediate products and the
    // DC subtraction, so the fast path has the same semantics as saturation.
    const auto limit = [&](unsigned channel, int factor) {
        return std::max(std::abs(int64_t(recordMinimumSample(channel))),
                        std::abs(int64_t(recordMaximumSample(channel)))) * std::abs(factor);
    };
    values.fitsInt32 = limit(0, values.firstFactor) + limit(1, values.secondFactor) + std::abs(values.mean) <= INT32_MAX;
    return values;
}

PackedAdcRecord::Bounds Scope::MathSamples::bounds(unsigned begin, unsigned end) const {
    const auto initial = fromPair(packed.raw(begin));
    PackedAdcRecord::Bounds result{initial, initial, initial};
    const auto scan = [&](const uint16_t *samples, unsigned length) {
        for (unsigned i = 0; i < length; ++i) {
            result.tail = fromPair(samples[i]);
            result.minimum = std::min(result.minimum, result.tail);
            result.maximum = std::max(result.maximum, result.tail);
        }
    };
    ++begin;
    if (begin < packed.headCount) {
        const auto middle = std::min(end, packed.headCount);
        scan(packed.head + begin, middle - begin);
        begin = middle;
    }
    if (begin < end) scan(packed.wrap + (begin - packed.headCount), end - begin);
    return result;
}

void Scope::copyMath(int32_t *values, unsigned capacity) const {
    if (!showsMath() || capacity < count_) return;
    const auto calculated = mathSamples();
    for (unsigned i = 0; i < count_; ++i) values[i] = calculated[i];
}
unsigned Scope::analogRange(unsigned channel) const { return adcGain_[channel] ? unsigned(gain_[channel]) : 6u; }
uint64_t Scope::nanosecondsPerDiv() const { return TimeNs[time_]; }

unsigned Scope::acquisitionRange(unsigned channel) const {
    if (sweepOwnsCapture_) return sweepRanges_[channel];
    return autoSetup_ == AutoSetup::Searching && adcGain_[channel] ? autoGain_[channel] : analogRange(channel);
}

uint64_t Scope::acquisitionTimebaseNs() const {
    return autoSetup_ == AutoSetup::Searching ? TimeNs[autoTime_] : nanosecondsPerDiv();
}

SamplePeriod Scope::acquisitionPeriod() const {
    if (!active_ || input_ == Input::Fault) return {};
    if (!acquiring()) return count_ ? recordPeriod_ : SamplePeriod{};
    if (autoSetup_ == AutoSetup::Searching) return {};
    return burstPeriod_.ticks ? burstPeriod_ : streamPeriod_;
}

bool Scope::rolling() const {
    return rollAuto_ && triggerMode_ == TriggerMode::Auto && trigger_.type == TriggerType::Edge &&
           nanosecondsPerDiv() >= 200000000;
}

int64_t Scope::spanAtZoom(int zoom) const {
    if (!periodNs_ || !recordPeriod_.ticks || !recordPeriod_.hz) return 0;
    // Scale the whole window by the timer ratio, never by a rounded ns/sample.
    // Split at seconds before multiplying so long timebases also fit in 64 bits.
    constexpr uint64_t second = 1000000000;
    const uint64_t ns = nanosecondsPerDiv() * 10 * (zoom < 0 ? -zoom : 1);
    const uint64_t tail = (ns % second) * recordPeriod_.hz;
    const uint64_t ticks = ns / second * recordPeriod_.hz + tail / second;
    const uint64_t scaled = ticks * SampleUnit + ((tail % second) * SampleUnit + second / 2) / second;
    const uint64_t divisor = uint64_t(recordPeriod_.ticks) * (zoom > 0 ? zoom : 1);
    return std::clamp<uint64_t>((scaled + divisor / 2) / divisor, SampleUnit, int64_t(INT32_MAX / 4) * SampleUnit);
}

int Scope::viewSamplesAtZoom(int zoom) const {
    return int(spanAtZoom(zoom) / SampleUnit);
}

int Scope::detailViewSamples() const {
    const int zoom = timeView() && !recordRolling_ ? zoom_ : 1;
    const int span = viewSamplesAtZoom(zoom);
    return zoom < 0 && count_ ? std::min(span, int(count_)) : span;
}

bool Scope::zoomShowsWholeRecord() const {
    return count_ && zoom_ < 0 && viewSamplesAtZoom(zoom_) > int(count_);
}

int Scope::viewSamples() const {
    return recordOverview_ ? int(count_) : detailViewSamples();
}

bool Scope::boundedTimeView(int span) const {
    return span <= int(count_) && (zoomed() || ((autoRecordDepth() || count_ > Capacity) && !centeredTriggerView_));
}

int64_t Scope::triggerPosition() const {
    const int64_t edge = int64_t(edgeIndex_) * SampleUnit;
    if (!recordEdgeTrigger_ || edgeIndex_ <= 0 || traceStyle_ != TraceStyle::Vectors) return edge;
    const int a = sample(edgeIndex_ - 1, recordTriggerChannel_), b = sample(edgeIndex_, recordTriggerChannel_);
    if (a == b || recordTriggerLevel_ == b || recordTriggerLevel_ < std::min(a, b) ||
        recordTriggerLevel_ > std::max(a, b)) return edge;
    // Locate the crossing on the same curve used by drawTrace. At either
    // end of a record the renderer also falls back to a straight segment.
    const int before = traceInterpolation_ == TraceInterpolation::Sinc ? 3 : 1;
    if (traceInterpolation_ != TraceInterpolation::Linear && edgeIndex_ > before && unsigned(edgeIndex_ + before) < count_) {
        int32_t taps[8];
        for (int i = 0; i < 2 * before + 2; ++i)
            taps[i] = sample(edgeIndex_ - 1 - before + i, recordTriggerChannel_);
        unsigned low = 0, high = TracePhases;
        while (high - low > 1) {
            const auto mid = (low + high) / 2;
            const int value = traceWeighted(taps, traceKernel(traceInterpolation_, mid));
            if (value == recordTriggerLevel_) return edge - (TracePhases - mid) * SampleUnit / TracePhases;
            if ((value < recordTriggerLevel_) == (a < b)) low = mid;
            else high = mid;
        }
        return edge - (2 * TracePhases - low - high) * SampleUnit / (2 * TracePhases);
    }
    const int distance = std::abs(b - a);
    return edge - (int64_t(std::abs(b - recordTriggerLevel_)) * SampleUnit + distance / 2) / distance;
}

Scope::TimeWindow Scope::timeWindow() const {
    if (recordOverview_) return {0, int64_t(count_) * SampleUnit};
    const int zoom = timeView() && !recordRolling_ ? zoom_ : 1;
    auto span = spanAtZoom(zoom);
    if (zoom < 0 && count_) span = std::min(span, int64_t(count_) * SampleUnit);
    return {windowStart(span), span};
}

int Scope::viewStart(int span) const {
    const auto window = timeWindow();
    if (span == window.span / SampleUnit) return window.first();
    return int(windowStart(int64_t(span) * SampleUnit) >> SampleBits);
}

int64_t Scope::windowStart(int64_t span) const {
    if (recordOverview_) return 0;
    const int64_t right = int64_t(count_) * SampleUnit - span;
    const int whole = int(span / SampleUnit);
    const auto step = span / 10;
    // A persisted pan may be much larger than this capture's usable range.
    constexpr int64_t limit = int64_t(INT32_MAX) * SampleUnit;
    const auto shift = !pan_ || !step ? 0 : std::clamp<int64_t>(pan_, -(limit / step), limit / step) * step;
    if (recordRolling_) {
        if (running_ || right <= 0) return right;
        return std::clamp(right + shift, int64_t(0), right);
    }
    int64_t origin = 0;
    if (lockTrigger_) {
        const bool sparse = whole < PlotColumns;
        const int anchor = centeredTriggerView_ ? int(spectrumCenterSample()) : recordAnchor();
        const int64_t center = triggered() && sparse ? triggerPosition() : int64_t(anchor) * SampleUnit;
        const int position = centeredTriggerView_ || !triggered() ? 500 : recordPretriggerPermille_;
        int64_t before = (span * position + 500) / 1000;
        if (!sparse || (!triggered() && !centeredTriggerView_)) before = before / SampleUnit * SampleUnit;
        origin = center - before;
    }
    if (right >= 0 && boundedTimeView(whole)) {
        const auto start = std::clamp(origin, int64_t(0), right);
        return std::clamp(start + shift, int64_t(0), right);
    }
    return std::clamp<int64_t>(origin + shift, int64_t(INT32_MIN / 2) * SampleUnit, int64_t(INT32_MAX / 2) * SampleUnit);
}

void Scope::movePan(Key key, unsigned repeats) {
    if (xy() || (running_ && rolling())) return;
    beginHeldView();
    const int direction = (key == Key::Right) != reversePan_ ? 1 : -1;
    // A tap moves one division. A continuous hold doubles the step every eight repeats.
    const int divisions = 1 << std::min(3u, repeats / 8);
    const auto window = timeWindow();
    const int span = int(window.span / SampleUnit);
    const auto step = std::max<int64_t>(1, window.span / 10);
    const int limit = count_ <= Capacity && zoom_ == 1 ? 10 :
        std::max(10, int((int64_t(count_) * SampleUnit + step - 1) / step));
    const int right = recordRolling_ ? 0 : limit;
    if (!recordRolling_ && !autoRecordDepth() && zoom_ == 1 && count_ <= Capacity) {
        pan_ = std::clamp(pan_ + direction * divisions, -limit, right);
        return;
    }
    // Stop at the first clamped step so one tap in the other direction moves immediately.
    auto position = window.start;
    if (!recordRolling_ && boundedTimeView(span)) {
        const auto end = int64_t(count_) * SampleUnit - window.span;
        if (end <= 0 || (direction < 0 ? position == 0 : position == end)) return;
        // A replacement live record may have shortened the range of usable pan positions.
        if (position == 0 || position == end) centerView(int((position + window.span / 2 + SampleUnit / 2) / SampleUnit));
    }
    for (int i = 0; i < divisions; ++i) {
        const int before = pan_;
        pan_ = std::clamp(pan_ + direction, -limit, right);
        const auto next = windowStart(window.span);
        if (next == position) {
            pan_ = before;
            break;
        }
        position = next;
    }
}

void Scope::resetRecordEdits() {
    triggerEdited_ = cursorsPinned_ = false;
    frozenTime_ = -1;
}

void Scope::beginHeldView() {
    pinTimeCursors();
    if (running_) return;
    if (count_ && frozenTime_ < 0) {
        frozenTime_ = time_;
        frozenPan_ = pan_;
        frozenZoom_ = zoom_;
    }
    if (heldView_.active) return;
    heldView_ = {pan_, {offset_[0], offset_[1]}, {rawGain_[0], rawGain_[1]},
                 {math_.gain[0], math_.gain[1]}, math_.offset, zoom_, true};
}

void Scope::restoreHeldView() {
    if (!heldView_.active) return;
    pan_ = heldView_.pan;
    zoom_ = heldView_.zoom;
    math_.offset = heldView_.mathOffset;
    for (unsigned ch = 0; ch < 2; ++ch) {
        offset_[ch] = heldView_.offset[ch];
        rawGain_[ch] = heldView_.rawGain[ch];
        math_.gain[ch] = heldView_.mathGain[ch];
    }
    heldView_.active = false;
}

void Scope::centerView(int center) {
    pan_ = 0;
    const auto window = timeWindow();
    const auto step = std::max<int64_t>(1, window.span / 10);
    const auto origin = window.start;
    const auto start = int64_t(center) * SampleUnit - window.span / 2;
    const auto right = int64_t(count_) * SampleUnit - window.span;
    if (boundedTimeView(detailViewSamples())) {
        if (right <= 0) return;
        if (start < SampleUnit) { pan_ = -int((origin + step - 1) / step); return; }
        if (start > right - SampleUnit) { pan_ = int((right - origin + step - 1) / step); return; }
    }
    pan_ = int((start - origin) / step);
}

void Scope::leaveRecordOverview() {
    recordOverview_ = false;
    centerView(int(overviewSample_));
}

void Scope::leaveZoom() {
    if (control_ != Control::Zoom) return;
    control_ = zoomReturn_;
    if (control_ == Control::Cursor && (!timeView() || cursors_.mode == CursorMode::Off)) control_ = Control::Scale;
}

bool Scope::saveReference() {
    const unsigned channel = displayedChannels() == 3 ? referenceSource_ : firstDisplayedChannel();
    if (!count_ || !(recordChannels_ & (1u << channel))) return false;
    if (!recordFromAdc_) {
#if defined(__ARM_ARCH_7EM__)
        return false;
#else
        const auto *samples = channelSamples(channel);
        for (unsigned i = 0; i < count_; ++i) storage_.syntheticReference[i] = int16_t(samples[i]);
#endif
    } else {
        for (int code = 0; code < 256; ++code)
            referenceLookup_[code] = calibratedCode(code - 128, recordMultiplier_[channel], recordZero_[channel]);
        if (const auto packed = rawAdcRecord()) {
            const unsigned shift = channel * 8;
            copyOffsetBinaryChannel(packed.head, storage_.adcReference, packed.headCount, shift);
            if (packed.headCount < count_)
                copyOffsetBinaryChannel(packed.wrap, storage_.adcReference + packed.headCount,
                                        count_ - packed.headCount, shift);
        } else {
            // Expanded captures retain calibrated values even after the ADC is reconfigured.
            const auto *samples = channelSamples(channel);
            const auto *const begin = std::begin(referenceLookup_), *const last = std::end(referenceLookup_) - 1;
            auto code = std::lower_bound(begin, last, samples[0]);
            for (unsigned i = 0; i < count_; ++i) {
                if (*code != samples[i]) code = std::lower_bound(begin, last, samples[i]);
                storage_.adcReference[i] = uint8_t(code - begin);
            }
        }
    }
    reference_ = {count_, channel, recordAnchor(), probeScale(channel), recordPeriod_, voltage(channel), recordFromAdc_};
    ++referenceRevision_;
    referenceVisible_ = true;
    return true;
}

void Scope::clearReference() {
    reference_ = {};
    referenceVisible_ = false;
    ++referenceRevision_;
}

int64_t Scope::cursorSample(unsigned pixel) const {
    const auto window = timeWindow();
    return window.start * PlotColumns + pixel * window.span;
}

void Scope::pinTimeCursors() {
    if (running_ || !count_ || !timeCursors() || cursorsPinned_) return;
    for (unsigned i = 0; i < 2; ++i) cursorSamples_[i] = cursorSample(cursors_.position[i]);
    cursorsPinned_ = true;
}

int Scope::cursorPosition(unsigned line) const {
    if (line >= 2 || !cursorsPinned_) return cursors_.position[line];
    const auto window = timeWindow();
    const auto fromLeft = cursorSamples_[line] - window.start * PlotColumns;
    const auto span = window.span;
    if (fromLeft < 0 || fromLeft > span * PlotColumns || !span) return -1;
    return int((fromLeft + span / 2) / span);
}

uint64_t Scope::cursorDeltaNs() const {
    if (!count_) return 0;
    const uint64_t distance = cursorsPinned_ ? uint64_t(std::abs(cursorSamples_[1] - cursorSamples_[0])) :
        uint64_t(timeWindow().span) * std::abs(cursors_.position[1] - cursors_.position[0]);
    return timeDistanceNs(distance);
}

uint64_t Scope::timeDistanceNs(uint64_t distance) const {
    if (!recordPeriod_.hz) return 0;
    constexpr uint64_t unit = PlotColumns * SampleUnit;
    const uint64_t fraction = distance % unit * recordPeriod_.ticks;
    const uint64_t ticks = distance / unit * recordPeriod_.ticks + fraction / unit;
    const uint64_t hz = recordPeriod_.hz;
    const uint64_t tail = (ticks % hz) * 1000000000 + (fraction % unit * 1000000000 + unit / 2) / unit;
    return ticks / hz * 1000000000 + (tail + hz / 2) / hz;
}

int Scope::cursorDeltaLevel() const {
    const int distance = std::abs(cursors_.position[3] - cursors_.position[2]);
    const auto scaled = int64_t(distance) * tipUnitsPerDiv(cursorChannel()) * 8;
    return int((scaled + PlotRows / 2) / PlotRows);
}

static int cursorStep(unsigned repeats) {
    // Keep taps fine. Each group of four held repeats doubles the speed.
    return 1 << std::min(3u, repeats / 4);
}

void Scope::moveCursor(Key key, unsigned repeats) {
    const bool time = selectedCursor_ < 2;
    if (time ? (key != Key::Left && key != Key::Right) : (key != Key::Up && key != Key::Down)) return;
    const int step = (key == Key::Right || key == Key::Down ? 1 : -1) * cursorStep(repeats);
    auto &position = cursors_.position[selectedCursor_];
    const int current = cursorPosition(selectedCursor_);
    // The first nudge brings just the off-screen line to the nearer edge.
    const int next = current < 0 ? (cursorSamples_[selectedCursor_] < cursorSample(0) ? 0 : PlotColumns) :
                     std::clamp(current + step, 0, time ? PlotColumns : PlotRows);
    if (next == current) return;
    if (time && cursorsPinned_) cursorSamples_[selectedCursor_] = cursorSample(next);
    position = next;
    ++revision_;
}

int Scope::triggerLevel() const {
    const auto field = decisionField(trigger_);
    if (field == Field::Low) return lowTrigger();
    if (field == Field::High) return highTrigger();
    return triggerLevel_[triggerChannel_];
}

unsigned Scope::triggerFieldCount() const {
    return trigger_.type == TriggerType::Edge ? std::size(EdgeFields) :
           trigger_.type == TriggerType::PulseWidth ? std::size(PulseFields) : std::size(BandFields);
}

Field Scope::triggerField(unsigned row) const {
    return trigger_.type == TriggerType::Edge ? EdgeFields[row] :
           trigger_.type == TriggerType::PulseWidth ? PulseFields[row] : BandFields[row];
}

void Scope::resetTriggerLevels() {
    using Units = ScopePreferences::TriggerLevels::Units;
    for (unsigned ch = 0; ch < 2; ++ch) {
        const auto width = unitsPerDiv(ch) / 4;
        const auto &saved = savedTriggerLevels_[ch];
        const bool useSaved = saved.units == (voltage(ch) ? Units::Millivolts : Units::Counts);
        triggerLevel_[ch] = useSaved ? saved.edge : 0;
        triggerLow_[ch] = useSaved ? saved.low : -width;
        triggerHigh_[ch] = useSaved ? saved.high : width;
    }
}

void Scope::rememberTriggerLevels(unsigned ch) {
    using Levels = ScopePreferences::TriggerLevels;
    const auto width = unitsPerDiv(ch) / 4;
    if (!triggerLevel_[ch] && triggerLow_[ch] == -width && triggerHigh_[ch] == width)
        savedTriggerLevels_[ch] = {};
    else
        savedTriggerLevels_[ch] = {triggerLevel_[ch], triggerLow_[ch], triggerHigh_[ch],
                                  voltage(ch) ? Levels::Units::Millivolts : Levels::Units::Counts};
}

void Scope::updateTriggerField(Field field, int step, unsigned repeats) {
    const bool wasRolling = rolling();
    bool changed = false;
    const auto assign = [&](auto &target, auto proposed) {
        if (target == proposed) return;
        target = proposed;
        changed = true;
    };
    switch (field) {
    case Field::Center: if (step > 0) centerTriggerView(); return;
    case Field::Midpoint: if (step > 0) setTriggerMidpoint(); return;
    case Field::Type:
        assign(trigger_.type, TriggerType((int(trigger_.type) + step + 4) % 4));
        if (trigger_.type != TriggerType::Runt && trigger_.condition == TriggerCondition::Any)
            trigger_.condition = TriggerCondition::Less;
        triggerMenuRow_ = std::min(triggerMenuRow_, triggerFieldCount() - 1);
        break;
    case Field::Source: assign(triggerChannel_, nextControlChannel(Control::Trigger)); break;
    case Field::Slope: assign(trigger_.rising, !trigger_.rising); break;
    case Field::Mode: assign(triggerMode_, TriggerMode((int(triggerMode_) + step + 3) % 3)); break;
    case Field::Condition: {
        const int length = trigger_.type == TriggerType::Runt ? 5 : 4;
        assign(trigger_.condition, TriggerCondition((int(trigger_.condition) + step + length) % length));
        break;
    }
    case Field::MinTime: assign(trigger_.minimumNs, std::min(adjustLimit(trigger_.minimumNs, step), trigger_.maximumNs)); break;
    case Field::MaxTime: assign(trigger_.maximumNs, std::max(adjustLimit(trigger_.maximumNs, step), trigger_.minimumNs)); break;
    case Field::Noise: assign(trigger_.reject, !trigger_.reject); break;
    case Field::Pretrigger:
        if (!wasRolling)
            assign(pretriggerPermille_, unsigned(std::clamp(int(pretriggerPermille_) + step * (repeats ? 50 : 10), 0, 1000)));
        break;
    case Field::Level:
    case Field::Low:
    case Field::High: {
        const auto ch = triggerChannel_;
        const int scale = 1 << std::min(3u, repeats / 8);
        const int delta = step * scale * std::max(1, unitsPerDiv(ch) / 8);
        int low = voltage(ch) ? -80000 : -128, high = voltage(ch) ? 80000 : 127;
        if (adcGain_[ch]) triggerInputLimits(ch, low, high);
        int &level = field == Field::Low ? triggerLow_[ch] : field == Field::High ? triggerHigh_[ch] : triggerLevel_[ch];
        if (field == Field::Low) high = std::min(high, triggerHigh_[ch] - 1);
        if (field == Field::High) low = std::max(low, triggerLow_[ch] + 1);
        if (low <= high) assign(level, std::clamp(std::clamp(level, low, high) + delta, low, high));
        if (changed) rememberTriggerLevels(ch);
        break;
    }
    }
    if (changed) {
        triggerChanged(wasRolling);
        redrawTrigger(field != Field::Level && field != Field::Low && field != Field::High && field != Field::Pretrigger);
    }
}

void Scope::redrawTrigger(bool viewChanged) {
    if (viewChanged || !timeView() || !plotView() || decoderView()) ++layoutRevision_;
    ++revision_;
}

const SerialEvents &Scope::decoded() const {
    return decodeWindow(0, UINT32_MAX, decoderPageStart());
}

bool Scope::decodeHeldCapture(SerialEvents &events, const SerialSettings &settings, unsigned cursor) const {
    if (running_ || !count_ || count_ > SerialInput::MaximumSamples) return false;
    const bool uart = settings.protocol == SerialProtocol::Uart;
    if (uart && cursor >= count_) return false;
    decodeSerial(events, serialInput(), settings, 0, UINT32_MAX, uart ? 0 : cursor,
                 SerialEvents::Limit::Page, uart && cursor ? cursor : 1);
    return true;
}

const SerialEvents &Scope::decodedAnnotations() const {
    const auto window = timeWindow();
    return decodeWindow(unsigned(std::clamp(window.first(), 0, int(count_))), unsigned(std::clamp(window.end(), 0, int(count_))));
}

const SerialEvents &Scope::decodeWindow(unsigned first, unsigned end, unsigned firstEvent, unsigned uartStart) const {
    if (decodedRecord_ != recordRevision_ || decodedOptions_ != decoderRevision_ ||
        first != serialEvents_.firstSample || end != serialEvents_.endSample || firstEvent != decodedFirstEvent_) {
        decodedRecord_ = recordRevision_;
        decodedOptions_ = decoderRevision_;
        decodedFirstEvent_ = firstEvent;
        decodeSerial(serialEvents_, serialInput(), serialSettings_, first, end, uartStart > 1 ? 0 : firstEvent,
                     SerialEvents::Limit::Page, uartStart);
    }
    return serialEvents_;
}

SerialInput Scope::serialInput() const {
    const auto packed = packedRecord();
    return {{!packed && (recordChannels_ & 1) ? channelSamples(0) : nullptr,
             !packed && (recordChannels_ & 2) ? channelSamples(1) : nullptr},
            count_, recordPeriod_, {voltage(0), voltage(1)}, {recordAc_[0], recordAc_[1]},
            {probeScale(0), probeScale(1)}, packed, recordChannels_};
}

unsigned Scope::decoderSelection() const {
    const auto count = decoded().count;
    return count ? std::min(decoderSelection_, count - 1) : 0;
}

unsigned Scope::decoderPageStart() const {
    return !running_ && decoderPageRecord_ == recordRevision_ && decoderPageOptions_ == decoderRevision_ ? decoderPageStart_ : 0;
}

unsigned Scope::decoderScroll() const {
    const unsigned count = decoded().count, rows = decoderRows();
    return std::min(decoderSelection_, count > rows ? count - rows : 0);
}

int Scope::decoderWaveStart(int span) const {
    const auto &events = decoded();
    if (!events.count) return viewStart(span);
    const int anchor = int(events.events[decoderSelection()].sample);
    return std::clamp(anchor - span / 4, 0, std::max(0, int(count_) - span));
}

unsigned Scope::protocolSerialFieldCount() const {
    switch (serialSettings_.protocol) {
    case SerialProtocol::Spi: return std::size(SpiFields) - !serialSettings_.spiManual;
    case SerialProtocol::Rs232: return std::size(Rs232Fields);
    case SerialProtocol::Rs485: return std::size(Rs485Fields);
    case SerialProtocol::Dmx: return std::size(DmxFields);
    case SerialProtocol::Lin: return std::size(LinFields);
    case SerialProtocol::Can: return std::size(CanFields) - (serialSettings_.canDifferential ? 2 : 1);
    case SerialProtocol::I2c: return std::size(I2cFields);
    default: return std::size(UartFields);
    }
}

unsigned Scope::serialFieldCount() const { return protocolSerialFieldCount() + 2; }

Serial Scope::serialField(unsigned row) const {
    const auto protocolRows = protocolSerialFieldCount();
    if (row >= protocolRows) return row == protocolRows ? Serial::Hysteresis : Serial::MinPulse;
    switch (serialSettings_.protocol) {
    case SerialProtocol::Spi: return SpiFields[row];
    case SerialProtocol::Rs232: return Rs232Fields[row];
    case SerialProtocol::Rs485: return Rs485Fields[row];
    case SerialProtocol::Dmx: return DmxFields[row];
    case SerialProtocol::Lin: return LinFields[row];
    case SerialProtocol::Can: return CanFields[row + (!serialSettings_.canDifferential && row >= CanLevelRow)];
    case SerialProtocol::I2c: return I2cFields[row];
    default: return UartFields[row];
    }
}

void Scope::adjustSerial(Serial field, int direction) {
    auto &s = serialSettings_;
    const auto step = [direction](int value, int low, int high) { return uint8_t(std::clamp(value + direction, low, high)); };
    switch (field) {
    case Serial::Protocol: {
        constexpr int protocols = int(SerialProtocol::Count);
        s.protocol = SerialProtocol((int(s.protocol) + direction + protocols) % protocols);
        decoderRow_ = 0;
        break;
    }
    case Serial::Channel: s.channel ^= 1; break;
    case Serial::Baud: stepSerialBaud(s, direction); break;
    case Serial::DetectBaud: return;
    case Serial::Bits: s.bits = step(s.bits, 5, 9); break;
    case Serial::Parity: {
        constexpr int modes = int(SerialParity::Count);
        s.parity = SerialParity((int(s.parity) + direction + modes) % modes);
        break;
    }
    case Serial::Stop: s.stopHalves = step(s.stopHalves, 2, 4); break;
    case Serial::Polarity: {
        auto &inverted = rs485Line(s.protocol) ? s.rs485Inverted : s.protocol == SerialProtocol::Can ? s.canInverted : s.inverted;
        inverted = !inverted;
        break;
    }
    case Serial::Order: s.msb = !s.msb; break;
    case Serial::Swap: s.swap = !s.swap; break;
    case Serial::SpiMode: s.spiMode = uint8_t((s.spiMode + direction + 4) % 4); break;
    case Serial::SpiBits: s.spiBits = step(s.spiBits, 4, 16); break;
    case Serial::SpiOrder: s.spiMsb = !s.spiMsb; break;
    case Serial::SpiSwap: s.spiSwap = !s.spiSwap; break;
    case Serial::SpiAlign:
        s.spiManual = !s.spiManual;
        if (!s.spiManual && !s.spiGapIndex) s.spiGapIndex = 4;
        break;
    case Serial::SpiGap: s.spiGapIndex = step(s.spiGapIndex, s.spiManual ? 0 : 1, SerialSettings::SpiGapCount - 1); break;
    case Serial::SpiStart:
        s.spiStart = unsigned(std::clamp(int(s.spiStart) + direction, 0, int(count_ ? count_ - 1 : recordDepth() - 1)));
        break;
    case Serial::Rs485Input: {
        using Source = SerialSettings::Rs485Input;
        constexpr int sources = int(Source::Count);
        s.rs485Input = Source((int(s.rs485Input) + direction + sources) % sources);
        break;
    }
    case Serial::Rs232Level:
        s.rs232ThresholdMv = int16_t(std::clamp(s.rs232ThresholdMv + 250 * direction, -25000, 25000));
        break;
    case Serial::LinBaud: s.linBaudIndex = step(s.linBaudIndex, 0, std::size(SerialSettings::LinRates) - 1); break;
    case Serial::LinChecksum: s.linEnhanced = !s.linEnhanced; break;
    case Serial::LinId: s.linId = uint8_t((int(s.linId) + direction + 64) % 64); break;
    case Serial::LinLength: s.linLengths[s.linId] = step(s.linLengths[s.linId], 0, 8); break;
    case Serial::CanBaud: s.canBaudIndex = step(s.canBaudIndex, 0, std::size(SerialSettings::CanRates) - 1); break;
    case Serial::CanInput: {
        const auto source = ((s.canDifferential ? 2 : int(s.channel)) + direction + 3) % 3;
        s.canDifferential = source == 2;
        if (!s.canDifferential) s.channel = uint8_t(source);
        break;
    }
    case Serial::CanLevel:
        s.canThresholdMv = int16_t(std::clamp(s.canThresholdMv + 50 * direction, -2500, 2500));
        break;
    case Serial::CanDataBaud:
        s.canDataBaudIndex = step(s.canDataBaudIndex, 0, std::size(SerialSettings::CanDataRates) - 1);
        break;
    case Serial::CanSample:
    case Serial::CanDataSample: {
        auto &point = field == Serial::CanSample ? s.canSamplePermille : s.canDataSamplePermille;
        point = uint16_t(std::clamp(int(point) + direction * 25, 100, 900));
        break;
    }
    case Serial::Rs485Level:
        if (s.rs485Input == SerialSettings::Rs485Input::Pair)
            s.rs485ThresholdMv = int16_t(std::clamp(s.rs485ThresholdMv + 50 * direction, -2500, 2500));
        else {
            auto &value = s.threshold[s.rs485Input == SerialSettings::Rs485Input::Receiver2];
            value = step(value, 0, SerialSettings::ThresholdCount - 1);
        }
        break;
    case Serial::Threshold1:
    case Serial::Threshold2: {
        auto &value = s.threshold[field == Serial::Threshold2];
        value = step(value, 0, SerialSettings::ThresholdCount - 1);
        break;
    }
    case Serial::Hysteresis: {
        const auto *at = std::lower_bound(std::begin(DecoderWidthsMv), std::end(DecoderWidthsMv), s.hysteresisMv);
        const auto index = std::clamp(int(at - DecoderWidthsMv) + direction, 0, int(std::size(DecoderWidthsMv)) - 1);
        s.hysteresisMv = DecoderWidthsMv[index];
        break;
    }
    case Serial::MinPulse:
        if (s.minPulseNs <= TriggerTimes[0] && direction < 0) s.minPulseNs = 0;
        else s.minPulseNs = s.minPulseNs ? std::min<uint32_t>(1000000, adjustLimit(s.minPulseNs, direction)) : TriggerTimes[0];
        break;
    }
    decoderSelection_ = 0;
    baudStatus_ = BaudStatus::Idle;
    ++decoderRevision_;
}

void Scope::baudAction() {
    if (running_ || !count_) {
        baudStatus_ = BaudStatus::NeedsHold;
        return;
    }
    if (baudStatus_ == BaudStatus::Ready && baudRecord_ == recordRevision_) {
        serialSettings_.customBaud = baudHint_;
        baudStatus_ = BaudStatus::Applied;
        decoderSelection_ = 0;
        ++decoderRevision_;
        return;
    }
    BaudIssue issue;
    baudHint_ = detectUartBaud(serialInput(), serialSettings_, &issue);
    baudRecord_ = recordRevision_;
    if (issue == BaudIssue::ShortCapture) baudStatus_ = BaudStatus::ShortCapture;
    else if (issue == BaudIssue::Ambiguous) baudStatus_ = BaudStatus::Ambiguous;
    else baudStatus_ = baudHint_ ? BaudStatus::Ready : BaudStatus::NoRate;
}

void Scope::openDecoderDetail() {
    if (!decoderDetailAvailable() || !decoded().count) return;
    decoderSelection_ = decoderSelection();
    decoderDetail_ = true;
    ++layoutRevision_;
    ++revision_;
}

void Scope::moveDecoderSelection(int step) {
    const auto &page = decoded();
    if (!page.count) return;
    const int current = int(decoderSelection());
    const int target = current + step;
    const auto start = decoderPageStart();
    int offset = target;
    if (target < 0 && start) {
        decoderPageStart_ = start - SerialEvents::Capacity;
        offset += int(SerialEvents::Capacity);
    } else if (target >= int(page.count) && !running_ && page.truncated) {
        decoderPageStart_ = start + page.count;
        offset -= int(page.count);
    } else {
        offset = std::clamp(target, 0, int(page.count) - 1);
        if (offset == current) return;
        decoderSelection_ = unsigned(offset);
        ++revision_;
        return;
    }
    const auto resume = target >= int(page.count) && page.uartResumeSample ? page.uartResumeSample : 1;
    decoderPageRecord_ = recordRevision_;
    decoderPageOptions_ = decoderRevision_;
    const auto &next = decodeWindow(0, UINT32_MAX, decoderPageStart_, resume);
    decoderSelection_ = next.count ? std::min(unsigned(offset), next.count - 1) : 0;
    ++revision_;
}

void Scope::decoderKey(Key key) {
    if (decoderDetail_) {
        if (key == Key::Left || key == Key::Right || key == Key::Up || key == Key::Down) {
            const int direction = key == Key::Left || key == Key::Up ? -1 : 1;
            moveDecoderSelection(direction);
            return;
        }
        if (key == Key::F3 && !running_ && decoded().count) decoderSplit_ = true;
        else if (key != Key::F4 && key != Key::Menu && key != Key::Mode) return;
        decoderDetail_ = false;
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (!decoderSettings_ && key == Key::Power) {
        toggleExport(ExportKind::Decoder);
        return;
    }
    if (!decoderSettings_ && key == Key::Menu) {
        decoderSplit_ = !decoderSplit_;
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (!remoteDecoderExport_ &&
        (key == Key::F1 || key == Key::F2 || key == Key::F3 || key == Key::F4 || key == Key::Menu || key == Key::Mode))
        setExportStatus(ExportStatus::Idle);
    if (key == Key::F1) adjustSerial(Serial::Protocol, 1);
    else if (key == Key::F2) decoderSettings_ = !decoderSettings_;
    else if (decoderSettings_ && uartFraming(serialSettings_.protocol) &&
             (key == Key::F3 || (key == Key::Menu && serialField(decoderRow_) == Serial::DetectBaud))) {
        decoderRow_ = 3; // Detect baud follows the configured rate.
        baudAction();
    } else if (key == Key::F4 || key == Key::Menu || key == Key::Mode) {
        if (decoderSettings_) decoderSettings_ = false;
        else { decoderView_ = false; measurementMenu_ = true; }
    } else if (!decoderSettings_ && key == Key::F3) {
        decoderAnnotations_ = !decoderAnnotations_;
        decoderView_ = false;
        analyzeToolsMenu_ = false;
        if (decoderAnnotations_ && !timeView()) view_ = View::Time;
    } else if (key == Key::Left || key == Key::Right || key == Key::Up || key == Key::Down) {
        const bool vertical = key == Key::Up || key == Key::Down;
        const int step = key == Key::Up || key == Key::Left ? -1 : 1;
        if (decoderSettings_) {
            if (vertical) decoderRow_ = unsigned(std::clamp(int(decoderRow_) + step, 0, int(serialFieldCount()) - 1));
            else adjustSerial(serialField(decoderRow_), step);
        } else {
            moveDecoderSelection(step * (vertical ? 1 : int(decoderRows())));
            return;
        }
    } else return;
    ++layoutRevision_;
    ++revision_;
}

unsigned Scope::counterAverages() const {
    constexpr unsigned Options[] = {1, 3, 10};
    return Options[counterAverage_];
}

bool Scope::counterEstimateEligible(unsigned channel) const {
    constexpr uint32_t MinimumRateHz = 80000000;
    constexpr int32_t BeforeMs = 1000, AfterMs = 3000;
    if (!counterEstimate_ || !captureTimerStamped_ || !count_ || demo_ ||
        !(displayedChannels() & counterSource_ & (1u << channel)) || !recordPeriod_.ticks ||
        recordPeriod_.ticks > recordPeriod_.hz / MinimumRateHz) return false;
    const auto &reading = counterReadings_[channel];
    const auto &window = counterWindows_[channel];
    return reading.status == CounterStatus::NoSignal && reading.quality == CounterQuality::Clean &&
           !reading.millihertz && window.durationMs &&
           int32_t(counterCaptureMs_ - (window.endMs - window.durationMs)) >= -BeforeMs &&
           int32_t(counterCaptureMs_ - window.endMs) <= AfterMs;
}

void Scope::setCounterReading(unsigned channel, CounterReading reading, CounterWindow window) {
    if (autoSetup_ == AutoSetup::Searching) {
        if (autoCounter_ == AutoCounter::Waiting && channel == autoCounterChannel_) autoCounterHint_ = reading;
        return;
    }
    auto &current = counterReadings_[channel];
    // Equal zero counts can make a held trace too old for the estimate.
    const bool checkEstimate = counterEstimate_ &&
        (current.status == CounterStatus::NoSignal || reading.status == CounterStatus::NoSignal);
    const bool estimatedBefore = checkEstimate && counterEstimateEligible(channel);
    const auto previousGate = counterWindows_[channel];
    const bool gateChanged = captureTimerStamped_ && reading.hasFrequency() &&
                             (window.durationMs || previousGate.durationMs) &&
                             (window.endMs != previousGate.endMs || window.durationMs != previousGate.durationMs);
    counterWindows_[channel] = window;
    const auto labeled = [](CounterQuality quality) {
        return quality == CounterQuality::Filtered || quality == CounterQuality::Changing;
    };
    const bool newLabel = current.quality != reading.quality && (labeled(current.quality) || labeled(reading.quality));
    const bool sameLabel = current.millihertz == reading.millihertz && current.status == reading.status && !newLabel;
    current = reading;
    const bool sameVisual = sameLabel && (!checkEstimate || estimatedBefore == counterEstimateEligible(channel));
    if (sameVisual && !gateChanged) return;
    if (!active_ || !(counterSource_ & (1u << channel)) || settingsPanel() || counterMenu_ ||
        triggerMenu_ || cursorMenu_ || decoderView_)
        return;
    if (!sameVisual && !measurementMenu_ && channel == counterReferenceChannel()) {
        ++revision_;
        return;
    }
    if (measurementMenu_ ? channel != measurementChannel() :
        !(displayedChannels() & (1u << channel)) || !readouts_.visible || spectrum() ||
        (!xy() && cursors_.mode != CursorMode::Off)) return;
    const bool pairedFooter = !measurementMenu_ && displayedChannels() == 3 && !twoReadingRows();
    const unsigned first = pairedFooter ? measurementPage() * 2 : 0;
    const unsigned last = pairedFooter ? first + 2 : MeasurementSlots;
    for (unsigned slot = first; slot < last; ++slot) {
        if (readouts_.slots[channel][slot] != Measurement::CounterFrequency) continue;
        ++revision_;
        break;
    }
}

void Scope::captureMetadata(ScopeTimeStamp completed, uint32_t msEpoch, bool hasTimerStamp, RawScopeRecord *remote) {
    counterCaptureMs_ = completed.ms;
    captureEndUs_ = completed.us;
    captureMsEpoch_ = msEpoch;
    captureTimerStamped_ = hasTimerStamp;
    captureCounters(completed.ms, displayedChannels(), recordCounters_, recordCounterWindows_);
    // A forced snapshot can be prepared before the board timestamps its last sample.
    if (remote && remote->count && remote->sequence == recordRevision_) copyRecordCounters(*remote);
}

void Scope::captureCounters(uint32_t recordMs, unsigned channels, CounterReading (&readings)[2],
                            CounterWindow (&windows)[2]) const {
    constexpr int32_t ClockSlackMs = 5, ExpireMs = 3000;
    for (unsigned ch = 0; ch < 2; ++ch) {
        readings[ch] = {};
        windows[ch] = {};
        if (!(counterSource_ & channels & (1u << ch))) continue;
        const auto window = counterWindows_[ch];
        const auto reading = counterReadings_[ch];
        if (!window.durationMs || !reading.hasFrequency() || reading.quality == CounterQuality::Changing) continue;
        const auto age = int32_t(recordMs - window.endMs);
        if (age > ExpireMs || int32_t(window.endMs - window.durationMs - recordMs) > ClockSlackMs) continue;
        readings[ch] = reading;
        windows[ch] = window;
    }
}

CounterReading Scope::recordCounterReading(unsigned channel) const {
    auto reading = correctCounterClock(recordCounters_[channel], counterPpm());
    if (reading.hasFrequency() && int32_t(counterCaptureMs_ - recordCounterWindows_[channel].endMs) > 500)
        reading.status = CounterStatus::Approximate;
    return reading;
}

void Scope::copyRecordCounters(RawScopeRecord &record) const {
    record.captureEndMs = counterCaptureMs_;
    record.captureEndUs = captureEndUs_;
    record.captureTimerStamped = captureTimerStamped_;
    record.timestampUs = recordTimestampUs();
    for (unsigned ch = 0; ch < 2; ++ch) {
        record.counters[ch] = correctCounterClock(recordCounters_[ch], counterPpm());
        record.counterWindows[ch] = record.counters[ch].hasFrequency() ? recordCounterWindows_[ch] : CounterWindow{};
    }
}

static uint64_t recordStartUs(unsigned count, SamplePeriod period, uint64_t end) {
    if (!count || !period.hz) return 0;
    constexpr uint32_t MicrosPerSecond = 1000000;
    const auto ticks = uint64_t(count - 1) * period.ticks;
    const auto rate = period.hz;
    if (rate % MicrosPerSecond == 0) {
        const auto divisor = rate / MicrosPerSecond;
        const uint64_t duration = ticks <= UINT32_MAX ? uint32_t(ticks) / divisor : ticks / divisor;
        return end >= duration ? end - duration : 0;
    }
    // Split the whole seconds from the remainder so the fractional conversion cannot overflow.
    const auto seconds = ticks / rate;
    if (seconds > end / MicrosPerSecond) return 0;
    const auto remaining = end - seconds * MicrosPerSecond;
    const auto fraction = ticks % rate * MicrosPerSecond / rate;
    return remaining >= fraction ? remaining - fraction : 0;
}

uint64_t Scope::recordTimestampUs() const {
    const uint64_t nearMs = (uint64_t(captureMsEpoch_) << 32) | counterCaptureMs_;
    const uint64_t end = captureTimerStamped_ ? extendMicrosecondClock(captureEndUs_, nearMs) : nearMs * 1000;
    return recordStartUs(count_, recordPeriod_, end);
}

ScopeTimeStamp Scope::captureStreamCompleted(ScopeTimeStamp blockDone, unsigned points, SamplePeriod period,
                                             uint32_t blockEpoch, unsigned records, RawScopeRecord *remote) {
    const auto finished = [&](unsigned sample, unsigned lag) {
        const uint64_t after = points - 1 - sample + uint64_t(lag) + interleaveBlockLag_;
        return blockDone.before(after * period.ticks, period.hz);
    };
    const auto epoch = [&](ScopeTimeStamp at) { return blockEpoch - unsigned(blockEpoch && at.ms > blockDone.ms); };
    const auto latest = finished(lastRecordSample_, lastRecordLag_);
    captureCompleted(latest, remote, epoch(latest));
    // A later trigger in this DMA block can replace the displayed frame.
    if (records > 1 && remote && remote->count && !remote->captureTimerStamped &&
        remote->sequence == forcedStreamSequence_ && recordRevision_ - remote->sequence < records) {
        const auto at = finished(forcedStreamSample_, 0);
        remote->captureEndMs = at.ms;
        remote->captureEndUs = at.us;
        remote->captureTimerStamped = true;
        const uint64_t nearMs = (uint64_t(epoch(at)) << 32) | at.ms;
        remote->timestampUs = recordStartUs(remote->count, remote->period, extendMicrosecondClock(at.us, nearMs));
        captureCounters(at.ms, remote->channels, remote->counters, remote->counterWindows);
        for (auto &counter : remote->counters) counter = correctCounterClock(counter, counterPpm());
    }
    return latest;
}

int Scope::counterAdcCode(unsigned channel, unsigned appliedRange) const {
    const int level = channel == triggerChannel_ ? triggerLevel() : triggerLevel_[channel];
    if (!adcGain_[channel]) return std::clamp(level, -128, 127);
    const int32_t denominator = adcScale_[channel][appliedRange];
    const int32_t scaled = level * 3200;
    const auto zero = adcZeroAtPosition(channel, appliedRange, appliedAnalogPosition_[channel]);
    if (zero) {
        constexpr int Fraction = ScopeZeroProfile::Fraction;
        const int64_t total = int64_t(scaled) * Fraction + int64_t(zero) * denominator;
        const int64_t divisor = int64_t(denominator) * Fraction;
        return int(std::clamp<int64_t>((total + (total < 0 ? -divisor / 2 : divisor / 2)) / divisor, -128, 127));
    }
    return std::clamp<int32_t>((scaled + (scaled < 0 ? -denominator / 2 : denominator / 2)) / denominator, -128, 127);
}

void Scope::counterKey(Key key) {
    if (key == Key::Menu || key == Key::F4 || key == Key::Mode) {
        counterMenu_ = false;
        measurementMenu_ = true;
    } else if (key == Key::Up || key == Key::Down) {
        counterRow_ = unsigned(std::clamp(int(counterRow_) + (key == Key::Down ? 1 : -1), 0, int(TopReadoutRow)));
    } else if (key == Key::Left || key == Key::Right) {
        const int step = key == Key::Right ? 1 : -1;
        if (counterRow_ == 0) {
            counterSource_ = unsigned((int(counterSource_) + step + 4) % 4);
            counterReadings_[0] = counterReadings_[1] = {};
        } else if (counterRow_ == 1) {
            counterAverage_ = unsigned(std::clamp(int(counterAverage_) + step, 0, 2));
            counterReadings_[0] = counterReadings_[1] = {};
        } else if (counterRow_ == 2) {
            counterPpm_[fastTimebase_] = int16_t(std::clamp(counterPpm() + step * 10, -1000, 1000));
        } else if (counterRow_ == 3 && (counterSource_ & 1) && counterTimed_ != (key == Key::Right)) {
            counterTimed_ = key == Key::Right;
            counterReadings_[0] = {};
        } else if (counterRow_ == 4 && counterFallback_ != (key == Key::Right)) {
            counterFallback_ = key == Key::Right;
        } else if (counterRow_ == 5 && counterEstimate_ != (key == Key::Right)) {
            counterEstimate_ = key == Key::Right;
        } else if (counterRow_ == TopReadoutRow) {
            const auto picked = TopReadout(std::clamp(int(topReadout_) + step, 0, int(TopReadout::Count) - 1));
            if (picked == topReadout_) return;
            topReadout_ = picked;
            rateWindow_ = {};
        } else return;
    } else return;
    ++layoutRevision_;
    ++revision_;
}

void Scope::rangeKey(bool held, bool cancelOnly) {
    if (captureBrowser_.active() || interleaveMatchMenu_) return;
    if (decoderDetail()) return;
    if (transferPanel_) {
        if (!held && !cancelOnly && sweepPage_ && !sweepResultsPage_) toggleExport(ExportKind::Sweep, true);
        return;
    }
    if (decoderView_ && !decoderSettings_ && !running_ && count_) {
        if (!held && !cancelOnly) toggleExport(ExportKind::Decoder, true);
        return;
    }
    if (!active_ || input_ == Input::Fault) return;
    if (autoSetup_ == AutoSetup::Searching) {
        if (!held) setAutoSetup(AutoSetup::Cancelled);
        return;
    }
    if (cancelOnly) return;
    if (held != classicAuto_) {
        if (held) {
            if (!timeView() || !count_ || recordRolling_ || rolling() || settingsPanel() || counterMenu_ ||
                decoderView_ || triggerMenu_ || cursorMenu_ || measurementMenu_ || control_ == Control::Zoom) return;
            zoomReturn_ = control_;
            control_ = Control::Zoom;
        } else {
            if (!pan_) return;
            beginHeldView();
            pan_ = 0;
        }
        ++layoutRevision_;
        ++revision_;
        return;
    }
    startAutoSetup();
}

bool Scope::startAutoSetup() {
    if (!active_ || transferPanel_ || captureBrowser_.active() || captureSettingsBusy() || input_ == Input::Fault) return false;
    if (recordOverview_) leaveRecordOverview();
    triggerMenu_ = measurementMenu_ = cursorMenu_ = decoderView_ = decoderSettings_ = decoderDetail_ = counterMenu_ = false;
    analyzeToolsMenu_ = false;
    if (channelMenu_ && !(enabledChannels() & (1u << selectedChannel_)))
        selectedChannel_ = enabledChannels() == 2 ? 1 : 0;
    channelMenu_ = acquisitionMenu_ = probeMenu_ = false;
    faceLayoutSetup_ = interleaveMatchMenu_ = interleaveProfilesMenu_ = false;
    interleaveVerify_ = InterleaveVerify::Off;
    autoGain_[0] = autoGain_[1] = std::size(Volts) - 1;
    autoTime_ = autoSurveyTime_ = timeIndex(50);
    autoAttempts_ = 0;
    autoTimed_ = false;
    autoCounter_ = AutoCounter::Idle;
    setAutoSetup(AutoSetup::Searching);
    return true;
}

bool Scope::exportReady(ExportKind kind) const {
    if (kind == ExportKind::Sweep) return sweepMeasured_ && !sweepRunning();
    return !running_ && count_;
}

bool Scope::requestDecoderExport() {
    if (!active_ || acquiring() || !exportReady(ExportKind::Decoder) ||
        exportStatus_ == ExportStatus::Requested || exportStatus_ == ExportStatus::Sending ||
        exportStatus_ == ExportStatus::Finalizing) return false;
    exportKind_ = ExportKind::Decoder;
    exportToDisk_ = remoteDecoderExport_ = true;
    exportGzip_ = false;
    exportRecord_ = recordRevision_;
    exportDecoder_ = decoderRevision_;
    ++exportSequence_;
    setExportStatus(ExportStatus::Requested);
    return true;
}

void Scope::toggleExport(ExportKind kind, bool disk) {
    if ((!disk && !serialExportAvailable()) || !exportReady(kind)) return;
    if (exportStatus_ == ExportStatus::Finalizing) return;
    const bool busy = exportStatus_ == ExportStatus::Requested || exportStatus_ == ExportStatus::Sending;
    if (busy && (remoteDecoderExport_ || exportToDisk_ != disk || exportKind_ != kind)) return;
    exportKind_ = kind;
    exportToDisk_ = disk;
    if (!busy) {
        remoteDecoderExport_ = false;
        exportGzip_ = gzipCaptures_ && disk && (kind == ExportKind::Waveform || kind == ExportKind::WaveformRaw);
        ++exportSequence_;
    }
    setExportStatus(busy ? ExportStatus::Idle : ExportStatus::Requested);
}

void Scope::setExportStatus(ExportStatus status) {
    if (exportStatus_ == status) return;
    exportStatus_ = status;
    if (status != ExportStatus::Requested && status != ExportStatus::Sending && status != ExportStatus::Finalizing)
        remoteDecoderExport_ = false;
    ++revision_;
    ++layoutRevision_;
}

bool Scope::captureSettingsBusy() const {
    return sweepRunning() || autoSetup_ == AutoSetup::Searching;
}

void Scope::triggerChanged(bool wasRolling) {
    if (!running_ && count_) triggerEdited_ = true;
    if (wasRolling && rolling()) return;
    if (running_ && (wasRolling || rolling())) {
        clearRecord();
        pan_ = 0;
    }
    restartAdcStream();
    ++triggerRevision_;
}

bool Scope::configureTrigger(TriggerMode mode, unsigned channel, bool positive, unsigned position) {
    return position <= 100 && configureTriggerPermille(mode, channel, positive, position * 10);
}

bool Scope::configureTriggerPermille(TriggerMode mode, unsigned channel, bool positive, unsigned position) {
    if (captureSettingsBusy() || channel >= 2 || !(enabledChannels() & (1u << channel)) || position > 1000 ||
        mode > TriggerMode::Single) return false;
    const bool viewChanged = mode != triggerMode_ || channel != triggerChannel_ || positive != trigger_.rising;
    if (!viewChanged && position == pretriggerPermille_) return true;
    const bool wasRolling = rolling();
    triggerMode_ = mode;
    triggerChannel_ = channel;
    trigger_.rising = positive;
    pretriggerPermille_ = position;
    triggerChanged(wasRolling);
    redrawTrigger(viewChanged);
    return true;
}

bool Scope::configureQualification(const TriggerQualification &settings) {
    if (captureSettingsBusy() || !validQualification(settings)) return false;
    if (settings.type == trigger_.type && settings.condition == trigger_.condition &&
        settings.minimumNs == trigger_.minimumNs && settings.maximumNs == trigger_.maximumNs &&
        settings.rising == trigger_.rising && settings.reject == trigger_.reject) return true;
    const bool wasRolling = rolling();
    trigger_ = settings;
    triggerMenuRow_ = std::min(triggerMenuRow_, triggerFieldCount() - 1);
    triggerChanged(wasRolling);
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::remoteTriggerLevel(TriggerField field, int &tipMillivolts) const {
    const auto ch = triggerChannel_;
    if (!adcGain_[ch]) return false;
    const int level = field == Field::Low ? triggerLow_[ch] : field == Field::High ? triggerHigh_[ch] : triggerLevel_[ch];
    tipMillivolts = level * probeScale(ch);
    return true;
}

void Scope::triggerInputLimits(unsigned ch, int &low, int &high) const {
    const auto range = acquisitionRange(ch);
    const int gain = adcScale_[ch][range];
    const int zero = adcZeroAtPosition(ch, range, analogFactory_ ? acquisitionAnalogPosition(ch) : appliedAnalogPosition_[ch]);
    low = calibratedCode(-128, gain, zero);
    high = calibratedCode(127, gain, zero);
}

bool Scope::configureTriggerLevel(TriggerField field, int tipMillivolts) {
    const auto ch = triggerChannel_;
    if (captureSettingsBusy() || !adcGain_[ch]) return false;
    int low, high;
    triggerInputLimits(ch, low, high);
    const int ratio = probeScale(ch);
    const int64_t reference = tipMillivolts;
    if (reference < int64_t(low) * ratio || reference > int64_t(high) * ratio) return false;
    const auto level = int((reference + (reference < 0 ? -ratio / 2 : ratio / 2)) / ratio);
    if ((field == Field::Low && level >= triggerHigh_[ch]) ||
        (field == Field::High && level <= triggerLow_[ch])) return false;
    int &target = field == Field::Low ? triggerLow_[ch] : field == Field::High ? triggerHigh_[ch] : triggerLevel_[ch];
    if (level != target) {
        const bool wasRolling = rolling();
        target = level;
        rememberTriggerLevels(ch);
        triggerChanged(wasRolling);
        redrawTrigger();
    }
    return true;
}

bool Scope::softkeyHoldAvailable(Key key) const {
    if (!active_ || !plotView() || decoderView_ || captureBrowser_.active()) return false;
    if (recordOverview_) return key == Key::F2;
    return key == Key::F1 || key == Key::F2 ||
           (key == Key::F3 && timeView()) ||
           key == Key::F4;
}

void Scope::softkeyHold(Key key) {
    if (!softkeyHoldAvailable(key) || captureSettingsBusy()) return;
    switch (key) {
    case Key::F1:
        if (timeView() && control_ == Control::Cursor) {
            cursorsPinned_ = false;
            cursors_.mode = CursorMode::Off;
            control_ = Control::Scale;
        } else if (canResumeCursors()) {
            control_ = Control::Cursor;
        } else if (selectedChannel_ == MathTrace) {
            analyzeRow_ = MathRow;
            measurementMenu_ = true;
        } else if (timeView()) {
            channelSetting_ = ChannelSetting::Enable;
            blockedChannelToggle_ = false;
            channelMenu_ = true;
        } else {
            probeChannel_ = uint8_t(spectrum() ? spectrumChannel() : selectedChannel_);
            probeChoice_ = probe_[probeChannel_];
            probeMenu_ = true;
        }
        break;
    case Key::F2: {
        if (spectrum()) {
            if (spectrumRangeEditing_) spectrumZoom_ = spectrumPan_ = 0;
            spectrumRangeEditing_ = true;
            break;
        }
        pinTimeCursors();
        if (resetZoomOnly_ && !running_ && count_ && frozenTime_ < 0) return;
        if (resetZoomOnly_ && !running_ && frozenTime_ >= 0) {
            time_ = std::max(frozenTime_, minimumTimeIndex());
            pan_ = frozenPan_;
            zoom_ = frozenZoom_;
            recordOverview_ = centeredTriggerView_ = false;
            heldView_.pan = pan_;
            heldView_.zoom = zoom_;
            break;
        }
        bool changed = pan_ != 0 || zoom_ != 1 || centeredTriggerView_ || recordOverview_;
        recordOverview_ = centeredTriggerView_ = false;
        zoom_ = 1;
        pan_ = 0;
        if (heldView_.active) {
            changed |= heldView_.pan != 0 || heldView_.zoom != 1;
            heldView_.pan = 0;
            heldView_.zoom = 1;
        }
        if (!resetZoomOnly_) {
            constexpr int Center = FactoryCalibration::CenterPosition;
            for (unsigned ch = 0; ch < channels(); ++ch) {
                const int displacement = running_ ? 0 : int(displayAnalogPosition(ch)) - Center;
                const int offset = (displacement + (displacement < 0 ? -5 : 5)) / 10;
                changed |= offset_[ch] != offset || (running_ && analogPosition_[ch] != Center);
                offset_[ch] = offset;
                if (running_) analogPosition_[ch] = Center;
                if (heldView_.active) {
                    changed |= heldView_.offset[ch] != offset;
                    heldView_.offset[ch] = offset;
                }
            }
            changed |= math_.offset || math_.gain[0] != 4 || math_.gain[1] != 5;
            math_.offset = 0;
            math_.gain[0] = 4;
            math_.gain[1] = 5;
            if (heldView_.active) {
                changed |= heldView_.mathOffset != 0 || heldView_.mathGain[0] != 4 || heldView_.mathGain[1] != 5;
                heldView_.mathOffset = 0;
                heldView_.mathGain[0] = 4;
                heldView_.mathGain[1] = 5;
            }
        }
        if (!changed) return;
        break;
    }
    case Key::F3: triggerMenu_ = true; break;
    case Key::F4:
        if (!spectrum()) return openPanel(PanelPage::Setup);
        view_ = View::Time;
        spectrumRangeEditing_ = false;
        break;
    default: return;
    }
    ++layoutRevision_;
    ++revision_;
}

void Scope::setTriggerMidpoint() {
    if (captureSettingsBusy()) return;
    const auto channel = triggerChannel_;
    const auto field = decisionField(trigger_);
    int &level = field == Field::Low ? triggerLow_[channel] :
                 field == Field::High ? triggerHigh_[channel] : triggerLevel_[channel];
    int nextLevel = level;
    // A held record can predate a calibration or coupling change. Keep its units and input path separate.
    if (!recordFromAdc_ || (bool(recordMultiplier_[channel]) == bool(adcGain_[channel]) && recordAc_[channel] == ac_[channel])) {
        const auto measured = measureRecord(channel, measurementBit(Measurement::Top) | measurementBit(Measurement::Bottom));
        if (measured.valid && measured.band) {
            int low = -128, high = 127;
            if (adcGain_[channel]) triggerInputLimits(channel, low, high);
            else if (!recordFromAdc_ && voltage(channel)) { low = -80000; high = 80000; }
            if (field == Field::Low) high = std::min(high, triggerHigh_[channel] - 1);
            if (field == Field::High) low = std::max(low, triggerLow_[channel] + 1);
            if (low <= high) {
                const int midpoint = int((measured.bottom + measured.top) / 2);
                nextLevel = std::clamp(midpoint, low, high);
            }
        }
    }
    if (level == nextLevel) return;
    const bool wasRolling = rolling();
    level = nextLevel;
    rememberTriggerLevels(channel);
    triggerChanged(wasRolling);
    redrawTrigger();
}

void Scope::centerTriggerView() {
    if (!timeView() || captureSettingsBusy()) return;
    beginHeldView();
    if (pretriggerPermille_ != 500) {
        const bool wasRolling = rolling();
        pretriggerPermille_ = 500;
        triggerChanged(wasRolling);
    }
    lockTrigger_ = true;
    pan_ = 0;
    if (heldView_.active) heldView_.pan = 0;
    centeredTriggerView_ = count_ && !recordRolling_;
    ++layoutRevision_;
    ++revision_;
}

void Scope::changeRunning(bool running) {
    const auto nextDepth = running && count_ ? recordDepth() : 0;
    cancelForce();
    running_ = running;
    if (running_) {
        resetRecordEdits();
        if (decoderPageStart_) decoderSelection_ = decoderPageStart_ = 0;
        restoreHeldView();
        recordOverview_ = centeredTriggerView_ = false;
    }
    baudStatus_ = BaudStatus::Idle;
    if (running_ && count_ && (capturedDepth_ != nextDepth || recordChannels_ != enabledChannels() ||
                              recordAc_[0] != acCoupled(0) || recordAc_[1] != acCoupled(1))) {
        clearRecord();
        pan_ = 0;
        if (!channelMenu_ && !(displayedChannels() & (1u << selectedChannel_))) selectedChannel_ = firstDisplayedChannel();
    }
    if (running_ && rolling()) pan_ = 0;
    restartAdcStream();
    ++triggerRevision_;
}

bool Scope::commandCapture(CaptureCommand command) {
    if (!active_ || sweepRunning() || (input_ == Input::Fault && command != CaptureCommand::Stop)) return false;
    if (autoSetup_ == AutoSetup::Searching) setAutoSetup(AutoSetup::Cancelled);
    const bool running = command != CaptureCommand::Stop;
    if (command == CaptureCommand::Single) triggerMode_ = TriggerMode::Single;
    else if (running == running_) return true;
    changeRunning(running); // A Single command always rearms the acquisition.
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::forceCapture(RawScopeRecord &snapshot) {
    if (!active_ || !running_ || captureSettingsBusy() || input_ == Input::Fault || recordDepth() > MaximumUsbDepth)
        return false;
    if (rolling()) return true;
    releaseRawRecord(snapshot);
    if (!forceSnapshot_) postRemaining_ = -1;
    forceSnapshot_ = &snapshot;
    snapshot.count = 0;
    return true;
}

void Scope::cancelForce() {
    if (!forceSnapshot_) return;
    if (burstCopySnapshot_) {
        burstCopied_ = 0;
        burstCopySnapshot_ = nullptr;
    }
    forceSnapshot_ = nullptr;
    postRemaining_ = -1;
}

void Scope::changeTimebase(int index) {
    const bool wasRolling = rolling();
    if (!running_) beginHeldView();
    time_ = index;
    if (!running_) {
        recordOverview_ = false;
        zoom_ = 1;
        if (heldView_.active) heldView_.zoom = 1;
    }
    if (running_ && (wasRolling || rolling())) {
        clearRecord();
        pan_ = 0;
    }
    restartAdcStream();
}

bool Scope::configureSampleDivider(unsigned ticks, uint32_t timerHz) {
    if (captureSettingsBusy()) return false;
    if (ticks && (!timerHz || ticks > 65536 || ticks < adcPlanNs(timerHz, fastTimebase_ ? 2000 : 10000).ticks))
        return false;
    if (ticks == sampleDivider_) return true;
    sampleDivider_ = ticks;
    if (running_ && rolling()) clearRecord();
    restartAdcStream();
    ++triggerRevision_;
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::configureRecordRate(bool enabled) {
    if (captureSettingsBusy()) return false;
    if (recordRate_ == enabled) return true;
    const auto previousTarget = streamingSampleTarget();
    recordRate_ = enabled;
    if (running_ && !activeSampleDivider() && !burstRequested() && streamingSampleTarget() != previousTarget) {
        restartAdcStream();
        ++triggerRevision_;
    }
    ++layoutRevision_;
    ++revision_;
    return true;
}

void Scope::setDacStreaming(bool active) {
    if (dacStreaming_ == active) return;
    dacStreaming_ = active;
    ++layoutRevision_;
    ++revision_;
}

unsigned Scope::interleaveBlockers() const {
    // OpenOSC's blocker bits. Auto requires a fast burst; explicit On can stream.
    unsigned blockers = burstAvailable() ? 0 : 1;
    if (interleaveMode_ == InterleaveMode::Off) blockers |= 128;
    if (burstTimerHz_ == 360000000 && interleaveMode_ == InterleaveMode::Auto) blockers |= 2;
    if (enabledChannels() != 1) blockers |= 8;
    if (rolling() && interleaveMode_ == InterleaveMode::Auto) blockers |= 16;
    if (dacStreaming_ && interleaveMode_ == InterleaveMode::Auto) blockers |= 64;
    if (captureSettingsBusy()) blockers |= 32;
    const auto autoLimitNs = burstTimerHz_ == 280000000 && plannedBurstRate() == BurstRate::Rate50 ?
                             TimeNs[Burst50Timebase] : 25;
    if (sampleDivider_ || (interleaveMode_ == InterleaveMode::Auto &&
                           (!burstRequested() || acquisitionTimebaseNs() > autoLimitNs)))
        blockers |= 4;
    return blockers;
}

bool Scope::configureInterleave(InterleaveMode mode) {
    if (interleaveMode_ == mode) return true;
    if (captureSettingsBusy() || (!burstAvailable() && mode != InterleaveMode::Off)) return false;
    const bool wasInterleaved = interleaveRequested();
    interleaveMode_ = mode;
    const int time = std::max(time_, minimumTimeIndex());
    if (wasInterleaved != interleaveRequested() || time != time_) {
        if (time != time_) changeTimebase(time);
        else restartAdcStream();
        cancelForce();
        ++triggerRevision_;
    }
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::interleaveOffset(int8_t &shift) const {
    if (!burstRequested()) {
        if (!streamInterleaved_ || streamPeriod_ != interleaveMatch_.streamPeriod || interleaveMatch_.streamShift == InterleaveOffsets::Missing)
            return false;
        shift = interleaveMatch_.streamShift;
        return true;
    }
    const auto value = burstTimerHz_ == 360000000 ?
        (dacStreaming_ ? interleaveOffsets_.shift360Loaded : interleaveOffsets_.shift360) : burstTimerHz_ == 280000000 ?
        (plannedBurstRate() == BurstRate::Rate100 ? interleaveOffsets_.shift280Fast : interleaveOffsets_.shift280) :
        interleaveOffsets_.shift[unsigned(plannedBurstRate()) - 1];
    if (value == InterleaveOffsets::Missing) return false;
    shift = value;
    return true;
}

unsigned Scope::interleaveFrontEnd() const {
    return unsigned(gain_[0]) | (analogPosition_[0] << 8) | (unsigned(ac_[0]) << 16);
}

unsigned Scope::interleaveGainPpm(SamplePeriod period, int8_t offset) const {
    return interleaveMatch_.gainSetup == InterleaveSetup{period, interleaveFrontEnd(), offset} ?
           interleaveMatch_.gainPpm : InterleaveUnityPpm;
}

unsigned Scope::interleaveGainPpm() const {
    int8_t shift;
    return interleaveRequested() && interleaveOffset(shift) ? interleaveGainPpm(acquisitionPeriod(), shift) : InterleaveUnityPpm;
}

bool Scope::configureInterleaveGain(unsigned ppm, int zeroQ8) {
    if (ppm < 800000 || ppm > 1200000 || zeroQ8 < -128 * 256 || zeroQ8 > 127 * 256 ||
        captureSettingsBusy() || interleaveCalibration_ == InterleaveCalibration::Running) return false;
    if (ppm != InterleaveUnityPpm) {
        int8_t shift;
        const auto period = acquisitionPeriod();
        if (!acquiring() || !interleaveRequested() || !period.ticks || !interleaveOffset(shift)) return false;
        interleaveMatch_.gainSetup = {period, interleaveFrontEnd(), shift};
        interleaveMatch_.gainZeroQ8 = int16_t(zeroQ8);
        interleaveMatch_.gainPpm = ppm;
        rebuildInterleaveGain();
    } else {
        if (interleaveMatch_.gainPpm == InterleaveUnityPpm) return true;
        interleaveMatch_.gainSetup = {};
        interleaveMatch_.gainZeroQ8 = 0;
        interleaveMatch_.gainPpm = InterleaveUnityPpm;
    }
    bindInterleaveMatchIdentity();
    cancelForce();
    restartAdcStream();
    ++triggerRevision_;
    ++layoutRevision_;
    ++revision_;
    return true;
}

void Scope::rebuildInterleaveGain() {
    constexpr uint32_t Unit = InterleaveUnityPpm * 256;
    const int zero = interleaveMatch_.gainZeroQ8;
    const int shift = interleaveMatch_.gainSetup.offset;
    const uint32_t step = interleaveMatch_.gainPpm * 256;
    const int64_t first = int64_t(-127 + shift) * step +
                          int64_t(zero) * (int(InterleaveUnityPpm) - int(interleaveMatch_.gainPpm)) + Unit / 2;
    // Start with floor division and keep the remainder nonnegative as the ADC code advances.
    const int64_t unit = Unit;
    int quotient = int((first - (first < 0 ? unit - 1 : 0)) / unit);
    uint32_t remainder = uint32_t(first - quotient * unit);
    const int stepQuotient = int(step / Unit);
    const uint32_t stepRemainder = step % Unit;
    interleaveGainCodes_[128] = 128;
    interleaveGainCodes_[127] = 127;
    for (int raw = -127; raw < 127; ++raw) {
        // Adding half a unit rounds ties upward. Negative ties must round away from zero.
        const int corrected = quotient - int(quotient <= 0 && remainder == 0);
        interleaveGainCodes_[uint8_t(raw)] = uint8_t(std::clamp(corrected, -128, 127));
        remainder += stepRemainder;
        quotient += stepQuotient;
        if (remainder >= Unit) {
            remainder -= Unit;
            ++quotient;
        }
    }
}

void Scope::bindInterleaveMatchIdentity() {
    interleaveMatch_.factoryIdentity = interleaveMatch_.any() && analogFactory_ && analogFactory_->hasScale(0) ?
                                      analogFactory_->identity() : 0;
}

Scope::InterleaveSkew Scope::interleaveSkew(SamplePeriod period, int8_t offset, unsigned gain) const {
    return interleaveMatch_.skewSetup == InterleaveSetup{period, interleaveFrontEnd(), offset} &&
           gain == interleaveMatch_.skewGainPpm ? InterleaveSkew{interleaveMatch_.skewPs, interleaveSkewQ15_} : InterleaveSkew{};
}

Scope::InterleaveSkew Scope::interleaveSkew() const {
    int8_t shift;
    if (!interleaveRequested() || !interleaveOffset(shift)) return {};
    const auto period = acquisitionPeriod();
    return interleaveSkew(period, shift, interleaveGainPpm(period, shift));
}

bool Scope::configureInterleaveSkew(int32_t picoseconds) {
    if (captureSettingsBusy() || interleaveCalibration_ == InterleaveCalibration::Running) return false;
    if (picoseconds) {
        int8_t shift;
        const auto period = acquisitionPeriod();
        if (!acquiring() || !interleaveRequested() || !period.ticks || !period.hz ||
            !interleaveOffset(shift) || picoseconds < -5000 || picoseconds > 5000) return false;
        const auto fraction = InterleaveMatchPreferences::skewFraction(period, picoseconds);
        if (!fraction) return false;
        interleaveMatch_.skewPs = picoseconds;
        interleaveSkewQ15_ = fraction;
        interleaveMatch_.skewSetup = {period, interleaveFrontEnd(), shift};
        interleaveMatch_.skewGainPpm = interleaveGainPpm(period, shift);
    } else {
        if (!interleaveMatch_.skewPs) return true;
        interleaveMatch_.skewPs = 0;
        interleaveSkewQ15_ = 0;
        interleaveMatch_.skewSetup = {};
        interleaveMatch_.skewGainPpm = InterleaveUnityPpm;
    }
    bindInterleaveMatchIdentity();
    cancelForce();
    restartAdcStream();
    ++triggerRevision_;
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool InterleaveFir::valid() const {
    int norm = 0;
    for (const int tap : taps) norm += std::abs(tap);
    return norm && norm <= MaximumNorm && zeroQ8 <= 127 * 256;
}

bool InterleaveFir::operator==(const InterleaveFir &other) const {
    return zeroQ8 == other.zeroQ8 && std::equal(std::begin(taps), std::end(taps), other.taps);
}

uint32_t InterleaveFir::signature() const {
    uint32_t hash = 2166136261u;
    for (const int tap : taps) hash = (hash ^ uint16_t(tap)) * 16777619u;
    hash = (hash ^ uint16_t(zeroQ8)) * 16777619u;
    return hash ? hash : 1;
}

InterleaveFir::Kernel InterleaveFir::kernel(int8_t shift) const {
    int sum = 0, high = 0;
    for (unsigned i = 0; i + 1 < Taps; i += 2) {
        high += taps[i];
        sum += taps[i + 1];
    }
    high += taps[Taps - 1];
    return {this, high * shift * 256 - (sum + high) * zeroQ8, shift};
}

const InterleaveFirProfile *InterleaveFirProfiles::find(const InterleaveSetup &setup, bool burst) const {
    for (const auto &entry : entries)
        if (entry.any() && entry.burst == burst && entry.setup == setup) return &entry;
    return nullptr;
}

bool InterleaveFirProfiles::save(const InterleaveFirProfile &profile) {
    if (!profile.any() || !profile.valid()) return false;
    InterleaveFirProfile *target = nullptr;
    for (auto &entry : entries) {
        if (entry.any()) {
            if (entry.burst == profile.burst && entry.setup == profile.setup) {
                target = &entry;
                break;
            }
        } else if (!target) target = &entry;
    }
    if (!target) return false;
    *target = profile;
    return true;
}

bool InterleaveFirProfiles::remove(const InterleaveSetup &setup, bool burst) {
    for (auto &entry : entries) {
        if (entry.any() && entry.burst == burst && entry.setup == setup) {
            entry = {};
            return true;
        }
    }
    return false;
}

void InterleaveFirProfiles::retain(const FactoryCalibration &factory) {
    for (auto &entry : entries) if (!entry.matches(factory)) entry = {};
}

unsigned InterleaveFirProfiles::count() const {
    return unsigned(std::count_if(std::begin(entries), std::end(entries), [](const auto &entry) { return entry.any(); }));
}

bool InterleaveFirProfiles::any() const {
    return std::any_of(std::begin(entries), std::end(entries), [](const auto &entry) { return entry.any(); });
}

bool InterleaveFirProfiles::valid() const {
    for (const auto &entry : entries) {
        if (!entry.valid() || (entry.any() && find(entry.setup, entry.burst) != &entry)) return false;
    }
    return true;
}

bool InterleaveFirProfiles::operator==(const InterleaveFirProfiles &other) const {
    if (count() != other.count()) return false;
    for (const auto &entry : entries) {
        if (!entry.any()) continue;
        const auto *match = other.find(entry.setup, entry.burst);
        if (!match || !(*match == entry)) return false;
    }
    return true;
}

const Scope::InterleaveFir *Scope::interleaveFir(SamplePeriod period, int8_t offset) const {
    const auto *profile = storage_.firProfiles.find({period, interleaveFrontEnd(), offset}, burstRequested());
    if (!profile || interleaveGainPpm(period, offset) != InterleaveUnityPpm ||
        interleaveSkew(period, offset, InterleaveUnityPpm).picoseconds)
        return nullptr;
    return &profile->filter;
}

const Scope::InterleaveFir *Scope::interleaveFir() const {
    int8_t shift;
    return interleaveRequested() && interleaveOffset(shift) ? interleaveFir(acquisitionPeriod(), shift) : nullptr;
}

bool Scope::configureInterleaveFir(const InterleaveFir &filter) {
    if (captureSettingsBusy() || interleaveCalibration_ == InterleaveCalibration::Running) return false;
    const bool disable = std::all_of(std::begin(filter.taps), std::end(filter.taps), [](int tap) { return tap == 0; });
    const auto period = acquisitionPeriod();
    int8_t shift = 0;
    const bool hasOffset = interleaveOffset(shift);
    const InterleaveSetup setup{period, interleaveFrontEnd(), shift};
    const bool burst = burstRequested();
    if (disable) {
        if (filter.zeroQ8) return false;
        bool removed = false;
        if (acquiring()) {
            if (interleaveRequested() && (!period.hz || !period.ticks)) return false;
            removed = hasOffset && storage_.firProfiles.remove(setup, burst);
        }
        else if (heldInterleave().firSignature) {
            const auto range = std::find(std::begin(Volts), std::end(Volts), recordMillivoltsDiv_[0]) - std::begin(Volts);
            removed = storage_.firProfiles.remove({recordPeriod_, unsigned(range) | unsigned(recordAnalogPosition_[0]) << 8,
                                                   recordInterleaveShift_}, recordBurst_);
        }
        if (!removed) return true;
    } else {
        if (!filter.valid() || !acquiring() || !interleaveRequested() || ac_[0] ||
            !period.hz || !period.ticks || !hasOffset || interleaveGainPpm() != InterleaveUnityPpm ||
            interleaveSkew().picoseconds) return false;
        const uint16_t identity = analogFactory_ && analogFactory_->hasScale(0) ? analogFactory_->identity() : uint16_t(0);
        if (!storage_.firProfiles.save({setup, filter, identity, burst})) return false;
    }
    cancelForce();
    restartAdcStream();
    ++triggerRevision_;
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::interleaveCalibrationReady() const {
    return interleaveCalibration_ != InterleaveCalibration::Running && active_ && running_ &&
           input_ == Input::Live && !ac_[0] && triggerMode_ != TriggerMode::Single && interleaveRequested() &&
           (burstRequested() ? burstPeriod_.ticks == burstTicks() / 2 : streamInterleaved_ && streamPeriod_.ticks);
}

bool Scope::interleaveMatchEditable() const {
    int8_t shift;
    const auto period = acquisitionPeriod();
    return interleaveCalibrationReady() && !captureSettingsBusy() && period.ticks && period.hz && interleaveOffset(shift);
}

bool Scope::interleaveProfilesAvailable() const {
    return storage_.firProfiles.any() && (interleaveVerify_ == InterleaveVerify::Save ||
           (interleaveVerify_ == InterleaveVerify::Off && !heldInterleaveToneAvailable()));
}

Scope::HeldInterleave Scope::heldInterleave() const {
    if (acquiring() || !count_ || !recordInterleaved_ || !rawAdcValid_) return {};
    return {recordInterleaveGainPpm_, recordInterleaveSkewPs_, recordInterleaveHighFirst_, recordInterleaveFir_};
}

bool Scope::heldInterleaveFitAvailable() const {
    return heldInterleave().gainPpm && recordInterleaveCalibrated_ &&
           !recordAc_[0] && !recordRolling_ && count_ >= InterleaveTone::Points;
}

bool Scope::heldInterleaveToneAvailable() const {
    return heldInterleaveFitAvailable() && recordInterleaveGainPpm_ == InterleaveUnityPpm &&
           !recordInterleaveSkewPs_ && !recordInterleaveFir_;
}

bool Scope::heldInterleaveTrainingAvailable() const {
    return heldInterleaveToneAvailable() && analogFactory_ && analogFactory_->hasScale(0) &&
           analogFactory_->identity() == recordFactoryIdentity_[0] &&
           recordPeriod_.hz > uint64_t(recordPeriod_.ticks) * 132000000;
}

bool Scope::InterleaveVerifySetup::matches(const InterleaveVerifySetup &other) const {
    return !(period != other.period) && timebase == other.timebase && depth == other.depth &&
           rangeMv == other.rangeMv && probe == other.probe && multiplier == other.multiplier &&
           zero == other.zero && position == other.position && shift == other.shift && factory == other.factory &&
           burst == other.burst;
}

void Scope::beginInterleaveVerifyTone() {
    using Verify = InterleaveVerify;
    using Issue = InterleaveVerifyIssue;
    interleaveVerifyIssue_ = Issue::None;
    if (!heldInterleaveFitAvailable()) {
        interleaveVerifyIssue_ = Issue::Setup;
        return;
    }
    const InterleaveVerifySetup current{recordPeriod_, recordTimebaseNs_, count_, recordMillivoltsDiv_[0],
                                        recordProbe_[0], recordMultiplier_[0], recordZero_[0],
                                        recordAnalogPosition_[0], recordInterleaveShift_, recordFactoryIdentity_[0], recordBurst_};
    if (interleaveVerifySetup_.period.hz) {
        if (!current.matches(interleaveVerifySetup_)) {
            interleaveVerifyIssue_ = Issue::Setup;
            return;
        }
        if (recordRevision_ == interleaveVerifyRecord_) {
            interleaveVerifyIssue_ = Issue::Fresh;
            return;
        }
    }
    const auto held = heldInterleave();
    const bool defaults = held.gainPpm == InterleaveUnityPpm && !held.skewPs && !held.firSignature;
    const bool baseline = interleaveVerify_ != Verify::After;
    if (baseline != defaults || (!baseline && interleaveVerifyIndex_ &&
                                 (held.gainPpm != interleaveVerifyGainPpm_ || held.skewPs != interleaveVerifySkewPs_ ||
                                  held.firSignature != interleaveVerifyFir_))) {
        interleaveVerifyIssue_ = Issue::Correction;
        return;
    }
    interleavePreviewing_ = false;
    interleaveToneRecord_ = recordRevision_;
    interleaveTone_.begin(recordPeriod_, interleaveVerifyToneMHz() * 1000000u, held.highFirst);
}

void Scope::acceptInterleaveVerifyTone() {
    using Verify = InterleaveVerify;
    auto &index = interleaveVerifyIndex_;
    interleaveVerifyRecord_ = recordRevision_;
    const int level = interleaveTone_.imageTenthsDbc();
    if (interleaveVerify_ == Verify::Before || interleaveVerify_ == Verify::Training) {
        if (!index) {
            interleaveVerifySetup_ = {recordPeriod_, recordTimebaseNs_, count_, recordMillivoltsDiv_[0], recordProbe_[0],
                                      recordMultiplier_[0], recordZero_[0], recordAnalogPosition_[0], recordInterleaveShift_,
                                      recordFactoryIdentity_[0], recordBurst_};
        }
        if (interleaveVerify_ == Verify::Training) {
            storage_.firTrainer.add(interleaveTone_.ratio());
            if (++index == std::size(InterleaveTrainingTonesMHz)) {
                index = 0;
                interleaveVerify_ = Verify::Solving;
            }
            return;
        }
        interleaveVerifyBefore_[index++] = int16_t(level);
        if (index == std::size(InterleaveVerifyTonesMHz)) {
            index = 0;
            interleaveVerify_ = Verify::After;
        }
        return;
    }
    const bool preview = interleaveVerify_ == Verify::Preview;
    if (!index && !preview) {
        interleaveVerifyGainPpm_ = recordInterleaveGainPpm_;
        interleaveVerifySkewPs_ = int16_t(recordInterleaveSkewPs_);
        interleaveVerifyFir_ = recordInterleaveFir_;
    }
    const int before = interleaveVerifyBefore_[index];
    interleaveVerifyDeteriorated_ |= level > std::max(before + 10, -520);
    interleaveVerifyImprovement_[index++] = int16_t(before - level);
    if (index == std::size(InterleaveVerifyTonesMHz)) {
        int16_t ranked[5];
        std::copy(std::begin(interleaveVerifyImprovement_), std::end(interleaveVerifyImprovement_), ranked);
        std::sort(std::begin(ranked), std::end(ranked));
        interleaveVerifyMedianTenths_ = ranked[2];
        interleaveVerify_ = !interleaveVerifyDeteriorated_ && ranked[2] >= 30 ?
                            (preview ? Verify::Save : Verify::Passed) : Verify::Failed;
        index = 0;
    }
}

bool Scope::installTrainedInterleaveFir() {
    const auto &setup = interleaveVerifySetup_;
    const auto range = std::find(std::begin(Volts), std::end(Volts), setup.rangeMv) - std::begin(Volts);
    const InterleaveFirProfile profile{{setup.period, unsigned(range) | unsigned(setup.position) << 8, int8_t(setup.shift)},
                                       storage_.firCandidate, setup.factory, setup.burst};
    if (!analogFactory_ || !profile.matches(*analogFactory_) || !profile.valid() || captureSettingsBusy() ||
        interleaveCalibration_ == InterleaveCalibration::Running) return false;
    if (!storage_.firProfiles.save(profile)) {
        interleaveVerifyIssue_ = InterleaveVerifyIssue::Full;
        return false;
    }
    cancelForce();
    restartAdcStream();
    ++triggerRevision_;
    return true;
}

void Scope::serviceInterleaveTone() {
    using State = InterleaveTone::State;
    using Verify = InterleaveVerify;
    if (!interleaveMatchMenu_) return;
    if (interleaveVerify_ == Verify::Solving) {
        if (!storage_.firTrainer.solveStep()) return;
        const int zero = interleaveVerifySetup_.zero;
        interleaveVerify_ = zero >= -32768 && zero <= 32512 && storage_.firTrainer.coefficients(storage_.firCandidate, int16_t(zero)) ?
                            Verify::Preview : Verify::FitFailed;
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (interleaveTone_.state() == State::Idle) return;
    const auto before = interleaveTone_.state();
    const bool preview = interleaveVerify_ == Verify::Preview;
    const bool verifying = preview || interleaveVerify_ == Verify::Before || interleaveVerify_ == Verify::After ||
                           interleaveVerify_ == Verify::Training;
    if (interleaveToneRecord_ != recordRevision_ ||
        !(verifying ? heldInterleaveFitAvailable() : heldInterleaveToneAvailable())) interleaveTone_ = {};
    else if (before == State::Measuring) interleaveTone_.service(rawAdcRecord(), preview && interleavePreviewing_ ? &storage_.firCandidate : nullptr);
    if (interleaveTone_.state() == before) return;
    if (verifying && (interleaveTone_.state() == State::Ready || interleaveTone_.state() == State::Range)) {
        if (preview && !interleavePreviewing_) {
            interleaveVerifyBefore_[interleaveVerifyIndex_] = int16_t(interleaveTone_.imageTenthsDbc());
            interleavePreviewing_ = true;
            interleaveTone_.beginPreview();
            return;
        }
        acceptInterleaveVerifyTone();
    } else if (preview && interleavePreviewing_ && interleaveTone_.state() != State::Idle) {
        interleaveVerify_ = Verify::Failed;
        interleaveVerifyMedianTenths_ = 0;
    }
    ++layoutRevision_;
    ++revision_;
}

void Scope::setInterleaveCalibration(InterleaveCalibration status) {
    interleaveCalibration_ = status;
    if (acquisitionMenu_ && interleaveRowSelected()) {
        ++layoutRevision_;
        ++revision_;
    }
}

bool Scope::startInterleaveCalibration(uint32_t now) {
    if (!interleaveCalibrationReady()) return false;
    interleaveMoments_[0] = interleaveMoments_[1] = {};
    interleaveCalibrationBursts_ = interleaveCalibrationWords_ = 0;
    interleaveBurstMeasured_ = true; // Wait for the next completed burst to enter processing.
    interleaveCalibrationStream_ = adcStreamGeneration_;
    interleaveCalibrationAt_ = now;
    interleaveCalibrationBurst_ = burstRequested();
    interleaveCalibrationPeriod_ = interleaveCalibrationBurst_ ? burstPeriod_ : streamPeriod_;
    interleaveCalibrationTimeout_ = 5000;
    if (!interleaveCalibrationBurst_)
        interleaveCalibrationTimeout_ += uint32_t(2000ull * StreamCalibrationWords * interleaveCalibrationPeriod_.ticks /
                                                  interleaveCalibrationPeriod_.hz);
    setInterleaveCalibration(InterleaveCalibration::Running);
    return true;
}

void Scope::cancelInterleaveCalibration() {
    if (interleaveCalibration_ == InterleaveCalibration::Running)
        setInterleaveCalibration(InterleaveCalibration::Cancelled);
}

void Scope::serviceInterleaveCalibration(uint32_t now) {
    if (interleaveCalibration_ != InterleaveCalibration::Running) return;
    if (!active_ || !running_ || input_ != Input::Live || ac_[0] || triggerMode_ == TriggerMode::Single ||
        !interleaveRequested() || burstRequested() != interleaveCalibrationBurst_ ||
        (interleaveCalibrationBurst_ && interleaveCalibrationPeriod_ != SamplePeriod{burstTicks() / 2, burstTimerHz_}) ||
        interleaveCalibrationStream_ != adcStreamGeneration_)
        setInterleaveCalibration(InterleaveCalibration::Interrupted);
    else if (now - interleaveCalibrationAt_ >= interleaveCalibrationTimeout_)
        setInterleaveCalibration(InterleaveCalibration::Timeout);
}

void Scope::measureInterleaveOffset(const BurstSamples &samples) {
    if (interleaveBurstMeasured_ || !interleaveCalibrationBurst_ || interleaveCalibration_ != InterleaveCalibration::Running ||
        interleaveCalibrationStream_ != adcStreamGeneration_) return;
    if (interleaveCalibrationPeriod_ != burstPeriod_ || interleaveCalibrationPeriod_.ticks != burstTicks() / 2) {
        setInterleaveCalibration(InterleaveCalibration::Interrupted);
        return;
    }
    interleaveBurstMeasured_ = true;
    // Sample only a short prefix of each new burst to bound foreground work.
    const unsigned count = std::min(samples.count / 2, 256u);
    for (unsigned i = 0; i < count; ++i) addInterleaveCalibrationWord(samples.word(i));
    interleaveCalibrationWords_ += count;
    if (++interleaveCalibrationBursts_ == 4) finishInterleaveCalibration();
}

void Scope::addInterleaveCalibrationWord(uint16_t pair) {
    const int code[] = {int8_t(pair >> 8), int8_t(pair)};
    for (unsigned adc = 0; adc < 2; ++adc) {
        auto &moments = interleaveMoments_[adc];
        moments.sum += code[adc];
        moments.squares += unsigned(code[adc] * code[adc]);
        moments.rails += code[adc] == -128 || code[adc] == 127;
    }
}

void Scope::finishInterleaveCalibration() {
    const auto words = interleaveCalibrationWords_;
    for (const auto &moments : interleaveMoments_) {
        if (moments.rails * 1000 > words) {
            setInterleaveCalibration(InterleaveCalibration::Clipped);
            return;
        }
    }
    for (const auto &moments : interleaveMoments_) {
        const auto variance = uint64_t(moments.squares) * words - int64_t(moments.sum) * moments.sum;
        if (variance > 100ull * words * words) { // More than ten ADC codes RMS.
            setInterleaveCalibration(InterleaveCalibration::Noisy);
            return;
        }
    }
    const auto difference = interleaveMoments_[1].sum - interleaveMoments_[0].sum;
    const auto magnitude = unsigned(std::abs(difference));
    if (magnitude > 16 * words) {
        setInterleaveCalibration(InterleaveCalibration::Limit);
        return;
    }
    const int shift = int((magnitude + words / 2) / words);
    const auto offset = int8_t(difference < 0 ? -shift : shift);
    if (!interleaveCalibrationBurst_) {
        interleaveMatch_.streamPeriod = interleaveCalibrationPeriod_;
        interleaveMatch_.streamShift = offset;
        bindInterleaveMatchIdentity();
    } else {
        auto &shift = burstTimerHz_ == 360000000 ?
            (dacStreaming_ ? interleaveOffsets_.shift360Loaded : interleaveOffsets_.shift360) : burstTimerHz_ == 280000000 ?
            (plannedBurstRate() == BurstRate::Rate100 ? interleaveOffsets_.shift280Fast : interleaveOffsets_.shift280) :
            interleaveOffsets_.shift[unsigned(plannedBurstRate()) - 1];
        shift = offset;
        if (analogFactory_ && analogFactory_->hasScale(0)) interleaveOffsets_.factoryIdentity = analogFactory_->identity();
    }
    setInterleaveCalibration(InterleaveCalibration::Done);
}

bool Scope::configureBurstRate(BurstRate rate) {
    if (burstRate_ == rate) return true;
    if (!burstAvailable() || rate > burstMenuMaximum() || captureSettingsBusy()) return false;
    burstRate_ = rate;
    if (interleaveCalibration_ != InterleaveCalibration::Running)
        setInterleaveCalibration(InterleaveCalibration::Idle);
    time_ = std::max(time_, minimumTimeIndex());
    cancelForce();
    restartAdcStream();
    ++triggerRevision_;
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::configureBurstOverlap(bool enabled) {
    if (!burstAvailable() || captureSettingsBusy()) return false;
    if (enabled == burstOverlapEnabled_) return true;
    burstOverlapEnabled_ = enabled;
    if (running_ && burstRequested()) {
        cancelForce();
        restartAdcStream();
        ++triggerRevision_;
    }
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::configureFastAdcRepair(bool enabled) {
    if (!fastAdcRepairAvailable() || captureSettingsBusy() || interleaveCalibration_ == InterleaveCalibration::Running)
        return false;
    if (enabled == fastAdcRepairEnabled_) return true;
    const bool wasRequested = fastAdcRepairRequested();
    fastAdcRepairEnabled_ = enabled;
    if (running_ && wasRequested != fastAdcRepairRequested()) {
        cancelForce();
        restartAdcStream();
        ++triggerRevision_;
    }
    ++layoutRevision_;
    ++revision_;
    return true;
}

bool Scope::configureTimebase(uint64_t nanoseconds) {
    if (captureSettingsBusy() || nanoseconds < TimeNs[0] || nanoseconds > TimeNs[std::size(TimeNs) - 1]) return false;
    const auto *first = TimeNs + minimumTimeIndex();
    const auto *upper = std::lower_bound(first, std::end(TimeNs), nanoseconds);
    // The nearest step on a log scale changes at the geometric mean.
    if (upper != first && double(nanoseconds) * nanoseconds < double(upper[-1]) * *upper) --upper;
    const int index = int(upper - TimeNs);
    if (index != time_) {
        changeTimebase(index);
        ++layoutRevision_;
        ++revision_;
    }
    return true;
}

bool Scope::configureRoll(bool enabled) {
    if (captureSettingsBusy()) return false;
    if (enabled == rollAuto_) return true;
    const bool before = rolling();
    rollAuto_ = enabled;
    if (before != rolling() && running_) {
        cancelForce();
        clearRecord();
        pan_ = 0;
        restartAdcStream();
        ++triggerRevision_;
    }
    ++layoutRevision_;
    ++revision_;
    return true;
}

void Scope::changeRecordDepth(unsigned index) {
    depthIndex_ = uint8_t(index);
    time_ = std::max(time_, minimumTimeIndex());
    if (running_) {
        clearRecord();
        pan_ = 0;
        restartAdcStream();
        ++triggerRevision_;
    }
}

unsigned Scope::maximumDepthIndex(unsigned capacity) const {
    return unsigned(std::lower_bound(std::begin(RecordDepths), std::end(RecordDepths), capacity) - RecordDepths);
}

bool Scope::configureRecordDepth(unsigned samples) {
    if (captureSettingsBusy() || !samples || samples > maximumRecordDepth())
        return false;
    const auto *next = std::lower_bound(std::begin(RecordDepths), std::end(RecordDepths), samples);
    const unsigned index = unsigned(next - RecordDepths);
    if (index != depthIndex_) {
        changeRecordDepth(index);
        ++layoutRevision_;
        ++revision_;
    }
    return true;
}

Scope::ChannelSettings Scope::channelSettings(unsigned channel) const {
    return {bool(enabledChannels() & (1u << channel)), ac_[channel], unsigned(Volts[gain_[channel]]),
            unsigned(probeRatio(channel)), offset_[channel]};
}

void Scope::frontendChanged() {
    if (!running_) return;
    clearRecord();
    restartAdcStream();
    ++triggerRevision_;
}

bool Scope::changeChannelEnabled(unsigned channel, bool enabled) {
    const auto before = enabledChannels();
    const auto bit = 1u << channel;
    const auto next = enabled ? before | bit : before & ~bit;
    if (!next || (xy() && next != 3)) return false;
    if (next != before) {
        enabledChannels_ = next;
        time_ = std::max(time_, minimumTimeIndex());
        if (!(next & (1u << triggerChannel_))) {
            triggerChannel_ ^= 1;
            if (!running_ && count_) triggerEdited_ = true;
        }
        frontendChanged();
    }
    return true;
}

void Scope::changeChannelCoupling(unsigned channel, bool ac) {
    if (ac_[channel] == ac) return;
    ac_[channel] = ac;
    frontendChanged();
}

void Scope::changeProbe(unsigned channel, unsigned index) {
    if (probe_[channel] == index) return;
    probe_[channel] = uint8_t(index);
    ++decoderRevision_;
    baudStatus_ = BaudStatus::Idle;
}

bool Scope::configureChannel(unsigned channel, const ChannelSettings &settings) {
    if (captureSettingsBusy() || channel >= channels() || settings.halfDivisions < -12 || settings.halfDivisions > 12) return false;
    const auto *range = std::find(std::begin(Volts), std::end(Volts), int(settings.millivolts));
    const auto *probe = std::find(std::begin(ProbeRatios), std::end(ProbeRatios), int(settings.probe));
    if (range == std::end(Volts) || probe == std::end(ProbeRatios) || !changeChannelEnabled(channel, settings.enabled))
        return false;
    changeChannelCoupling(channel, settings.ac);
    changeProbe(channel, unsigned(probe - ProbeRatios));
    gain_[channel] = int(range - Volts);
    if (offset_[channel] != settings.halfDivisions) beginHeldView();
    offset_[channel] = settings.halfDivisions;
    if (!channelMenu_ && selectedChannel_ < 2 && !(adjustableChannels() & (1u << selectedChannel_)))
        selectedChannel_ = adjustableChannels() == 2;
    ++layoutRevision_;
    ++revision_;
    return true;
}

void Scope::bindAnalogCalibration(const FactoryCalibration &factory, const ScopePwmProfile &pwm) {
    analogFactory_ = &factory;
    analogPwm_ = &pwm;
    if (!interleaveOffsets_.matches(factory)) interleaveOffsets_ = {};
    if (!interleaveMatch_.matches(factory)) { interleaveMatch_ = {}; interleaveSkewQ15_ = 0; }
    storage_.firProfiles.retain(factory);
    for (unsigned ch = 0; ch < FactoryCalibration::Channels; ++ch)
        if (!validAnalogPosition(ch, analogPosition_[ch])) analogPosition_[ch] = FactoryCalibration::CenterPosition;
}

bool Scope::validAnalogPosition(unsigned channel, unsigned position) const {
    using Cal = FactoryCalibration;
    if (position == Cal::CenterPosition) return true;
    if (position > Cal::MaximumPosition || !analogFactory_ || !analogFactory_->acquisitionGain(channel)) return false;
    // Position stays set when the user changes range. Check every range before applying it.
    for (unsigned range = 0; range < Cal::Ranges; ++range) {
        uint16_t compare;
        if (!analogPwm_->compareAt(channel, range, position, *analogFactory_, compare)) return false;
    }
    return true;
}

bool Scope::configureAnalogPosition(unsigned channel, unsigned position) {
    if (captureSettingsBusy() || channel >= channels()) return false;
    if (position == analogPosition_[channel]) return true;
    if (!validAnalogPosition(channel, position)) return false;
    analogPosition_[channel] = uint8_t(position);
    ++revision_;
    ++layoutRevision_;
    return true;
}

unsigned Scope::acquisitionAnalogPosition(unsigned channel) const {
    return autoSetup_ == AutoSetup::Searching || sweepOwnsCapture_ ? FactoryCalibration::CenterPosition : analogPosition(channel);
}

bool Scope::selectScreen(bool active) {
    if (active == active_) return true;
    if (!active) {
        if (sweepRunning() || exportStatus_ == ExportStatus::Requested || exportStatus_ == ExportStatus::Sending ||
            exportStatus_ == ExportStatus::Finalizing || !captureBrowser_.close()) return false;
        if (autoSetup_ == AutoSetup::Searching) setAutoSetup(AutoSetup::Cancelled);
        if (recordOverview_) leaveRecordOverview();
        openPanel(PanelPage::None);
        generatorSweep_ = false;
        leaveZoom();
        spectrumRangeEditing_ = false;
        measurementMenu_ = triggerMenu_ = cursorMenu_ = channelMenu_ = acquisitionMenu_ = probeMenu_ = false;
        analyzeToolsMenu_ = false;
        faceLayoutSetup_ = interleaveMatchMenu_ = interleaveProfilesMenu_ = false;
        editingPlotColors_ = false;
        interleaveVerify_ = InterleaveVerify::Off;
        counterMenu_ = decoderView_ = decoderSettings_ = decoderDetail_ = transferPanel_ = sweepPage_ = sweepResultsPage_ = false;
        setExportStatus(ExportStatus::Idle);
    }
    active_ = active;
    cancelForce();
    ++layoutRevision_;
    ++revision_;
    return true;
}

const char *Scope::extraHistoryLabel() const {
    constexpr const char *Labels[]{"UP TO 0%", "UP TO +25%", "UP TO +50%", "UP TO +100%", "UP TO +200%"};
    static_assert(std::size(Labels) == std::size(ScopePreferences::ExtraHistoryPercent));
    return Labels[extraHistory_];
}

void Scope::stepRecordDepth(int direction) {
    if (captureSettingsBusy()) return;
    const auto maximum = maximumDepthIndex(maximumRecordDepth());
    const int current = autoRecordDepth() ? -1 : int(std::min<unsigned>(depthIndex_, maximum));
    const int next = std::clamp(current + direction, -1, int(maximum));
    if (next == current) return;
    changeRecordDepth(next < 0 ? ScopePreferences::AutoDepth : unsigned(next));
    ++layoutRevision_;
    ++revision_;
}

bool Scope::configureAutoRecordDepth(unsigned historyIndex) {
    if (captureSettingsBusy() || historyIndex >= std::size(ScopePreferences::ExtraHistoryPercent)) return false;
    if (autoRecordDepth() && historyIndex == extraHistory_) return true;
    extraHistory_ = uint8_t(historyIndex);
    changeRecordDepth(ScopePreferences::AutoDepth);
    ++layoutRevision_;
    ++revision_;
    return true;
}

unsigned Scope::nextTraceChannel() const {
    return nextControlChannel(Control::Scale);
}

unsigned Scope::nextControlChannel(Control control) const {
    if (control == Control::Trigger)
        return enabledChannels() == 3 ? triggerChannel_ ^ 1u : triggerChannel_;
    const unsigned choices = adjustableChannels() | (showsMath() ? 1u << MathTrace : 0u);
    for (unsigned step = 1; step <= MathTrace; ++step) {
        const unsigned ch = (selectedChannel_ + step) % (MathTrace + 1);
        if (choices & (1u << ch)) return ch;
    }
    return selectedChannel_;
}

unsigned Scope::acquisitionRowCount() const {
    switch (acquisitionPage_) {
    case AcquisitionPage::Capture: return (burstAvailable() ? 5 : 3) + unsigned(autoRecordDepth());
    case AcquisitionPage::Controls: return 5;
    case AcquisitionPage::Files: return 1;
    }
    return 1;
}

unsigned Scope::acquisitionSelection() const {
    if (acquisitionPage_ == AcquisitionPage::Files) return 0;
    const auto index = acquisitionPage_ == AcquisitionPage::Capture ? acquisitionCaptureRow_ : acquisitionControlsRow_;
    return std::min<unsigned>(index, acquisitionRowCount() - 1);
}

unsigned Scope::acquisitionRow(unsigned index) const {
    const auto format = captureFormatRow();
    if (acquisitionPage_ == AcquisitionPage::Files) return format;
    if (acquisitionPage_ == AcquisitionPage::Controls) {
        const unsigned rows[]{1, format + 1, panDirectionRow(), triggerAnchorRow(), acquisitionLayoutRow()};
        return rows[index];
    }
    if (index == 0) return 0;
    if (autoRecordDepth()) {
        if (index == 1) return ExtraHistoryRow;
        --index;
    }
    if (index == 1) return 2;
    if (burstAvailable() && index < 4) return BurstRateRow + index - 2;
    return format + 3;
}

void Scope::key(Key key, unsigned repeats, uint32_t now) {
    if (impedanceMode_) return impedanceKey(key);
    if (captureBrowser_.active()) {
        if (captureBrowser_.key(key)) { ++layoutRevision_; ++revision_; }
        return;
    }
    if (key == Key::Range) {
        rangeKey(false);
        return;
    }
    if (probeMenu_ && key != Key::Hold) {
        switch (key) {
        case Key::Up: case Key::Left:
            if (!probeChoice_) return;
            --probeChoice_;
            break;
        case Key::Down: case Key::Right:
            if (probeChoice_ + 1u >= probeChoices()) return;
            ++probeChoice_;
            break;
        case Key::F1: case Key::Menu:
            changeProbe(probeChannel_, probeChoice_);
            probeMenu_ = false;
            break;
        case Key::F4: case Key::Mode: probeMenu_ = false; break;
        default: return;
        }
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (recordOverview_) {
        if (key == Key::Left || key == Key::Right) {
            const int step = int((count_ + 15) / 16);
            const auto next = unsigned(std::clamp(int(overviewSample_) + (key == Key::Right ? step : -step), 0, int(count_ - 1)));
            if (next != overviewSample_) { overviewSample_ = next; ++revision_; }
            return;
        }
        if (key == Key::Down || key == Key::Power) return;
        leaveRecordOverview();
        if (key == Key::Up || key == Key::F4 || key == Key::Menu) {
            ++layoutRevision_;
            ++revision_;
            return;
        }
    }
    if (autoSetup_ == AutoSetup::Searching) {
        setAutoSetup(AutoSetup::Cancelled);
        if (key == Key::Hold && !running_) return;
    }
    if (transferPanel_) {
        transferKey(key);
        return;
    }
    if (decoderView_ && key != Key::Hold) {
        decoderKey(key);
        return;
    }
    if (counterMenu_ && key != Key::Hold) {
        counterKey(key);
        return;
    }
    if (faceLayoutSetup_) {
        if (key == Key::F4 || key == Key::Menu || key == Key::Mode) faceLayoutSetup_ = false;
        else if (key == Key::F1) faceLayoutRow_ = faceLayoutOrder_ = 0;
        else if (key == Key::F2) swapChannels_ = !swapChannels_;
        else if (key == Key::F3) {
            using Mode = ScopePreferences::Persistence;
            persistence_ = Mode((unsigned(persistence_) + 1) % unsigned(Mode::Count));
            ++persistenceRevision_;
        } else if (key == Key::Power) {
            ++persistenceRevision_;
            ++peakHoldRevision_;
            ++traceAverageRevision_;
            if (reference_.count) clearReference();
        } else if (key == Key::Up && faceLayoutRow_) --faceLayoutRow_;
        else if (key == Key::Down && faceLayoutRow_ + 1 < ScopePreferences::SoftKeys) ++faceLayoutRow_;
        else if (key == Key::Left || key == Key::Right) {
            const int target = int(faceLayoutRow_) + (key == Key::Left ? -1 : 1);
            if (target < 0 || target >= ScopePreferences::SoftKeys) return;
            faceLayoutOrder_ = faceLayoutOrder_ ? 0 : 2;
            faceLayoutRow_ = uint8_t(target);
        } else return;
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (interleaveProfilesMenu_) {
        if (key == Key::F4 || key == Key::Menu || key == Key::Mode) {
            if (interleaveProfileConfirm_) interleaveProfileConfirm_ = false;
            else interleaveProfilesMenu_ = false;
        } else if (key == Key::F3 && interleaveProfile(interleaveProfileRow_).any() &&
                   !captureSettingsBusy() && interleaveCalibration_ != InterleaveCalibration::Running) {
            if (interleaveProfileConfirm_) {
                const auto &entry = interleaveProfile(interleaveProfileRow_);
                const bool active = interleaveFir() == &entry.filter;
                storage_.firProfiles.remove(entry.setup, entry.burst);
                interleaveProfileConfirm_ = false;
                if (interleaveVerifyIssue_ == InterleaveVerifyIssue::Full) interleaveVerifyIssue_ = InterleaveVerifyIssue::None;
                if (active) {
                    cancelForce();
                    restartAdcStream();
                    ++triggerRevision_;
                }
            } else interleaveProfileConfirm_ = true;
        } else if (!interleaveProfileConfirm_ && (key == Key::Up || key == Key::Down)) {
            const auto next = uint8_t(std::clamp(int(interleaveProfileRow_) + (key == Key::Down ? 1 : -1),
                                                 0, int(InterleaveFirProfiles::Capacity) - 1));
            if (next == interleaveProfileRow_) return;
            interleaveProfileRow_ = next;
        } else return;
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (interleaveMatchMenu_) {
        if (key == Key::F4 || key == Key::Menu || key == Key::Mode) {
            interleaveMatchMenu_ = false;
        } else if (key == Key::F2 && interleaveProfilesAvailable()) {
            interleaveProfilesMenu_ = true;
            interleaveProfileConfirm_ = false;
            interleaveProfileRow_ = 0;
        } else if (key == Key::F3 && interleaveVerify_ == InterleaveVerify::Save) {
            if (installTrainedInterleaveFir()) interleaveVerify_ = InterleaveVerify::Passed;
        } else if (key == Key::F3 && interleaveVerify_ == InterleaveVerify::Off && heldInterleaveTrainingAvailable()) {
            interleaveVerify_ = InterleaveVerify::Training;
            interleaveVerifySetup_ = {};
            interleaveVerifyIssue_ = InterleaveVerifyIssue::None;
            interleaveVerifyIndex_ = 0;
            interleaveVerifyDeteriorated_ = false;
            interleaveTone_ = {};
            storage_.firTrainer.reset();
        } else if (key == Key::F1 && interleaveVerify_ == InterleaveVerify::Off && interleaveMatchEditable() && interleaveFir()) {
            configureInterleaveFir({});
            return;
        } else if (key == Key::F1 && (heldInterleaveFitAvailable() || interleaveVerify_ != InterleaveVerify::Off)) {
            interleaveVerify_ = interleaveVerify_ == InterleaveVerify::Off ? InterleaveVerify::Before : InterleaveVerify::Off;
            interleaveVerifySetup_ = {};
            interleaveVerifyIssue_ = InterleaveVerifyIssue::None;
            interleaveVerifyIndex_ = 0;
            interleaveVerifyDeteriorated_ = false;
            interleaveTone_ = {};
        } else if (key == Key::F2 && (interleaveVerify_ == InterleaveVerify::Before || interleaveVerify_ == InterleaveVerify::After ||
                                     interleaveVerify_ == InterleaveVerify::Training || interleaveVerify_ == InterleaveVerify::Preview)) {
            if (interleaveTone_.state() == InterleaveTone::State::Measuring) return;
            if (!heldInterleave().gainPpm) return;
            interleaveTone_ = {};
            beginInterleaveVerifyTone();
        } else if (interleaveVerify_ == InterleaveVerify::Off && heldInterleaveToneAvailable() && (key == Key::Left || key == Key::Right)) {
            const int next = std::clamp(int(interleaveToneIndex_) + (key == Key::Right ? 1 : -1),
                                        0, int(std::size(InterleaveTonesMHz)) - 1);
            if (next == interleaveToneIndex_) return;
            interleaveToneIndex_ = uint8_t(next);
            interleaveTone_ = {};
        } else if (key == Key::F2 && interleaveVerify_ == InterleaveVerify::Off && heldInterleaveToneAvailable()) {
            if (interleaveTone_.state() == InterleaveTone::State::Measuring) return;
            interleaveToneRecord_ = recordRevision_;
            interleaveTone_.begin(recordPeriod_, interleaveToneMHz() * 1000000u, recordInterleaveHighFirst_);
        } else if (key == Key::Up || key == Key::Down) {
            interleaveSkewSelected_ = key == Key::Down;
        } else if ((key == Key::Left || key == Key::Right || key == Key::F3) && interleaveMatchEditable()) {
            const int direction = key == Key::Left ? -1 : 1;
            if (interleaveSkewSelected_) {
                const int current = interleaveSkew().picoseconds;
                const int limit = InterleaveMatchPreferences::skewLimitPs(acquisitionPeriod());
                const int next = key == Key::F3 ? 0 : std::clamp(current + direction * 25, -limit, limit);
                if (next != current) configureInterleaveSkew(next);
            } else {
                const int current = int(interleaveGainPpm());
                const int next = key == Key::F3 ? int(InterleaveUnityPpm) : std::clamp(current + direction * 1000, 800000, 1200000);
                if (next != current) configureInterleaveGain(unsigned(next),
                    current == int(InterleaveUnityPpm) ? 0 : interleaveMatch_.gainZeroQ8);
            }
            return;
        } else return;
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (acquisitionMenu_ && key != Key::Hold) {
        const auto row = acquisitionRow();
        const bool files = acquisitionPage_ == AcquisitionPage::Files;
        const bool exportBusy = exportStatus_ == ExportStatus::Requested || exportStatus_ == ExportStatus::Sending ||
                                exportStatus_ == ExportStatus::Finalizing;
        if (key == Key::F4 || key == Key::Mode) {
            if (files) acquisitionPage_ = acquisitionFilesReturn_;
            else {
                acquisitionMenu_ = false;
                measurementMenu_ = true;
            }
            if (!remoteDecoderExport_) exportStatus_ = ExportStatus::Idle;
        } else if (files) {
            if (key == Key::F1 || key == Key::F2) {
                toggleExport(ExportKind::Waveform, key == Key::F2);
                return;
            }
            if (key == Key::Power) {
                toggleExport(ExportKind::WaveformRaw, true);
                return;
            }
            if (key == Key::F3 && !exportBusy) {
                setExportStatus(ExportStatus::Idle);
                captureBrowser_.open();
            } else if (key == Key::Left || key == Key::Right) {
                gzipCaptures_ = key == Key::Right;
            } else return;
        } else if (key == Key::F1 || key == Key::F2 || key == Key::F3) {
            if (key == Key::F3) acquisitionFilesReturn_ = acquisitionPage_;
            const auto page = key == Key::F1 ? AcquisitionPage::Capture :
                              key == Key::F2 ? AcquisitionPage::Controls : AcquisitionPage::Files;
            if (page == acquisitionPage_) return;
            acquisitionPage_ = page;
        } else if (key == Key::Menu) {
            if (burstRateRowSelected() && fastAdcRepairAvailable()) {
                configureFastAdcRepair(!fastAdcRepairEnabled_);
                return;
            }
            if (interleaveRowSelected()) {
                interleaveMatchMenu_ = true;
                interleaveSkewSelected_ = false;
                interleaveTone_ = {};
                interleaveVerifyIssue_ = InterleaveVerifyIssue::None;
            } else if (row == acquisitionLayoutRow()) {
                faceLayoutSetup_ = true;
                faceLayoutRow_ = 0;
            } else return;
        } else if (key == Key::Power) {
            if (burstRateRowSelected()) configureBurstOverlap(!burstOverlapEnabled_);
            else if (interleaveRowSelected()) {
                if (interleaveCalibration_ == InterleaveCalibration::Running) cancelInterleaveCalibration();
                else startInterleaveCalibration(now);
            }
            return;
        } else if (key == Key::Up || key == Key::Down) {
            const auto current = acquisitionSelection();
            const auto next = unsigned(std::clamp(int(current) + (key == Key::Down ? 1 : -1), 0,
                                                  int(acquisitionRowCount()) - 1));
            if (current == next) return;
            auto &selection = acquisitionPage_ == AcquisitionPage::Capture ? acquisitionCaptureRow_ : acquisitionControlsRow_;
            selection = uint8_t(next);
        } else if ((key != Key::Left && key != Key::Right) || row == acquisitionLayoutRow()) {
            return;
        } else if (row == triggerAnchorRow()) {
            const bool lock = key == Key::Left;
            if (lockTrigger_ == lock) return;
            pinTimeCursors();
            lockTrigger_ = lock;
            centeredTriggerView_ = false;
        } else if (row == panDirectionRow()) {
            const bool reverse = key == Key::Right;
            if (reversePan_ == reverse) return;
            reversePan_ = reverse;
        } else if (row == captureFormatRow() + 3) {
            configureRecordRate(key == Key::Right);
            return;
        } else if (row == captureFormatRow() + 1) {
            resetZoomOnly_ = key == Key::Right;
        } else if (interleaveRowSelected()) {
            const auto next = InterleaveMode(std::clamp(int(interleaveMode_) + (key == Key::Right ? 1 : -1),
                                                        int(InterleaveMode::Off), int(InterleaveMode::Auto)));
            configureInterleave(next);
            return;
        } else if (burstRateRowSelected()) {
            const auto next = BurstRate(std::clamp(int(burstRate_) + (key == Key::Right ? 1 : -1),
                                                   int(BurstRate::Off), int(burstMenuMaximum())));
            configureBurstRate(next);
            return;
        } else if (row == 2) {
            const int next = std::clamp(int(traceAverageIndex_) + (key == Key::Right ? 1 : -1), 0, 3);
            if (next == traceAverageIndex_) return;
            traceAverageIndex_ = uint8_t(next);
            ++traceAverageRevision_;
        } else if (row == 1) {
            classicAuto_ = key == Key::Right;
        } else if (row == ExtraHistoryRow) {
            const int last = int(std::size(ScopePreferences::ExtraHistoryPercent)) - 1;
            configureAutoRecordDepth(unsigned(std::clamp(int(extraHistory_) + (key == Key::Right ? 1 : -1), 0, last)));
            return;
        } else {
            stepRecordDepth(key == Key::Right ? 1 : -1);
            return;
        }
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (channelMenu_ && key != Key::Hold) {
        blockedChannelToggle_ = false;
        const bool back = key == Key::F4 || key == Key::Mode;
        const bool select = key == Key::Menu;
        const bool edit = key == Key::Left || key == Key::Right;
        const bool browse = key == Key::Up || key == Key::Down;
        const int direction = key == Key::Right || key == Key::Down ? 1 : -1;
        if (channelDensityEdit_) {
            using Density = ScopePreferences::Density;
            auto &mode = density_[selectedChannel_];
            auto &color = densityColor_[selectedChannel_];
            if (back) channelDensityEdit_ = false;
            else if (browse) {
                const int last = mode == Density::Mono ? 1 : 0;
                channelEditRow_ = uint8_t(std::clamp(int(channelEditRow_) + direction, 0, last));
            } else if (edit) {
                if (channelEditRow_ == 0)
                    mode = Density(std::clamp(int(mode) + direction, 0, int(Density::Count) - 1));
                else
                    color = uint8_t(std::clamp(int(color) + direction, 0, int(ScopePreferences::DensityColors) - 1));
            } else return;
        } else if (channelAnalogEdit_) {
            if (back) channelAnalogEdit_ = blockedAnalogPosition_ = false;
            else if (browse) {
                channelEditRow_ = uint8_t(std::clamp(int(channelEditRow_) + direction, 0, 2));
                blockedAnalogPosition_ = false;
            } else if (channelEditRow_ == 1 && (edit || select)) {
                coarseAnalogStep_ = select ? !coarseAnalogStep_ : direction > 0;
            } else if ((channelEditRow_ == 0 && edit) || (channelEditRow_ == 2 && select)) {
                using Cal = FactoryCalibration;
                const int steps = coarseAnalogStep_ ? 10 : 1;
                const int position = select ? Cal::CenterPosition
                                            : int(analogPosition(selectedChannel_)) - steps * direction;
                blockedAnalogPosition_ = !configureAnalogPosition(
                    selectedChannel_, unsigned(std::clamp(position, 0, int(Cal::MaximumPosition))));
            } else return;
        } else if (back) {
            channelMenu_ = false;
            if (!(adjustableChannels() & (1u << selectedChannel_))) selectedChannel_ = adjustableChannels() == 2;
        } else if (browse) {
            channelSetting_ = ChannelSetting(std::clamp(int(channelSetting_) + direction, 0, int(channelSettingsCount()) - 1));
        } else if (edit || select) {
            const bool right = key == Key::Right;
            const auto channel = selectedChannel_;
            switch (channelSetting_) {
            case ChannelSetting::Enable:
                blockedChannelToggle_ = !changeChannelEnabled(channel, select ? !(enabledChannels() & (1u << channel)) : right);
                break;
            case ChannelSetting::Coupling:
                changeChannelCoupling(channel, select ? !ac_[channel] : right);
                break;
            case ChannelSetting::Probe: {
                const int last = int(std::size(ProbeRatios)) - 1;
                const int next = select ? (int(probe_[channel]) + 1) % (last + 1)
                                        : std::clamp(int(probe_[channel]) + direction, 0, last);
                changeProbe(channel, unsigned(next));
                break;
            }
            case ChannelSetting::Polarity:
                inverted_[channel] = select ? !inverted_[channel] : right;
                break;
            case ChannelSetting::Density:
                if (!select) return;
                channelDensityEdit_ = true;
                channelEditRow_ = 0;
                break;
            case ChannelSetting::Offset:
                if (!select) return;
                channelAnalogEdit_ = true;
                blockedAnalogPosition_ = coarseAnalogStep_ = false;
                channelEditRow_ = 0;
                break;
            case ChannelSetting::SwitchChannel:
                if (!select) return;
                selectedChannel_ ^= 1;
                break;
            }
        } else return;
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (cursorMenu_) {
        if (spectrum()) {
            switch (key) {
            case Key::Left:
            case Key::Right:
                spectrumCursorMode_ = CursorMode((unsigned(spectrumCursorMode_) + (key == Key::Right ? 1 : 3)) % 4);
                spectrumCursor_ = spectrumCursorMode_ == CursorMode::Level ? 2 : 0;
                break;
            case Key::F2:
                if (spectrumCursorMode_ != CursorMode::Both) return;
                spectrumCursor_ ^= 2;
                break;
            case Key::Menu: measurementMenu_ = true; [[fallthrough]];
            case Key::F4:
            case Key::Mode: cursorMenu_ = false; break;
            default: return;
            }
            ++revision_;
            ++layoutRevision_;
            return;
        }
        switch (key) {
        case Key::F1: if (!levelCursors() || displayedChannels() != 3) return; cursors_.channel ^= 1; break;
        case Key::Left:
        case Key::Right:
            cursors_.mode = CursorMode((unsigned(cursors_.mode) + (key == Key::Right ? 1 : 3)) % 4);
            selectedCursor_ = cursors_.mode == CursorMode::Level ? 2 : 0;
            if (!timeCursors()) cursorsPinned_ = false;
            if (cursors_.mode == CursorMode::Off && control_ == Control::Cursor) control_ = Control::Scale;
            break;
        case Key::Menu: cursorMenu_ = false; measurementMenu_ = true; break;
        case Key::F4:
        case Key::Mode:
            cursorMenu_ = false;
            control_ = cursors_.mode == CursorMode::Off ? Control::Scale : Control::Cursor;
            break;
        default: return;
        }
        ++revision_;
        ++layoutRevision_;
        return;
    }
    if (plotColorMenu()) {
        switch (key) {
        case Key::Up:
        case Key::Down:
            selectedPlotColor_ = PlotColor(std::clamp(int(selectedPlotColor_) + (key == Key::Up ? -1 : 1),
                                                      0, int(PlotColor::Count) - 1));
            break;
        case Key::Left:
        case Key::Right: {
            const auto value = plotColor(selectedPlotColor_);
            constexpr unsigned shifts[] = {11, 5, 0}, masks[] = {31, 63, 31};
            const auto shift = shifts[plotColorComponent_], mask = masks[plotColorComponent_];
            const int old = (value >> shift) & mask;
            const int step = (key == Key::Right ? 1 : -1) * (repeats >= 5 ? 4 : 1);
            const unsigned next = unsigned(std::clamp(old + step, 0, int(mask)));
            if (next == unsigned(old)) return;
            plotOverrides_.set(selectedPlotColor_, uint16_t((value & ~(mask << shift)) | (next << shift)));
            break;
        }
        case Key::F1: plotColorComponent_ = uint8_t((plotColorComponent_ + 1) % 3); break;
        case Key::F2: plotOverrides_.reset(selectedPlotColor_); break;
        case Key::F3: plotOverrides_ = {}; break;
        case Key::F4:
        case Key::Mode:
        case Key::Menu: editingPlotColors_ = false; break;
        default: return;
        }
        ++revision_;
        ++layoutRevision_;
        return;
    }
    if (measurementMenu_) {
        if (analyzeToolsMenu_ && key != Key::F1 && key != Key::F2 && key != Key::F3 &&
            key != Key::F4 && key != Key::Mode) return;
        switch (key) {
        case Key::F1:
            if (analyzeToolsMenu_ || analyzeRow_ == ViewRow) {
                counterMenu_ = true;
                measurementMenu_ = false;
                break;
            }
            if (analyzeRow_ == PlotColorsRow) {
                hiddenPlotLabels_ ^= ScopePreferences::HideZero;
                break;
            }
            if (analyzeRow_ == GridBrightnessRow) {
                using Style = ScopePreferences::GridStyle;
                gridStyle_ = Style((unsigned(gridStyle_) + 1) % unsigned(Style::Count));
                break;
            }
            if (analyzeRow_ == TraceBrightnessRow) {
                if (displayedChannels() != 3) return;
                measurementChannel_ ^= 1;
                break;
            }
            if (analyzeRow_ >= SpectrumRow) return;
            if (analyzeRow_ == WaveformRow)
                traceInterpolation_ = TraceInterpolation((unsigned(traceInterpolation_) + 1) % unsigned(TraceInterpolation::Count));
            else if (analyzeRow_ == ReferenceRow) {
                if (displayedChannels() != 3) return;
                referenceSource_ ^= 1;
            } else if (displayedChannels() == 3) measurementChannel_ ^= 1;
            break;
        case Key::F2:
            if (analyzeToolsMenu_ || analyzeRow_ == ViewRow) {
                acquisitionPage_ = AcquisitionPage::Capture;
                acquisitionMenu_ = true;
                measurementMenu_ = false;
            } else if (analyzeMeasurementsPage()) {
                analyzeToolsMenu_ = true;
            } else if (analyzeRow_ == ReferenceRow) {
                if (!saveReference()) return;
            } else if (analyzeRow_ == PlotColorsRow) {
                editingPlotColors_ = true;
            } else if (analyzeRow_ == WaveformRow)
                traceStyle_ = TraceStyle((unsigned(traceStyle_) + 1) % unsigned(TraceStyle::Count));
            else if (analyzeRow_ == GridBrightnessRow || analyzeRow_ == TraceBrightnessRow) {
                auto &brightness = analyzeRow_ == GridBrightnessRow ? gridBrightness_ : traceBrightness_[measurementChannel()];
                if (brightness == 100) return;
                brightness = 100;
            }
            else if (analyzeRow_ == SpectrumRow) fft_.removeDc = !fft_.removeDc;
            else if (analyzeRow_ == MathRow && math_.mode != Math::Off) math_.removeDc = !math_.removeDc;
            else readouts_.visible = !readouts_.visible;
            break;
        case Key::F3:
            if (analyzeToolsMenu_ || analyzeRow_ == ViewRow) {
                decoderView_ = true;
                decoderSettings_ = decoderDetail_ = measurementMenu_ = false;
                break;
            }
            if (analyzeRow_ == TraceBrightnessRow) {
                using Reduction = ScopePreferences::Reduction;
                traceReduction_ = Reduction((unsigned(traceReduction_) + 1) % unsigned(Reduction::Count));
                break;
            }
            if (analyzeRow_ == PlotColorsRow) {
                hiddenPlotLabels_ ^= ScopePreferences::HideTrigger;
                break;
            }
            if (spectrum() && analyzeRow_ == SpectrumRow) {
                measurementMenu_ = false;
                cursorMenu_ = true;
                break;
            }
            if (analyzeRow_ >= SpectrumRow) return;
            if (analyzeRow_ == WaveformRow) {
                configureWaveformAa(!waveformAa_);
                return;
            }
            if (analyzeRow_ == ReferenceRow) {
                if (!reference_.count) return;
                clearReference();
                break;
            }
            if (!timeView()) return;
            measurementMenu_ = false;
            cursorMenu_ = true;
            break;
        case Key::Power:
            if (analyzeRow_ == PlotColorsRow) {
                hiddenPlotLabels_ ^= ScopePreferences::HideScale;
                break;
            }
            if (analyzeRow_ == WaveformRow) {
                peakHold_ = !peakHold_;
                ++peakHoldRevision_;
                break;
            }
            if (analyzeRow_ < MeasurementSlots) {
                if (!timeView()) return;
                measurementViewport_ = !measurementViewport_;
                break;
            }
            if (analyzeRow_ != ViewRow) return;
            measurementMenu_ = false;
            transferPanel_ = true;
            sweepPage_ = sweepResultsPage_ = false;
            prepareTransfer();
            break;
        case Key::Hold:
            if (triggerMode_ != TriggerMode::Single) return;
            changeRunning(true);
            break;
        case Key::F4:
        case Key::Mode:
            if (analyzeToolsMenu_) analyzeToolsMenu_ = false;
            else measurementMenu_ = false;
            break;
        case Key::Up:
        case Key::Down:
            analyzeRow_ = unsigned(std::clamp(int(analyzeRow_) + (key == Key::Down ? 1 : -1),
                                              0, int(PlotColorsRow)));
            break;
        case Key::Left:
        case Key::Right: {
            if (analyzeRow_ == MeasurementFooterRow) {
                const bool visible = key == Key::Right;
                if (readouts_.visible == visible) return;
                readouts_.visible = visible;
                break;
            }
            if (analyzeRow_ == PlotColorsRow) {
                using Colors = ScopePreferences::PlotColors;
                const auto next = Colors(std::clamp(int(plotColors_) + (key == Key::Right ? 1 : -1), 0, int(Colors::Count) - 1));
                if (next == plotColors_) return;
                plotColors_ = next;
                break;
            }
            if (analyzeRow_ >= GridBrightnessRow) {
                const bool trace = analyzeRow_ == TraceBrightnessRow;
                auto &brightness = trace ? traceBrightness_[measurementChannel()] : gridBrightness_;
                const int percent = std::clamp(int(brightness) + (key == Key::Right ? 10 : -10), trace ? 10 : 0, 100);
                if (percent == brightness) return;
                brightness = uint8_t(percent);
                break;
            }
            if (analyzeRow_ == SpectrumRow) {
                const bool fullRate = key == Key::Right;
                if (fft_.fullRate == fullRate) return;
                fft_.fullRate = fullRate;
                break;
            }
            if (analyzeRow_ == ReferenceRow) {
                const bool visible = key == Key::Right;
                if (!reference_.count || visible == referenceVisible_) return;
                referenceVisible_ = visible;
                break;
            }
            if (analyzeRow_ == ViewRow) {
                constexpr unsigned count = unsigned(View::Count);
                const unsigned direction = key == Key::Right ? 1 : count - 1;
                auto next = View((unsigned(view_) + direction) % count);
                if (next == View::XY && enabledChannels() != 3) next = View((unsigned(next) + direction) % count);
                view_ = next;
                spectrumRangeEditing_ = false;
                if (!timeView()) {
                    leaveZoom();
                    if (control_ == Control::Cursor) control_ = Control::Scale;
                }
                if (!timeView() && selectedChannel_ == MathTrace) selectedChannel_ = firstDisplayedChannel();
                break;
            }
            if (analyzeRow_ == MathRow) {
                math_.mode = Math((unsigned(math_.mode) + (key == Key::Right ? 1 : 2)) % 3);
                if (!showsMath() && selectedChannel_ == MathTrace) selectedChannel_ = 0;
                break;
            }
            if (analyzeRow_ == RollRow) {
                configureRoll(key == Key::Right);
                return;
            }
            if (analyzeRow_ == WaveformRow) {
                configureWaveformAa(key == Key::Right);
                return;
            }
            auto &m = readouts_.slots[measurementChannel()][analyzeRow_];
            constexpr int Count = int(Measurement::Count);
            m = Measurement((int(m) + (key == Key::Right ? 1 : -1) + Count) % Count);
            readouts_.secondPage = analyzeRow_ >= 2 && extraReadings();
            break;
        }
        default: return;
        }
        ++revision_;
        ++layoutRevision_;
        return;
    }
    if (triggerMenu_) {
        if (key == Key::Left || key == Key::Right)
            return updateTriggerField(triggerField(triggerMenuRow_), key == Key::Right ? 1 : -1, repeats);
        if (key == Key::Menu) {
            const auto field = triggerField(triggerMenuRow_);
            if (field == Field::Noise) return updateTriggerField(field, trigger_.reject ? -1 : 1);
            if (field == Field::Center || field == Field::Midpoint) return updateTriggerField(field, 1);
            return;
        }
        if (key == Key::F4 || key == Key::Mode) triggerMenu_ = false;
        else if (key == Key::Up || key == Key::Down) {
            const auto next = menuSelection(key, triggerMenuRow_, 0, triggerFieldCount());
            if (next == triggerMenuRow_) return;
            triggerMenuRow_ = next;
        } else return;
        ++revision_;
        ++layoutRevision_;
        return;
    }
    if (spectrum() && key != Key::Mode && key != Key::Hold && key != Key::Power) {
        switch (key) {
        case Key::Up:
        case Key::Down:
        case Key::Left:
        case Key::Right: {
            if (spectrumRangeEditing_) {
                const auto zoom = spectrumZoom_;
                const auto pan = spectrumPan_;
                if (key == Key::Up || key == Key::Down)
                    spectrumZoom_ = uint8_t(std::clamp(int(zoom) + (key == Key::Up ? 1 : -1), 0, SpectrumMaxZoom));
                const int span = SpectrumRangeUnits >> spectrumZoom_;
                const int shift = key == Key::Right ? span / 4 : key == Key::Left ? -span / 4 : 0;
                spectrumPan_ = uint8_t(std::clamp(int(pan) + shift, 0, SpectrumRangeUnits - span));
                if (spectrumZoom_ != zoom || spectrumPan_ != pan) {
                    ++revision_;
                    ++layoutRevision_;
                }
                return;
            }
            if (spectrumCursorMode_ == CursorMode::Off) return;
            const bool level = spectrumCursor_ >= 2;
            const bool vertical = key == Key::Up || key == Key::Down;
            const bool forward = key == Key::Right || key == Key::Down;
            if (vertical != level) {
                const auto next = (spectrumCursor_ & 2u) + unsigned(forward);
                if (next != spectrumCursor_) { spectrumCursor_ = next; ++revision_; }
                return;
            }
            auto &position = spectrumCursors_[spectrumCursor_];
            const auto next = std::clamp(position + (forward ? 1 : -1) * cursorStep(repeats), 0, level ? PlotRows : PlotColumns - 1);
            if (next != position) { position = next; ++revision_; }
            return;
        }
        case Key::F1:
            if (!pairedRecord()) return;
            fft_.channel ^= 1;
            break;
        case Key::F2:
            if (spectrumRangeEditing_) spectrumRangeEditing_ = false;
            else fft_.window = SpectrumWindow((unsigned(fft_.window) + 1) % 4);
            break;
        case Key::F3:
            fft_.linear = !fft_.linear;
            break;
        case Key::Menu:
            if (spectrumCursorMode_ == CursorMode::Both) {
                spectrumCursor_ ^= 2;
                ++revision_;
                return;
            }
            [[fallthrough]];
        case Key::F4:
            measurementMenu_ = true;
            break;
        default: return;
        }
        ++revision_;
        ++layoutRevision_;
        return;
    }
    if (control_ == Control::Cursor &&
        (key == Key::Up || key == Key::Down || key == Key::Left || key == Key::Right)) {
        moveCursor(key, repeats);
        return;
    }
    if (control_ == Control::Zoom && (key == Key::Up || key == Key::Down || key == Key::Left || key == Key::Right)) {
        if (!count_ || recordRolling_ || rolling()) return;
        const auto before = pan_;
        if (key == Key::Left || key == Key::Right) {
            movePan(key, repeats);
            if (pan_ == before) return;
        } else {
            using Viewport = ScopePreferences::Viewport;
            constexpr int MinimumZoomSamples = 11;
            const bool zoomIn = key == Key::Up;
            const int next = zoomIn ? (zoom_ == -2 ? 1 : zoom_ < 0 ? zoom_ / 2 : std::min(Viewport::MaximumZoom, zoom_ * 2)) :
                                      (zoom_ == 1 ? -2 : zoom_ > 1 ? zoom_ / 2 : std::max(-Viewport::MaximumZoomOut, zoom_ * 2));
            const int oldSpan = viewSamples(), oldCenter = viewStart(oldSpan) + oldSpan / 2;
            const int nextSpan = viewSamplesAtZoom(next);
            if (next != zoom_ && (zoomIn ? (next <= 1 || nextSpan >= MinimumZoomSamples) :
                                          (next >= 1 || (nextSpan > oldSpan && nextSpan <= int(count_))))) {
                beginHeldView();
                zoom_ = next;
                centerView(oldCenter);
            } else if (!zoomIn && zoom_ <= 1 && !running_ && count_ > Capacity && int(count_) > oldSpan) {
                beginHeldView();
                overviewSample_ = unsigned(std::clamp(oldCenter, 0, int(count_ - 1)));
                recordOverview_ = true;
            } else return;
        }
        ++layoutRevision_;
        ++revision_;
        return;
    }
    switch (key) {
    case Key::Mode: selectScreen(!active_); return;
    case Key::F4:
        if (control_ == Control::Zoom) leaveZoom();
        else measurementMenu_ = true;
        break;
    case Key::Power: {
        if (!readingPages()) return;
        readouts_.secondPage = !readouts_.secondPage;
        break;
    }
    case Key::F1:
        if (timeView() && control_ == Control::Cursor) {
            const unsigned first = timeCursors() ? 0 : 2, end = levelCursors() ? 4 : 2;
            selectedCursor_ = selectedCursor_ + 1 == end ? first : selectedCursor_ + 1;
            ++revision_;
            return;
        }
        [[fallthrough]];
    case Key::F2: {
        if (timeView()) {
            if (key == Key::F1) selectedChannel_ = nextTraceChannel();
            else {
                if (control_ == traceControl_)
                    traceControl_ = traceControl_ == Control::Scale ? Control::Position : Control::Scale;
                control_ = traceControl_;
            }
        } else {
            const auto next = key == Key::F1 ? Control::Scale : Control::Position;
            if (control_ == next) selectedChannel_ = nextControlChannel(next);
            control_ = next;
        }
        break;
    }
    case Key::F3:
        if (control_ == Control::Trigger) return updateTriggerField(Field::Source, 1);
        control_ = Control::Trigger;
        break;
    case Key::Menu: {
        const auto card = control_ == Control::Zoom ? zoomReturn_ : control_;
        if (card == Control::Cursor) measurementMenu_ = true;
        else if (card == Control::Trigger) triggerMenu_ = true;
        else if (selectedChannel_ == MathTrace) {
            analyzeRow_ = MathRow;
            measurementMenu_ = true;
        }
        else {
            channelMenu_ = true;
            channelDensityEdit_ = channelAnalogEdit_ = blockedAnalogPosition_ = false;
            channelSetting_ = ChannelSetting::Coupling;
        }
        break;
    }
    case Key::Hold:
        changeRunning(!running_);
        break;
    case Key::Up:
    case Key::Down: {
        const int step = key == Key::Up ? 1 : -1;
        if (control_ == Control::Scale) {
            const auto ch = selectedChannel_;
            if (ch == MathTrace) {
                beginHeldView();
                const bool calibrated = voltage(0);
                auto &gain = math_.gain[calibrated];
                const auto levels = calibrated ? MathOptions::VoltageScaleCount : MathOptions::CountScaleCount;
                gain = std::clamp(gain - step, 0, int(levels) - 1);
            } else if (voltage(ch)) gain_[ch] = std::clamp(gain_[ch] - step, 0, int(std::size(Volts)) - 1);
            else {
                beginHeldView();
                rawGain_[ch] = std::clamp(rawGain_[ch] - step, 0, int(std::size(Counts)) - 1);
            }
        } else if (control_ == Control::Position) {
            beginHeldView();
            const auto ch = selectedChannel_;
            auto &offset = ch == MathTrace ? math_.offset : offset_[ch];
            offset = std::clamp(offset + step, -12, 12);
        } else return updateTriggerField(decisionField(trigger_), inverted(triggerChannel_) ? -step : step, repeats);
        break;
    }
    case Key::Left:
    case Key::Right: {
        const int step = key == Key::Right ? 1 : -1;
        if (control_ == Control::Scale) {
            const int next = std::clamp(time_ + step, minimumTimeIndex(), int(std::size(TimeNs)) - 1);
            if (next == time_) return;
            changeTimebase(next);
        } else if (control_ == Control::Position) {
            const auto before = pan_;
            movePan(key, repeats);
            if (pan_ == before) return;
        } else return updateTriggerField(Field::Pretrigger, step, repeats);
        break;
    }
    default: return;
    }
    ++revision_;
    ++layoutRevision_;
}

void Scope::restartAdcStream() {
    // The old capture stays readable until streaming actually writes over it.
    if (adcWords_) progressSequence_ = adcStreamGeneration_;
    ++adcStreamGeneration_;
    write_ = historySize_ = sinceFrame_ = 0;
    if (autoSetup_ != AutoSetup::Searching) {
        if (borrowedRecord_ && rolling()) {
            const auto &view = borrowedRecord_->borrowed;
            if (view && view.head != storage_.record) {
                // Each Roll block replaces the displayed record. Leave the USB snapshot
                // in place until the new write head approaches its first sample.
                const auto origin = unsigned(view.head - storage_.history);
                const auto count = borrowedRecord_->count;
                write_ = storage_.advance(storage_.advance(origin, count), (origin + count) & 1u);
            }
        } else if (rawAdcValid_ && recordInHistory_ && count_ > MaximumDepth && !rolling()) {
            // Keep the ADC pair parity even and resume beside the held record.
            write_ = storage_.advance(storage_.advance(recordAdcOrigin_, count_), recordAdcOrigin_ & 1u);
        }
    }
    adcWords_ = rollSamples_ = 0;
    nextInput_ = 0;
    postRemaining_ = -1;
    streamPeriodNs_ = 0;
    streamPeriod_ = {};
    streamAutoDepth_ = 0;
    streamAutoDepthLimited_ = false;
    streamInterleaved_ = false;
    streamInterleaveShift_ = InterleaveOffsets::Missing;
    streamInterleaveGainPpm_ = InterleaveUnityPpm;
    streamInterleaveSkewPs_ = 0;
    streamInterleaveFir_ = 0;
    interleaveTailCount_ = interleaveBlockLag_ = 0;
    burstPeriod_ = {};
}

Scope::AcquisitionProgress Scope::acquisitionProgress() const {
    using Status = AcquisitionProgress::Status;
    if (!active_) return {};
    const auto sequence = adcWords_ ? adcStreamGeneration_ : progressSequence_;
    if (input_ == Input::Fault) return {0, sequence, Status::HardwareError, false};
    if (!acquiring()) return {0, sequence, count_ ? Status::Ok : Status::NoData, false};
    if (input_ != Input::Live || !adcWords_) return {0, sequence, Status::Busy, false};
    return {adcWords_, sequence, Status::Ok, true};
}

void Scope::clearRecord() {
    count_ = 0;
    recordOverview_ = false;
    const bool zoomFocused = control_ == Control::Zoom;
    leaveZoom();
    if (zoomFocused) ++layoutRevision_;
    centeredTriggerView_ = false;
    pendingAdc_ = false;
    rawAdcValid_ = false;
    savedRecordSamples_ = 0;
    recordCounters_[0] = recordCounters_[1] = {};
    demo_ = recordRolling_ = false;
    edgeIndex_ = -1;
    resetRecordEdits();
    ++recordRevision_;
}

void Scope::setAutoSetup(AutoSetup state) {
    cancelForce();
    if (autoSetup_ == AutoSetup::Searching || state == AutoSetup::Searching)
        counterReadings_[0] = counterReadings_[1] = {};
    autoSetup_ = state;
    autoClock_ = false;
    restartAdcStream();
    ++triggerRevision_;
    ++layoutRevision_;
    ++revision_;
}

void Scope::serviceAutoSetup(uint32_t now) {
    if (autoSetup_ == AutoSetup::Idle) return;
    if (!autoClock_) {
        autoAt_ = now;
        autoClock_ = true;
    }
    if (autoSetup_ == AutoSetup::Searching) {
        autoNow_ = now;
        if (now - autoAt_ >= 6500 || input_ == Input::Fault) setAutoSetup(AutoSetup::Timeout);
    } else if (now - autoAt_ >= 1800) {
        autoSetup_ = AutoSetup::Idle;
        ++layoutRevision_;
        ++revision_;
    }
}

bool Scope::applyAutoCounterHint() {
    if (autoCounter_ != AutoCounter::Waiting) return false;
    const auto reading = correctCounterClock(autoCounterHint_, counterPpm());
    if (autoNow_ - autoCounterAt_ < 120 && reading.status != CounterStatus::Unavailable) {
        if (!reading.hasFrequency()) return false;
        // Aim for three cycles across ten divisions, inside the survey's acquisition budget.
        constexpr uint64_t Target = 300000000; // Millihertz times microseconds per division.
        const auto candidate = timeIndex(std::min<uint64_t>(SlowestSurvey, 1 + (Target - 1) / reading.millihertz));
        if (candidate != autoTime_) {
            autoSurveyTime_ = autoTime_;
            autoTime_ = candidate;
            autoCounterHint_ = reading;
            autoCounter_ = AutoCounter::Verify;
            restartAdcStream();
            ++triggerRevision_;
            return true;
        }
    }
    autoCounter_ = AutoCounter::Finished;
    return false;
}

bool Scope::evaluateAutoSetup(SamplePeriod period) {
    constexpr unsigned LastGain = std::size(Volts) - 1;
    if (++autoAttempts_ > 24) {
        setAutoSetup(AutoSetup::Timeout);
        return false;
    }

    WaveformMeasurements signals[2];
    bool usable[2]{}, clipped[2]{}, rangeChanged = false;
    const unsigned enabled = enabledChannels();
    const PackedRecord raw{storage_.history, nullptr, Capacity};
    measureAdcSurvey(raw, enabled, Capacity, period, signals);
    for (unsigned ch = 0; ch < channels(); ++ch) {
        if (!(enabled & (1u << ch))) continue;
        const auto &s = signals[ch];
        constexpr int Fraction = ScopeZeroProfile::Fraction;
        const int peak = std::max(adcZero_[ch] - s.minimum * Fraction, s.maximum * Fraction - adcZero_[ch]);
        clipped[ch] = s.minimum <= -125 || s.maximum >= 125;
        usable[ch] = !clipped[ch] && (peak >= 4 * Fraction || s.maximum - s.minimum >= 4);
        if (!adcGain_[ch]) continue;
        auto &range = autoGain_[ch];
        if (clipped[ch]) {
            if (range < LastGain) {
                ++range;
                rangeChanged = true;
            }
            continue;
        }
        const auto millivolts = calibratedFraction(std::max(4 * Fraction, peak), adcMultiplier_[ch]);
        if (millivolts * 2 >= Volts[range] * 3 && millivolts * 2 <= Volts[range] * 7) continue;
        unsigned next = 0;
        while (next < LastGain && millivolts > 3 * Volts[next]) ++next;
        if (next != range) {
            range = next;
            rangeChanged = true;
        }
    }
    const auto retry = [&]() {
        restartAdcStream();
        ++triggerRevision_;
        return false;
    };
    if (rangeChanged) {
        if (autoCounter_ == AutoCounter::Waiting) autoCounter_ = AutoCounter::Idle;
        return retry();
    }

    const auto current = triggerChannel_, other = current ^ 1;
    const auto periodic = [&](unsigned ch) { return usable[ch] && signals[ch].stablePeriod; };
    const bool slowSource = !autoTimed_ && TimeNs[autoTime_] / 1000 < SlowestSurvey && usable[current] &&
                            signals[current].maximum - signals[current].minimum >= 4 && signals[current].pulses < 2;
    unsigned source = periodic(current) || slowSource || (!periodic(other) && usable[current]) ? current : other;
    if (autoCounter_ == AutoCounter::Verify) {
        source = autoCounterChannel_;
        autoCounter_ = AutoCounter::Finished;
        const auto expected = autoCounterHint_.millihertz, actual = signals[source].frequencyMilliHz;
        const auto difference = expected > actual ? expected - actual : actual - expected;
        const auto tolerance = expected / (autoCounterHint_.status == CounterStatus::Approximate ? 5 : 20);
        if (!periodic(source) || difference > tolerance) {
            autoTime_ = autoSurveyTime_;
            return retry();
        }
        autoTimed_ = true;
    }
    const auto s = signals[source];
    const bool hasPeriod = periodic(source);
    if (hasPeriod && autoCounter_ == AutoCounter::Waiting) autoCounter_ = AutoCounter::Finished;
    if (!hasPeriod && !autoTimed_ && autoCounter_ == AutoCounter::Idle &&
        (counterSource_ & (1u << source)) && usable[source] && s.maximum - s.minimum >= 4) {
        // Match the comparator to the observed signal on this range before accepting a count.
        autoCounterChannel_ = source;
        autoCounterCode_ = s.minimum + (s.maximum - s.minimum) / 2;
        autoCounterAt_ = autoNow_;
        autoCounterHint_ = {};
        autoCounter_ = AutoCounter::Waiting;
    }
    if (hasPeriod && !autoTimed_) {
        // Aim for at least three periods across ten divisions, then verify at the chosen timebase.
            const auto suggested = timeIndex((3 * s.periodNs + 9999) / 10000);
        if (suggested != autoTime_) {
            autoSurveyTime_ = autoTime_;
            autoTime_ = suggested;
            autoTimed_ = true;
            return retry();
        }
    } else if (!hasPeriod) {
        if (autoTimed_ && autoTime_ != autoSurveyTime_) {
            autoTime_ = autoSurveyTime_;
            return retry();
        }
        if (!autoTimed_ && TimeNs[autoTime_] / 1000 < SlowestSurvey && !(clipped[0] && clipped[1])) {
            autoTime_ = timeIndex(std::min<uint64_t>(SlowestSurvey, TimeNs[autoTime_] / 100));
            return retry();
        }
        if (!usable[source]) {
            setAutoSetup(clipped[0] || clipped[1] ? AutoSetup::Clipped : AutoSetup::NoSignal);
            return false;
        }
    }

    for (unsigned ch = 0; ch < channels(); ++ch) {
        if (!(enabledChannels() & (1u << ch))) continue;
        if (adcGain_[ch]) gain_[ch] = int(autoGain_[ch]);
        else {
            const auto peak = std::max(-signals[ch].minimum, signals[ch].maximum);
            unsigned range = 0;
            while (range + 1 < std::size(Counts) && peak > 3 * Counts[range]) ++range;
            rawGain_[ch] = int(range);
        }
        offset_[ch] = 0;
    }
    if (hasPeriod) time_ = int(autoTime_);
    pan_ = 0;
    zoom_ = 1;
    if (control_ == Control::Zoom) control_ = Control::Scale;
    pretriggerPermille_ = 500;
    triggerMode_ = TriggerMode::Auto;
    trigger_.type = TriggerType::Edge;
    if (trigger_.condition == TriggerCondition::Any) trigger_.condition = TriggerCondition::Less;
    trigger_.rising = true;
    triggerMenuRow_ = 0;
    triggerChannel_ = source;
    savedTriggerLevels_[0] = savedTriggerLevels_[1] = {};
    resetTriggerLevels();
    triggerLevel_[source] = adcLookup_[source][uint8_t(s.minimum + (s.maximum - s.minimum) / 2)];
    rememberTriggerLevels(source);
    heldView_.active = false;
    centeredTriggerView_ = false;
    running_ = true;
    if (autoTime_ == unsigned(time_) && recordDepth() == Capacity) {
        publishAdc(0, streamPeriodNs_, period, -1, Capacity);
        setAutoSetup(AutoSetup::Done);
        return true;
    }
    clearRecord();
    setAutoSetup(AutoSetup::Done);
    return false;
}

#if !defined(__ARM_ARCH_7EM__)
void Scope::capture(const int16_t *samples, unsigned count, uint32_t periodNs, bool demo) {
    const SamplePeriod period(periodNs);
    if (!active_ || !running_ || !samples || count < 2 || count > storage_.depth || !periodNs) return;
    std::copy_n(samples, count, storage_.samples[0]);
    pendingAdc_ = false;
    rawAdcValid_ = false;
    recordFromAdc_ = false;
    recordStream_ = adcStreamGeneration_;
    if (centeredTriggerView_ || edgeIndex_ >= 0 || recordRolling_ || recordChannels_ != 1 ||
        (zoomed() && (recordPeriod_ != period || (zoom_ < 0 && count_ != count)))) ++layoutRevision_;
    count_ = count;
    periodNs_ = periodNs;
    recordPeriod_ = period;
    demo_ = demo;
    counterCaptureMs_ = 0;
    captureMsEpoch_ = 0;
    captureTimerStamped_ = false;
    centeredTriggerView_ = false;
    edgeIndex_ = -1;
    recordRolling_ = false;
    recordChannels_ = 1;
    capturedDepth_ = recordDepth();
    recordAc_[0] = acCoupled(0);
    recordAc_[1] = acCoupled(1);
    recordFullScale_[0] = unsigned(unitsPerDiv(0) * 4);
    recordCounters_[0] = recordCounters_[1] = {};
    if (selectedChannel_ == MathTrace) selectedChannel_ = 0;
    resetRecordEdits();
    ++recordRevision_;
    ++revision_;
}

#endif

const char *Scope::inputFaultText() const {
    switch (inputFault_) {
    case InputFault::Offset: return "OFFSET ERR";
    case InputFault::StreamSync: return "DMA SYNC";
    case InputFault::StreamTimeout: return "DMA TIMEOUT";
    case InputFault::StreamDma: return "DMA ERROR";
    case InputFault::BurstDma: return "BURST DMA";
    case InputFault::BurstTimeout: return "BURST TIMEOUT";
    case InputFault::BurstStop: return "BURST STOP";
    default: return "ADC ERR";
    }
}

void Scope::setInput(Input input, InputFault reason) {
    if (input_ == input && inputFault_ == reason) return;
    inputFault_ = reason;
    if (input == Input::Off || input == Input::Fault) cancelForce();
    const bool changedUnits = (input_ == Input::Off) != (input == Input::Off);
    input_ = input;
    if (!showsMath() && selectedChannel_ == MathTrace) selectedChannel_ = 0;
    if (changedUnits) {
        clearRecord();
        resetTriggerLevels();
        restartAdcStream();
    }
    ++revision_;
    ++layoutRevision_;
}

bool Scope::restoreGainProfile(const ScopeGainProfile &profile) {
    if (active_ || dual_ || count_) return false;
    gainProfile_ = profile;
    return true;
}

bool Scope::configureGainCorrection(unsigned channel, unsigned millivolts, unsigned ppm) {
    if (!active_ || channel >= channels() || !adcGain_[channel] || nominalAdcScale_ || captureSettingsBusy() ||
        interleaveCalibration_ == InterleaveCalibration::Running) return false;
    const unsigned range = unsigned(gain_[channel]);
    if (unsigned(Volts[range]) != millivolts || !gainProfile_.setCorrection(channel, range, ppm)) return false;
    adcScale_[channel][range] = gainProfile_.adjust(channel, range, Volts[range] * adcGain_[channel]);
    cancelForce();
    restartAdcStream();
    ++triggerRevision_;
    ++revision_;
    return true;
}

bool Scope::restoreZeroProfile(const ScopeZeroProfile &profile) {
    if (active_ || dual_ || count_) return false;
    zeroProfile_ = profile;
    return true;
}

bool Scope::configureZeroCorrection(unsigned channel, unsigned millivolts, unsigned position, int correction) {
    if (!active_ || channel >= channels() || !adcGain_[channel] || nominalAdcScale_ || captureSettingsBusy() ||
        (analogPwm_ && analogPwm_->enabled()) || interleaveCalibration_ == InterleaveCalibration::Running) return false;
    const unsigned range = unsigned(gain_[channel]);
    if (unsigned(Volts[range]) != millivolts || analogPosition_[channel] != position ||
        !zeroProfile_.setCorrection(channel, range, position, correction)) return false;
    cancelForce();
    restartAdcStream();
    ++triggerRevision_;
    ++revision_;
    return true;
}

bool Scope::setAppliedAnalogPositions(unsigned first, unsigned second) {
    constexpr unsigned Center = FactoryCalibration::CenterPosition, Limit = FactoryCalibration::MaximumPosition;
    if (first > Limit || second > Limit || (first != Center && !adcGain_[0]) || (second != Center && !adcGain_[1]))
        return false;
    if (first == appliedAnalogPosition_[0] && second == appliedAnalogPosition_[1]) return true;
    restartAdcStream();
    appliedAnalogPosition_[0] = uint8_t(first);
    appliedAnalogPosition_[1] = uint8_t(second);
    return true;
}

int32_t Scope::adcZeroAtPosition(unsigned channel, unsigned range, unsigned position) const {
    if (position == FactoryCalibration::CenterPosition)
        return zeroProfileActive() ? zeroProfile_.center(channel, range) : 0;
    if (!adcGain_[channel]) return 0;
    // The PWM places ground at this ADC code using the factory gain.
    const auto positionZero = ScopeZeroProfile::factoryZero(position, adcGain_[channel]);
    return positionZero + (zeroProfileActive() ? zeroProfile_.correctionAt(channel, range, position) : 0);
}

void Scope::setAdcGains(uint16_t ch1, uint16_t ch2, bool nominal) {
    if (dual_ && adcGain_[0] == ch1 && adcGain_[1] == ch2 && nominalAdcScale_ == nominal) return;
    dual_ = true;
    adcGain_[0] = ch1;
    adcGain_[1] = ch2;
    nominalAdcScale_ = nominal;
    for (unsigned channel = 0; channel < FactoryCalibration::Channels; ++channel) {
        for (unsigned range = 0; range < FactoryCalibration::Ranges; ++range) {
            const int factory = Volts[range] * adcGain_[channel];
            adcScale_[channel][range] = nominal ? factory : gainProfile_.adjust(channel, range, factory);
        }
    }
    if (!showsMath() && selectedChannel_ == MathTrace) selectedChannel_ = 0;
    clearRecord();
    resetTriggerLevels();
    restartAdcStream();
    ++revision_;
    ++layoutRevision_;
}

void Scope::prepareAdc() {
    const bool correctedZero = zeroProfileActive();
    for (unsigned ch = 0; ch < 2; ++ch) {
        const auto range = acquisitionRange(ch);
        const int gain = adcScale_[ch][range];
        const auto position = appliedAnalogPosition_[ch];
        // Centered inputs have zero offset when no correction profile is active.
        const int32_t zero = gain && (correctedZero || position != FactoryCalibration::CenterPosition)
                             ? adcZeroAtPosition(ch, range, position) : 0;
        if (adcMultiplier_[ch] == gain && adcZero_[ch] == zero) continue;
        // Preserve the visible record's calibration before rebuilding the acquisition table.
        if (rawAdcValid_ && !recordUsesSavedLookup_) {
            std::memcpy(savedAdcLookup_, adcLookup_, sizeof savedAdcLookup_);
            recordUsesSavedLookup_ = true;
        }
        adcMultiplier_[ch] = gain;
        adcZero_[ch] = zero;
        adcFullScale_[ch] = unsigned(std::max<int32_t>(1, -calibratedCode(-128, gain)));
        burstPeriod_ = {};
        buildAdcLookup(adcLookup_[ch], gain, zero);
    }
}

#if !defined(__ARM_ARCH_7EM__)
void Scope::convertRecordAdc(unsigned first, unsigned end) const {
    const auto *tables = recordAdcLookup();
    const auto convert = [&](const uint16_t *source, unsigned offset, unsigned length) {
        if (recordChannels_ != 3) {
            const unsigned channel = recordChannels_ == 2;
            const auto *lookup = tables[channel];
            auto *target = storage_.samples[channel] + offset;
            const unsigned shift = channel * 8;
            for (unsigned i = 0; i < length; ++i) target[i] = lookup[(source[i] >> shift) & 255];
        } else {
            auto *first = storage_.samples[0] + offset, *second = storage_.samples[1] + offset;
            for (unsigned i = 0; i < length; ++i) {
                const unsigned raw = source[i];
                first[i] = tables[0][raw & 255];
                second[i] = tables[1][raw >> 8];
            }
        }
    };
    const auto range = [&](unsigned begin, unsigned finish) {
        if (recordInHistory_) {
            const unsigned origin = storage_.advance(recordAdcOrigin_, begin);
            const unsigned head = std::min(finish - begin, storage_.historyWords - origin);
            convert(storage_.history + origin, begin, head);
            if (begin + head < finish) convert(storage_.history, begin + head, finish - begin - head);
        } else convert(storage_.record + begin, begin, finish - begin);
    };
    if (first >= convertedEnd_ || end <= convertedFirst_) {
        range(first, end);
        convertedFirst_ = first;
        convertedEnd_ = end;
    } else {
        if (first < convertedFirst_) {
            range(first, convertedFirst_);
            convertedFirst_ = first;
        }
        if (end > convertedEnd_) {
            range(convertedEnd_, end);
            convertedEnd_ = end;
        }
    }
    pendingAdc_ = convertedFirst_ != 0 || convertedEnd_ != count_;
}

#endif

Scope::PackedRecord Scope::packedRecord() const {
    return pendingAdc_ ? rawAdcRecord() : PackedRecord{};
}

Scope::PackedRecord Scope::rawAdcRecord() const {
    if (!rawAdcValid_) return {};
    const auto *lookup = recordAdcLookup();
    if (!recordInHistory_) return {storage_.record, nullptr, count_, lookup};
    auto record = storage_.packedHistory(recordAdcOrigin_, count_);
    record.lookup = lookup;
    return record;
}

int32_t Scope::recordAdcLevel(unsigned channel, int code) const {
    return calibratedCode(code, recordMultiplier_[channel], recordZero_[channel]);
}

uint32_t Scope::decoderSettingsFingerprint() const {
    const auto &s = serialSettings_;
    const uint32_t fields[]{unsigned(s.protocol), unsigned(s.parity), s.channel, s.baudIndex, s.bits, s.stopHalves,
                            s.threshold[0], s.threshold[1], uint32_t(s.hysteresisMv), s.minPulseNs,
                            s.customBaud, s.inverted, s.msb, s.swap,
                            s.spiStart, s.spiMode, s.spiBits, s.spiGapIndex, s.spiMsb, s.spiSwap, s.spiManual,
                            uint16_t(s.rs232ThresholdMv), uint16_t(s.rs485ThresholdMv), unsigned(s.rs485Input),
                            s.rs485Inverted, s.linBaudIndex, s.linId, s.linEnhanced, s.canBaudIndex, s.canDataBaudIndex,
                            s.canSamplePermille, s.canDataSamplePermille, s.canInverted, s.canDifferential, uint16_t(s.canThresholdMv),
                            unsigned(probeScale(0)), unsigned(probeScale(1))};
    uint32_t hash = 2166136261u;
    for (auto value : fields) {
        for (unsigned byte = 0; byte < 4; ++byte, value >>= 8) hash = (hash ^ uint8_t(value)) * 16777619u;
    }
    for (const auto length : s.linLengths) hash = (hash ^ length) * 16777619u;
    return hash;
}

uint32_t Scope::recordFingerprint() const {
    // Hash capture metadata in a fixed byte order, independent of the buffer's location.
    const uint32_t fields[]{recordPeriod_.hz, recordPeriod_.ticks, count_, uint32_t(edgeIndex_), recordChannels_,
                            uint32_t(recordAc_[0]), uint32_t(recordAc_[1]), uint32_t(recordRolling_),
                            recordFromAdc_ ? uint32_t(recordMultiplier_[0]) : 0,
                            recordFromAdc_ ? uint32_t(recordMultiplier_[1]) : 0};
    uint32_t hash = 2166136261u;
    const auto append = [&](uint32_t value) {
        hash = (hash ^ uint8_t(value)) * 16777619u;
        hash = (hash ^ uint8_t(value >> 8)) * 16777619u;
        hash = (hash ^ uint8_t(value >> 16)) * 16777619u;
        hash = (hash ^ (value >> 24)) * 16777619u;
    };
    for (auto value : fields) append(value);
    if (recordFromAdc_ && recordInterleaved_ && recordInterleaveGainPpm_ != InterleaveUnityPpm)
        append(recordInterleaveGainPpm_);
    if (recordFromAdc_ && recordInterleaved_ && recordInterleaveSkewPs_)
        append(uint32_t(recordInterleaveSkewPs_));
    if (recordFromAdc_ && recordInterleaved_ && recordInterleaveFir_) append(recordInterleaveFir_);
    if (recordFromAdc_) append(uint32_t(recordProbe_[0]) | (uint32_t(recordProbe_[1]) << 16));
    if (recordFromAdc_ && (recordZero_[0] || recordZero_[1])) {
        if (recordZero_[0] >= INT16_MIN && recordZero_[0] <= INT16_MAX &&
            recordZero_[1] >= INT16_MIN && recordZero_[1] <= INT16_MAX)
            append(uint16_t(recordZero_[0]) | (uint32_t(uint16_t(recordZero_[1])) << 16));
        else {
            append(uint32_t(recordZero_[0]));
            append(uint32_t(recordZero_[1]));
        }
    }
    return hash;
}

bool Scope::copyRawRecord(RawScopeRecord &record) const {
    return copyRawRecordSlice(record, 0, count_) != 0;
}

bool Scope::borrowRawRecord(RawScopeRecord &record) {
    if (!count_ || count_ > MaximumUsbDepth || !recordFromAdc_ ||
        (!pendingAdc_ && !retainRaw_) || !rawAdcValid_) return false;
    materializeBorrowedRecord();
    record.borrowed = rawAdcRecord();
    record.borrowed.lookup = nullptr;
    completeRawRecord(record);
    borrowedRecord_ = &record;
    borrowedCopied_ = 0;
    return true;
}

void Scope::releaseRawRecord(RawScopeRecord &record) {
    if (borrowedRecord_ == &record) borrowedRecord_ = nullptr;
    if (record.borrowed) {
        record.borrowed = {};
        record.count = 0;
    }
}

void Scope::materializeBorrowedRecord(unsigned maximum) {
    if (!borrowedRecord_) return;
    auto &record = *borrowedRecord_;
    if (record.borrowed) {
        const unsigned count = std::min(maximum, record.count - borrowedCopied_);
        const auto part = record.borrowed.slice(borrowedCopied_, count);
        auto *const target = record.samples + borrowedCopied_;
        copyAdcSamples(target, part.head, part.headCount);
        if (part.headCount < count) copyAdcSamples(target + part.headCount, part.wrap, count - part.headCount);
        borrowedCopied_ += count;
        if (borrowedCopied_ < record.count) return;
    }
    record.borrowed = {};
    borrowedRecord_ = nullptr;
}

bool Scope::borrowSharesHistoryRecord() const {
    return borrowedRecord_ && rawAdcValid_ && recordInHistory_ && borrowedRecord_->count == count_ &&
           borrowedRecord_->borrowed.head == storage_.history + recordAdcOrigin_;
}

void Scope::preserveBorrowedHistory(unsigned incoming, bool preserveDisplay) {
    const auto &view = borrowedRecord_->borrowed;
    if (!view || view.head == storage_.record) return;
    const unsigned origin = unsigned(view.head - storage_.history);
    const unsigned distance = storage_.distance(write_, origin);
    const bool immediate = distance > storage_.historyWords - borrowedRecord_->count || incoming > distance;
    // Start ahead of the next wrap. A restart or large ingest may give less than a block of warning.
    if (!immediate && distance - incoming > CaptureCopyLead) return;
    constexpr unsigned CopyRatio = 8;
    static_assert(CopyRatio * (CaptureCopyLead - FastDmaBlock) >= MaximumUsbDepth);
    const unsigned words = immediate ? MaximumUsbDepth : std::min(incoming, FastDmaBlock) * CopyRatio;
    if (preserveDisplay && borrowSharesHistoryRecord() && count_ <= storage_.depth) savePackedRecord(words);
    else materializeBorrowedRecord(words);
}

unsigned Scope::copyRawRecordSlice(RawScopeRecord &record, unsigned first, unsigned maximum) const {
    if (!maximum || first >= count_ || count_ > MaximumUsbDepth || !recordFromAdc_ ||
        (!pendingAdc_ && !retainRaw_) || !rawAdcValid_) return 0;
    if (!first) {
        record.count = 0;
        record.borrowed = {};
    }
    const unsigned count = std::min(maximum, count_ - first);
    if (recordInHistory_) {
        const unsigned origin = storage_.advance(recordAdcOrigin_, first);
        const unsigned head = std::min(count, storage_.historyWords - origin);
        copyAdcSamples(record.samples + first, storage_.history + origin, head);
        if (head < count) copyAdcSamples(record.samples + first + head, storage_.history, count - head);
    } else copyAdcSamples(record.samples + first, storage_.record + first, count);
    if (first + count == count_) completeRawRecord(record);
    return count;
}

void Scope::completeRawRecord(RawScopeRecord &record) const {
    record.channels = recordChannels_;
    record.period = recordPeriod_;
    record.interleaved = recordInterleaved_;
    record.interleaveCalibrated = recordInterleaveCalibrated_;
    record.interleaveHighFirst = recordInterleaved_ && recordInterleaveHighFirst_;
    record.interleaveFir = recordInterleaved_ ? recordInterleaveFir_ : 0;
    record.interleaveShift = recordInterleaved_ ? recordInterleaveShift_ : 0;
    record.interleaveGainPpm = recordInterleaved_ ? recordInterleaveGainPpm_ : InterleaveUnityPpm;
    record.interleaveSkewPs = recordInterleaved_ ? recordInterleaveSkewPs_ : 0;
    record.trigger = edgeIndex_;
    record.sequence = recordRevision_;
    record.generation = recordStream_;
    record.fingerprint = recordFingerprint();
    for (unsigned ch = 0; ch < 2; ++ch) {
        record.gain[ch] = unsigned(recordMultiplier_[ch]);
        record.zero[ch] = recordZero_[ch];
        record.analogPosition[ch] = recordAnalogPosition_[ch];
        record.millivoltsPerDiv[ch] = recordMillivoltsDiv_[ch];
        record.probe[ch] = recordProbe_[ch];
        record.acCoupled[ch] = recordAc_[ch];
    }
    copyRecordCounters(record);
    record.count = count_;
}

void Scope::savePackedRecord(unsigned maximum) {
    if (borrowedRecord_ && borrowedRecord_->borrowed.head == storage_.record) materializeBorrowedRecord();
    // A full-ring Roll record has no spare history for a triggered acquisition.
    if (count_ > storage_.depth) {
        clearRecord();
        return;
    }
    const unsigned start = storage_.advance(recordAdcOrigin_, savedRecordSamples_);
    const unsigned length = std::min(maximum, count_ - savedRecordSamples_);
    const unsigned head = std::min(length, storage_.historyWords - start);
    auto *const saved = storage_.record + savedRecordSamples_;
    copyAdcSamples(saved, storage_.history + start, head);
    if (head < length) copyAdcSamples(saved + head, storage_.history, length - head);
    savedRecordSamples_ += length;
    // Both readers stay on the original ring until the entire backup is complete.
    if (savedRecordSamples_ != count_) return;
    if (borrowSharesHistoryRecord()) {
        borrowedRecord_->borrowed = {storage_.record, nullptr, count_};
        borrowedCopied_ = 0;
    }
    recordInHistory_ = false;
}

void Scope::publishAdc(unsigned origin, uint32_t periodNs, SamplePeriod period, int edge, unsigned count, bool rolling) {
    recordAdcOrigin_ = origin;
    recordInHistory_ = true;
    recordInterleaveHighFirst_ = !(origin & 1);
    const bool calibrated = streamInterleaved_ && streamInterleaveShift_ != InterleaveOffsets::Missing;
    recordInterleaveShift_ = calibrated ? streamInterleaveShift_ : 0;
    recordInterleaveGainPpm_ = streamInterleaveGainPpm_;
    recordInterleaveSkewPs_ = streamInterleaveSkewPs_;
    recordInterleaveFir_ = streamInterleaveFir_;
    recordBurst_ = false;
    publishRecord(periodNs, period, false, edge, count, rolling, streamInterleaved_, calibrated);
}

void Scope::publishRecord(uint32_t periodNs, SamplePeriod period, bool demo, int edge, unsigned count, bool rolling,
                          bool interleaved, bool interleaveCalibrated) {
    const unsigned enabled = enabledChannels();
    pendingAdc_ = true;
    rawAdcValid_ = true;
    savedRecordSamples_ = 0;
    recordUsesSavedLookup_ = false;
#if !defined(__ARM_ARCH_7EM__)
    convertedFirst_ = convertedEnd_ = 0;
#endif
    recordFromAdc_ = true;
    recordStream_ = adcStreamGeneration_;
    lastRecordLag_ = 0;
    if (centeredTriggerView_ || (count_ && recordChannels_ != enabled) ||
        appliedAnalogPosition_[0] != recordAnalogPosition_[0] || appliedAnalogPosition_[1] != recordAnalogPosition_[1] ||
        recordRolling_ != rolling || recordInterleaved_ != interleaved || recordInterleaveCalibrated_ != interleaveCalibrated ||
        (edgeIndex_ >= 0) != (edge >= 0) ||
        (!rolling && zoomed() && (recordPeriod_ != period || (zoom_ < 0 && count_ != count))) ||
        (edge >= 0 && (recordPretriggerPermille_ != pretriggerPermille_ || recordPeriod_ != period)))
        ++layoutRevision_;
    centeredTriggerView_ = false;
    count_ = count;
    periodNs_ = periodNs;
    recordPeriod_ = period;
    recordTimebaseNs_ = acquisitionTimebaseNs();
    demo_ = demo;
    recordRolling_ = rolling;
    recordInterleaved_ = interleaved;
    recordInterleaveCalibrated_ = interleaveCalibrated;
    recordChannels_ = enabled;
    capturedDepth_ = recordDepth();
    recordAc_[0] = acCoupled(0);
    recordAc_[1] = acCoupled(1);
    for (unsigned ch = 0; ch < 2; ++ch) {
        recordMultiplier_[ch] = adcMultiplier_[ch];
        recordZero_[ch] = adcZero_[ch];
        recordAnalogPosition_[ch] = appliedAnalogPosition_[ch];
        recordMillivoltsDiv_[ch] = uint16_t(Volts[acquisitionRange(ch)]);
        recordFactoryIdentity_[ch] = analogFactory_ && analogFactory_->hasScale(ch) ? analogFactory_->identity() : 0;
        recordProbe_[ch] = uint16_t(probeScale(ch));
        recordClipMin_[ch] = adcLookup_[ch][128];
        recordClipMax_[ch] = adcLookup_[ch][127];
        recordFullScale_[ch] = adcFullScale_[ch];
    }
    edgeIndex_ = edge;
    recordTriggerChannel_ = uint8_t(triggerChannel_);
    recordTriggerLevel_ = triggerLevel();
    recordEdgeTrigger_ = edge >= 0 && trigger_.type == TriggerType::Edge;
    recordPretriggerPermille_ = pretriggerPermille_;
    if (edge >= 0 && !demo && autoSetup_ != AutoSetup::Searching && !sweepRunning()) ++triggerEvents_;
    recordCounters_[0] = recordCounters_[1] = {};
    counterCaptureMs_ = 0;
    captureMsEpoch_ = 0;
    captureTimerStamped_ = false;
    resetRecordEdits();
    ++recordRevision_;
    ++revision_;
}

void Scope::captureAdc(const volatile uint32_t (&portSamples)[Capacity], uint32_t periodNs, bool demo) {
    if (!active_ || !running_ || !periodNs) return;
    if (borrowedRecord_ && borrowedRecord_->borrowed.head == storage_.record) materializeBorrowedRecord();
    if (!dual_) setAdcGains(0, 0);
    setInput(Input::Live);
    prepareAdc();
    for (unsigned i = 0; i < Capacity; ++i) storage_.record[i] = uint16_t(portSamples[i]);
    recordInHistory_ = false;
    publishRecord(periodNs, SamplePeriod(periodNs), demo, -1, Capacity, false);
}

unsigned Scope::ingestAdc(const uint32_t *block, unsigned count, SamplePeriod period, unsigned decimation) {
    return ingestAdcSamples(block, count, period, decimation);
}

unsigned Scope::ingestAdc(const uint16_t *block, unsigned count, SamplePeriod period, unsigned decimation) {
    return ingestAdcSamples(block, count, period, decimation);
}

namespace {
// Fold the two signed-byte rails into a single unsigned comparison.
bool adcRailCode(int code) { return unsigned(code + 127) >= 254; }

uint8_t deskewHighCode(int center, int previous2, int previous, int next, int next2, int16_t fractionQ15) {
    if (adcRailCode(previous2) || adcRailCode(previous) || adcRailCode(next) || adcRailCode(next2)) return uint8_t(center);
    // LOW samples lie at -3, -1, +1 and +3 sample intervals around HIGH.
    // The centered derivative stencil translates HIGH onto the LOW time grid.
    const int delta = (27 * (next - previous) - (next2 - previous2)) * fractionQ15;
    constexpr int Unit = 48 * 32768;
    const int step = delta < 0 ? -((-delta + Unit / 2) / Unit) : (delta + Unit / 2) / Unit;
    return uint8_t(std::clamp(center + step, -128, 127));
}

#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
constexpr uint32_t interleaveHighCorrection(int8_t shift) { return uint32_t(uint8_t(shift)) * 0x01000100u; }

[[gnu::always_inline]] inline uint32_t correctHighAdcBytes(uint32_t codes, uint32_t correction) {
    asm("qadd8 %0, %0, %1" : "+r" (codes) : "r" (correction));
    return codes;
}

[[gnu::always_inline]] inline void expandInterleavedPair(uint32_t codes, uint16_t *out) {
    uint32_t low, high;
    // Widen each ADC's bytes to halfwords, then pair each HIGH with its following LOW.
    asm("uxtb16 %[low], %[codes]\n\t"
        "uxtb16 %[high], %[codes], ror #8\n\t"
        "pkhbt %[codes], %[high], %[low], lsl #16\n\t"
        "pkhtb %[low], %[low], %[high], asr #16"
        : [codes] "+&r"(codes), [low] "=&r"(low), [high] "=&r"(high));
    std::memcpy(out, &codes, sizeof codes);
    std::memcpy(out + 2, &low, sizeof low);
}
#endif

template<bool CorrectOffset>
[[gnu::always_inline]] inline void expandInterleavedBlock(uint16_t *block, unsigned words, int8_t shift) {
    const auto expandWord = [&](unsigned i) {
        const auto pair = block[i];
        if constexpr (CorrectOffset)
            block[2 * i] = uint8_t(std::clamp(int(int8_t(pair >> 8)) + shift, -128, 127));
        else block[2 * i] = uint8_t(pair >> 8);
        block[2 * i + 1] = uint8_t(pair);
    };
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    if (words & 1) expandWord(words - 1);
    const auto correction = interleaveHighCorrection(shift);
    for (unsigned i = words & ~1u; i; i -= 2) {
        uint32_t codes;
        std::memcpy(&codes, block + i - 2, sizeof codes);
        if constexpr (CorrectOffset) codes = correctHighAdcBytes(codes, correction);
        expandInterleavedPair(codes, block + 2 * (i - 2));
    }
#else
    for (unsigned i = words; i; --i) expandWord(i - 1);
#endif
}
}

unsigned Scope::ingestInterleavedAdc(uint16_t *block, unsigned wordCount, SamplePeriod wordPeriod) {
    if (!block || !wordCount || wordCount > FastDmaBlock / 2 || !wordPeriod.hz || !wordPeriod.ticks ||
        (wordPeriod.ticks & 1) || !active_ || !acquiring() || enabledChannels() != 1) return 0;
    const SamplePeriod period{wordPeriod.ticks / 2, wordPeriod.hz};
    const auto shift = period != interleaveMatch_.streamPeriod ? InterleaveOffsets::Missing : interleaveMatch_.streamShift;
    const auto gain = shift == InterleaveOffsets::Missing ? InterleaveUnityPpm : interleaveGainPpm(period, shift);
    const auto skew = shift == InterleaveOffsets::Missing ? InterleaveSkew{} : interleaveSkew(period, shift, gain);
    if (interleaveCalibration_ == InterleaveCalibration::Running && !interleaveCalibrationBurst_ &&
        !(interleaveCalibrationPeriod_ != period) && interleaveCalibrationStream_ == adcStreamGeneration_) {
        const auto remaining = std::min(wordCount, StreamCalibrationWords - interleaveCalibrationWords_);
        for (unsigned i = 0; i < remaining; ++i) addInterleaveCalibrationWord(block[i]);
        interleaveCalibrationWords_ += remaining;
        if (interleaveCalibrationWords_ == StreamCalibrationWords) finishInterleaveCalibration();
    }
    if (storage_.firProfiles.any() && shift != InterleaveOffsets::Missing) {
        if (const auto *filter = interleaveFir(period, shift)) return ingestFilteredAdc(block, wordCount, period, shift, *filter);
    }
    if (skew.fractionQ15) return ingestDeskewedAdc(block, wordCount, period, shift, gain, skew);
    // The caller owns a scratch block with room for both points of every word.
    // Expand backwards so the two output samples never overwrite an unread pair.
    if (gain != InterleaveUnityPpm) {
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
        auto *source = block + wordCount;
        auto *target = block + 2 * wordCount;
        const auto *const gains = interleaveGainCodes_;
        if (wordCount & 1) {
            const auto pair = *--source;
            *--target = uint8_t(pair);
            *--target = gains[pair >> 8];
        }
        unsigned remaining = wordCount / 2;
        if (remaining) {
            // Correct only HIGH and pack [HIGH, LOW] into two halfwords.
            uint32_t low, high;
            asm volatile("1: ldrb %[high], [%[source], #-1]\n\t"
                         "ldrb %[low], [%[source], #-2]!\n\t"
                         "ldrb %[high], [%[gains], %[high]]\n\t"
                         "orr %[high], %[high], %[low], lsl #16\n\t"
                         "str %[high], [%[target], #-4]!\n\t"
                         "ldrb %[high], [%[source], #-1]\n\t"
                         "ldrb %[low], [%[source], #-2]!\n\t"
                         "ldrb %[high], [%[gains], %[high]]\n\t"
                         "orr %[high], %[high], %[low], lsl #16\n\t"
                         "str %[high], [%[target], #-4]!\n\t"
                         "subs %[remaining], %[remaining], #1\n\t"
                         "bne 1b"
                         : [source] "+&r"(source), [target] "+&r"(target), [remaining] "+&r"(remaining),
                           [low] "=&r"(low), [high] "=&r"(high)
                         : [gains] "r"(gains)
                         : "cc", "memory");
        }
#else
        for (unsigned i = wordCount; i; --i) {
            const auto pair = block[i - 1];
            block[2 * i - 2] = interleaveGainCodes_[pair >> 8];
            block[2 * i - 1] = uint8_t(pair);
        }
#endif
    } else if (shift == InterleaveOffsets::Missing || !shift) expandInterleavedBlock<false>(block, wordCount, 0);
    else expandInterleavedBlock<true>(block, wordCount, shift);
    return ingestAdcSamples(block, wordCount * 2, period, 1, true, shift, gain, 0, wordCount);
}

unsigned Scope::ingestDeskewedAdc(uint16_t *block, unsigned words, SamplePeriod period, int8_t shift,
                                 unsigned gain, InterleaveSkew skew) {
    const int carried = streamInterleaved_ && !(streamPeriod_ != period) && streamInterleaveShift_ == shift &&
        streamInterleaveGainPpm_ == gain && streamInterleaveSkewPs_ == skew.picoseconds && !streamInterleaveFir_ ?
        int(interleaveTailCount_) : 0;
    const auto wordAt = [&](int i) { return i < 0 ? interleaveTail_[carried + i] : block[i]; };
    const int count = int(words);
    const unsigned tailCount = unsigned(std::min(carried + count, 3));
    uint16_t tail[3];
    for (unsigned i = 0; i < tailCount; ++i) tail[i] = wordAt(count - int(tailCount) + int(i));
    const int first = carried ? -1 : 0;
    const auto emit = [&](int i, uint16_t pair, int previous2, int previous, int next2,
                          bool haveNeighbors) __attribute__((always_inline)) {
        const int raw = int8_t(pair >> 8);
        const int center = gain != InterleaveUnityPpm ? int8_t(interleaveGainCodes_[pair >> 8]) :
                                                       std::clamp(raw + shift, -128, 127);
        uint8_t high = uint8_t(raw);
        if (!adcRailCode(raw)) {
            high = uint8_t(center);
            if (haveNeighbors && !adcRailCode(center))
                high = deskewHighCode(center, previous2, previous, int8_t(pair), next2, skew.fractionQ15);
        }
        block[2 * (i - first)] = high;
        block[2 * (i - first) + 1] = uint8_t(pair);
    };
    // The newest word becomes the far LOW neighbor. Walk backwards so expanding
    // the interleaved output in place leaves the remaining input intact.
    if (count >= 4) {
        auto later = block[count - 1], pair = block[count - 2], earlier = block[count - 3];
        for (int i = count - 2; i >= 2; --i) {
            const auto outer = block[i - 2];
            emit(i, pair, int8_t(outer), int8_t(earlier), int8_t(later), true);
            later = pair;
            pair = earlier;
            earlier = outer;
        }
    }
    for (int i = std::min(count - 2, 1); i >= first; --i) {
        const auto pair = wordAt(i);
        if (i + carried >= 2)
            emit(i, pair, int8_t(wordAt(i - 2)), int8_t(wordAt(i - 1)), int8_t(wordAt(i + 1)), true);
        else emit(i, pair, 0, 0, 0, false);
    }
    const auto published = ingestAdcSamples(block, 2 * unsigned(count - 1 - first), period, 1, true, shift, gain,
                                            skew.picoseconds, words);
    std::copy_n(tail, tailCount, interleaveTail_);
    interleaveTailCount_ = tailCount;
    interleaveBlockLag_ = carried ? 2 : 0;
    return published;
}

unsigned Scope::ingestFilteredAdc(uint16_t *block, unsigned words, SamplePeriod period, int8_t shift,
                                  const InterleaveFir &filter) {
    constexpr int HalfRadius = InterleaveFir::Radius / 2;
    const auto signature = filter.signature();
    const int carried = streamInterleaved_ && !(streamPeriod_ != period) && streamInterleaveShift_ == shift &&
                        streamInterleaveFir_ == signature ? int(interleaveTailCount_) : 0;
    const auto wordAt = [&](int index) { return index < 0 ? interleaveTail_[carried + index] : block[index]; };
    const int count = int(words);
    const int tailCount = std::min(carried + count, int(InterleaveFir::Radius));
    uint16_t tail[InterleaveFir::Radius];
    for (int i = 0; i < tailCount; ++i) tail[i] = wordAt(count - tailCount + i);

    const int pending = std::min(carried, HalfRadius);
    const int first = -pending, end = count - HalfRadius;
    if (first < end) {
        const auto kernel = filter.kernel(shift);
        uint16_t window[InterleaveFir::Radius + 1]{};
        for (int j = 0; j <= int(InterleaveFir::Radius); ++j) {
            const int at = end - 1 - HalfRadius + j;
            if (at >= -carried) window[j] = wordAt(at);
        }
        // Keep future neighbors in the window while expanding backwards over the input.
        for (int i = end - 1; i >= first; --i) {
            const auto pair = window[HalfRadius];
            block[2 * (i - first) + 1] = uint8_t(pair);
            block[2 * (i - first)] = i - HalfRadius >= -carried ? kernel.apply(window) :
                                      uint8_t(std::clamp(int(int8_t(pair >> 8)) + shift, -128, 127));
            for (unsigned j = InterleaveFir::Radius; j; --j) window[j] = window[j - 1];
            if (i > first && i - HalfRadius - 1 >= -carried) window[0] = wordAt(i - HalfRadius - 1);
        }
    }
    const unsigned emitted = 2 * unsigned(std::max(0, end - first));
    const auto result = ingestAdcSamples(block, emitted, period, 1, true, shift, InterleaveUnityPpm, 0, words, signature);
    std::copy_n(tail, tailCount, interleaveTail_);
    interleaveTailCount_ = unsigned(tailCount);
    interleaveBlockLag_ = 2 * unsigned(pending);
    return result;
}

namespace {
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
template<bool AtLeast>
uint32_t edgeMatches(uint32_t codes, uint32_t threshold, uint32_t selected) {
    uint32_t hits;
    asm volatile("ssub8 %0, %1, %2\n\t"
                 "sel %0, %3, %4"
                 : "=&r" (hits)
                 : "r" (AtLeast ? codes : threshold), "r" (AtLeast ? threshold : codes),
                   "r" (selected), "r" (0) : "cc");
    return hits;
}

inline uint32_t decisiveCodes(uint32_t codes, uint32_t base, uint32_t span, uint32_t selected) {
    uint32_t hits;
    // Wrapping subtraction makes the ignored interval [0, span) in every ADC byte.
    asm volatile("usub8 %0, %1, %2\n\t"
                 "usub8 %0, %0, %3\n\t"
                 "sel %0, %4, %5"
                 : "=&r" (hits)
                 : "r" (codes), "r" (base), "r" (span), "r" (selected), "r" (0) : "cc");
    return hits;
}

ScopeTrigger::EdgeAction lastDecisiveAction(const uint16_t *samples, unsigned first, unsigned end, unsigned shift,
                                           int low, int width, const ScopeTrigger::EdgeAction *actions) {
    using Action = ScopeTrigger::EdgeAction;
    const auto action = [&](unsigned i) { return actions[(samples[i] >> shift) & 255]; };
    if (width >= 256) return Action::Ignore;
    if (end > first && (reinterpret_cast<uintptr_t>(samples + end) & 2)) {
        const auto tail = action(--end);
        if (tail != Action::Ignore) return tail;
    }
    const uint32_t base = uint32_t(uint8_t(low)) * 0x01010101u;
    const uint32_t span = uint32_t(width) * 0x01010101u;
    const uint32_t selected = 0x00010001u << shift;
    const auto *tail = static_cast<const uint16_t *>(__builtin_assume_aligned(samples + end, 4));
    // Search the newest matching pair first to preserve the final arming state.
    while (end - first >= 8) {
        tail -= 8;
        end -= 8;
        uint32_t words[4];
        std::memcpy(words, tail, sizeof words);
        const auto firstHits = decisiveCodes(words[0], base, span, selected);
        const auto secondHits = decisiveCodes(words[1], base, span, selected);
        const auto thirdHits = decisiveCodes(words[2], base, span, selected);
        const auto fourthHits = decisiveCodes(words[3], base, span, selected);
        if (firstHits | secondHits | thirdHits | fourthHits) {
            if (fourthHits) return action(end + 6 + (fourthHits > UINT16_MAX));
            if (thirdHits) return action(end + 4 + (thirdHits > UINT16_MAX));
            if (secondHits) return action(end + 2 + (secondHits > UINT16_MAX));
            return action(end + (firstHits > UINT16_MAX));
        }
    }
    while (end - first >= 2) {
        tail -= 2;
        end -= 2;
        uint32_t codes;
        std::memcpy(&codes, tail, sizeof codes);
        const auto hits = decisiveCodes(codes, base, span, selected);
        if (hits) return action(end + (hits > UINT16_MAX));
    }
    return end > first ? action(first) : Action::Ignore;
}

template<bool AtLeast>
int interleavedHighCutoff(const Scope::BurstSamples &samples, int cutoff) {
    constexpr int All = AtLeast ? -128 : 127;
    if (cutoff == All) return All;
    if (!samples.highGainCodes) return cutoff - samples.highAdcShift;
    // The gain map is monotone, with both rails preserved.
    unsigned first = 0, last = 255;
    while (first < last) {
        const unsigned middle = (first + last) / 2;
        const int raw = AtLeast ? int(middle) - 128 : 127 - int(middle);
        const int code = int8_t(samples.highGainCodes[uint8_t(raw)]);
        if (AtLeast ? code >= cutoff : code <= cutoff) last = middle;
        else first = middle + 1;
    }
    return AtLeast ? int(first) - 128 : 127 - int(first);
}

struct InterleavedBand {
    uint32_t base, span, selected;
};

InterleavedBand interleavedBand(const Scope::BurstSamples &samples, int low, int high) {
    // HIGH is compared in raw ADC codes. LOW already uses the original code space.
    const auto rawHighCutoff = [&](int cutoff) {
        return cutoff == 128 ? 128 : std::clamp(interleavedHighCutoff<true>(samples, cutoff), -128, 128);
    };
    const int highLow = rawHighCutoff(low);
    const int highWidth = rawHighCutoff(high) - highLow;
    return {uint32_t(uint8_t(low)) * 0x00010001u | uint32_t(uint8_t(highLow)) * 0x01000100u,
            uint32_t(high - low) * 0x00010001u | uint32_t(uint8_t(highWidth)) * 0x01000100u,
            highWidth == 256 ? 0x00010001u : 0x01010101u};
}

ScopeTrigger::EdgeAction lastDecisiveInterleavedAction(const Scope::BurstSamples &samples, unsigned first, unsigned end,
                                                      int low, int high, const ScopeTrigger::EdgeAction *actions) {
    using Action = ScopeTrigger::EdgeAction;
    constexpr unsigned Points = 2 * Scope::BurstPlan::Lanes;
    if (high - low >= 256) return Action::Ignore;
    const auto action = [&](unsigned i) { return actions[uint8_t(samples.sample(i))]; };
    while (end > first && end % Points) {
        const auto tail = action(--end);
        if (tail != Action::Ignore) return tail;
    }
    if (end - first >= Points) {
        const auto [base, span, selected] = interleavedBand(samples, low, high);
        const auto last = [&](uint16_t earlier, uint16_t later) {
            const uint32_t codes = earlier | (uint32_t(later) << 16);
            auto hits = decisiveCodes(codes, base, span, selected);
            if (!hits) return Action::Ignore;
            // Each halfword holds HIGH first in time, followed by LOW. Reverse the bytes within each pair.
            asm("rev16 %0, %0" : "+r" (hits));
            const unsigned hit = 31u - unsigned(__builtin_clz(hits));
            const auto pair = uint16_t(codes >> (hit & 16u));
            return actions[hit & 8u ? uint8_t(pair) : samples.highCode(pair)];
        };
        do {
            end -= Points;
            const unsigned word = end / Points;
            const auto later = last(samples.lane[2][word], samples.lane[3][word]);
            if (later != Action::Ignore) return later;
            const auto earlier = last(samples.lane[0][word], samples.lane[1][word]);
            if (earlier != Action::Ignore) return earlier;
        } while (end - first >= Points);
    }
    while (end > first) {
        const auto tail = action(--end);
        if (tail != Action::Ignore) return tail;
    }
    return Action::Ignore;
}

ScopeTrigger::EdgeAction lastDecisiveBurstAction(const Scope::BurstSamples &samples, unsigned first, unsigned end,
                                                unsigned shift, int low, int width,
                                                const ScopeTrigger::EdgeAction *actions) {
    using Action = ScopeTrigger::EdgeAction;
    constexpr unsigned Lanes = Scope::BurstPlan::Lanes;
    if (width >= 256) return Action::Ignore;
    const auto action = [&](unsigned i) { return actions[(samples.word(i) >> shift) & 255]; };
    while (end > first && end % Lanes) {
        const auto tail = action(--end);
        if (tail != Action::Ignore) return tail;
    }
    const auto *const lane0 = reinterpret_cast<const uint8_t *>(samples.lane[0]) + shift / 8;
    const auto *const lane1 = reinterpret_cast<const uint8_t *>(samples.lane[1]) + shift / 8;
    const auto *const lane2 = reinterpret_cast<const uint8_t *>(samples.lane[2]) + shift / 8;
    const auto *const lane3 = reinterpret_cast<const uint8_t *>(samples.lane[3]) + shift / 8;
    const uint32_t base = uint32_t(uint8_t(low)) * 0x01010101u;
    const uint32_t span = uint32_t(width) * 0x01010101u;
    while (end - first >= Lanes) {
        end -= Lanes;
        const unsigned offset = sizeof(uint16_t) * (end / Lanes);
        const uint32_t codes = uint32_t(lane0[offset]) | (uint32_t(lane1[offset]) << 8) |
                               (uint32_t(lane2[offset]) << 16) | (uint32_t(lane3[offset]) << 24);
        const auto hits = decisiveCodes(codes, base, span, 0x01010101u);
        if (hits) return actions[uint8_t(codes >> ((31u - unsigned(__builtin_clz(hits))) & ~7u))];
    }
    while (end > first) {
        const auto tail = action(--end);
        if (tail != Action::Ignore) return tail;
    }
    return Action::Ignore;
}
#endif

template<bool AtLeast>
unsigned findEdgeCode(const uint16_t *samples, unsigned first, unsigned end, unsigned shift, int cutoff) {
    if (first == end || cutoff < -128 || cutoff > 127) return end;
    const auto matches = [&](unsigned index) {
        const int code = int8_t(samples[index] >> shift);
        return AtLeast ? code >= cutoff : code <= cutoff;
    };
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    if (first < end && (reinterpret_cast<uintptr_t>(samples + first) & 2)) {
        if (matches(first)) return first;
        ++first;
    }
    if (end - first < 2) return first < end && matches(first) ? first : end;
    const auto *aligned = static_cast<const uint16_t *>(__builtin_assume_aligned(samples + first, 4));
    const uint32_t threshold = uint32_t(uint8_t(cutoff)) * 0x01010101u;
    const uint32_t selected = 0x00010001u << shift;
    unsigned i = 0;
    // Check eight samples before branching, then locate the first matching pair.
    for (; end - first >= 8; first += 8, i += 8) {
        uint32_t words[4];
        std::memcpy(words, aligned + i, sizeof words);
        const auto near1 = edgeMatches<AtLeast>(words[0], threshold, selected);
        const auto near2 = edgeMatches<AtLeast>(words[1], threshold, selected);
        const auto far1 = edgeMatches<AtLeast>(words[2], threshold, selected);
        const auto far2 = edgeMatches<AtLeast>(words[3], threshold, selected);
        if (near1 | near2 | far1 | far2) {
            if (near1) return first + (unsigned(__builtin_ctz(near1)) >> 4);
            if (near2) return first + 2 + (unsigned(__builtin_ctz(near2)) >> 4);
            if (far1) return first + 4 + (unsigned(__builtin_ctz(far1)) >> 4);
            return first + 6 + (unsigned(__builtin_ctz(far2)) >> 4);
        }
    }
    for (; end - first >= 4; first += 4, i += 4) {
        uint32_t firstWord, secondWord;
        std::memcpy(&firstWord, aligned + i, sizeof firstWord);
        std::memcpy(&secondWord, aligned + i + 2, sizeof secondWord);
        const auto left = edgeMatches<AtLeast>(firstWord, threshold, selected);
        const auto right = edgeMatches<AtLeast>(secondWord, threshold, selected);
        if (left | right)
            return left ? first + (unsigned(__builtin_ctz(left)) >> 4) :
                          first + 2 + (unsigned(__builtin_ctz(right)) >> 4);
    }
    if (end - first >= 2) {
        uint32_t pair;
        std::memcpy(&pair, aligned + i, sizeof pair);
        // Signed byte comparison on both ADC pairs. SEL masks out the other channel.
        const auto hits = edgeMatches<AtLeast>(pair, threshold, selected);
        if (hits) return first + (unsigned(__builtin_ctz(hits)) >> 4);
        first += 2;
    }
#endif
    while (first < end && !matches(first)) ++first;
    return first;
}

template<class Qualifies, class Mask>
[[gnu::always_inline]] inline unsigned findBurstLaneCode(const Scope::BurstSamples &samples, unsigned first, unsigned end,
                                                        unsigned shift, Qualifies qualifies, [[maybe_unused]] Mask mask) {
    const auto matches = [&](unsigned index) { return qualifies(int8_t(samples.word(index) >> shift)); };
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    constexpr unsigned Lanes = Scope::BurstPlan::Lanes;
    constexpr unsigned PairBytes = sizeof(uint16_t);
    while (first < end && first % Lanes) {
        if (matches(first)) return first;
        ++first;
    }
    // Each lane stores interleaved CH1 and CH2 bytes. Select the channel once.
    const unsigned channel = shift / 8;
    const auto *const lane0 = reinterpret_cast<const uint8_t *>(samples.lane[0]) + channel;
    const auto *const lane1 = reinterpret_cast<const uint8_t *>(samples.lane[1]) + channel;
    const auto *const lane2 = reinterpret_cast<const uint8_t *>(samples.lane[2]) + channel;
    const auto *const lane3 = reinterpret_cast<const uint8_t *>(samples.lane[3]) + channel;
    const unsigned byteEnd = PairBytes * (end / Lanes);
    for (unsigned offset = PairBytes * (first / Lanes); offset < byteEnd; offset += PairBytes) {
        const uint32_t codes = uint32_t(lane0[offset]) | (uint32_t(lane1[offset]) << 8) |
                               (uint32_t(lane2[offset]) << 16) | (uint32_t(lane3[offset]) << 24);
        const auto hits = mask(codes);
        if (hits) return (offset / PairBytes) * Lanes + (unsigned(__builtin_ctz(hits)) >> 3);
    }
    first = std::max(first, (byteEnd / PairBytes) * Lanes);
#endif
    while (first < end && !matches(first)) ++first;
    return first;
}

template<bool AtLeast>
unsigned findBurstEdge(const Scope::BurstSamples &samples, unsigned first, unsigned end, unsigned shift, int cutoff) {
    if (first == end || cutoff < -128 || cutoff > 127) return end;
    const auto qualifies = [&](int code) {
        return AtLeast ? code >= cutoff : code <= cutoff;
    };
    if (samples.interleavedCh1) {
        if (samples.neighborhoodCorrection()) {
            while (first < end && !qualifies(int8_t(samples.sample(first)))) ++first;
            return first;
        }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
        constexpr unsigned Points = 2 * Scope::BurstPlan::Lanes;
        if (end - first >= Points) {
            while (first < end && first % Points) {
                if (qualifies(int8_t(samples.sample(first)))) return first;
                ++first;
            }
        }
        if (end - first >= Points) {
            // Compare the raw lanes with separate thresholds. A positive gain
            // preserves code order, including the two unmodified rail codes.
            constexpr int LastHigh = AtLeast ? 127 : -128;
            const int high = interleavedHighCutoff<AtLeast>(samples, cutoff);
            const uint32_t selected = (AtLeast ? high > LastHigh : high < LastHigh) ? 0x00010001u : 0x01010101u;
            const uint32_t threshold = uint32_t(uint8_t(cutoff)) * 0x00010001u |
                                       uint32_t(uint8_t(std::clamp(high, -128, 127))) * 0x01000100u;
            const auto hitsFor = [&](uint16_t earlier, uint16_t later) {
                return edgeMatches<AtLeast>(earlier | (uint32_t(later) << 16), threshold, selected);
            };
            const auto firstHit = [](uint32_t hits) {
                // The HIGH byte is chronologically first. Swap only on a match.
                asm("rev16 %0, %0" : "+r" (hits));
                return unsigned(__builtin_ctz(hits)) >> 3;
            };
            for (unsigned word = first / Points; end - first >= Points; ++word, first += Points) {
                if (const auto hits = hitsFor(samples.lane[0][word], samples.lane[1][word])) return first + firstHit(hits);
                if (const auto hits = hitsFor(samples.lane[2][word], samples.lane[3][word])) return first + 4 + firstHit(hits);
            }
        }
#endif
        if (first == end) return end;
        if ((first & 1) && qualifies(int8_t(samples.word(first / 2)))) return first;
        first += first & 1;
        for (; end - first >= 2; first += 2) {
            const auto pair = samples.word(first / 2);
            if (qualifies(int8_t(samples.highCode(pair)))) return first;
            if (qualifies(int8_t(pair))) return first + 1;
        }
        if (first < end && !qualifies(int8_t(samples.highCode(samples.word(first / 2))))) ++first;
        return first;
    }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    const uint32_t threshold = uint32_t(uint8_t(cutoff)) * 0x01010101u;
    const auto mask = [&](uint32_t codes) { return edgeMatches<AtLeast>(codes, threshold, 0x01010101u); };
#else
    const auto mask = nullptr;
#endif
    return findBurstLaneCode(samples, first, end, shift, qualifies, mask);
}

unsigned findBurstOutsideBand(const Scope::BurstSamples &samples, unsigned first, unsigned end,
                              unsigned shift, int low, int high) {
    const unsigned width = unsigned(std::max(0, high - low));
    if (!width || first == end) return first;
    if (width >= 256) return end;
    const auto qualifies = [&](int code) { return unsigned(code - low) >= width; };
    if (!samples.interleavedCh1) {
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
        const uint32_t base = uint32_t(uint8_t(low)) * 0x01010101u;
        const uint32_t span = width * 0x01010101u;
        const auto mask = [&](uint32_t codes) { return decisiveCodes(codes, base, span, 0x01010101u); };
#else
        const auto mask = nullptr;
#endif
        return findBurstLaneCode(samples, first, end, shift, qualifies, mask);
    }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    constexpr unsigned Points = 2 * Scope::BurstPlan::Lanes;
    if (!samples.neighborhoodCorrection() && end - first >= Points) {
        while (first < end && first % Points) {
            if (qualifies(int8_t(samples.sample(first)))) return first;
            ++first;
        }
        if (end - first >= Points) {
            const auto [base, span, selected] = interleavedBand(samples, low, high);
            const auto hitsFor = [&](uint16_t earlier, uint16_t later) {
                return decisiveCodes(earlier | (uint32_t(later) << 16), base, span, selected);
            };
            const auto firstHit = [](uint32_t hits) {
                // Within each halfword, HIGH arrives before LOW.
                asm("rev16 %0, %0" : "+r" (hits));
                return unsigned(__builtin_ctz(hits)) >> 3;
            };
            for (unsigned word = first / Points; end - first >= Points; ++word, first += Points) {
                if (const auto hits = hitsFor(samples.lane[0][word], samples.lane[1][word])) return first + firstHit(hits);
                if (const auto hits = hitsFor(samples.lane[2][word], samples.lane[3][word])) return first + 4 + firstHit(hits);
            }
        }
    }
#endif
    while (first < end && !qualifies(int8_t(samples.sample(first)))) ++first;
    return first;
}
}

unsigned Scope::BurstPlan::repairBusGlitches(const std::array<uint16_t *, Lanes> &lanes, unsigned first,
                                            unsigned end, unsigned channels) const {
    constexpr auto suspect = [](uint8_t code) { return (code | 0x40) == 0x7f; };
    const auto wordAt = [&](unsigned index) -> uint16_t & { return lanes[index % Lanes][index / Lanes]; };
    const unsigned last = transfers * Lanes - 1;
    unsigned repaired = 0;
    const auto replace = [&](uint8_t code, int before, int after) {
        if (!suspect(code) || unsigned(before + 8) > 16 || unsigned(after + 8) > 16) return code;
        ++repaired;
        return uint8_t((before + after) / 2);
    };
    const auto repairWord = [&](unsigned index, uint16_t pair) __attribute__((noinline)) {
        const uint16_t before = wordAt(index ? index - 1 : 1);
        const uint16_t after = wordAt(index < last ? index + 1 : last - 1);
        const uint8_t low = uint8_t(pair), high = uint8_t(pair >> 8);
        uint16_t updated = pair;
        if (interleaved) {
            // HIGH then LOW are adjacent samples of CH1. At either record boundary
            // the other byte in this word is the one available neighbor.
            updated = replace(low, int8_t(high), int8_t(index < last ? after >> 8 : high));
            updated |= uint16_t(replace(high, int8_t(index ? before : low), int8_t(low))) << 8;
        } else {
            if (channels & 1) updated = (updated & 0xff00) | replace(low, int8_t(before), int8_t(after));
            if (channels & 2) updated = uint8_t(updated) |
                (uint16_t(replace(high, int8_t(before >> 8), int8_t(after >> 8))) << 8);
        }
        // A candidate exceeds the neighbor threshold itself, so adjacent candidates
        // never pass and in-place writes cannot make a later candidate eligible.
        if (updated != pair) wordAt(index) = updated;
    };
    if (interleaved) channels = 3;
    const uint32_t selected = ((channels & 1) ? 0x00010001u : 0) | ((channels & 2) ? 0x01000100u : 0);
    const auto matches = [selected](uint32_t packed) __attribute__((always_inline)) {
        // Ignore bit 6, then detect a zero in each byte after comparing with +63.
        const uint32_t diff = (packed ^ 0x3f3f3f3fu) & 0xbfbfbfbfu;
#if defined(__ARM_FEATURE_DSP)
        uint32_t zeros;
        asm("uqsub8 %0, %1, %2" : "=r"(zeros) : "r"(0x01010101u), "r"(diff) : "cc");
        return zeros & selected;
#else
        // A borrow can flag a neighboring byte. repairWord checks the original code again.
        return (diff - 0x01010101u) & ~diff & (selected << 7);
#endif
    };
    for (unsigned lane = 0; lane < Lanes; ++lane) {
        const auto *const source = lanes[lane];
        unsigned group = first;
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        // Each DMA lane is contiguous. Read two lane words with one load while
        // keeping chronological neighbor lookup in the rare repair path.
        for (; end - group >= 2; group += 2) {
            uint32_t packed;
            std::memcpy(&packed, source + group, sizeof packed);
            const uint32_t hits = matches(packed);
            if (hits & 0xffffu) repairWord(group * Lanes + lane, uint16_t(packed));
            if (hits >> 16) repairWord((group + 1) * Lanes + lane, uint16_t(packed >> 16));
        }
#endif
        for (; group < end; ++group) {
            const uint16_t pair = source[group];
            if (matches(pair) & 0xffffu) repairWord(group * Lanes + lane, pair);
        }
    }
    return repaired;
}

uint8_t Scope::BurstSamples::deskewedHigh(unsigned wordIndex, uint16_t pair) const {
    const int raw = int8_t(pair >> 8);
    if (adcRailCode(raw)) return uint8_t(raw);
    const int center = int8_t(highCode(pair));
    if (wordIndex < 2 || wordIndex + 1 >= count / 2 || adcRailCode(center)) return uint8_t(center);
    return deskewHighCode(center, int8_t(word(wordIndex - 2)), int8_t(word(wordIndex - 1)), int8_t(pair),
                          int8_t(word(wordIndex + 1)), skew.fractionQ15);
}

uint8_t Scope::BurstSamples::filteredHigh(unsigned wordIndex, uint16_t centerWord) const {
    constexpr unsigned HalfRadius = InterleaveFir::Radius / 2;
    if (wordIndex < HalfRadius || wordIndex + HalfRadius >= count / 2) return highCode(centerWord);
    const uint16_t window[] = {word(wordIndex - 2), word(wordIndex - 1), centerWord,
                               word(wordIndex + 1), word(wordIndex + 2)};
    return fir.apply(window);
}

uint8_t InterleaveFir::Kernel::apply(const uint16_t (&window)[Radius + 1]) const {
    const int center = int8_t(window[Radius / 2] >> 8) + shift;
    const auto offsetOnly = [&] { return uint8_t(std::clamp(center, -128, 127)); };
    const auto *const taps = filter->taps;
    int sum = 0;
    // While all inputs are off the rails, the offset and zero are constant.
    // Fold them into one bias and multiply the original signed ADC bytes.
    for (unsigned tap = 0; tap + 1 < Taps; tap += 2) {
        const auto pair = window[tap / 2];
        const int high = int8_t(pair >> 8), low = int8_t(pair);
        if (adcRailCode(high) || adcRailCode(high + shift) || adcRailCode(low)) return offsetOnly();
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
        uint32_t coefficients, samples;
        std::memcpy(&coefficients, taps + tap, sizeof coefficients);
        asm("sxtb16 %[samples], %[bytes]\n\t"
            "smladx %[sum], %[samples], %[coefficients], %[sum]"
            : [samples] "=&r"(samples), [sum] "+r"(sum)
            : [bytes] "r"(uint32_t(pair) | (uint32_t(pair) << 8)), [coefficients] "r"(coefficients));
#else
        sum += taps[tap] * high + taps[tap + 1] * low;
#endif
    }
    const int last = int8_t(window[Radius] >> 8);
    if (adcRailCode(last) || adcRailCode(last + shift)) return offsetOnly();
    sum += taps[Taps - 1] * last;
    const auto rounded = [](int value, int divisor) {
        return value < 0 ? -((-value + divisor / 2) / divisor) : (value + divisor / 2) / divisor;
    };
    const int correctedQ8 = center * 256 - rounded(sum * 256 + biasQ8, Unity);
    return uint8_t(std::clamp(rounded(correctedQ8, 256), -128, 127));
}

#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
namespace {
// Keep the calibrated copy separate so the packed offset-only loop retains its small register footprint.
[[gnu::noinline]] void copyGainMatchedBurst(const Scope::BurstSamples &samples, unsigned first, unsigned end,
                                            uint16_t *dest) {
    constexpr unsigned Points = 2 * Scope::BurstPlan::Lanes;
    while (first < end && first % Points) *dest++ = samples.sample(first++);
    const auto *const gains = samples.highGainCodes;
    const auto expand = [&](uint16_t pair, uint16_t *out) {
        const uint32_t codes = gains[pair >> 8] | (uint32_t(uint8_t(pair)) << 16);
        std::memcpy(out, &codes, sizeof codes);
    };
    for (unsigned i = first / Points; end - first >= Points; ++i, first += Points, dest += Points) {
        expand(samples.lane[0][i], dest);
        expand(samples.lane[1][i], dest + 2);
        expand(samples.lane[2][i], dest + 4);
        expand(samples.lane[3][i], dest + 6);
    }
    for (; first < end; ++first) *dest++ = samples.sample(first);
}
}
#endif

void Scope::BurstSamples::copy(unsigned first, unsigned length, uint16_t *dest) const {
    if (interleavedCh1) {
        const unsigned end = first + length;
        if (fir) {
            for (; first < end; ++first) *dest++ = sample(first);
            return;
        }
        if (skew.fractionQ15) {
            while (first < end && (first < 4 || (first & 1))) *dest++ = sample(first++);
            const unsigned limit = std::min(end, count >= 2 ? count - 2 : 0);
            if (first + 1 < limit) {
                unsigned index = first / 2;
                int previous2 = int8_t(word(index - 2)), previous = int8_t(word(index - 1));
                auto pair = word(index);
                // Keep the LOW neighbors in registers as the copy advances through the lanes.
                for (; first + 1 < limit; first += 2) {
                    const auto following = word(++index);
                    const int low = int8_t(pair), raw = int8_t(pair >> 8);
                    const int center = adcRailCode(raw) ? raw : int8_t(highCode(pair));
                    *dest++ = adcRailCode(center) ? uint8_t(center) :
                              deskewHighCode(center, previous2, previous, low, int8_t(following), skew.fractionQ15);
                    *dest++ = uint8_t(low);
                    previous2 = previous;
                    previous = low;
                    pair = following;
                }
            }
            for (; first < end; ++first) *dest++ = sample(first);
            return;
        }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
        if (highGainCodes) return copyGainMatchedBurst(*this, first, end, dest);
#endif
        if (first < end && (first & 1)) *dest++ = uint8_t(word(first++ / 2));
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
        constexpr unsigned Points = 2 * BurstPlan::Lanes;
        const unsigned groups = (end - first) / Points;
        if (groups) {
            const unsigned group = first / Points, phase = (first / 2) % BurstPlan::Lanes;
            const auto *const firstLane = lane[phase] + group;
            const auto *const secondLane = lane[(phase + 1) % BurstPlan::Lanes] + group + (phase + 1) / BurstPlan::Lanes;
            const auto *const thirdLane = lane[(phase + 2) % BurstPlan::Lanes] + group + (phase + 2) / BurstPlan::Lanes;
            const auto *const fourthLane = lane[(phase + 3) % BurstPlan::Lanes] + group + (phase + 3) / BurstPlan::Lanes;
            const auto correction = interleaveHighCorrection(highAdcShift);
            const auto expand = [&](uint16_t earlier, uint16_t later, uint16_t *out) {
                expandInterleavedPair(correctHighAdcBytes(earlier | (uint32_t(later) << 16), correction), out);
            };
            for (unsigned i = 0; i < groups; ++i, dest += Points) {
                expand(firstLane[i], secondLane[i], dest);
                expand(thirdLane[i], fourthLane[i], dest + 4);
            }
            first += groups * Points;
        }
#endif
        for (; end - first >= 2; first += 2) {
            const auto pair = word(first / 2);
            *dest++ = highCode(pair);
            *dest++ = uint8_t(pair);
        }
        if (first < end) *dest = highCode(word(first / 2));
        return;
    }
    constexpr unsigned Lanes = BurstPlan::Lanes;
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    // Word-align the destination before writing a group as two packed words.
    if (length >= Lanes && (reinterpret_cast<uintptr_t>(dest) & 2u)) {
        *dest++ = word(first++);
        --length;
    }
#endif
    const unsigned groups = length / Lanes;
    if (groups) {
        // Rotate the lane pointers once so every complete group starts at the requested phase.
        const unsigned group = first / Lanes, phase = first % Lanes;
        const auto *const firstLane = lane[phase] + group;
        const auto *const secondLane = lane[(phase + 1) % Lanes] + group + (phase + 1) / Lanes;
        const auto *const thirdLane = lane[(phase + 2) % Lanes] + group + (phase + 2) / Lanes;
        const auto *const fourthLane = lane[(phase + 3) % Lanes] + group + (phase + 3) / Lanes;
        for (unsigned i = 0; i < groups; ++i) {
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
            const uint32_t earlier = firstLane[i] | (uint32_t(secondLane[i]) << 16);
            const uint32_t later = thirdLane[i] | (uint32_t(fourthLane[i]) << 16);
            asm volatile("strd %1, %2, [%0], #8" : "+&r"(dest) : "r"(earlier), "r"(later) : "memory");
#else
            dest[0] = firstLane[i];
            dest[1] = secondLane[i];
            dest[2] = thirdLane[i];
            dest[3] = fourthLane[i];
            dest += Lanes;
#endif
        }
    }
    for (unsigned copied = groups * Lanes; copied < length; ++copied)
        *dest++ = word(first + copied);
}

void Scope::configureAdcTrigger(SamplePeriod period) {
    using Action = ScopeTrigger::EdgeAction;
    const auto *lookup = adcLookup_[triggerChannel_];
    const int low = lowTrigger(), high = highTrigger();
    qualifier_.configure(trigger_, triggerLevel_[triggerChannel_], low, high,
                         lookup[128], lookup[127], lookup[2] - lookup[0], period);
    // Calibrated values are monotone in signed-code order, even after rounding.
    // Find the ends of the low and high intervals, then fill the byte lookup table.
    const auto lower = trigger_.rising ? Action::Arm : Action::Cross;
    const auto upper = trigger_.rising ? Action::Cross : Action::Arm;
    const auto partition = [&](unsigned first, auto precedes) {
        unsigned end = 256;
        while (first < end) {
            const unsigned middle = (first + end) / 2;
            if (precedes(lookup[middle ^ 128])) first = middle + 1;
            else end = middle;
        }
        return first;
    };
    const unsigned lowEnd = partition(0, [&](int value) { return qualifier_.classifyEdge(value) == lower; });
    const unsigned highStart = partition(lowEnd, [&](int value) { return qualifier_.classifyEdge(value) != upper; });
    const int16_t lowCode = int(lowEnd) - 129, highCode = int(highStart) - 128;
    edgeArmCode_ = trigger_.rising ? lowCode : highCode;
    edgeCrossCode_ = trigger_.rising ? highCode : lowCode;
    if (trigger_.type == TriggerType::Transition) {
        const auto boundary = trigger_.rising ? partition(0, [&](int value) { return value < high; }) :
                                                partition(0, [&](int value) { return value <= low; });
        transitionFinishCode_ = int(boundary) - (trigger_.rising ? 128 : 129);
    }

    const auto fill = [&](unsigned first, unsigned end, Action action) {
        const unsigned start = uint8_t(first + 128);
        const unsigned count = end - first;
        const unsigned head = std::min(count, 256 - start);
        std::memset(edgeActions_ + start, int(action), head);
        if (head < count) std::memset(edgeActions_, int(action), count - head);
    };
    fill(0, lowEnd, lower);
    fill(lowEnd, highStart, Action::Ignore);
    fill(highStart, 256, upper);
}

void Scope::beginAdcBurst(SamplePeriod period, unsigned words) {
    if (!dual_) setAdcGains(0, 0);
    prepareAdc();
    setInput(Input::Live);
    const bool zeroReady = acquisitionMenu_ && interleaveRowSelected() && interleaveCalibrationReady();
    if (burstPeriod_ != period || !burstPeriod_.ticks) configureAdcTrigger(period);
    else qualifier_.reset();
    burstPeriod_ = period;
    adcWords_ += words;
    if (acquisitionMenu_ && interleaveRowSelected() && interleaveCalibrationReady() != zeroReady) {
        ++layoutRevision_;
        ++revision_;
    }
    burstCursor_ = 0;
    burstCopied_ = 0;
    burstCopySnapshot_ = nullptr;
    interleaveBurstMeasured_ = false;
}

unsigned Scope::burstRecordTarget(unsigned depth, bool sliced) {
    const bool preserveDisplay = sliced && rawAdcValid_;
    const auto current = recordInHistory_ ? recordAdcOrigin_ : DedicatedRecord;
    if (!borrowedRecord_ || !borrowedRecord_->borrowed)
        return preserveDisplay && current == DedicatedRecord ? 0 : DedicatedRecord;

    const auto *pinned = borrowedRecord_->borrowed.head;
    const auto pinnedOrigin = pinned == storage_.record ? DedicatedRecord : unsigned(pinned - storage_.history);
    const auto overlaps = [this, depth](unsigned dest, unsigned source, unsigned count) {
        if (dest == DedicatedRecord || source == DedicatedRecord) return dest == source;
        // The existing record may wrap around the end of the ring.
        return storage_.distance(dest, source) < depth || storage_.distance(source, dest) < count;
    };
    const auto after = [&](unsigned origin, unsigned count) {
        if (origin == DedicatedRecord) return DedicatedRecord;
        const auto end = storage_.advance(origin, count);
        return storage_.advance(end, end & 1u);
    };
    // Keep both published views readable. Try the ends of their allocations
    // as well as the usual slots, since a streaming record can wrap or start anywhere.
    const unsigned afterPin = after(pinnedOrigin, borrowedRecord_->count);
    const unsigned afterDisplay = preserveDisplay ? after(current, count_) : DedicatedRecord;
    for (const unsigned candidate : {DedicatedRecord, 0u, MaximumDepth, afterPin, afterDisplay}) {
        if (candidate != DedicatedRecord && depth > storage_.historyWords - candidate) continue;
        if (preserveDisplay && overlaps(candidate, current, count_)) continue;
        if (!overlaps(candidate, pinnedOrigin, borrowedRecord_->count)) return candidate;
    }
    // A wrapped streaming record can occupy parts of both history halves.
    materializeBorrowedRecord();
    return current == DedicatedRecord ? 0 : DedicatedRecord;
}

Scope::BurstResult Scope::scanAdcBurst(const BurstSamples &samples, unsigned maximum) {
    using State = BurstResult::State;
    using Action = ScopeTrigger::EdgeAction;
    const unsigned depth = recordDepth();
    if (!running_ || !burstPeriod_.hz || !burstPeriod_.ticks || samples.count < depth) return {State::Empty};
    if (samples.interleavedCh1 && (enabledChannels() != 1 || triggerChannel_ != 0 || (samples.count & 1)))
        return {State::Empty};
    if (samples.interleavedCh1) measureInterleaveOffset(samples);
    const unsigned before = pretriggerPermille_ * (depth - 1) / 1000;
    const unsigned after = depth - before - 1;
    const unsigned lastEdge = samples.count - after;
    const unsigned shift = triggerChannel_ * 8;
    const unsigned end = burstCursor_ + std::min(maximum, samples.count - burstCursor_);
    const auto complete = [&](unsigned start, int edge, unsigned origin) {
        recordInHistory_ = origin != DedicatedRecord;
        if (recordInHistory_) recordAdcOrigin_ = origin;
        recordInterleaveHighFirst_ = !(start & 1);
        recordInterleaveShift_ = samples.highAdcShift;
        recordInterleaveGainPpm_ = samples.gainPpm;
        recordInterleaveSkewPs_ = samples.skew.picoseconds;
        recordInterleaveFir_ = samples.fir ? samples.fir.filter->signature() : 0;
        recordBurst_ = true;
        publishRecord(adcPeriodNs(burstPeriod_.hz, burstPeriod_.ticks), burstPeriod_, false, edge, depth, false,
                      samples.interleavedCh1, samples.offsetCalibrated);
        if (forceSnapshot_) {
            // The local frame and the USB snapshot share the finalized samples.
            borrowRawRecord(*forceSnapshot_);
            cancelForce();
        }
        if (triggerMode_ == TriggerMode::Single) {
            running_ = false;
            ++layoutRevision_;
        }
        return BurstResult{State::Captured, start + depth - 1};
    };
    const auto copySlice = [&] {
        auto *target = burstRecordBuffer(burstCopyOrigin_);
        const auto length = std::min(maximum, depth - burstCopied_);
        samples.copy(burstCopyStart_ + burstCopied_, length, target + burstCopied_);
        burstCopied_ += length;
        if (burstCopied_ != depth) return BurstResult{State::Pending};
        burstCopied_ = 0;
        return complete(burstCopyStart_, burstCopyEdge_, burstCopyOrigin_);
    };
    const auto publish = [&](unsigned start, int edge) {
        // Deskew needs a four-neighbor interpolation for each HIGH sample.
        // Bound the longer copies so the board can check its foreground budget.
        const unsigned inlineLimit = samples.neighborhoodCorrection() ? 4 * DmaBlock : MaximumBurstDepth;
        const bool sliced = depth > inlineLimit;
        const unsigned origin = burstRecordTarget(depth, sliced);
        if (!sliced) {
            samples.copy(start, depth, burstRecordBuffer(origin));
            return complete(start, edge, origin);
        }
        burstCopyStart_ = start;
        burstCopyEdge_ = edge;
        burstCopyOrigin_ = origin;
        burstCopySnapshot_ = forceSnapshot_;
        burstCopied_ = 0;
        return copySlice();
    };
    if (forceSnapshot_ && (!burstCopied_ || forceSnapshot_ != burstCopySnapshot_)) return publish(samples.count - depth, -1);
    if (burstCopied_) return copySlice();
    const auto find = [&](unsigned first, unsigned last, bool arm) {
        const int cutoff = arm ? edgeArmCode_ : edgeCrossCode_;
        return arm != trigger_.rising ? findBurstEdge<true>(samples, first, last, shift, cutoff) :
                                       findBurstEdge<false>(samples, first, last, shift, cutoff);
    };
    if (trigger_.type == TriggerType::Edge) {
        bool armed = qualifier_.edgeArmed();
        if (burstCursor_ < before) {
            // An earlier edge cannot form a complete record. Only the last decisive code arms or disarms it.
            const unsigned skip = std::min(before, end);
            for (unsigned i = skip; i > burstCursor_;) {
                const auto action = edgeActions_[(samples.sample(--i) >> shift) & 255];
                if (action != Action::Ignore) { armed = action == Action::Arm; break; }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
                const unsigned minimum = samples.interleavedCh1 ? 32 : 8;
                if (i - burstCursor_ >= minimum && !samples.neighborhoodCorrection()) {
                    const int low = (trigger_.rising ? edgeArmCode_ : edgeCrossCode_) + 1;
                    const int high = trigger_.rising ? edgeCrossCode_ : edgeArmCode_;
                    const auto last = samples.interleavedCh1 ?
                        lastDecisiveInterleavedAction(samples, burstCursor_, i, low, high, edgeActions_) :
                        lastDecisiveBurstAction(samples, burstCursor_, i, shift, low, high - low, edgeActions_);
                    if (last != Action::Ignore) armed = last == Action::Arm;
                    break;
                }
#endif
            }
            burstCursor_ = skip;
        }
        const unsigned limit = std::min(end, lastEdge);
        if (burstCursor_ < limit) {
            if (!armed) {
                burstCursor_ = find(burstCursor_, limit, true);
                armed = burstCursor_ != limit;
                if (armed) ++burstCursor_;
            }
            if (armed) {
                const auto crossing = find(burstCursor_, limit, false);
                if (crossing != limit) return publish(crossing - before, int(before));
            }
        }
        qualifier_.setEdgeArmed(armed);
        if (end < lastEdge) { burstCursor_ = end; return {State::Pending}; }
    } else {
        const auto *lookup = adcLookup_[triggerChannel_];
        unsigned i = burstCursor_;
        const unsigned limit = i < lastEdge ? std::min(end, lastEdge) : end;
        // Revisit the lane scan after a bounded scalar run. Rejected candidates
        // may leave another long stable run within the same service slice.
        constexpr unsigned ScalarRun = 32;
        while (i < limit) {
            const unsigned first = i;
            if (qualifier_.idle()) {
                if (!qualifier_.edgeArmed()) {
                    i = find(i, limit, true);
                    if (i < limit) {
                        qualifier_.setEdgeArmed(true);
                        ++i;
                    }
                }
                if (i < limit) i = find(i, limit, false);
            } else if (qualifier_.canSkipActiveRun()) {
                unsigned next;
                if (trigger_.type == TriggerType::Transition) {
                    const int low = trigger_.rising ? edgeCrossCode_ : transitionFinishCode_ + 1;
                    const int high = trigger_.rising ? transitionFinishCode_ : edgeCrossCode_ + 1;
                    next = findBurstOutsideBand(samples, i, limit, shift, low, high);
                } else {
                    next = trigger_.rising ? findBurstEdge<false>(samples, i, limit, shift, edgeCrossCode_ - 1) :
                                             findBurstEdge<true>(samples, i, limit, shift, edgeCrossCode_ + 1);
                }
                qualifier_.advanceActiveRun(next - i);
                i = next;
            }
            // Retry only when the packed search skipped a useful part of the slice.
            const unsigned scalarEnd = i - first >= ScalarRun / 2 ? i + std::min(ScalarRun, limit - i) : limit;
            for (; i < scalarEnd; ++i) {
                const int age = qualifier_.feed(lookup[(samples.sample(i) >> shift) & 255]);
                if (age < 0 || unsigned(age) > i) continue;
                const unsigned crossing = i - unsigned(age);
                if (crossing >= before && crossing < lastEdge) return publish(crossing - before, int(before));
            }
        }
        // Past the last usable crossing, only an in-progress pulse/runt return
        // can still qualify. Its first return sample must precede lastEdge.
        if (limit < lastEdge || (limit < samples.count && qualifier_.returnAge() >= int(limit - lastEdge))) {
            burstCursor_ = limit;
            return {State::Pending};
        }
    }
    if (triggerMode_ == TriggerMode::Auto) return publish(samples.count - depth, -1);
    return {State::Empty};
}

unsigned Scope::findAdcTriggerCode(const uint16_t *block, unsigned first, unsigned end, bool arm) const {
    const unsigned shift = triggerChannel_ * 8;
    const int cutoff = arm ? edgeArmCode_ : edgeCrossCode_;
    return arm != trigger_.rising ? findEdgeCode<true>(block, first, end, shift, cutoff) :
                                   findEdgeCode<false>(block, first, end, shift, cutoff);
}

void Scope::copyAdcHistory(const uint16_t *block, unsigned count) {
    const unsigned head = std::min(count, storage_.historyWords - write_);
    copyAdcSamples(storage_.history + write_, block, head);
    if (head < count) copyAdcSamples(storage_.history, block + head, count - head);
}

unsigned Scope::scanEdgeBlock(const uint16_t *block, unsigned count, SamplePeriod period, unsigned depth,
                                unsigned beforeEdge, unsigned waitSamples) {
    using Action = ScopeTrigger::EdgeAction;
    const unsigned shift = triggerChannel_ * 8;
    const auto action = [&](unsigned index) { return edgeActions_[(block[index] >> shift) & 255]; };
    const bool automatic = triggerMode_ == TriggerMode::Auto;
    const unsigned afterEdge = depth - beforeEdge - 1;
    // This block fits beside any record it publishes, even across the history wrap.
    static_assert(FastDmaBlock <= MaximumRollDepth - MaximumStreamingDepth);
    static_assert(FastDmaBlock <= CaptureCopyLead);
    unsigned i = 0, published = 0;
    int remaining = postRemaining_;
    unsigned autoAt = automatic ? std::max(1u, waitSamples - sinceFrame_) - 1 : 0;
    bool armed = qualifier_.edgeArmed();
    const auto skipUntil = [&](unsigned end) {
        // No edge can publish here. Only the last decisive sample sets the Schmitt state.
        unsigned j = end;
        for (; j > i;) {
            const auto next = action(--j);
            if (next != Action::Ignore) { armed = next == Action::Arm; break; }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
            if (j - i >= 8) {
                const int low = (trigger_.rising ? edgeArmCode_ : edgeCrossCode_) + 1;
                const int high = trigger_.rising ? edgeCrossCode_ : edgeArmCode_;
                const auto last = lastDecisiveAction(block, i, j, shift, low, high - low, edgeActions_);
                if (last != Action::Ignore) armed = last == Action::Arm;
                break;
            }
#endif
        }
        i = end;
    };
    const auto publish = [&](int edge) {
        publishAdc(storage_.retreat(storage_.advance(write_, i), depth), streamPeriodNs_, period, edge, depth);
        lastRecordSample_ = i - 1;
        ++published;
        autoAt = i - 1 + waitSamples;
        remaining = -1;
    };

    if (historySize_ < beforeEdge) skipUntil(std::min(count, beforeEdge - historySize_));
    while (i < count) {
        if (remaining > 0) {
            const auto skipped = std::min(unsigned(remaining), count - i);
            skipUntil(i + skipped);
            remaining -= int(skipped);
            if (remaining > 0) break;
        } else {
            const unsigned end = automatic ? std::min(count, autoAt + 1) : count;
            if (!armed) {
                i = findAdcTriggerCode(block, i, end, true);
                if (i < end) { armed = true; ++i; }
            }
            if (armed) i = findAdcTriggerCode(block, i, end, false);
            if (i == end) {
                if (automatic && i == autoAt + 1) publish(-1);
                continue;
            }
            armed = false;
            ++i;
            if (afterEdge) { remaining = int(afterEdge); continue; }
        }
        publish(int(beforeEdge));
        if (triggerMode_ == TriggerMode::Single) {
            running_ = false;
            ++layoutRevision_;
            break;
        }
    }
    qualifier_.setEdgeArmed(armed);
    write_ = storage_.advance(write_, i);
    historySize_ = std::min(historySize_ + i, storage_.historyWords - 1);
    if (automatic) sinceFrame_ = i > autoAt ? waitSamples : waitSamples - (autoAt + 1 - i);
    postRemaining_ = remaining;
    return published;
}

unsigned Scope::ingestDecimatedEdgeBlock(const uint16_t *block, unsigned count, SamplePeriod period, unsigned depth,
                                         unsigned beforeEdge, unsigned waitSamples, unsigned decimation, unsigned retained) {
    const unsigned phase = nextInput_;
    alignas(4) uint16_t wrap[DmaBlock / 2];
    // The trigger scanner needs contiguous samples. Write straight into the
    // history ring unless this block straddles the end.
    const bool wraps = retained > storage_.historyWords - write_;
    auto *const compact = wraps ? wrap : storage_.history + write_;
    unsigned source = phase;
    for (unsigned i = 0; i < retained; ++i, source += decimation) compact[i] = block[source];
    if (wraps) copyAdcHistory(compact, retained);
    nextInput_ = source - count;
    const auto published = scanEdgeBlock(compact, retained, period, depth, beforeEdge, waitSamples);
    // The board timestamps a record relative to the original DMA block.
    if (published) lastRecordSample_ = phase + lastRecordSample_ * decimation;
    return published;
}

template<class Sample>
unsigned Scope::ingestAdcSamples(const Sample *block, unsigned count, SamplePeriod period, unsigned decimation,
                                 bool interleaved, int8_t interleaveShift, unsigned interleaveGainPpm,
                                 int32_t interleaveSkewPs, unsigned interleaveWords, uint32_t interleaveFir) {
    if (!active_ || !acquiring() || !block || !period.ticks || !period.hz || (!count && !interleaveWords) || !decimation ||
        count > UINT32_MAX - decimation) return 0;
    const uint64_t effectiveTicks = uint64_t(period.ticks) * decimation;
    if (effectiveTicks > UINT32_MAX) return 0;
    if (!dual_) setAdcGains(0, 0);
    if (input_ != Input::Live) setInput(Input::Live);
    period.ticks = uint32_t(effectiveTicks);
    // An empty decimated block only advances the stream's phase and raw word count.
    if (__builtin_expect(!interleaved && nextInput_ >= count, false) && autoSetup_ != AutoSetup::Searching && !forceSnapshot_ &&
        !burstPeriod_.ticks && inputDecimation_ == decimation && !(streamPeriod_ != period)) {
        nextInput_ -= count;
        adcWords_ += count;
        return 0;
    }
    prepareAdc();
    const auto *lookup = adcLookup_[triggerChannel_];
    const bool surveying = autoSetup_ == AutoSetup::Searching;
    if (surveying && applyAutoCounterHint()) return 0;
    const bool roll = !surveying && rolling();
    if (streamPeriod_ != period || inputDecimation_ != decimation || streamInterleaved_ != interleaved ||
        streamInterleaveShift_ != interleaveShift || streamInterleaveGainPpm_ != interleaveGainPpm ||
        streamInterleaveSkewPs_ != interleaveSkewPs || streamInterleaveFir_ != interleaveFir) {
        const bool updateCalibrationPanel = interleaved && acquisitionMenu_ && interleaveRowSelected() && !interleaveCalibrationReady();
        restartAdcStream();
        streamPeriod_ = period;
        streamInterleaved_ = interleaved;
        streamInterleaveShift_ = interleaveShift;
        streamInterleaveGainPpm_ = interleaveGainPpm;
        streamInterleaveSkewPs_ = interleaveSkewPs;
        streamInterleaveFir_ = interleaveFir;
        inputDecimation_ = decimation;
        streamPeriodNs_ = std::max<uint32_t>(1, adcPeriodNs(period.hz, period.ticks));
        streamAutoWaitSamples_ = 1 + 19999999u / streamPeriodNs_;
        if (autoRecordDepth() && !surveying) {
            const auto samples = screenSamples(period);
            streamAutoDepth_ = depthForScreen(samples, maximumRecordDepth());
            streamAutoDepthLimited_ = streamAutoDepth_ < samples;
            if (acquisitionMenu_ || panelPage_ == PanelPage::Capture) {
                ++layoutRevision_;
                ++revision_;
            }
        }
        if (!roll && !surveying) configureAdcTrigger(period);
        if (updateCalibrationPanel && interleaveCalibrationReady()) { ++layoutRevision_; ++revision_; }
    }
    adcWords_ += interleaved ? interleaveWords : count;
    if (!count) return 0;

    const auto periodNs = streamPeriodNs_;
    unsigned i = nextInput_;
    if (roll) cancelForce();
    if (i >= count) {
        nextInput_ = i - count;
        return 0;
    }
    const unsigned incoming = count - i;
    const unsigned kept = decimation == 1 ? incoming : incoming <= decimation ? 1 : 1 + (incoming - 1) / decimation;
    if (borrowedRecord_) preserveBorrowedHistory(kept, !roll);
    if (roll) {
        // This call always publishes a new record before yielding to the reader.
        const unsigned depth = recordDepth();
        const auto fromWrite = [&](unsigned length) {
            if (__builtin_expect(length > storage_.historyWords, false)) length %= storage_.historyWords;
            return storage_.advance(write_, length);
        };
        if (kept == 1) {
            storage_.history[write_] = uint16_t(block[i]);
        } else {
            // An oversized input block can replace the entire visible history.
            const unsigned stored = std::min(kept, depth);
            const unsigned skipped = kept - stored;
            unsigned source = i + skipped * decimation;
            const unsigned start = fromWrite(skipped);
            const unsigned head = std::min(stored, storage_.historyWords - start);
            const auto copy = [&](uint16_t *dest, unsigned length) {
                if constexpr (std::is_same_v<Sample, uint16_t>) {
                    if (decimation == 1) {
                        copyAdcSamples(dest, block + source, length);
                        source += length;
                        return;
                    }
                }
                for (unsigned j = 0; j < length; ++j, source += decimation) dest[j] = uint16_t(block[source]);
            };
            copy(storage_.history + start, head);
            if (head < stored) copy(storage_.history, stored - head);
        }
        write_ = fromWrite(kept);
        historySize_ += std::min(kept, depth - historySize_);
        rollSamples_ += kept;
        const unsigned next = i + kept * decimation;
        nextInput_ = next - count;
        lastRecordSample_ = next - decimation;
        publishAdc(storage_.retreat(write_, historySize_), periodNs, period, -1, historySize_, true);
        return 1;
    }
    preserveRecordAdc(kept);
    if (surveying) {
        // Each trial starts at the beginning of the ring and takes at most Capacity samples.
        const unsigned stored = std::min(kept, Capacity - historySize_);
        auto *dest = storage_.history + write_;
        if constexpr (std::is_same_v<Sample, uint16_t>) {
            if (decimation == 1) copyAdcSamples(dest, block + i, stored);
        }
        if (!std::is_same_v<Sample, uint16_t> || decimation != 1)
            for (unsigned j = 0, source = i; j < stored; ++j, source += decimation)
                dest[j] = uint16_t(block[source]);
        write_ += stored;
        historySize_ += stored;
        const unsigned next = i + stored * decimation;
        if (historySize_ == Capacity) {
            if (!evaluateAutoSetup(period)) return 0;
            lastRecordSample_ = next - decimation;
            return 1;
        }
        nextInput_ = next - count;
        return 0;
    }
    const unsigned depth = recordDepth();

    const unsigned beforeEdge = pretriggerPermille_ * (depth - 1) / 1000;
    const unsigned afterEdge = depth - beforeEdge - 1;
    const unsigned shift = triggerChannel_ * 8;
    const bool automatic = triggerMode_ == TriggerMode::Auto;
    const bool edgeOnly = trigger_.type == TriggerType::Edge;
    const unsigned waitSamples = std::max(depth, streamAutoWaitSamples_);
    unsigned published = 0;
    if (forceSnapshot_) {
        // With no threshold to qualify, the endpoint is known as soon as the
        // force is armed. Include any missing pretrigger history in the wait.
        const unsigned remaining = postRemaining_ >= 0 ? unsigned(postRemaining_) :
            depth - std::min(beforeEdge, historySize_);
        const unsigned accepted = std::min(kept, remaining);
        if constexpr (std::is_same_v<Sample, uint16_t>) {
            if (decimation == 1) copyAdcHistory(block + i, accepted);
        }
        if (!std::is_same_v<Sample, uint16_t> || decimation != 1)
            for (unsigned j = 0, source = i; j < accepted; ++j, source += decimation)
                storage_.history[storage_.advance(write_, j)] = uint16_t(block[source]);
        write_ = storage_.advance(write_, accepted);
        i += accepted * decimation;
        historySize_ = std::min(storage_.historyWords - 1, historySize_ + accepted);
        if (accepted < remaining) {
            postRemaining_ = int(remaining - accepted);
            if (automatic && sinceFrame_ < waitSamples)
                sinceFrame_ += std::min(accepted, waitSamples - sinceFrame_);
            nextInput_ = i - count;
            return 0;
        }
        publishAdc(storage_.retreat(write_, depth), periodNs, period, -1, depth);
        borrowRawRecord(*forceSnapshot_);
        cancelForce();
        qualifier_.reset();
        forcedStreamSample_ = lastRecordSample_ = i - decimation;
        forcedStreamSequence_ = recordRevision_;
        sinceFrame_ = 0;
        published = 1;
        if (triggerMode_ == TriggerMode::Single) {
            running_ = false;
            ++layoutRevision_;
            return published;
        }
        // An oversized input may reach the new snapshot within this same call.
        if (borrowedRecord_ && kept != accepted) preserveBorrowedHistory(kept - accepted, true);
        preserveRecordAdc(kept - accepted);
    } else if constexpr (std::is_same_v<Sample, uint16_t>) {
        if (edgeOnly) {
            if (decimation == 1 && !i && count <= FastDmaBlock) {
                copyAdcHistory(block, count);
                return scanEdgeBlock(block, count, period, depth, beforeEdge, waitSamples);
            }
            // Short DMA blocks at long timebases typically retain one sample.
            // Compact only when enough samples remain to scan as a block.
            if (count <= DmaBlock && decimation > 1 && decimation <= (count - i) / 8)
                return ingestDecimatedEdgeBlock(block, count, period, depth, beforeEdge, waitSamples, decimation, kept);
        } else if (decimation == 1 && !i && count <= FastDmaBlock &&
                   (qualifier_.idle() || qualifier_.canSkipActiveRun())) {
            // Leave the next publication boundary to the scalar loop even if the input stays stable.
            unsigned end = count;
            if (postRemaining_ > 0) end = std::min(end, unsigned(postRemaining_ - 1));
            else if (automatic) end = std::min(end, std::max(1u, waitSamples - sinceFrame_) - 1);
            if (qualifier_.idle()) {
                if (!qualifier_.edgeArmed()) {
                    i = findAdcTriggerCode(block, 0, end, true);
                    if (i < end) {
                        qualifier_.setEdgeArmed(true);
                        ++i;
                    }
                }
                if (i < end) i = findAdcTriggerCode(block, i, end, false);
            } else {
                i = trigger_.rising ? findEdgeCode<false>(block, 0, end, shift, edgeCrossCode_ - 1) :
                                      findEdgeCode<true>(block, 0, end, shift, edgeCrossCode_ + 1);
                if (trigger_.type == TriggerType::Transition && i)
                    i = trigger_.rising ? findEdgeCode<true>(block, 0, i, shift, transitionFinishCode_) :
                                          findEdgeCode<false>(block, 0, i, shift, transitionFinishCode_);
                qualifier_.advanceActiveRun(i);
            }
            if (i) {
                copyAdcHistory(block, i);
                write_ = storage_.advance(write_, i);
                historySize_ = std::min(storage_.historyWords - 1, historySize_ + i);
                if (postRemaining_ > 0) postRemaining_ -= int(i);
                if (automatic) sinceFrame_ = std::min(waitSamples, sinceFrame_ + i);
            }
        }
    }
    for (; i < count; i += decimation) {
        const auto raw = uint16_t(block[i]);
        const unsigned code = (raw >> shift) & 255;
        int age = -1;
        if (edgeOnly && std::is_same_v<Sample, uint16_t>) {
            using Action = ScopeTrigger::EdgeAction;
            // Reuse the acquisition's calibrated code classification on short blocks.
            const auto action = edgeActions_[code];
            if (action == Action::Arm) qualifier_.setEdgeArmed(true);
            else if (action == Action::Cross && qualifier_.edgeArmed()) {
                qualifier_.setEdgeArmed(false);
                age = 0;
            }
        } else age = edgeOnly ? qualifier_.feedEdge(lookup[code]) : qualifier_.feed(lookup[code]);
        storage_.history[write_] = raw;
        if (++write_ == storage_.historyWords) write_ = 0;

        unsigned late = 0;
        if (postRemaining_ >= 0) --postRemaining_;
        else if (age >= 0 && unsigned(age) + beforeEdge <= historySize_) {
            if (unsigned(age) > afterEdge) late = unsigned(age) - afterEdge;
            postRemaining_ = late ? 0 : int(afterEdge) - age;
        }

        if (historySize_ < storage_.historyWords - 1) ++historySize_;
        if (automatic && sinceFrame_ < waitSamples) ++sinceFrame_;
        if (postRemaining_ == 0) {
            publishAdc(storage_.retreat(write_, depth + late), periodNs, period, int(beforeEdge), depth);
            lastRecordSample_ = i;
            lastRecordLag_ = late;
            ++published;
            postRemaining_ = -1;
            sinceFrame_ = 0;
            if (triggerMode_ == TriggerMode::Single) {
                running_ = false;
                ++layoutRevision_;
                return published;
            }
            const unsigned tail = count - i - 1;
            preserveRecordAdc(decimation == 1 ? tail : tail / decimation);
        } else if (postRemaining_ < 0 && automatic && sinceFrame_ >= waitSamples) {
            publishAdc(storage_.retreat(write_, depth), periodNs, period, -1, depth);
            const unsigned tail = count - i - 1;
            preserveRecordAdc(decimation == 1 ? tail : tail / decimation);
            lastRecordSample_ = i;
            ++published;
            sinceFrame_ = 0;
        }
    }
    nextInput_ = i - count;
    return published;
}

Scope::AdcPlan Scope::adcPlan(uint32_t timerHz, int microsecondsPerDiv) {
    return microsecondsPerDiv > 0 ? adcPlanNs(timerHz, uint64_t(microsecondsPerDiv) * 1000) : AdcPlan{};
}

namespace {
Scope::AdcPlan planAdcRate(uint32_t timerHz, uint64_t nanosecondsPerDiv, unsigned samples, unsigned minimumTicks) {
    constexpr uint64_t TimebaseFactor = 100000000;
    const uint64_t divisor = samples * TimebaseFactor;
    constexpr uint64_t TimerLimit = 65536;
    if (!timerHz || !nanosecondsPerDiv || nanosecondsPerDiv > (UINT64_MAX - (divisor - 1)) / timerHz) return {};
    const uint64_t ticks = (uint64_t(timerHz) * nanosecondsPerDiv + divisor - 1) / divisor;
    // Keep the screen plan's 20 ms/div clock as the slowest unprescaled clock.
    constexpr uint64_t ScreenDivisor = Scope::StreamingScreenSamples * TimebaseFactor;
    const uint64_t rawLimit = std::clamp<uint64_t>((uint64_t(timerHz) * 20000000 + ScreenDivisor - 1) /
                                                ScreenDivisor, minimumTicks, TimerLimit);
    const uint64_t decimation = (ticks + rawLimit - 1) / rawLimit;
    return {uint32_t(std::max<uint64_t>(minimumTicks, (ticks + decimation - 1) / decimation)), uint32_t(decimation)};
}
}

Scope::AdcPlan Scope::adcPlanNs(uint32_t timerHz, uint64_t nanosecondsPerDiv) {
    // Project 384 of the default 512 samples across the ten divisions.
    return planAdcRate(timerHz, nanosecondsPerDiv, StreamingScreenSamples, 4);
}

unsigned Scope::streamingSampleTarget() const {
    return recordRate_ && autoSetup_ != AutoSetup::Searching && !sweepOwnsCapture_ && !rolling() ?
           std::max(StreamingScreenSamples, autoRecordDepth() ? Capacity : recordDepth()) : StreamingScreenSamples;
}

Scope::AdcPlan Scope::streamingAdcPlan(uint32_t timerHz) const {
    const auto minDacTicks = dacStreaming_ ? dacMinimumTicks() : 1u;
    if (const auto divider = activeSampleDivider()) return {std::max(divider, minDacTicks), 1};
    const auto target = streamingSampleTarget();
    if (target == StreamingScreenSamples) return planAdcRate(timerHz, acquisitionTimebaseNs(), target, std::max(4u, minDacTicks));
    const auto minimum = std::max<uint32_t>(adcPlanNs(timerHz, TimeNs[fastTimebase_ ? FastStreamingTimebase : StandardTimebase]).ticks,
                                            minDacTicks);
    return planAdcRate(timerHz, acquisitionTimebaseNs(), target, minimum);
}

uint32_t Scope::adcPeriodNs(uint32_t timerHz, uint32_t ticks) {
    return timerHz ? uint32_t((uint64_t(ticks) * 1000000000 + timerHz / 2) / timerHz) : 0;
}

bool Scope::prepareTransfer() {
    auto status = TransferStatus::NeedsHold;
    if (!running_ && pairedRecord())
        status = voltage(0) && voltage(1) ? TransferStatus::Measuring : TransferStatus::NeedsCalibration;
    const bool eligible = status == TransferStatus::Measuring;
    if (eligible && transferBound_ && transferRecord_ == recordRevision_ &&
        transferProbes_[0] == probe_[0] && transferProbes_[1] == probe_[1]) return false;
    if (!eligible && !transferBound_ && transferPoint_.status == status) return false;
    transferBound_ = eligible;
    transferRecord_ = recordRevision_;
    transferProbes_[0] = probe_[0];
    transferProbes_[1] = probe_[1];
    transferPoint_ = {};
    transferPoint_.status = status;
    transferResponse_ = {};
    transferTone_ = {};
    return true;
}

uint32_t Scope::impedanceReferenceMilliohms() const {
    return impedanceMode_ ? impedanceReferences_.value() : ImpedanceReferenceProfiles::presetValue(impedanceReference_);
}

ImpedanceResult Scope::impedanceResult() const {
    if (impedanceMode_) return impedanceResult(impedancePoint_);
    if (!impedancePanel() || transferPoint_.status != TransferStatus::Ready) return {};
    return dividerImpedance(transferResponse_, transferPoint_.frequencyMilliHz, impedanceReferenceMilliohms());
}

ImpedanceResult Scope::impedanceResult(unsigned index) const {
    if (index >= impedanceMeasured_) return {};
    const auto &point = impedancePoints_[index];
    const auto reference = impedanceRemoteReference_ ? impedanceRemoteReference_ : impedanceReferenceMilliohms();
    return dividerImpedance(point.response, point.frequencyMilliHz, reference);
}

Scope::ImpedanceReading Scope::impedanceAttempt(unsigned ordinal) const {
    for (unsigned i = 0; i < impedanceMeasured_; ++i) {
        const auto &point = impedancePoints_[i];
        if (point.ordinal == ordinal)
            return {point.frequencyMilliHz, impedanceResult(i), TransferStatus::Ready, point.calibrated};
    }
    for (unsigned i = 0; i < impedanceFailureCount_; ++i) {
        const auto &point = impedanceFailures_[i];
        if (point.ordinal == ordinal) return {point.frequencyMilliHz, {}, point.status, false};
    }
    return {};
}

void Scope::beginImpedanceMeasurement(uint32_t referenceMilliohms) {
    if (++impedanceRunId_ == 0) ++impedanceRunId_;
    impedanceRemoteReference_ = referenceMilliohms;
    impedanceMeasured_ = impedanceSkipped_ = impedancePoint_ = impedanceFailureCount_ = 0;
    impedanceFailure_ = TransferStatus::NoFrame;
    impedanceRunSource_ = impedanceSource_;
    sweepCancel_ = false;
    setSweepState(SweepState::Requested);
}

bool Scope::startRemoteImpedance(const Generator &generator, unsigned startHz, unsigned stopHz,
                                uint32_t referenceMilliohms, unsigned averages, bool pwm) {
    if (!impedanceMode_ || impedancePage_ != ImpedancePage::Main || sweepRunning() ||
        !generator.available() || generator.enabled() || !dual_ || startHz < 100 ||
        (stopHz && stopHz <= startHz) || std::max(startHz, stopHz) > generator.sweepMaximumMilliHz(pwm) / 1000 ||
        referenceMilliohms < ImpedanceReferenceProfiles::Minimum || referenceMilliohms > ImpedanceReferenceProfiles::Maximum)
        return false;
    const auto &tones = SweepPreferences::Frequencies;
    const auto start = std::find(std::begin(tones), std::end(tones), startHz);
    const auto stop = stopHz ? std::find(std::begin(tones), std::end(tones), stopHz) : start;
    const auto average = std::find(std::begin(ImpedanceAverages), std::end(ImpedanceAverages), averages);
    if (start == std::end(tones) || stop == std::end(tones) || average == std::end(ImpedanceAverages)) return false;
    impedanceStart_ = uint8_t(start - std::begin(tones));
    impedanceStop_ = uint8_t(stop - std::begin(tones));
    impedanceAverage_ = uint8_t(average - std::begin(ImpedanceAverages));
    impedanceSweeping_ = stopHz != 0;
    impedancePwm_ = pwm;
    impedanceSetting_ = ImpedanceSetting::Measure;
    beginImpedanceMeasurement(referenceMilliohms);
    return true;
}

bool Scope::cancelRemoteImpedance(uint32_t run) {
    if (!run || run != impedanceRunId_ || !impedanceMode_ || impedanceCalibrating() || !sweepRunning()) return false;
    sweepCancel_ = true;
    return true;
}

unsigned Scope::impedanceStartHz() const { return SweepPreferences::Frequencies[impedanceStart_]; }
unsigned Scope::impedanceStopHz() const { return impedanceSweeping_ ? SweepPreferences::Frequencies[impedanceStop_] : 0; }

unsigned Scope::impedanceResultFrequency() const {
    return impedanceMeasured_ ? (impedancePoints_[impedancePoint_].frequencyMilliHz + 500) / 1000 : 0;
}

TransferStatus Scope::impedanceResultStatus() const {
    return impedanceMeasured_ ? TransferStatus::Ready : impedanceFailure_;
}

void Scope::prepareImpedanceTone() {
    impedanceAutoDrive_ = ImpedanceAutoStart;
    impedanceCalFixedRanges_ = false;
    impedancePreferredCal_ = nullptr;
    impedanceCalRangeTried_ = false;
    if (!impedanceCalibrating()) return;
    // Learn the input ranges separately for DAC sine and PWM. A shared
    // source can be much larger than the signal across the part.
    const auto &pair = impedanceRangeHistory_[impedanceCalPwm_][impedanceTone_];
    if (pair.probe[0] != probeScale(0) || pair.probe[1] != probeScale(1)) return;
    sweepRanges_[0] = pair.range[0];
    sweepRanges_[1] = pair.range[1];
    impedanceCalFixedRanges_ = true;
}

void Scope::prepareImpedancePass(const Generator &generator) {
    if (impedanceCalibrating() && SweepPreferences::Frequencies[impedanceStart_] > generator.sweepMaximumMilliHz() / 1000)
        impedanceCalPwm_ = true;
    const auto maximum = generator.sweepMaximumMilliHz(impedanceSweepPwm()) / 1000;
    impedanceTone_ = impedanceStart_;
    impedanceEndTone_ = impedanceSweeping_ ? impedanceStop_ : impedanceStart_;
    while (impedanceTone_ && SweepPreferences::Frequencies[impedanceTone_] > maximum) --impedanceTone_;
    while (impedanceEndTone_ > impedanceTone_ && SweepPreferences::Frequencies[impedanceEndTone_] > maximum) --impedanceEndTone_;
    if (!impedanceCalibrating()) {
        impedanceStart_ = impedanceTone_;
        if (impedanceSweeping_) impedanceStop_ = impedanceEndTone_;
    }
    sweepRanges_[0] = analogRange(0);
    sweepRanges_[1] = analogRange(1);
    prepareImpedanceTone();
}

unsigned Scope::nextImpedanceTone() const {
    return std::min(unsigned(impedanceTone_) + (impedanceSweepPwm() ? 3u : 1u), unsigned(impedanceEndTone_));
}

unsigned Scope::impedancePwmBins() const {
    if (impedanceTone_ == impedanceEndTone_) return 1;
    const auto base = SweepPreferences::Frequencies[impedanceTone_];
    const auto next = SweepPreferences::Frequencies[nextImpedanceTone()];
    // Stop before the next fundamental. That tone will be measured on its own.
    return std::min(unsigned(impedancePwmAverages_.size()), ((next - 1) / base + 1) / 2);
}

bool Scope::advanceImpedanceTone(Generator &generator) {
    if (impedanceTone_ == impedanceEndTone_) {
        if (impedanceCalibrating() && !impedanceCalPwm_) {
            impedanceCalPwm_ = true;
            prepareImpedancePass(generator);
            return true;
        }
        if (!impedanceCalibrating()) impedanceSetting_ = ImpedanceSetting::Result;
        finishSweep(generator, SweepState::Done);
        return false;
    }
    impedanceTone_ = uint8_t(nextImpedanceTone());
    prepareImpedanceTone();
    return true;
}

void Scope::saveImpedancePoint(TransferStatus status, TransferVector response, uint32_t frequencyMilliHz, unsigned nominalHz) {
    if (impedanceCalibrating()) {
        if (status == TransferStatus::Ready) recordImpedanceCalibration(response, frequencyMilliHz);
        return;
    }
    const bool calibrated = status == TransferStatus::Ready && correctImpedanceResponse(response, frequencyMilliHz);
    const auto reference = impedanceRemoteReference_ ? impedanceRemoteReference_ : impedanceReferenceMilliohms();
    const auto result = status == TransferStatus::Ready
        ? dividerImpedance(response, frequencyMilliHz, reference) : ImpedanceResult{};
    const auto ordinal = uint8_t(impedanceMeasured_ + impedanceSkipped_);
    if (result.valid && (result.esrOhms >= 0 || result.inductanceHenries > 0) && impedanceMeasured_ < std::size(impedancePoints_)) {
        impedancePoints_[impedanceMeasured_++] = {response, frequencyMilliHz, nominalHz, ordinal, calibrated};
        impedanceRangeHistory_[impedancePwm_][impedanceTone_] = {
            {recordProbe_[0], recordProbe_[1]}, {uint8_t(sweepRanges_[0]), uint8_t(sweepRanges_[1])}};
    } else {
        if (impedanceFailureCount_ < std::size(impedanceFailures_))
            impedanceFailures_[impedanceFailureCount_++] = {frequencyMilliHz, status, ordinal};
        ++impedanceSkipped_;
        impedanceFailure_ = status;
    }
}

void Scope::recordImpedanceCalibration(TransferVector response, uint32_t frequencyMilliHz) {
    // With both probes on the same node the ratio should be close to unity.
    const double error = response.real - 1;
    auto &count = impedanceCalCount_[impedanceCalPwm_];
    auto &pending = impedancePendingCalibration_[impedanceCalPwm_];
    if (error * error + response.imag * response.imag > .25 * .25 || count >= pending.size()) return;
    auto &point = pending[count++];
    point = {response, recordPeriod_, frequencyMilliHz, impedanceCalPwm_ ? sweepFrequencyMilliHz_ : 0,
             {recordProbe_[0], recordProbe_[1]}, {uint8_t(sweepRanges_[0]), uint8_t(sweepRanges_[1])},
             {recordAnalogPosition_[0], recordAnalogPosition_[1]}, {recordMultiplier_[0], recordMultiplier_[1]}};
}

const Scope::ImpedanceCalibrationPoint *Scope::findImpedanceCalibration(uint32_t frequencyMilliHz) const {
    if (!frequencyMilliHz) return nullptr;
    const auto excitation = impedancePwm_ ? sweepFrequencyMilliHz_ : 0;
    const auto &calibration = impedanceCalibration_[impedancePwm_];
    const auto match = std::find_if(calibration.begin(), calibration.end(), [&](const auto &entry) {
        return entry.frequencyMilliHz == frequencyMilliHz && entry.excitationMilliHz == excitation;
    });
    return match == calibration.end() ? nullptr : &*match;
}

bool Scope::matchesImpedanceCalibration(const ImpedanceCalibrationPoint &point) const {
    if (point.period != recordPeriod_) return false;
    for (unsigned ch = 0; ch < 2; ++ch) {
        if (point.probe[ch] != recordProbe_[ch] || Volts[point.range[ch]] != recordMillivoltsDiv_[ch] ||
            point.position[ch] != recordAnalogPosition_[ch] || point.multiplier[ch] != recordMultiplier_[ch]) return false;
    }
    return true;
}

bool Scope::correctImpedanceResponse(TransferVector &response, uint32_t frequencyMilliHz) const {
    const auto *point = findImpedanceCalibration(frequencyMilliHz);
    if (!point || !matchesImpedanceCalibration(*point)) return false;
    auto factor = point->response;
    if (impedanceRunSource_ == 0) {
        const double power = factor.real * factor.real + factor.imag * factor.imag;
        factor = {factor.real / power, -factor.imag / power};
    }
    response = {response.real * factor.real - response.imag * factor.imag,
                response.real * factor.imag + response.imag * factor.real};
    return true;
}

void Scope::impedanceReferenceKey(Key key) {
    using Profiles = ImpedanceReferenceProfiles;
    if (impedanceReferenceEditor()) {
        if (key == Key::Menu) {
            impedanceReferences_.milliohms[impedanceReferenceRow_] = impedanceReferenceDraft_;
            impedanceReferences_.selected = impedanceReferenceRow_ + 1;
            impedancePage_ = ImpedancePage::Main;
        } else if (key == Key::F4) {
            impedancePage_ = ImpedancePage::ReferencePicker;
        } else if (key == Key::Left || key == Key::Right) {
            impedanceReferenceDigit_ = uint8_t(std::clamp(int(impedanceReferenceDigit_) + (key == Key::Left ? 1 : -1), 0, 8));
        } else if (key == Key::Up || key == Key::Down) {
            constexpr int32_t Steps[]{1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000};
            const auto step = Steps[impedanceReferenceDigit_] * (key == Key::Up ? 1 : -1);
            const auto value = int32_t(impedanceReferenceDraft_) + step;
            impedanceReferenceDraft_ = uint32_t(std::clamp(value, int32_t(Profiles::Minimum), int32_t(Profiles::Maximum)));
        } else return;
    } else if (key == Key::Up || key == Key::Down) {
        const auto count = impedanceReferencePresets() ? Profiles::PresetCount : Profiles::Count + 1;
        impedanceReferenceRow_ = uint8_t(menuSelection(key, impedanceReferenceRow_, 0, count));
    } else if (impedanceReferencePresets()) {
        if (key == Key::F4) {
            impedanceReferenceRow_ = Profiles::Count;
            impedancePage_ = ImpedancePage::ReferencePicker;
        } else if (key == Key::Menu) {
            impedanceReferences_.preset = impedanceReferenceRow_;
            impedanceReferences_.selected = 0;
            impedancePage_ = ImpedancePage::Main;
        } else return;
    } else if (key == Key::F4) {
        impedancePage_ = ImpedancePage::Main;
    } else if (impedanceReferenceRow_ == Profiles::Count) {
        if (key != Key::Menu) return;
        impedanceReferenceRow_ = impedanceReferences_.preset;
        impedancePage_ = ImpedancePage::ReferencePresets;
    } else if (key == Key::Menu || key == Key::F2) {
        const auto saved = impedanceReferences_.milliohms[impedanceReferenceRow_];
        if (key == Key::Menu && saved) {
            impedanceReferences_.selected = impedanceReferenceRow_ + 1;
            impedancePage_ = ImpedancePage::Main;
        } else {
            impedanceReferenceDraft_ = saved ? saved : impedanceReferences_.value();
            impedanceReferenceDigit_ = 3;
            impedancePage_ = ImpedancePage::ReferenceEditor;
        }
    } else return;
    ++layoutRevision_;
    ++revision_;
}

void Scope::impedanceKey(Key key) {
    using Field = ImpedanceSetting;
    if (key == Key::Mode) {
        transferPanel_ = false;
    } else if (impedanceReferencePicker() || impedanceReferencePresets() || impedanceReferenceEditor()) {
        impedanceReferenceKey(key);
        return;
    } else if (impedanceWiring()) {
        if (key == Key::F4) impedancePage_ = ImpedancePage::Main;
        else if (key == Key::Right) impedancePage_ = ImpedancePage::WiringCalibration;
        else if (key == Key::Left) impedancePage_ = ImpedancePage::Wiring;
        else return;
    } else if (impedanceCalibrating()) {
        if (sweepRunning()) {
            if (key != Key::Menu && key != Key::F4) return;
            sweepCancel_ = true;
        } else if (key == Key::F4) {
            impedancePage_ = ImpedancePage::Advanced;
            setSweepState(impedanceBeforeCalibration_);
        } else if (key == Key::Menu) {
            impedanceCalPwm_ = false;
            for (unsigned mode = 0; mode < 2; ++mode) {
                impedanceCalCount_[mode] = 0;
                impedancePendingCalibration_[mode].fill({});
            }
            sweepCancel_ = false;
            setSweepState(SweepState::Requested);
        } else return;
    } else if (impedanceAdvanced() && key == Key::F4) {
        impedancePage_ = ImpedancePage::Main;
        impedanceSetting_ = Field::Advanced;
    } else if (key == Key::F4) {
        transferPanel_ = false;
    } else if (sweepRunning()) {
        if (key != Key::Menu) return;
        sweepCancel_ = true;
    } else if (key == Key::Up || key == Key::Down) {
        const int direction = key == Key::Down ? 1 : -1;
        const auto first = impedanceAdvanced() ? Field::Excitation : Field::Wiring;
        const auto last = impedanceAdvanced() ? Field::Calibrate : Field::Result;
        impedanceSetting_ = Field(std::clamp(int(impedanceSetting_) + direction, int(first), int(last)));
    } else if (key == Key::Menu && impedanceSetting_ == Field::Reference) {
        impedanceReferenceRow_ = impedanceReferences_.selected ? impedanceReferences_.selected - 1 : 0;
        impedancePage_ = ImpedancePage::ReferencePicker;
    } else if (key == Key::Menu && impedanceSetting_ == Field::Wiring) {
        impedancePage_ = ImpedancePage::Wiring;
    } else if (key == Key::Menu && impedanceSetting_ == Field::Advanced) {
        impedancePage_ = ImpedancePage::Advanced;
        impedanceSetting_ = Field::Excitation;
    } else if (key == Key::Menu && impedanceSetting_ == Field::Calibrate) {
        impedancePage_ = ImpedancePage::Calibration;
        impedanceBeforeCalibration_ = sweepState_;
        setSweepState(SweepState::Idle);
    } else if (key == Key::Menu && impedanceSetting_ == Field::Measure) {
        beginImpedanceMeasurement();
    } else if (key == Key::Left || key == Key::Right) {
        const int direction = key == Key::Right ? 1 : -1;
        constexpr int MinTone = 6; // 100 Hz
        const int maxTone = impedancePwm_ ? int(std::size(SweepPreferences::Frequencies)) - 1 : std::max(MinTone, int(sweepLastFixedStep_));
        switch (impedanceSetting_) {
        case Field::Reference:
            impedanceReferences_.preset = uint8_t(std::clamp(int(impedanceReferences_.preset) + direction, 0,
                                                             int(ImpedanceReferenceProfiles::PresetCount) - 1));
            impedanceReferences_.selected = 0;
            break;
        case Field::Frequency:
            impedanceStart_ = uint8_t(std::clamp(int(impedanceStart_) + direction, MinTone, maxTone));
            impedanceStop_ = std::clamp(impedanceStop_, impedanceStart_, uint8_t(maxTone));
            break;
        case Field::SweepTo:
            if (impedanceSweeping_ && direction > 0)
                impedanceStop_ = uint8_t(std::min(int(impedanceStop_) + 1, maxTone));
            else if (impedanceSweeping_ && impedanceStop_ > impedanceStart_)
                --impedanceStop_;
            else
                impedanceSweeping_ = direction > 0;
            break;
        case Field::Excitation:
            impedancePwm_ = direction > 0;
            break;
        case Field::Drive:
            if (impedancePwm_) return;
            impedanceDrive_ = uint8_t(std::clamp(int(impedanceDrive_) + 5 * direction, 0, 100));
            break;
        case Field::Average:
            impedanceAverage_ = uint8_t(std::clamp(int(impedanceAverage_) + direction, 0,
                                                  int(std::size(ImpedanceAverages)) - 1));
            break;
        case Field::Source: {
            const unsigned from = impedanceSource_ < 2 ? unsigned(displayChannel(impedanceSource_)) + 1 : 0;
            const int next = std::clamp(int(from) + direction, 0, 2);
            impedanceSource_ = uint8_t(next ? (next - 1) ^ unsigned(swapChannels()) : 2);
            break;
        }
        case Field::Graph:
            impedanceGraph_ = ImpedanceGraph(std::clamp(int(impedanceGraph_) + direction, 0, int(ImpedanceGraph::Count) - 1));
            break;
        case Field::Result:
            impedancePoint_ = uint8_t(std::clamp(int(impedancePoint_) + direction, 0, std::max(0, int(impedanceMeasured_) - 1)));
            break;
        default: return;
        }
    } else return;
    ++layoutRevision_;
    ++revision_;
}

void Scope::transferKey(Key key) {
    if (impedancePanel() && (key == Key::Left || key == Key::Right)) {
        const auto next = std::clamp(int(impedanceReference_) + (key == Key::Right ? 1 : -1), 0, int(ImpedanceReferenceProfiles::PresetCount) - 1);
        if (next != impedanceReference_) {
            impedanceReference_ = uint8_t(next);
            ++layoutRevision_;
            ++revision_;
        }
        return;
    }
    if (sweepResultsPage_) {
        if (key == Key::F4 || key == Key::F2 || key == Key::Menu || key == Key::Mode) {
            sweepResultsPage_ = false;
            ++layoutRevision_;
            ++revision_;
        }
        return;
    }
    if (sweepPage_ && key == Key::Power) {
        toggleExport(ExportKind::Sweep);
        return;
    }
    const bool exporting = exportStatus_ == ExportStatus::Requested || exportStatus_ == ExportStatus::Sending ||
                           exportStatus_ == ExportStatus::Finalizing;
    if (exporting && (key == Key::F1 || key == Key::F2 || key == Key::F3)) return;
    if (sweepPage_ && sweepMeasured_ && sweepEditing() && (key == Key::F4 || key == Key::F2)) {
        sweepEditing_ = false;
    } else if (key == Key::Menu && sweepPage_ && sweepMeasured_ && !sweepRunning() && !sweepEditing()) {
        sweepView_ = SweepView((unsigned(sweepView_) + 1) % unsigned(SweepView::Count));
    } else if (key == Key::F4 || key == Key::Menu || key == Key::Mode) {
        transferPanel_ = false;
        measurementMenu_ = true;
    } else if (key == Key::F2 && !sweepRunning()) {
        setExportStatus(ExportStatus::Idle);
        if (sweepPage_ && sweepMeasured_) {
            sweepResultsPage_ = true;
        } else {
            sweepPage_ = !sweepPage_;
            sweepEditing_ = false;
            if (!sweepPage_) prepareTransfer();
        }
    } else if (!sweepPage_) return;
    else if (key == Key::F1) {
        if (sweepRunning()) {
            sweepCancel_ = true;
            ++revision_;
        }
        else {
            setExportStatus(ExportStatus::Idle);
            sweepCancel_ = false;
            setSweepState(SweepState::Requested);
        }
        return;
    } else if (sweepRunning()) return;
    else if (key == Key::F3) {
        sweepSetting_ = SweepSetting((unsigned(sweepSetting_) + 1) % unsigned(SweepSetting::Count));
        if (sweepSetting_ == SweepSetting::Low && sweep_.drive != SweepPreferences::Drive::Custom)
            sweepSetting_ = SweepSetting::Settle;
        sweepEditing_ = true;
        setExportStatus(ExportStatus::Idle);
        ++layoutRevision_;
        ++revision_;
        return;
    } else if (!sweepEditing() && key == Key::Hold) {
        sweepSelectedCursor_ ^= 1;
    } else if (!sweepEditing() && (key == Key::Up || key == Key::Down)) {
        if (sweepView_ == SweepView::Table) {
            auto &cursor = sweepCursors_[sweepSelectedCursor_];
            const int step = key == Key::Up ? -int(SweepTableRows) : int(SweepTableRows);
            const auto next = unsigned(std::clamp(int(cursor) + step, 0, int(sweepMeasured_) - 1));
            if (cursor == next) return;
            cursor = next;
            sweepCursorMarkers_[sweepSelectedCursor_] = BodeMarker::None;
        } else if (!jumpSweepMarker(key == Key::Down)) return;
    } else if (key == Key::Left || key == Key::Right ||
               ((sweepSetting_ == SweepSetting::Low || sweepSetting_ == SweepSetting::High) && (key == Key::Up || key == Key::Down))) {
        const int direction = key == Key::Right || key == Key::Up ? 1 : -1;
        if (!sweepEditing()) {
            auto &cursor = sweepCursors_[sweepSelectedCursor_];
            const unsigned next = unsigned(std::clamp(int(cursor) + direction, 0, int(sweepMeasured_) - 1));
            if (cursor == next) return;
            cursor = next;
            sweepCursorMarkers_[sweepSelectedCursor_] = BodeMarker::None;
        }
        else switch (sweepSetting_) {
        case SweepSetting::Start: {
            const auto grid = pendingSweepGrid();
            sweep_.start = uint8_t(std::clamp(int(grid.start) + direction, 0, int(grid.maximumStart())));
            break;
        }
        case SweepSetting::Stop: {
            const int last = sweepLastFixedStep_;
            const int current = sweep_.stop > last ? last + 1 : sweep_.stop;
            const auto start = pendingSweepGrid().start;
            const auto next = std::clamp(current + direction, int(start) + 1, last + 1);
            sweep_.start = start;
            sweep_.stop = uint8_t(next > last ? SweepPreferences::Limit : unsigned(next));
            break;
        }
        case SweepSetting::Average:
            sweep_.averages = uint8_t(std::clamp(int(sweep_.averages) + direction, 0, int(std::size(SweepPreferences::Averages)) - 1));
            break;
        case SweepSetting::Settle:
            sweep_.settle = uint8_t(std::clamp(int(sweep_.settle) + direction, 0, int(std::size(SweepPreferences::SettleMs)) - 1));
            break;
        case SweepSetting::Density:
            sweep_.density = uint8_t(std::clamp(int(sweep_.density) + direction, 0, int(std::size(SweepPreferences::PointsPerDecade)) - 1));
            break;
        case SweepSetting::Drive:
            sweep_.drive = SweepPreferences::Drive(std::clamp(int(sweep_.drive) + direction, 0, int(SweepPreferences::Drive::Count) - 1));
            break;
        case SweepSetting::Low:
        case SweepSetting::High: {
            const auto step = key == Key::Up || key == Key::Down ? direction * 100 : direction;
            if (sweepSetting_ == SweepSetting::Low) sweep_.low = uint16_t(std::clamp(int(sweep_.low) + step, 0, int(sweep_.high) - 1));
            else sweep_.high = uint16_t(std::clamp(int(sweep_.high) + step, int(sweep_.low) + 1, 4095));
            break;
        }
        default: return;
        }
    } else return;
    ++layoutRevision_;
    ++revision_;
}

bool Scope::jumpSweepMarker(bool forward) {
    auto &current = sweepCursorMarkers_[sweepSelectedCursor_];
    unsigned index = unsigned(current);
    constexpr unsigned Named = unsigned(BodeMarker::Count) - 1;
    for (unsigned i = 0; i < Named; ++i) {
        index = forward ? index % Named + 1 : index <= 1 ? Named : index - 1;
        const auto marker = BodeMarker(index);
        const bool phase = marker >= BodeMarker::PhaseZero;
        if ((phase && sweepView_ == SweepView::Gain) || (!phase && sweepView_ == SweepView::Phase)) continue;
        const auto &crossing = sweepResults_.marker(marker);
        if (!crossing.frequencyMilliHz || crossing.pointIndex >= sweepMeasured_) continue;
        if (marker == current) return false;
        current = marker;
        sweepCursors_[sweepSelectedCursor_] = crossing.pointIndex;
        return true;
    }
    return false;
}

unsigned Scope::sweepAverages() const { return SweepPreferences::Averages[shownSweepSettings().averages]; }

void Scope::setSweepLimit(uint32_t milliHz) {
    if (milliHz <= 1000) return;
    sweepLimitMilliHz_ = milliHz;
    const auto &frequencies = SweepPreferences::Frequencies;
    sweepLastFixedStep_ = uint8_t(std::upper_bound(std::begin(frequencies), std::end(frequencies), milliHz / 1000) - frequencies - 1);
}

Scope::SweepGrid Scope::pendingSweepGrid() const {
    SweepGrid grid;
    grid.fixedStop = std::min(sweep_.stop, sweepLastFixedStep_);
    grid.atLimit = sweep_.stop > sweepLastFixedStep_;
    grid.endMilliHz = grid.atLimit ? sweepLimitMilliHz_ : SweepPreferences::Frequencies[grid.fixedStop] * 1000;
    grid.start = uint8_t(std::min<unsigned>(sweep_.start, grid.maximumStart()));
    grid.density = uint8_t(SweepPreferences::PointsPerDecade[sweep_.density]);
    return grid;
}

Scope::SweepGrid Scope::shownSweepGrid() const { return showSweepRun() ? sweepRunGrid_ : pendingSweepGrid(); }

uint32_t Scope::SweepGrid::startMilliHz() const { return SweepPreferences::Frequencies[start] * 1000; }

unsigned Scope::SweepGrid::maximumStart() const {
    return fixedStop - unsigned(endMilliHz == SweepPreferences::Frequencies[fixedStop] * 1000);
}

static unsigned sweepLogStep(unsigned entry) {
    constexpr unsigned LogMicro[] = {0, 301030, 698970};
    return entry / 3 * 1000000 + LogMicro[entry % 3];
}

void Scope::SweepGrid::prepare() {
    logSpan = density ? bodeLogRatio(endMilliHz, startMilliHz()) : 0;
    pointCount = uint16_t(sizeForSpan(logSpan));
    if (!density && endMilliHz != SweepPreferences::Frequencies[fixedStop] * 1000)
        finalLogPosition = logPosition(pointCount - 1);
}

unsigned Scope::SweepGrid::size() const {
    return pointCount ? pointCount : sizeForSpan(density ? bodeLogRatio(endMilliHz, startMilliHz()) : 0);
}

unsigned Scope::SweepGrid::sizeForSpan(double span) const {
    if (!density)
        return fixedStop - start + 1 + unsigned(endMilliHz != SweepPreferences::Frequencies[fixedStop] * 1000);
    constexpr double Log10 = 2.302585092994046;
    const auto count = span * density / Log10 - 1e-9;
    const auto whole = unsigned(count);
    const auto intervals = std::max(1u, whole + unsigned(count > whole));
    return std::min(intervals + 1, SweepPreferences::MaximumPoints);
}

uint32_t Scope::SweepGrid::target(unsigned index) const {
    const auto last = size() - 1;
    if (index >= last) return endMilliHz;
    if (!density) return SweepPreferences::Frequencies[start + index] * 1000;
    if (!index) return startMilliHz();
    const auto span = pointCount ? logSpan : bodeLogRatio(endMilliHz, startMilliHz());
    return uint32_t(bodeFrequencyFromLogRatio(startMilliHz(), span * index / last));
}

unsigned Scope::SweepGrid::logPosition(unsigned index) const {
    if (density) return index;
    const auto step = start + index;
    if (step <= fixedStop) return sweepLogStep(step);
    if (finalLogPosition) return finalLogPosition;
    const auto position = unsigned(bodeLogRatio(endMilliHz, 1000) * (1000000 / 2.302585092994046) + .5);
    return std::max(sweepLogStep(step - 1) + 1, position);
}

uint8_t Scope::SweepGrid::plotColumn(unsigned index) const {
    const unsigned begin = logPosition(0), span = logPosition(size() - 1) - begin;
    return uint8_t((logPosition(index) - begin) * SweepPlotWidth / span);
}

uint32_t Scope::sweepStartMilliHz() const { return shownSweepGrid().startMilliHz(); }
uint32_t Scope::sweepStopMilliHz() const { return shownSweepGrid().endMilliHz; }
bool Scope::sweepStopAtLimit() const { return shownSweepGrid().atLimit; }
unsigned Scope::sweepSize() const { return shownSweepGrid().size(); }
uint32_t Scope::sweepTargetMilliHz(unsigned index) const { return shownSweepGrid().target(index); }
unsigned Scope::sweepLogPosition(unsigned index) const { return shownSweepGrid().logPosition(index); }

void Scope::setSweepState(SweepState state) {
    sweepState_ = state;
    ++layoutRevision_;
    ++revision_;
}

void Scope::finishSweep(Generator &generator, SweepState state) {
    generator.stopSweepTone();
    if (impedanceMode_ && impedanceCalibrating() && state == SweepState::Done) {
        for (unsigned mode = 0; mode < 2; ++mode)
            if (impedanceCalCount_[mode]) impedanceCalibration_[mode] = impedancePendingCalibration_[mode];
    }
    if (sweepOwnsCapture_) {
        running_ = false;
        time_ = sweepSavedTime_;
        depthIndex_ = sweepSavedDepth_;
        triggerMode_ = sweepSavedMode_;
        trigger_ = sweepSavedTrigger_;
        rollAuto_ = sweepSavedRoll_;
        if (impedanceMode_) triggerChannel_ = sweepSavedTriggerChannel_;
        sweepOwnsCapture_ = false;
        restartAdcStream();
        ++triggerRevision_;
        if (!impedanceMode_) {
            sweepResults_ = analyzeBode(storage_.sweepPoints, sweepMeasured_);
            sweepLastState_ = state;
        }
    }
    setSweepState(state);
}

bool Scope::adjustSweepRanges(const TransferPoint &point) {
    if (!transferTone_.processed() || sweepRangeRetries_ >= std::size(Volts)) return false;
    constexpr unsigned TightenBelow = 200, WidenAbove = 850, HeadroomTarget = 650;
    if (impedanceMode_ && impedanceCalibrating() && impedanceCalFixedRanges_) {
        const bool canReduceDrive = !impedanceSweepPwm() && impedanceAutoDrive_ > 5;
        const bool needsRangeRetry = point.status == TransferStatus::WeakOutput || point.status == TransferStatus::NoReference ||
            (point.status == TransferStatus::Clipped && !canReduceDrive);
        if (!needsRangeRetry) return false;
        impedanceCalFixedRanges_ = false;
    }
    if (impedanceMode_ && impedancePreferredCal_) {
        if (point.status == TransferStatus::Ready && point.peakPermille[0] <= WidenAbove &&
            point.peakPermille[1] <= WidenAbove && matchesImpedanceCalibration(*impedancePreferredCal_)) return false;
        impedancePreferredCal_ = nullptr;
    }
    bool changed = false;
    for (unsigned ch = 0; ch < 2; ++ch) {
        const unsigned current = sweepRanges_[ch];
        unsigned next = current;
        if ((point.clippedChannels & (1u << ch)) || point.peakPermille[ch] > WidenAbove) {
            if (next + 1 < std::size(Volts)) ++next;
            // Don't repeat a narrower range that clipped or nearly clipped at this frequency.
            sweepRangeFloors_[ch] = next;
        } else if (point.peakPermille[ch] < TightenBelow) {
            // Include DC headroom. A small tone on a large offset can still clip.
            while (next > sweepRangeFloors_[ch] &&
                   unsigned(point.peakPermille[ch]) * Volts[current] <= HeadroomTarget * unsigned(Volts[next - 1]))
                --next;
        }
        sweepRanges_[ch] = next;
        changed |= next != current;
    }
    if (changed) ++sweepRangeRetries_;
    return changed;
}

void Scope::armSweepCapture(uint32_t now) {
    cancelForce();
    clearRecord();
    restartAdcStream();
    ++triggerRevision_;
    sweepRecord_ = recordRevision_;
    sweepAt_ = now + 750 + unsigned(microsecondsPerDiv()) / 50;
    running_ = true;
    setSweepState(SweepState::Capturing);
}

void Scope::settleSweepTone(uint32_t frequencyMilliHz, uint32_t now) {
    sweepFrequencyMilliHz_ = frequencyMilliHz;
    if (impedanceMode_ && !impedancePwm_ && !impedanceCalibrating() && !impedanceCalRangeTried_) {
        impedanceCalRangeTried_ = true;
        const auto *point = findImpedanceCalibration(frequencyMilliHz);
        if (point && point->probe[0] == probeScale(0) && point->probe[1] == probeScale(1)) {
            // Start on the calibrated range pair. A usable capture can stay
            // there even below the usual auto-ranging threshold.
            sweepRanges_[0] = point->range[0];
            sweepRanges_[1] = point->range[1];
            impedancePreferredCal_ = point;
        }
    }
    sweepAt_ = now + std::max<uint32_t>(impedanceMode_ ? 60 : sweepSettleMs(), (4000000 + frequencyMilliHz - 1) / frequencyMilliHz);
    setSweepState(SweepState::Settling);
}

bool Scope::serviceImpedancePwm(Generator &generator, uint32_t now) {
    auto &point = transferPoint_;
    TransferVector response;
    if (point.status == TransferStatus::Measuring && !appendTransferSamples(point, &response)) return false;
    if (!impedancePwmBin_ && point.status != TransferStatus::NoFrame && adjustSweepRanges(point)) {
        impedancePwmAverages_.fill({});
        sweepRecords_ = 0;
        sweepAt_ = now;
        setSweepState(SweepState::Settling);
        return false;
    }

    const auto bins = impedancePwmBins();
    const bool badRecord = point.status == TransferStatus::NoFrame || point.status == TransferStatus::Clipped;
    if (!badRecord) {
        auto &bin = impedancePwmAverages_[impedancePwmBin_];
        bin.status = point.status;
        if (point.status == TransferStatus::Ready) {
            if (!impedanceCalibrating()) impedanceRunSource_ = uint8_t(impedanceFittedSource_);
            bin.sum.accumulate(response);
            ++bin.records;
        }
        if (++impedancePwmBin_ < bins) {
            const auto frequency = sweepFrequencyMilliHz_ * (2 * impedancePwmBin_ + 1);
            point = {};
            point.status = transferTone_.begin(count_, recordPeriod_, frequency);
            return false;
        }
        if (++sweepRecords_ < impedanceAverages() &&
            std::any_of(impedancePwmAverages_.begin(), impedancePwmAverages_.end(), [](const auto &bin) { return bin.records; })) {
            armSweepCapture(now);
            return false;
        }
    }

    const auto base = SweepPreferences::Frequencies[impedanceTone_];
    for (unsigned i = 0; i < bins; ++i) {
        const auto &bin = impedancePwmAverages_[i];
        const auto harmonic = 2 * i + 1;
        const auto frequency = sweepFrequencyMilliHz_ * harmonic;
        if (badRecord) saveImpedancePoint(point.status, {}, frequency, base * harmonic);
        else if (!bin.records) saveImpedancePoint(bin.status, {}, frequency, base * harmonic);
        else saveImpedancePoint(TransferStatus::Ready, {bin.sum.real / bin.records, bin.sum.imag / bin.records}, frequency, base * harmonic);
    }
    return advanceImpedanceTone(generator);
}

void Scope::serviceSweep(Generator &generator, uint32_t now) {
    using State = SweepState;
    if (!sweepRunning()) return;
    if (!transferPanel_ || !sweepPage_ || generator.active() || sweepCancel_) {
        finishSweep(generator, State::Cancelled);
        return;
    }
    if (impedanceMode_ && sweepState_ == State::Requested && !generator.sweepToneActive() &&
        (generator.enabled() || generator.failed()))
        generator.configureOutput(false);
    if (generator.failed()) {
        finishSweep(generator, State::GeneratorFault);
        return;
    }
    if (generator.enabled() && !generator.sweepToneActive()) {
        finishSweep(generator, State::JackBusy);
        return;
    }
    if (input_ == Input::Fault) {
        finishSweep(generator, State::CaptureFault);
        return;
    }

    if (sweepState_ == State::Requested) {
        const bool missingInputs = impedanceMode_ ? !dual_ : running_ || !pairedRecord() || enabledChannels() != 3;
        if (missingInputs || !voltage(0) || !voltage(1)) {
            finishSweep(generator, State::NeedsInputs);
            return;
        }
        sweepSavedTime_ = time_;
        sweepSavedDepth_ = depthIndex_;
        sweepSavedMode_ = triggerMode_;
        sweepSavedTrigger_ = trigger_;
        sweepSavedRoll_ = rollAuto_;
        if (impedanceMode_) {
            sweepSavedTriggerChannel_ = triggerChannel_;
            triggerChannel_ = !impedanceCalibrating() && impedanceRunSource_ < 2 ? impedanceRunSource_ : 0;
            prepareImpedancePass(generator);
        } else {
            sweepRanges_[0] = analogRange(0);
            sweepRanges_[1] = analogRange(1);
            sweepRun_ = sweep_;
            sweepRunGrid_ = pendingSweepGrid();
            sweepRunGrid_.prepare();
            sweepEditing_ = false;
            sweepMeasured_ = sweepCursors_[0] = sweepCursors_[1] = 0;
            sweepGainLow_ = -60;
            sweepGainHigh_ = 60;
            sweepCursorMarkers_[0] = sweepCursorMarkers_[1] = BodeMarker::None;
            sweepView_ = SweepView::Both;
            sweepSelectedCursor_ = 1;
            ++sweepResultsRevision_;
        }
        sweepOwnsCapture_ = true;
        depthIndex_ = 2; // 512 samples
        triggerMode_ = TriggerMode::Auto;
        trigger_.type = TriggerType::Edge;
        rollAuto_ = false;
        transferBound_ = false;
        transferPoint_ = {};
    }

    if (sweepState_ == State::Tuning) {
        if (!generator.outputApplying() && generator.outputRunning())
            settleSweepTone(generator.plan().actualMilliHz, now);
        else if (int32_t(now - sweepAt_) >= 0) finishSweep(generator, State::GeneratorFault);
        return;
    }

    if (sweepState_ == State::Capturing) {
        const bool received = recordRevision_ != sweepRecord_;
        if (!received && int32_t(now - sweepAt_) < 0) return;
        running_ = false;
        if (received && !pairedRecord()) {
            finishSweep(generator, State::CaptureFault);
            return;
        }
        auto &point = transferPoint_;
        point = {};
        impedancePwmBin_ = 0;
        point.frequencyMilliHz = sweepFrequencyMilliHz_;
        point.status = received ? transferTone_.begin(count_, recordPeriod_, sweepFrequencyMilliHz_) : TransferStatus::NoFrame;
        setSweepState(State::Measuring);
        return;
    }

    if (sweepState_ == State::Measuring && impedanceMode_ && impedanceSweepPwm()) {
        if (!serviceImpedancePwm(generator, now)) return;
    } else if (sweepState_ == State::Measuring) {
        auto &point = transferPoint_;
        TransferVector response;
        if (point.status == TransferStatus::Measuring && !appendTransferSamples(point, &response)) return;
        const bool calibrating = impedanceMode_ && impedanceCalibrating();
        if (point.status != TransferStatus::NoFrame && adjustSweepRanges(point)) {
            sweepSum_ = {};
            sweepRecords_ = 0;
            // The board's front-end driver waits for the new analog range to
            // settle when it arms this retry. The generator stays at this tone.
            sweepAt_ = now;
            setSweepState(State::Settling);
            return;
        }
        const auto averages = impedanceMode_ ? impedanceAverages() : sweepAverages();
        if (impedanceMode_ && !calibrating && point.status == TransferStatus::Ready)
            impedanceRunSource_ = uint8_t(impedanceFittedSource_);
        if (point.status == TransferStatus::Ready && averages > 1) {
            sweepSum_.accumulate(response);
            if (++sweepRecords_ < averages) {
                armSweepCapture(now);
                return;
            }
            sweepSum_.apply(point, sweepRecords_);
            response = {sweepSum_.real / sweepRecords_, sweepSum_.imag / sweepRecords_};
        }
        if (calibrating) {
            if (point.status == TransferStatus::Clipped && impedanceAutoDrive_ > 5) {
                impedanceAutoDrive_ = uint8_t(std::max(5, impedanceAutoDrive_ / 2));
            } else {
                saveImpedancePoint(point.status, response, uint32_t(point.frequencyMilliHz), SweepPreferences::Frequencies[impedanceTone_]);
                if (!advanceImpedanceTone(generator)) return;
            }
        } else if (impedanceMode_) {
            if (!impedanceDrive_ && point.status == TransferStatus::WeakOutput && impedanceAutoDrive_ < 100) {
                // Keep the current frequency and restart capture at the higher drive.
                impedanceAutoDrive_ = uint8_t(std::min(100, impedanceAutoDrive_ + 15));
            } else {
                saveImpedancePoint(point.status, response, uint32_t(point.frequencyMilliHz), SweepPreferences::Frequencies[impedanceTone_]);
                if (!advanceImpedanceTone(generator)) return;
            }
        } else {
            point.averagedRecords = uint8_t(point.status == TransferStatus::Ready ? averages : point.gainValid ? 1 : 0);
            for (unsigned ch = 0; ch < 2; ++ch) point.rangeMvPerDiv[ch] = uint16_t(Volts[sweepRanges_[ch]]);
            auto &saved = storage_.sweepPoints[sweepMeasured_];
            saved = {
                uint32_t(point.frequencyMilliHz), int16_t(std::clamp<int32_t>(point.gainTenthsDb, INT16_MIN, INT16_MAX)),
                int16_t(point.phaseTenths), {point.rangeMvPerDiv[0], point.rangeMvPerDiv[1]},
                point.status, point.gainValid, point.averagedRecords, sweepRunGrid_.plotColumn(sweepMeasured_)
            };
            if (saved.gainValid) {
                sweepGainLow_ = std::min(sweepGainLow_, saved.gainTenthsDb);
                sweepGainHigh_ = std::max(sweepGainHigh_, saved.gainTenthsDb);
            }
            sweepCursors_[1] = sweepMeasured_++;
            ++sweepResultsRevision_;
            if (sweepMeasured_ == sweepRunGrid_.size()) {
                finishSweep(generator, State::Done);
                return;
            }
        }
    } else if (sweepState_ == State::Settling) {
        if (int32_t(now - sweepAt_) >= 0) {
            const unsigned divisor = impedanceMode_ && impedanceSweepPwm() ? 2 : 1;
            const auto rate = uint64_t(sweepFrequencyMilliHz_) * divisor;
            time_ = int(timeIndex((1000000000ull + rate - 1) / rate));
            armSweepCapture(now);
        }
        return;
    }

    const auto frequency = impedanceMode_ ? SweepPreferences::Frequencies[impedanceTone_] * 1000
                                          : sweepRunGrid_.target(sweepMeasured_);
    const bool fromGenerator = sweepRun_.drive == SweepPreferences::Drive::FromGenerator;
    const auto settings = generator.preferences();
    const auto level = impedanceMode_ ? GeneratorLevel::Custom
        : fromGenerator ? settings.level : GeneratorLevel(unsigned(sweepRun_.drive) - 1);
    const unsigned low = impedanceMode_ ? 0 : fromGenerator ? settings.low : sweepRun_.low;
    const unsigned drive = impedanceDrive_ && !impedanceCalibrating() ? impedanceDrive_ : impedanceAutoDrive_;
    const unsigned high = impedanceMode_ ? (4095 * drive + 50) / 100 : fromGenerator ? settings.high : sweepRun_.high;
    if (!generator.sweepTone(frequency, level, low, high, impedanceMode_ && impedanceSweepPwm())) {
        finishSweep(generator, State::JackBusy);
        return;
    }
    sweepRangeFloors_[0] = sweepRangeFloors_[1] = sweepRangeRetries_ = sweepRecords_ = 0;
    sweepSum_ = {};
    if (impedanceMode_ && impedanceSweepPwm()) impedancePwmAverages_.fill({});
    if (generator.outputApplying() || !generator.outputRunning()) {
        sweepAt_ = now + 1000;
        setSweepState(State::Tuning);
    } else settleSweepTone(generator.plan().actualMilliHz, now);
}

bool Scope::appendTransferSamples(TransferPoint &point, TransferVector *vector) {
    constexpr unsigned SamplesPerPass = 256;
    const unsigned first = transferTone_.processed(), end = std::min(count_, first + SamplesPerPass);
    if (const auto packed = packedRecord()) transferTone_.append(packed, end - first);
    else {
        const auto *ch1 = channelSamples(0);
        const auto *ch2 = channelSamples(1);
        transferTone_.append(ch1 + first, ch2 + first, end - first);
    }
    if (end < count_) return false;
    const int ratios[2]{impedanceMode_ ? 1 : probeScale(0), impedanceMode_ ? 1 : probeScale(1)};
    const unsigned fourCodes[2]{recordFourCodes(0), recordFourCodes(1)};
    point = transferTone_.result(ratios, fourCodes, recordClipMin_, recordClipMax_, vector,
                                 impedanceMode_ && !impedanceCalibrating() ? impedanceRunSource_ : 0,
                                 impedanceMode_ ? &impedanceFittedSource_ : nullptr);
    return true;
}

void Scope::serviceTransfer() {
    if (!transferPanel_ || sweepPage_) return;
    const bool changed = prepareTransfer();
    if (!transferPending() && !changed) return;
    if (transferPending() && !transferTone_.processed()) {
        const auto frequency = fullRecordCh1_.valid && fullRecordCh1_.revision == recordRevision_ ?
                               fullRecordCh1_.milliHz : measureRecord(0, measurementBit(Measurement::Frequency)).frequencyMilliHz;
        transferPoint_.frequencyMilliHz = frequency;
        transferPoint_.status = transferTone_.begin(count_, recordPeriod_, frequency);
    }
    if (transferPending() && !appendTransferSamples(transferPoint_, &transferResponse_)) return;
    ++layoutRevision_;
    ++revision_;
}

bool ScopeCsv::begin(const Scope &scope, Scope::ExportKind kind, bool decoderSummary) {
    count_ = index_ = pageStart_ = 0;
    decoderMetadataRow_ = 0;
    header_ = false;
    useUartPages_ = false;
    summaryPending_ = kind == Scope::ExportKind::Decoder && decoderSummary;
    kind_ = kind;
    timestampStep_ = 0;
    timestampDivisor_ = 0;
    if (kind == Scope::ExportKind::WaveformRaw || !scope.exportReady(kind)) return false;
    if (kind == Scope::ExportKind::Sweep) {
        count_ = scope.sweepMeasured_;
        record_ = scope.sweepResultsRevision_;
        header_ = true;
        return true;
    }
    const auto period = scope.recordPeriod();
    if (scope.running() || !scope.count() || !period.hz || !period.ticks) return false;
    record_ = scope.recordRevision();
    count_ = scope.count();
    channels_ = scope.displayedChannels();
    anchor_ = scope.triggered() ? scope.edgeIndex() : 0;
    period_ = period;
    if (kind == Scope::ExportKind::Waveform) {
        const auto factor = std::gcd(period.hz, NanosecondsPerSecond);
        const auto denominator = period.hz / factor;
        const uint64_t numerator = uint64_t(period.ticks) * (NanosecondsPerSecond / factor);
        // Keep exact nanosecond rounding with one shift or one native divide.
        if (!(denominator & (denominator - 1)) && numerator <= (UINT64_MAX - denominator / 2) / count_) {
            timestampStep_ = numerator;
            timestampShift_ = unsigned(__builtin_ctz(denominator));
        } else if (numerator <= (UINT32_MAX - denominator / 2) / (count_ > 1 ? count_ - 1 : 1)) {
            timestampStep_ = numerator;
            timestampDivisor_ = denominator;
        }
    }
    if (kind_ == Scope::ExportKind::Decoder) {
        protocol_ = scope.serialSettings().protocol;
        decoderRevision_ = scope.decoderRevision_;
        decoderTimestampUs_ = scope.recordTimestampUs();
        if (!summaryPending_) {
            useUartPages_ = prepareUartPages(scope);
            if (useUartPages_) uartPages_->read(events_, scope.serialSettings());
            else if (!scope.decoderPageStart()) events_ = scope.decoded();
            else decodeSerial(events_, scope.serialInput(), scope.serialSettings());
        }
    }
    for (unsigned ch = 0; ch < 2; ++ch)
        ratios_[ch] = scope.voltage(ch) ? scope.probeScale(ch) : 0;
    header_ = true;
    return true;
}

bool ScopeCsv::matches(const Scope &scope) const {
    if (kind_ == Scope::ExportKind::Sweep)
        return count_ && !scope.sweepRunning() && record_ == scope.sweepResultsRevision_;
    return count_ && !scope.running() && record_ == scope.recordRevision() &&
           (kind_ != Scope::ExportKind::Decoder || decoderRevision_ == scope.decoderRevision_);
}

bool ScopeCsv::prepareUartPages(const Scope &scope) {
    if (!uartPages_ || !uartFraming(protocol_)) return false;
    if (uartScope_ == &scope && uartRecord_ == record_ && uartOptions_ == decoderRevision_) {
        uartPages_->rewind();
        return true;
    }
    if (!uartPages_->begin(scope.serialInput(), scope.serialSettings())) {
        uartScope_ = nullptr;
        return false;
    }
    uartScope_ = &scope;
    uartRecord_ = record_;
    uartOptions_ = decoderRevision_;
    return true;
}

void ScopeCsv::nextDecoderPage(const Scope &scope, unsigned first) {
    pageStart_ = first;
    if (useUartPages_) uartPages_->read(events_, scope.serialSettings());
    else {
        // Replay protocols whose events can share a sample or rely on earlier framing.
        const auto resume = events_.uartResumeSample;
        decodeSerial(events_, scope.serialInput(), scope.serialSettings(), 0, UINT32_MAX, resume ? 0 : first,
                     SerialEvents::Limit::Page, resume ? resume : 1);
    }
}

const SerialEvents &ScopeCsv::summarizeDecoder(const Scope &scope) {
    if (summaryPending_) {
        if (prepareUartPages(scope)) uartPages_->read(events_, scope.serialSettings(), SerialEvents::Limit::CountOnly);
        else decodeSerial(events_, scope.serialInput(), scope.serialSettings(), 0, UINT32_MAX, 0, SerialEvents::Limit::CountOnly);
        summaryPending_ = false;
    }
    return events_;
}

unsigned ScopeCsv::countDecoderClipped(const Scope &scope, unsigned first, unsigned end) const {
    const auto record = scope.rawAdcRecord();
    if (!record) return 0;
    unsigned clipped = 0;
    for (unsigned i = first; i < end; ++i) {
        const auto pair = record.raw(i) ^ 0x8080u;
        const unsigned low = pair & 255;
        const unsigned high = pair >> 8;
        clipped += low == 0 || low == 255 || high == 0 || high == 255;
    }
    return clipped;
}

unsigned ScopeCsv::next(const Scope &scope, char (&line)[Capacity]) {
    return nextRow<true>(scope, line);
}

unsigned ScopeCsv::nextDecoderSize(const Scope &scope) { return nextRow<false>(scope, nullptr); }

template<bool Write>
unsigned ScopeCsv::nextRow(const Scope &scope, char *line) {
    const bool decoder = kind_ == Scope::ExportKind::Decoder;
    if constexpr (!Write) { if (!decoder) return 0; }
    if (summaryPending_ || !matches(scope)) return 0;
    if (decoder) {
        if (index_ - pageStart_ == events_.count && events_.truncated) nextDecoderPage(scope, index_);
        // An empty capture decode emits one status row and no event rows.
        if (index_ && index_ - pageStart_ >= events_.count) return 0;
    } else if (index_ >= count_) return 0;
    unsigned pos = 0;
    const auto character = [&](char value) {
        if constexpr (Write) line[pos] = value;
        ++pos;
    };
    const auto append = [&](const char *text) {
        if constexpr (Write) {
            while (*text) character(*text++);
        } else pos += std::strlen(text);
    };
    const auto number = [&](uint64_t value, unsigned minimum = 1) {
        if constexpr (Write) {
            const auto write = [&](auto magnitude) {
                char reverse[20];
                unsigned digits = 0;
                do {
                    reverse[digits++] = char('0' + magnitude % 10);
                    magnitude /= 10;
                } while (magnitude || digits < minimum);
                while (digits) character(reverse[--digits]);
            };
            if (value <= UINT32_MAX) write(uint32_t(value));
            else write(value);
        } else {
            unsigned digits = 1;
            for (; value >= 10; value /= 10) ++digits;
            pos += std::max(digits, minimum);
        }
    };
    const auto time = [&](unsigned sample) {
        const int delta = int(sample) - anchor_;
        const auto distance = unsigned(delta < 0 ? -delta : delta);
        constexpr auto Fraction = NanosecondsPerSecond;
        if constexpr (Write) {
            if (timestampStep_) {
                const auto rounded = timestampDivisor_ ?
                    (distance * uint32_t(timestampStep_) + timestampDivisor_ / 2) / timestampDivisor_ :
                    (distance * timestampStep_ + ((1u << timestampShift_) / 2)) >> timestampShift_;
                const auto seconds = rounded <= UINT32_MAX ? uint32_t(rounded) / Fraction : rounded / Fraction;
                if (delta < 0 && rounded) character('-');
                number(seconds);
                character('.');
                number(uint32_t(rounded - seconds * Fraction), 9);
                return;
            }
        }
        const uint64_t ticks = uint64_t(distance) * period_.ticks;
        uint64_t seconds = ticks / period_.hz;
        if constexpr (Write) {
            const uint64_t scaled = (ticks % period_.hz) * Fraction + period_.hz / 2;
            uint32_t fraction = uint32_t(scaled / period_.hz);
            if (fraction == Fraction) {
                ++seconds;
                fraction = 0;
            }
            if (delta < 0 && (seconds || fraction)) character('-');
            number(seconds);
            character('.');
            number(fraction, 9);
        } else {
            // A whole timer tick at this rate is at least one displayed nanosecond.
            if (period_.hz <= Fraction) {
                if (delta < 0) ++pos;
            } else {
                const uint64_t scaled = (ticks % period_.hz) * Fraction + period_.hz / 2;
                if (scaled >= uint64_t(period_.hz) * Fraction) ++seconds;
                if (delta < 0 && (seconds || scaled >= period_.hz)) ++pos;
            }
            number(seconds);
            pos += 10; // Decimal point and nine fractional digits.
        }
    };
    constexpr unsigned DecoderMetadataRows = 19;
    if (decoder && header_ && decoderMetadataRow_ < DecoderMetadataRows) {
        const auto &settings = scope.serialSettings();
        const auto hex32 = [&](uint32_t value) {
            append("0x");
            if constexpr (Write) {
                constexpr char Hex[] = "0123456789ABCDEF";
                for (unsigned shift = 32; shift; shift -= 4) character(Hex[(value >> (shift - 4)) & 15]);
            } else pos += 8;
        };
        switch (decoderMetadataRow_++) {
        case 0: append("# format=carlosc-decode-events-csv-v1"); break;
        case 1: append("# protocol="); append(serialProtocolName(protocol_)); break;
        case 2: append("# record_generation="); number(scope.recordStream()); break;
        case 3: append("# record_sequence="); number(record_); break;
        case 4: append("# record_timestamp_us="); number(decoderTimestampUs_); break;
        case 5: append("# record_samples="); number(count_); break;
        case 6: append("# record_fingerprint="); hex32(scope.recordFingerprint()); break;
        case 7: append("# settings_hash="); hex32(scope.decoderSettingsFingerprint()); break;
        case 8: append("# fs_numerator="); number(period_.hz); break;
        case 9: append("# fs_denominator="); number(period_.ticks); break;
        case 10: append("# time_reference="); append(scope.triggered() ? "trigger" : "start"); break;
        case 11:
            append("# trigger_index=");
            if (scope.triggered()) number(anchor_);
            break;
        case 12:
            append("# hysteresis_mode=");
            append(settings.hysteresisMv < 0 ? "auto" : "manual");
            break;
        case 13: append("# min_pulse_ns="); number(settings.minPulseNs); break;
        case 14: append("# glitches="); number(events_.levels.glitches); break;
        case 15:
            if (settings.differentialInput()) append("# source=CH1-CH2");
            else if (protocol_ == SerialProtocol::I2c)
                append(settings.swap ? "# source=SDA:CH2,SCL:CH1" : "# source=SDA:CH1,SCL:CH2");
            else if (protocol_ == SerialProtocol::Spi)
                append(settings.spiSwap ? "# source=SCLK:CH2,DATA:CH1" : "# source=SCLK:CH1,DATA:CH2");
            else {
                append("# source=CH");
                const auto channel = rs485Line(protocol_) ?
                    unsigned(settings.rs485Input == SerialSettings::Rs485Input::Receiver2) : settings.channel;
                number(1 + channel);
            }
            break;
        case 16:
        case 17: {
            const unsigned channel = decoderMetadataRow_ - 17;
            const auto &levels = events_.levels.line[channel];
            using Unit = SerialLevels::Line::Unit;
            append(channel ? "# ch2_levels=" : settings.differentialInput() ? "# difference_levels=" : "# ch1_levels=");
            if (levels.unit != Unit::Unknown) {
                append(levels.unit == Unit::Millivolts ? "mV," : "counts,");
                if (levels.threshold < 0) character('-');
                number(uint64_t(levels.threshold < 0 ? -levels.threshold : levels.threshold));
                character(',');
                number(levels.hysteresis);
            }
            break;
        }
        case 18: append("# record_origin=0"); break;
        }
    } else if (header_) {
        header_ = false;
        if (kind_ == Scope::ExportKind::Sweep)
            append("target_hz,frequency_hz,gain_db,phase_deg,status,ch1_mv_div,ch2_mv_div,records");
        else if (decoder) append("event_index,sample,time_s,protocol,kind,value_hex,flags_hex,detail_hex,status");
        else {
            append("time_s");
            if (channels_ & 1) append(ratios_[0] ? ",CH1_mV" : ",CH1_counts");
            if (channels_ & 2) append(ratios_[1] ? ",CH2_mV" : ",CH2_counts");
        }
    } else if (kind_ == Scope::ExportKind::Sweep) {
        const auto &point = scope.sweepPoint(index_);
        const auto tenths = [&](int value) {
            if (value < 0) character('-');
            const auto magnitude = value < 0 ? uint64_t(-int64_t(value)) : uint64_t(value);
            number(magnitude / 10);
            append(".");
            number(magnitude % 10);
        };
        constexpr const char *Status[] = {"needs_hold", "needs_calibration", "measuring", "no_reference",
                                          "few_cycles", "alias", "clipped", "weak_output", "ok", "no_frame"};
        static_assert(std::size(Status) == unsigned(TransferStatus::NoFrame) + 1);
        const auto target = scope.sweepRunGrid_.target(index_);
        number(target / 1000);
        if (target % 1000) {
            character('.');
            number(target % 1000, 3);
        }
        append(",");
        if (point.frequencyMilliHz) {
            number(point.frequencyMilliHz / 1000);
            append(".");
            number(point.frequencyMilliHz % 1000, 3);
        }
        append(",");
        if (point.gainValid) tenths(point.gainTenthsDb);
        append(",");
        if (point.status == TransferStatus::Ready) tenths(point.phaseTenths);
        append(",");
        append(Status[unsigned(point.status)]);
        for (const auto range : point.rangeMvPerDiv) {
            append(",");
            number(range);
        }
        append(",");
        number(point.averagedRecords);
        ++index_;
    } else if (decoder) {
        const char *status = events_.needsDc ? "source_needs_dc" : events_.needsCalibration ? "needs_calibration" :
                             events_.missingInput ? "missing_input" : events_.slow ? "low_sample_rate" :
                             events_.count ? "ok" : "no_events";
        if (events_.count) {
            constexpr const char *Names[] = {"uart_data", "start", "restart", "stop", "address", "address_prefix", "data", "cut",
                                             "spi_word", "spi_cut", "dmx_fragment", "dmx_break", "dmx_start_code", "dmx_slot", "dmx_cut",
                                             "lin_fragment", "lin_break", "lin_sync", "lin_pid", "lin_data", "lin_checksum", "lin_cut",
                                             "can_frame", "can_extended", "can_remote", "can_remote_extended", "can_control", "can_data",
                                             "can_cut", "can_stuff", "can_fd", "can_fd_brs", "can_fd_control", "can_error", "can_overload"};
            static_assert(std::size(Names) == unsigned(SerialEvent::Count));
            const auto &event = events_.events[index_ - pageStart_];
            const auto hex = [&](unsigned value, unsigned digits) {
                constexpr char Hex[] = "0123456789ABCDEF";
                append(",0x");
                if constexpr (Write) {
                    while (digits) character(Hex[(value >> (4 * --digits)) & 15]);
                } else pos += digits;
            };
            number(index_);
            append(",");
            number(event.sample);
            append(",");
            time(event.sample);
            append(",");
            append(serialProtocolName(protocol_));
            append(",");
            append(Names[unsigned(event.kind)]);
            hex(event.value, 4);
            hex(event.flags, 2);
            hex(event.detail, 4);
            append(",");
        } else {
            append(",,,");
            append(serialProtocolName(protocol_));
            append(",,,,,");
        }
        append(status);
        ++index_;
    } else {
        time(index_);
        const auto packed = scope.packedRecord();
        const auto raw = packed ? packed.raw(index_) : 0;
        for (unsigned ch = 0; ch < 2; ++ch) {
            if (!(channels_ & (1u << ch))) continue;
            const auto level = packed ? packed.lookup[ch][uint8_t(raw >> (8 * ch))] : scope.sample(index_, ch);
            const int64_t sample = int64_t(level) * std::max(1, ratios_[ch]);
            character(',');
            if (sample < 0) character('-');
            number(uint64_t(sample < 0 ? -sample : sample));
        }
        ++index_;
    }
    append("\r\n");
    if constexpr (Write) line[pos] = 0;
    return pos;
}

unsigned Scope::adcBlockSamples(uint32_t periodNs, unsigned clockDivider) {
    if (!periodNs) return DmaBlock;
    // Limit completion interrupts at 10 MS/s and above. These blocks still fill in at most 103 µs.
    const unsigned maximum = periodNs <= 100 ? FastDmaBlock : DmaBlock;
    const unsigned block = std::clamp<unsigned>(1000000u / periodNs, 4, maximum);
    // Preserve the interrupt budget when the timer prescaler replaces software decimation.
    return 1 + (block - 1) / std::max(1u, clockDivider);
}
}
