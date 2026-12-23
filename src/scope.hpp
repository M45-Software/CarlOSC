// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "capture_browser.hpp"
#include "meter.hpp"
#include "scope_measurements.hpp"
#include "scope_preferences.hpp"
#include "scope_trigger.hpp"
#include "spectrum.hpp"
#include "trace_interpolation.hpp"
#include "serial_decode.hpp"
#include "frequency_counter.hpp"
#include "timing.hpp"
#include <algorithm>
#include <array>

namespace carl {
class Generator;
struct RawScopeRecord;
class Scope {
public:
    enum class Control : uint8_t { Scale, Position, Trigger, Cursor, Zoom };
    using CursorMode = ScopePreferences::CursorMode;
    using Math = ScopePreferences::MathMode;
    using View = ScopePreferences::View;
    enum class TraceStyle : uint8_t { Vectors, Points, Envelope, Count };
    enum class InputFault : uint8_t { Unknown, Offset, StreamSync, StreamTimeout, StreamDma, BurstDma, BurstTimeout, BurstStop };
    enum class Input : uint8_t { Off, Starting, Live, Fault };
    enum class TriggerMode : uint8_t { Auto, Normal, Single };
    enum class CaptureCommand : uint8_t { Run, Stop, Single };
    bool commandCapture(CaptureCommand command);
    bool forceCapture(RawScopeRecord &snapshot);
    bool forcePending() const { return forceSnapshot_ != nullptr; }
    void cancelForce();
    bool configureTimebase(uint64_t nanoseconds);
    bool configureSampleDivider(unsigned ticks, uint32_t timerHz);
    unsigned sampleDivider() const { return sampleDivider_; }
    unsigned activeSampleDivider() const { return sampleDivider_ && !captureSettingsBusy() ? sampleDivider_ : 0; }
    bool recordRate() const { return recordRate_; }
    bool configureRecordRate(bool enabled);
    unsigned streamingSampleTarget() const;
    void setDacStreaming(bool active);
    bool dacStreaming() const { return dacStreaming_; }
    unsigned dacMinimumTicks() const { return fastTimebase_ && burstTimerHz_ != 360000000 ? 4 : 8; }
    bool configureRoll(bool enabled);
    bool configureRecordDepth(unsigned samples);
    bool configureAutoRecordDepth(unsigned historyIndex);
    bool autoRecordDepth() const { return depthIndex_ == ScopePreferences::AutoDepth; }
    unsigned extraHistoryIndex() const { return extraHistory_; }
    bool autoDepthLimited() const;
    const char *extraHistoryLabel() const;
    bool configureTrigger(TriggerMode mode, unsigned channel, bool positive, unsigned position);
    bool configureTriggerPermille(TriggerMode mode, unsigned channel, bool positive, unsigned position);
    bool configureQualification(const TriggerQualification &settings);
    struct ChannelSettings {
        bool enabled, ac;
        unsigned millivolts, probe;
        int halfDivisions;
    };
    ChannelSettings channelSettings(unsigned channel) const;
    bool configureChannel(unsigned channel, const ChannelSettings &settings);
    void bindAnalogCalibration(const FactoryCalibration &factory, const ScopePwmProfile &pwm);
    bool configureAnalogPosition(unsigned channel, unsigned position);
    unsigned analogPosition(unsigned channel) const { return analogPosition_[channel]; }
    unsigned acquisitionAnalogPosition(unsigned channel) const;
    unsigned displayAnalogPosition(unsigned channel) const {
        return count_ && recordFromAdc_ ? recordAnalogPosition_[channel] : appliedAnalogPosition_[channel];
    }
    enum class SweepSetting : uint8_t { Start, Stop, Average, Drive, Low, High, Settle, Density, Count };
    enum class SweepView : uint8_t { Both, Gain, Phase, Table, Count };
    static constexpr unsigned SweepTableRows = 8;
    enum class SweepState : uint8_t {
        Idle, Requested, Settling, Capturing, Measuring, Done, Cancelled, NeedsInputs, JackBusy, CaptureFault,
        Tuning, GeneratorFault
    };
    enum class ExportKind : uint8_t { Waveform, Decoder, Sweep, WaveformRaw };
    enum class ExportStatus : uint8_t { Idle, Requested, Sending, Finalizing, Done, JackBusy, DiskUnavailable, DiskError, RawUnavailable };
    enum class AutoSetup : uint8_t { Idle, Searching, Done, Cancelled, NoSignal, Clipped, Timeout };
    enum class TriggerField : uint8_t {
        Type, Source, Slope, Mode, Level, Low, High, Condition, MinTime, MaxTime, Noise, Pretrigger, Center, Midpoint
    };
    bool remoteTriggerLevel(TriggerField field, int &tipMillivolts) const;
    bool configureTriggerLevel(TriggerField field, int tipMillivolts);
    static constexpr unsigned Capacity = 512;
    static constexpr unsigned StreamingScreenSamples = 384;
    static constexpr unsigned MaximumDepth = 65536, MaximumBurstDepth = 32768; // Four ordinary lanes in AHB SRAM.
    static constexpr unsigned MaximumUsbDepth = 73728;
    static_assert(MaximumUsbDepth <= SerialUartPages::MaximumSamples);
    static constexpr unsigned ExtendedStreamingDepth = 98304, MaximumSplitDepth = 106496;
    static constexpr unsigned PreviousStreamingDepth = 114688, MaximumStreamingDepth = 126976;
    static constexpr unsigned MaximumRollDepth = 2 * MaximumDepth;
    static_assert(MaximumRollDepth <= SerialInput::MaximumSamples);
    static constexpr unsigned CaptureCopyLead = 16384;
    static constexpr unsigned captureHistoryWords(unsigned recordDepth, unsigned rollDepth) {
        return std::min(MaximumRollDepth, std::max(rollDepth, recordDepth + CaptureCopyLead));
    }
    static constexpr unsigned DmaBlock = 256;
    static constexpr unsigned FastDmaBlock = 1024;
    struct DmaQueue {
        static constexpr unsigned Slots = 128, Capacity = Slots - 2;
        static_assert((Slots & (Slots - 1)) == 0);
        static constexpr unsigned stride(unsigned block) { return block > DmaBlock ? FastDmaBlock : DmaBlock; }
        static constexpr unsigned slots(unsigned block) { return Slots * DmaBlock / stride(block); }
        static constexpr unsigned slot(uint32_t sequence, unsigned slots = Slots) { return (sequence - 1) & (slots - 1); }
        static constexpr unsigned dropped(uint32_t ready, uint32_t consumed, unsigned slots = Slots) {
            const auto pending = ready - consumed;
            return pending > slots - 2 ? pending - (slots - 2) : 0;
        }
        static constexpr bool available(uint32_t ready, uint32_t sequence, unsigned slots = Slots) {
            return ready - sequence < slots - 2;
        }
        static constexpr bool yieldForDisplay(uint32_t ready, uint32_t consumed, unsigned slots = Slots) {
            // With only a short queue, leave the remaining blocks for the next
            // service pass. A deeper queue takes priority over early rendering.
            const auto pending = ready - consumed;
            return pending && pending <= 4 * slots / Slots;
        }
    };
    static constexpr unsigned MeasurementSlots = ScopePreferences::Readouts::Slots;
    static constexpr unsigned MeasurementFooterRow = MeasurementSlots;
    static constexpr unsigned WaveformRow = MeasurementFooterRow + 1, RollRow = WaveformRow + 1;
    static constexpr unsigned MathRow = RollRow + 1, ViewRow = MathRow + 1, ReferenceRow = ViewRow + 1, MathTrace = 2;
    static constexpr unsigned SpectrumRow = ReferenceRow + 1;
    static constexpr unsigned GridBrightnessRow = SpectrumRow + 1;
    static constexpr unsigned TraceBrightnessRow = GridBrightnessRow + 1;
    static constexpr unsigned PlotColorsRow = TraceBrightnessRow + 1;
    static constexpr int DecoderRows = 8;
    enum class SerialField : uint8_t {
        Protocol, Channel, Baud, Bits, Parity, Stop, Polarity, Order, Swap, Threshold1, Threshold2,
        SpiMode, SpiBits, SpiOrder, SpiSwap, SpiAlign, SpiGap, SpiStart, DetectBaud, Rs485Input, Rs232Level, Rs485Level,
        LinBaud, LinChecksum, LinId, LinLength, CanBaud, CanDataBaud, CanSample, CanDataSample, CanInput, CanLevel,
        Hysteresis, MinPulse
    };
    static constexpr int PlotColumns = ScopePreferences::PlotColumns, PlotRows = ScopePreferences::PlotRows;
    static constexpr unsigned SweepPlotWidth = PlotColumns - 45;
    static_assert(SweepPlotWidth <= UINT8_MAX);
    struct AdcPlan {
        uint32_t ticks = 0, decimation = 1;
        uint64_t effectiveTicks() const { return uint64_t(ticks) * decimation; }
    };
    enum class BurstRate : uint8_t { Off, Rate50, Rate100, Auto = ScopePreferences::AutoBurst }; // 200 MHz rate names also identify the timer dividers.
    enum class InterleaveMode : uint8_t { Off, On, Auto };
    enum class InterleaveCalibration : uint8_t { Idle, Running, Done, Noisy, Clipped, Limit, Timeout, Interrupted, Cancelled };
    static constexpr unsigned InterleaveUnityPpm = InterleaveMatchPreferences::UnityPpm;
    struct InterleaveSkew {
        int32_t picoseconds = 0;
        int16_t fractionQ15 = 0;
    };
    struct BurstPlan {
        static constexpr unsigned Lanes = 4;
        static constexpr unsigned Rate50Ticks = 4, Rate100Ticks = 2;
        static constexpr unsigned OrdinaryLaneTransfers = MaximumBurstDepth / 2;
        static constexpr unsigned SplitLaneTransfers = MaximumDepth / 2;
        unsigned transfers, ticks;
        bool interleaved = false;
        constexpr bool usesSplitBanks(bool available) const {
            // At 50 Mwords/s the split banks can also double the overlap slot size.
            return available && (transfers > OrdinaryLaneTransfers ||
                                 (ticks >= Rate50Ticks && transfers > OrdinaryLaneTransfers / 2));
        }
        constexpr bool fitsOverlap(bool splitAvailable = false) const {
            return transfers <= (usesSplitBanks(splitAvailable) ? SplitLaneTransfers : OrdinaryLaneTransfers) / 2;
        }
        constexpr unsigned samples() const { return transfers * Lanes * (interleaved ? 2 : 1); }
        constexpr unsigned sampleTicks() const { return ticks / (interleaved ? 2 : 1); }
        constexpr unsigned timerReload() const { return ticks * Lanes - 1; }
        constexpr unsigned compare(unsigned lane) const { return ticks * lane + ticks / 2; }
        // The caller owns the completed DMA slot. Visit complete lane groups before trigger scanning.
        unsigned repairBusGlitches(const std::array<uint16_t *, Lanes> &lanes, unsigned first, unsigned end,
                                   unsigned channels) const;
        static constexpr BurstPlan forDepth(unsigned depth, unsigned ticks, bool interleaved = false) {
            return {depth / (interleaved ? 4u : 2u), ticks, interleaved};
        }
    };
    struct BurstQueue {
        static constexpr unsigned None = 2;
        unsigned filling = None, ready = None, processing = None;

        bool canArm(bool overlap) const {
            return filling == None && ready == None && (overlap || processing == None);
        }
        unsigned arm() { return filling = processing == 0 ? 1 : 0; }
        void filled() { ready = filling; filling = None; }
        void beginProcessing() { processing = ready; ready = None; }
        void processed() { processing = None; }
    };
    using InterleaveFir = carl::InterleaveFir;
    struct BurstSamples {
        const uint16_t *lane[BurstPlan::Lanes];
        unsigned count; // Chronological samples, twice the word count in interleaved mode.
        // Interleaved words hold two CH1 codes in HIGH, LOW time order.
        bool interleavedCh1 = false;
        int8_t highAdcShift = 0;
        bool offsetCalibrated = false;
        const uint8_t *highGainCodes = nullptr; // Gain map is monotone in signed ADC order and preserves both rails.
        unsigned gainPpm = InterleaveUnityPpm;
        InterleaveSkew skew{};
        InterleaveFir::Kernel fir{};
        bool neighborhoodCorrection() const { return fir || skew.fractionQ15; }
        uint16_t word(unsigned index) const { return lane[index % BurstPlan::Lanes][index / BurstPlan::Lanes]; }
        uint8_t highCode(uint16_t pair) const {
            if (highGainCodes) return highGainCodes[pair >> 8];
            return uint8_t(std::clamp(int(int8_t(pair >> 8)) + highAdcShift, -128, 127));
        }
        uint8_t deskewedHigh(unsigned wordIndex, uint16_t pair) const;
        uint8_t filteredHigh(unsigned wordIndex, uint16_t centerWord) const;
        uint16_t sample(unsigned index) const {
            if (!interleavedCh1) return word(index);
            const auto pair = word(index / 2);
            if (index & 1) return uint8_t(pair);
            if (fir) return filteredHigh(index / 2, pair);
            return skew.fractionQ15 ? deskewedHigh(index / 2, pair) : highCode(pair);
        }
        void copy(unsigned first, unsigned length, uint16_t *dest) const;
    };
    struct BurstResult {
        enum class State : uint8_t { Pending, Empty, Captured } state;
        unsigned lastSample = 0;
    };
    struct Storage {
#if defined(__ARM_ARCH_7EM__)
        template<unsigned Depth, unsigned ReferenceDepth, unsigned HistoryWords>
        Storage(uint16_t (&record)[Depth], uint8_t (&reference)[ReferenceDepth], uint16_t (&history)[HistoryWords],
                InterleaveTrainer &trainer)
            : record(record), adcReference(reference), history(history), depth(Depth), rollDepth(ReferenceDepth),
              historyWords(HistoryWords), firTrainer(trainer) {
            static_assert(Depth == MaximumDepth || Depth == MaximumUsbDepth ||
                          Depth == MaximumSplitDepth || Depth == MaximumStreamingDepth);
            static_assert(ReferenceDepth == Depth || (Depth == MaximumStreamingDepth && ReferenceDepth == MaximumRollDepth));
            static_assert(HistoryWords == captureHistoryWords(Depth, ReferenceDepth));
        }
        uint16_t *const record;
        uint8_t *const adcReference;
        uint16_t *const history;
        const unsigned depth, rollDepth, historyWords;
        InterleaveTrainer &firTrainer;
#else
        int32_t samples[2][MaximumRollDepth];
        union {
            uint8_t adcReference[MaximumRollDepth];
            int16_t syntheticReference[MaximumStreamingDepth];
        };
        uint16_t record[MaximumStreamingDepth];
        alignas(64) uint16_t history[MaximumRollDepth];
        unsigned depth = MaximumDepth, rollDepth = MaximumDepth, historyWords = MaximumRollDepth;
        InterleaveTrainer firTrainer;
#endif
        // These moves are bounded by one lap. Larger injected Roll blocks
        // reduce their offsets before calling advance.
        unsigned advance(unsigned origin, unsigned length) const {
            const unsigned next = origin + length;
            return next >= historyWords ? next - historyWords : next;
        }
        unsigned retreat(unsigned origin, unsigned length) const {
            return origin >= length ? origin - length : origin + historyWords - length;
        }
        unsigned distance(unsigned from, unsigned to) const {
            return to >= from ? to - from : to + historyWords - from;
        }
        PackedAdcRecord packedHistory(unsigned origin, unsigned count) const {
            const auto head = std::min(count, historyWords - origin);
            return {history + origin, count > head ? history : nullptr, head};
        }
        BodePoint sweepPoints[ScopePreferences::Sweep::MaximumPoints];
        InterleaveFir firCandidate;
        InterleaveFirProfiles firProfiles;
    };
#if defined(__ARM_ARCH_7EM__)
    explicit Scope(Storage &storage, bool fastTimebase = false, bool retainRaw = false, bool enableBurst = true,
                   bool splitBurst = false, uint32_t burstTimerHz = 200000000, bool fastAdc280 = false)
        : storage_(storage), fastTimebase_(fastTimebase), retainRaw_(retainRaw), enableBurst_(enableBurst),
          splitBurst_(splitBurst), fastAdc280_(fastAdc280), burstTimerHz_(burstTimerHz),
          depthIndex_(ScopePreferences::AutoDepth) {}
#else
    enum class DepthProfile { Base, Usb, Standard, Split };
    Scope() = default;
    explicit Scope(bool fastTimebase, bool retainRaw = false, bool enableBurst = true, bool splitBurst = false,
                   DepthProfile depthProfile = DepthProfile::Base, uint32_t burstTimerHz = 200000000, bool fastAdc280 = false)
        : fastTimebase_(fastTimebase), retainRaw_(retainRaw), enableBurst_(enableBurst),
          splitBurst_(splitBurst), fastAdc280_(fastAdc280), burstTimerHz_(burstTimerHz) {
        if (depthProfile == DepthProfile::Standard) {
            storage_.depth = MaximumStreamingDepth;
            storage_.rollDepth = MaximumRollDepth;
        } else if (depthProfile == DepthProfile::Usb) {
            storage_.depth = storage_.rollDepth = MaximumUsbDepth;
            storage_.historyWords = captureHistoryWords(storage_.depth, storage_.rollDepth);
        } else if (depthProfile == DepthProfile::Split) {
            storage_.depth = storage_.rollDepth = MaximumSplitDepth;
            storage_.historyWords = captureHistoryWords(storage_.depth, storage_.rollDepth);
        }
    }
#endif

    struct MathSamples {
        const int32_t *first = nullptr, *second = nullptr;
        PackedAdcRecord packed;
        int firstFactor = 1, secondFactor = 1;
        int64_t mean = 0;
        bool fitsInt32 = false;
        int32_t combine(int32_t a, int32_t b) const {
            if (fitsInt32) return a * firstFactor + b * secondFactor - int32_t(mean);
            const int64_t value = int64_t(a) * firstFactor + int64_t(b) * secondFactor - mean;
            return int32_t(std::clamp<int64_t>(value, INT32_MIN, INT32_MAX));
        }
        int32_t fromPair(uint16_t pair) const {
            return combine(packed.lookup[0][pair & 255], packed.lookup[1][pair >> 8]);
        }
        int32_t operator[](unsigned index) const {
            return packed ? fromPair(packed.raw(index)) : combine(first[index], second[index]);
        }
        // Requires a packed record and a nonempty interval within the capture.
        PackedAdcRecord::Bounds bounds(unsigned begin, unsigned end) const;
    };
    struct Reference {
        unsigned count = 0, channel = 0;
        int anchor = 0, probe = 1;
        SamplePeriod period;
        bool volts = false, adc = false;
    };
    const Reference &reference() const { return reference_; }
    uint32_t referenceRevision() const { return referenceRevision_; }
    // Stored values remain ordered by calibrated level, so the renderer can scan before converting.
    const uint8_t *referenceAdcData() const { return storage_.adcReference; }
    const int16_t *referenceSyntheticData() const {
#if defined(__ARM_ARCH_7EM__)
        return nullptr;
#else
        return storage_.syntheticReference;
#endif
    }
    int32_t referenceValue(uint8_t code) const { return referenceLookup_[code]; }
    int32_t referenceValue(int16_t sample) const { return sample; }
    int32_t referenceSample(unsigned index) const {
        return reference_.adc ? referenceValue(referenceAdcData()[index]) : referenceValue(referenceSyntheticData()[index]);
    }
    unsigned referenceSource() const { return referenceSource_; }
    bool referenceVisible() const { return referenceVisible_; }
    bool showsReference() const {
        return referenceVisible_ && reference_.count && count_ && timeView() && reference_.volts == voltage(reference_.channel);
    }
    int recordAnchor() const { return recordRolling_ ? int(count_) - 1 : triggered() ? edgeIndex_ : int(count_ / 2); }
    MathSamples mathSamples(unsigned first = 0, unsigned end = UINT32_MAX) const;

    void key(Key key, unsigned repeats = 0, uint32_t now = 0);
    bool softkeyHoldAvailable(Key key) const;
    void softkeyHold(Key key);
    bool probeMenu() const { return probeMenu_; }
    unsigned probeChoice() const { return probeChoice_; }
    unsigned probeChannel() const { return probeChannel_; }
    static unsigned probeChoices();
    static int probeChoiceRatio(unsigned index);
    void rangeKey(bool held, bool cancelOnly = false);
    bool startAutoSetup();
#if !defined(__ARM_ARCH_7EM__)
    // The host preview supplies a chronological record in millivolts.
    void capture(const int16_t *samples, unsigned count, uint32_t periodNs, bool demo = false);
#endif
    void captureAdc(const volatile uint32_t (&portSamples)[Capacity], uint32_t periodNs, bool demo = false);
    unsigned ingestAdc(const uint32_t *block, unsigned count, SamplePeriod period, unsigned decimation = 1);
    unsigned ingestAdc(const uint16_t *block, unsigned count, SamplePeriod period, unsigned decimation = 1);
    unsigned ingestInterleavedAdc(uint16_t *block, unsigned wordCount, SamplePeriod wordPeriod);
    void beginAdcBurst(SamplePeriod period, unsigned words = 0);
    BurstResult scanAdcBurst(const BurstSamples &samples, unsigned maximum);
    void restartAdcStream();
    void serviceAutoSetup(uint32_t now);
    unsigned autoCounterSource() const {
        return autoSetup_ == AutoSetup::Searching && autoCounter_ == AutoCounter::Waiting ? 1u << autoCounterChannel_ : 0;
    }
    int autoCounterAdcCode() const { return autoCounterCode_; }
    void setInput(Input input, InputFault reason = InputFault::Unknown);
    const char *inputFaultText() const;
    void setAdcGains(uint16_t ch1, uint16_t ch2, bool nominal = false);
    bool restoreGainProfile(const ScopeGainProfile &profile);
    bool configureGainCorrection(unsigned channel, unsigned millivolts, unsigned ppm);
    const ScopeGainProfile &gainProfile() const { return gainProfile_; }
    bool gainProfileActive() const { return gainProfile_.enabled() && !nominalAdcScale_; }
    bool restoreZeroProfile(const ScopeZeroProfile &profile);
    const ScopeZeroProfile &zeroProfile() const { return zeroProfile_; }
    bool configureZeroCorrection(unsigned channel, unsigned millivolts, unsigned position, int correction);
    // Call after the front-end PWM has accepted both positions.
    bool setAppliedAnalogPositions(unsigned first, unsigned second);
    bool zeroProfileActive() const { return zeroProfile_.enabled() && !nominalAdcScale_; }
    static AdcPlan adcPlan(uint32_t timerHz, int microsecondsPerDiv);
    static AdcPlan adcPlanNs(uint32_t timerHz, uint64_t nanosecondsPerDiv);
    AdcPlan streamingAdcPlan(uint32_t timerHz) const;
    static uint32_t adcPeriodNs(uint32_t timerHz, uint32_t ticks);
    static unsigned adcBlockSamples(uint32_t periodNs, unsigned clockDivider = 1);
    bool active() const { return active_; }
    bool selectScreen(bool active);
    bool running() const { return running_; }
    bool acquiring() const { return running_ || autoSetup_ == AutoSetup::Searching; }
    struct AcquisitionProgress {
        // Numeric status values match the OpenOSC acquisition progress reply.
        enum class Status : uint8_t { Ok = 0, NoData = 1, Busy = 2, HardwareError = 11 };
        uint64_t words = 0;
        uint32_t sequence = 0;
        Status status = Status::NoData;
        bool active = false;
    };
    AcquisitionProgress acquisitionProgress() const;
    AutoSetup autoSetup() const { return autoSetup_; }
    bool demo() const { return demo_; }
    bool nominalAdcScale() const { return nominalAdcScale_ && !demo_ && input_ != Input::Off; }
    unsigned channels() const { return dual_ ? 2 : 1; }
    unsigned enabledChannels() const { return impedanceMode_ && sweepOwnsCapture_ ? 3u : enabledChannels_ & (dual_ ? 3u : 1u); }
    unsigned displayedChannels() const { return count_ ? recordChannels_ : enabledChannels(); }
    bool recordDepthPending() const { return !running_ && count_ && capturedDepth_ != recordDepth(); }
    unsigned firstDisplayedChannel() const { return (displayedChannels() & 1) ? 0 : 1; }
    bool blockedChannelToggle() const { return blockedChannelToggle_; }
    unsigned selectedChannel() const { return selectedChannel_; }
    unsigned nextControlChannel(Control control) const;
    unsigned nextTraceChannel() const;
    Control traceControl() const { return traceControl_; }
    unsigned triggerChannel() const { return triggerChannel_; }
    TriggerMode triggerMode() const { return triggerMode_; }
    bool rising() const { return trigger_.rising; }
    const TriggerQualification &qualification() const { return trigger_; }
    bool triggerMenu() const { return triggerMenu_; }
    bool channelMenu() const { return channelMenu_; }

    enum class ChannelSetting : uint8_t { Enable, Coupling, Probe, Polarity, Density, Offset, SwitchChannel };
    ChannelSetting channelSetting() const { return channelSetting_; }
    unsigned channelSettingsCount() const { return unsigned(ChannelSetting::SwitchChannel) + (channels() > 1); }
    unsigned channelEditRow() const { return channelEditRow_; }
    bool coarseAnalogStep() const { return coarseAnalogStep_; }
    bool channelAnalogEdit() const { return channelMenu_ && channelAnalogEdit_; }
    bool channelDensityEdit() const { return channelMenu_ && channelDensityEdit_; }
    ScopePreferences::Density density(unsigned channel) const { return density_[channel]; }
    unsigned densityColor(unsigned channel) const { return densityColor_[channel]; }
    unsigned densityMask() const {
        using Density = ScopePreferences::Density;
        return unsigned(density_[0] != Density::Off) | unsigned(density_[1] != Density::Off) << 1;
    }
    bool blockedAnalogPosition() const { return blockedAnalogPosition_; }
    enum class AcquisitionPage : uint8_t { Capture, Controls, Files };
    bool acquisitionMenu() const { return acquisitionMenu_; }
    AcquisitionPage acquisitionPage() const { return acquisitionPage_; }
    const CaptureBrowser &captureBrowser() const { return captureBrowser_; }
    void allowCaptureDelete(bool writable) { captureBrowser_.allowDelete(writable); }
    void serviceCaptureBrowser(AwgStorage &storage, bool available, NorWriteBatch *writer) {
        if (captureBrowser_.service(storage, available, writer)) { ++layoutRevision_; ++revision_; }
    }
    ExportStatus exportStatus() const { return exportStatus_; }
    ExportKind exportKind() const { return exportKind_; }
    bool exportToDisk() const { return exportToDisk_; }
    void allowSerialExport(bool available) { serialExportAvailable_ = available; }
    bool serialExportAvailable() const { return serialExportAvailable_; }
    bool gzipExport() const { return exportGzip_; }
    bool gzipCaptures() const { return gzipCaptures_; }
    uint32_t exportSequence() const { return exportSequence_; }
    bool exportPanel() const {
        if (remoteDecoderExport_)
            return exportRecord_ == recordRevision_ && exportDecoder_ == decoderRevision_;
        if (exportKind_ == ExportKind::Sweep) return transferPanel_ && sweepPage_ && !sweepResultsPage_;
        return exportKind_ == ExportKind::Decoder ? decoderView_ && !decoderSettings_ :
               acquisitionMenu_ && acquisitionPage_ == AcquisitionPage::Files;
    }
    bool exportReady() const { return exportReady(exportKind_); }
    void setExportStatus(ExportStatus status);
    unsigned acquisitionSelection() const;
    unsigned acquisitionRow(unsigned index) const;
    unsigned acquisitionRow() const { return acquisitionRow(acquisitionSelection()); }
    unsigned acquisitionRowCount() const;
    unsigned panDirectionRow() const { return captureFormatRow() + 4; }
    unsigned triggerAnchorRow() const { return panDirectionRow() + 1; }
    unsigned acquisitionLayoutRow() const { return triggerAnchorRow() + 1; }
    bool faceLayoutSetup() const { return faceLayoutSetup_; }
    unsigned faceLayoutRow() const { return faceLayoutRow_; }
    unsigned faceLayoutOrder() const { return faceLayoutOrder_; }
    bool swapChannels() const { return swapChannels_; }
    ScopePreferences::Persistence persistence() const { return persistence_; }
    uint32_t persistenceRevision() const { return persistenceRevision_; }
    unsigned displayChannel(unsigned input) const { return swapChannels_ && input < 2 ? input ^ 1u : input; }
    bool reversePan() const { return reversePan_; }
    bool lockTrigger() const { return lockTrigger_; }
    unsigned captureFormatRow() const { return burstAvailable() ? 5 : 3; }
    static constexpr unsigned BurstRateRow = 3, InterleaveRow = 4, ExtraHistoryRow = 255;
    bool burstRateRowSelected() const { return acquisitionPage_ == AcquisitionPage::Capture && burstAvailable() && acquisitionRow() == BurstRateRow; }
    bool interleaveRowSelected() const { return acquisitionPage_ == AcquisitionPage::Capture && burstAvailable() && acquisitionRow() == InterleaveRow; }
    bool interleaveMatchMenu() const { return interleaveMatchMenu_; }
    bool interleaveProfilesMenu() const { return interleaveProfilesMenu_; }
    bool interleaveProfilesAvailable() const;
    unsigned interleaveProfileRow() const { return interleaveProfileRow_; }
    bool interleaveProfileConfirm() const { return interleaveProfileConfirm_; }
    const InterleaveFirProfile &interleaveProfile(unsigned row) const { return storage_.firProfiles.entries[row]; }
    bool interleaveSkewSelected() const { return interleaveSkewSelected_; }
    bool interleaveMatchEditable() const;
    bool resetZoomOnly() const { return resetZoomOnly_; }
    const char *rehomeLabel() const { return resetZoomOnly_ ? "RESET ZOOM" : "REHOME"; }
    bool burstAvailable() const { return fastTimebase_ && enableBurst_; }
    bool configureBurstRate(BurstRate rate);
    bool configureBurstOverlap(bool enabled);
    bool burstOverlapEnabled() const { return burstOverlapEnabled_; }
    bool fastAdcRepairAvailable() const { return burstAvailable() && fastAdc280_ && burstTimerHz_ == 280000000; }
    bool fastAdcRepairEnabled() const { return fastAdcRepairEnabled_; }
    bool fastAdcRepairRequested() const {
        return fastAdcRepairAvailable() && fastAdcRepairEnabled_ && burstRequested() &&
               plannedBurstRate() == BurstRate::Rate100;
    }
    bool configureFastAdcRepair(bool enabled);
    bool configureInterleave(InterleaveMode mode);
    InterleaveMode interleaveMode() const { return interleaveMode_; }
    unsigned interleaveBlockers() const;
    bool interleaveRequested() const { return interleaveBlockers() == 0; }
    bool displayedInterleave() const { return count_ ? recordFromAdc_ && recordInterleaved_ : interleaveRequested(); }
    bool displayedInterleaveCalibrated() const { return count_ && recordFromAdc_ && recordInterleaveCalibrated_; }
    struct HeldInterleave {
        unsigned gainPpm = 0;
        int32_t skewPs = 0;
        bool highFirst = false;
        uint32_t firSignature = 0;
    };
    HeldInterleave heldInterleave() const;
    bool heldInterleaveFitAvailable() const;
    bool heldInterleaveToneAvailable() const;
    bool heldInterleaveTrainingAvailable() const;
    unsigned interleaveToneMHz() const { return InterleaveTonesMHz[interleaveToneIndex_]; }
    const InterleaveTone &interleaveTone() const { return interleaveTone_; }
    void serviceInterleaveTone();
    enum class InterleaveVerify : uint8_t { Off, Before, After, Passed, Failed, Training, Solving, Preview, Save, FitFailed };
    enum class InterleaveVerifyIssue : uint8_t { None, Setup, Correction, Fresh, Full };
    InterleaveVerify interleaveVerify() const { return interleaveVerify_; }
    InterleaveVerifyIssue interleaveVerifyIssue() const { return interleaveVerifyIssue_; }
    unsigned interleaveVerifyToneMHz() const {
        return interleaveVerify_ == InterleaveVerify::Training ? InterleaveTrainingTonesMHz[interleaveVerifyIndex_] :
                                                                InterleaveVerifyTonesMHz[interleaveVerifyIndex_];
    }
    int interleaveVerifyMedianTenths() const { return interleaveVerifyMedianTenths_; }
    bool interleaveOffset(int8_t &shift) const;
    bool configureInterleaveGain(unsigned ppm, int zeroQ8 = 0);
    unsigned interleaveGainPpm(SamplePeriod period, int8_t offset) const;
    unsigned interleaveGainPpm() const;
    const uint8_t *interleaveGainCodes() const { return interleaveGainCodes_; }
    bool configureInterleaveSkew(int32_t picoseconds);
    InterleaveSkew interleaveSkew(SamplePeriod period, int8_t offset, unsigned gain) const;
    InterleaveSkew interleaveSkew() const;
    bool configureInterleaveFir(const InterleaveFir &filter);
    const InterleaveFir *interleaveFir(SamplePeriod period, int8_t offset) const;
    const InterleaveFir *interleaveFir() const;
    bool interleaveCalibrationReady() const;
    bool startInterleaveCalibration(uint32_t now);
    void cancelInterleaveCalibration();
    void serviceInterleaveCalibration(uint32_t now);
    InterleaveCalibration interleaveCalibration() const { return interleaveCalibration_; }
    BurstRate burstRate() const { return burstRate_; }
    BurstRate maximumBurstRate() const {
        // The 360 MHz and standard 280 MHz profiles use four timer ticks per ADC sample.
        return burstTimerHz_ == 360000000 || (burstTimerHz_ == 280000000 && !fastAdc280_) ?
               BurstRate::Rate50 : BurstRate::Rate100;
    }
    bool autoBurstAvailable() const { return burstAvailable() && burstTimerHz_ == 200000000; }
    BurstRate burstMenuMaximum() const { return autoBurstAvailable() ? BurstRate::Auto : maximumBurstRate(); }
    BurstRate selectedBurstRate() const {
        if (burstRate_ != BurstRate::Auto) return burstRate_;
        // The split-bank 50 MS/s path can hold a longer record than 100 MS/s.
        const unsigned fastDepth = interleaveMode_ == InterleaveMode::On && enabledChannels() == 1 ?
                                   MaximumDepth : MaximumBurstDepth;
        return splitBurst_ && !autoRecordDepth() && recordDepth() > fastDepth ? BurstRate::Rate50 : BurstRate::Rate100;
    }
    unsigned burstRateMsps(BurstRate rate) const {
        if (rate == BurstRate::Auto) rate = selectedBurstRate();
        return rate == BurstRate::Off ? 0 : burstTimerHz_ / (rate == BurstRate::Rate50 ? 4000000 : 2000000);
    }
    BurstRate plannedBurstRate() const {
        const auto rate = selectedBurstRate();
        return dacStreaming_ && rate == BurstRate::Rate100 ? BurstRate::Rate50 : rate;
    }
    bool burstRequested() const {
        return burstRate_ != BurstRate::Off && burstAvailable() && autoSetup_ != AutoSetup::Searching &&
            !sweepRunning() && !sampleDivider_ && burstDepthAvailable() && acquisitionTimebaseNs() <= 2000;
    }
    unsigned burstTicks() const {
        const auto rate = plannedBurstRate();
        if (rate == BurstRate::Off) return 0;
        const unsigned ticks = rate == BurstRate::Rate100 ? BurstPlan::Rate100Ticks : BurstPlan::Rate50Ticks;
        return dacStreaming_ ? std::max(ticks, dacMinimumTicks()) : ticks;
    }
    unsigned plannedBurstMsps() const {
        const auto ticks = burstTicks();
        return ticks ? burstTimerHz_ / (ticks * 1000000u) : 0;
    }
    unsigned traceAverages() const { return 1u << (2 * traceAverageIndex_); }
    uint32_t traceAverageRevision() const { return traceAverageRevision_; }
    bool classicAuto() const { return classicAuto_; }
    unsigned zoom() const { return unsigned(std::max(1, zoom_)); }
    unsigned zoomOut() const { return unsigned(std::max(1, -zoom_)); }
    bool zoomed() const { return zoom_ != 1; }
    bool zoomShowsWholeRecord() const;
    bool recordOverview() const { return recordOverview_; }
    unsigned overviewSample() const { return overviewSample_; }
    int detailViewSamples() const;
    bool settingsPanel() const { return channelMenu_ || acquisitionMenu_ || transferPanel_ || probeMenu_; }
    bool plotView() const {
        return (panelPage_ == PanelPage::None || panelChild_) && !counterMenu_ && (!decoderView_ || decoderSplit()) && !measurementMenu_ &&
               !triggerMenu_ && !cursorMenu_ && !settingsPanel();
    }
    bool waveformReady() const {
        if (decoderSplit()) return count() != 0;
        if (spectrum()) return count() >= Spectrum::Minimum;
        return xy() ? pairedRecord() : count() != 0;
    }
    bool transferPanel() const { return transferPanel_; }
    const TransferPoint &transferPoint() const { return transferPoint_; }
    static constexpr unsigned ImpedanceRow = 5;
    bool impedancePanel() const {
        return transferPanel_ && panelPage_ == PanelPage::Analyze && panelSelection_ == ImpedanceRow;
    }
    uint32_t impedanceReferenceMilliohms() const;
    const ImpedanceReferenceProfiles &impedanceReferenceProfiles() const { return impedanceReferences_; }
    void restoreImpedanceReferenceProfiles(const ImpedanceReferenceProfiles &profiles) {
        if (profiles.valid()) impedanceReferences_ = profiles;
    }
    bool impedanceReferencePicker() const { return impedancePage_ == ImpedancePage::ReferencePicker; }
    bool impedanceReferencePresets() const { return impedancePage_ == ImpedancePage::ReferencePresets; }
    bool impedanceReferenceEditor() const { return impedancePage_ == ImpedancePage::ReferenceEditor; }
    unsigned impedanceReferenceRow() const { return impedanceReferenceRow_; }
    unsigned impedanceReferenceDigit() const { return impedanceReferenceDigit_; }
    uint32_t impedanceReferenceDraft() const { return impedanceReferenceDraft_; }
    ImpedanceResult impedanceResult() const;
    enum class ImpedanceSetting : uint8_t { Wiring, Reference, Frequency, SweepTo, Advanced, Measure, Result,
                                            Excitation, Drive, Average, Source, Graph, Calibrate, Count };
    enum class ImpedanceGraph : uint8_t { Both, Inductance, Esr, Count };
    bool openImpedanceMode(bool fromGenerator);
    bool startRemoteImpedance(const Generator &generator, unsigned startHz, unsigned stopHz,
                              uint32_t referenceMilliohms, unsigned averages, bool pwm);
    bool cancelRemoteImpedance(uint32_t run);
    uint32_t impedanceRunId() const { return impedanceRunId_; }
    uint32_t impedanceRemoteReferenceMilliohms() const { return impedanceRemoteReference_; }
    struct ImpedanceReading {
        uint32_t frequencyMilliHz = 0;
        ImpedanceResult value;
        TransferStatus status = TransferStatus::NoFrame;
        bool calibrated = false;
    };
    unsigned impedanceAttemptCount() const { return impedanceMeasured_ + impedanceFailureCount_; }
    ImpedanceReading impedanceAttempt(unsigned ordinal) const;
    bool impedanceMode() const { return impedanceMode_; }
    bool impedanceWiring() const { return impedancePage_ == ImpedancePage::Wiring || impedanceCalibrationHelp(); }
    bool impedanceCalibrationHelp() const { return impedancePage_ == ImpedancePage::WiringCalibration; }
    bool impedanceAdvanced() const { return impedancePage_ == ImpedancePage::Advanced; }
    bool impedanceCalibrating() const { return impedancePage_ == ImpedancePage::Calibration; }
    unsigned impedanceCalibrationCount(bool pwm) const { return impedanceCalCount_[pwm]; }
    bool impedanceCalibrationPwm() const { return impedanceCalPwm_; }
    bool impedanceResultCalibrated() const { return impedanceMeasured_ && impedancePoints_[impedancePoint_].calibrated; }
    bool impedanceReturnToGenerator() const { return impedanceFromGenerator_; }
    ImpedanceSetting impedanceSetting() const { return impedanceSetting_; }
    unsigned impedanceStartHz() const;
    unsigned impedanceStopHz() const;
    unsigned impedanceDrive() const { return impedanceDrive_; }
    bool impedancePwm() const { return impedancePwm_; }
    unsigned impedanceAverages() const { return ImpedanceAverages[impedanceAverage_]; }
    unsigned impedanceMeasured() const { return impedanceMeasured_; }
    unsigned impedanceSkipped() const { return impedanceSkipped_; }
    ImpedanceGraph impedanceGraph() const { return impedanceGraph_; }
    unsigned impedanceResultIndex() const { return impedancePoint_; }
    unsigned impedanceResultNominalHz(unsigned index) const { return impedancePoints_[index].nominalHz; }
    unsigned impedanceResultOrdinal(unsigned index) const { return impedancePoints_[index].ordinal; }
    ImpedanceResult impedanceResult(unsigned index) const;
    unsigned impedanceSource() const { return impedanceSource_; }
    unsigned impedanceResultSource() const { return impedanceRunSource_; }
    unsigned impedanceResultFrequency() const;
    TransferStatus impedanceResultStatus() const;
    bool transferPending() const { return transferPanel_ && transferPoint_.status == TransferStatus::Measuring; }
    void serviceTransfer();
    void serviceSweep(Generator &generator, uint32_t now);
    bool sweepPage() const { return sweepPage_; }
    bool sweepResultsPage() const { return sweepResultsPage_; }
    bool sweepEditing() const { return !sweepRunning() && (sweepEditing_ || !sweepMeasured_); }
    SweepView sweepView() const { return sweepView_; }
    const BodeResults &sweepResults() const { return sweepResults_; }
    SweepState sweepState() const { return sweepState_; }
    SweepState sweepLastState() const { return sweepLastState_; }
    bool sweepRunning() const {
        return sweepState_ == SweepState::Requested || sweepState_ == SweepState::Tuning || sweepState_ == SweepState::Settling ||
               sweepState_ == SweepState::Capturing || sweepState_ == SweepState::Measuring;
    }
    void setSweepLimit(uint32_t milliHz);
    bool sweepStopAtLimit() const;
    uint32_t sweepStartMilliHz() const;
    uint32_t sweepStopMilliHz() const;
    unsigned sweepLogPosition(unsigned index) const;
    unsigned sweepSize() const;
    uint32_t sweepTargetMilliHz(unsigned index) const;
    unsigned sweepMeasured() const { return sweepMeasured_; }
    int sweepMinimumGain() const { return sweepGainLow_; }
    int sweepMaximumGain() const { return sweepGainHigh_; }
    unsigned sweepCursor(unsigned index) const { return sweepCursors_[index]; }
    unsigned sweepSelectedCursor() const { return sweepSelectedCursor_; }
    BodeMarker sweepCursorMarker() const { return sweepCursorMarkers_[sweepSelectedCursor_]; }
    SweepSetting sweepSetting() const { return sweepSetting_; }
    unsigned sweepAverages() const;
    unsigned sweepSettleMs() const { return ScopePreferences::Sweep::SettleMs[shownSweepSettings().settle]; }
    unsigned sweepPointsPerDecade() const { return ScopePreferences::Sweep::PointsPerDecade[shownSweepSettings().density]; }
    const ScopePreferences::Sweep &sweepSettings() const { return sweep_; }
    const BodePoint &sweepPoint(unsigned index) const { return storage_.sweepPoints[index]; }
    unsigned recordDepth() const;
    unsigned maximumRecordDepth() const { return rolling() ? storage_.rollDepth : storage_.depth; }
    bool acCoupled(unsigned channel) const { return !(impedanceMode_ && sweepOwnsCapture_) && ac_[channel]; }
    bool displayedAcCoupled(unsigned channel) const { return count_ ? recordAc_[channel] : ac_[channel]; }
    bool inverted(unsigned channel) const { return channel < 2 && inverted_[channel]; }
    int probeRatio(unsigned channel) const;
    int probeScale(unsigned channel) const { return voltage(channel) ? probeRatio(channel) : 1; }
    int tipUnitsPerDiv(unsigned channel) const;
    enum class PanelPage : uint8_t { None, Analyze, Info, Math, Files, Reading, Setup, Capture, Advanced, Display, Controls };
    PanelPage panelPage() const { return panelPage_; }
    unsigned panelSelection() const { return panelSelection_; }
    bool panelChild() const { return panelChild_; }
    bool generatorSweep() const { return generatorSweep_; }
    void openPanel(PanelPage page, unsigned row = 0);
    void panelKey(Key key, unsigned repeats, uint32_t now);
    bool openGeneratorSweep();
    void leaveGeneratorSweep();
    unsigned panelRows() const;
    bool readingSlotSelected() const;
    const char *panelTitle() const;
    const char *panelLabel(unsigned row) const;
    const char *panelHelp() const;
    struct PanelValue {
        const char *text;
        const char *left = nullptr, *right = nullptr;
        bool on = false;
        PanelValue(const char *text) : text(text) {}
        explicit PanelValue(bool on, const char *left = "OFF", const char *right = "ON")
            : text(on ? right : left), left(left), right(right), on(on) {}
    };
    PanelValue panelValue(unsigned row, char *number) const;
    bool measurementMenu() const { return measurementMenu_; }
    bool analyzeToolsMenu() const { return measurementMenu_ && analyzeToolsMenu_; }
    bool counterMenu() const { return counterMenu_; }
    unsigned counterRow() const { return counterRow_; }
    unsigned counterSource() const { return counterSource_; }
    unsigned counterReferenceChannel() const { return counterSource_ == 3 ? triggerChannel_ : unsigned(counterSource_ == 2); }
    unsigned counterAverages() const;
    bool counterTimed() const { return counterTimed_; }
    using TopReadout = ScopePreferences::Counter::Readout;
    static constexpr unsigned TopReadoutRow = 6;
    TopReadout topReadout() const { return topReadout_; }
    ScopeFrameRates frameRates() const { return rateWindow_.rates(); }
    void sampleFrameRates(uint32_t now, uint32_t captures, uint32_t waveforms, bool visible) {
        rateWindow_.sample(now, captures, waveforms, visible && topReadout_ == TopReadout::Frames);
    }
    bool counterFallback() const { return counterFallback_; }
    bool counterEstimate() const { return counterEstimate_; }
    bool counterEstimateEligible(unsigned channel) const;
    bool counterHeaderVisible() const {
        return counterSource_ && autoSetup_ != AutoSetup::Searching && !counterMenu_ && !settingsPanel() &&
               !measurementMenu_ && !triggerMenu_ && !cursorMenu_ && !decoderView_;
    }
    int counterPpm() const { return counterPpm_[fastTimebase_]; }
    CounterReading counterReading(unsigned channel) const {
        if (!(counterSource_ & (1u << channel))) return {0, CounterStatus::Unavailable};
        return correctCounterClock(counterReadings_[channel], counterPpm());
    }
    void setCounterReading(unsigned channel, CounterReading reading, CounterWindow window = {});
    void captureCounterReadings(uint32_t recordMs, RawScopeRecord *remote = nullptr) {
        captureMetadata({recordMs, 0}, 0, false, remote);
    }
    void captureCompleted(ScopeTimeStamp completed, RawScopeRecord *remote = nullptr, uint32_t msEpoch = 0) {
        captureMetadata(completed, msEpoch, true, remote);
    }
    ScopeTimeStamp captureStreamCompleted(ScopeTimeStamp blockDone, unsigned points, SamplePeriod period,
                                          uint32_t blockEpoch, unsigned records, RawScopeRecord *remote);
    CounterReading recordCounterReading(unsigned channel) const;
    int counterAdcCode(unsigned channel, unsigned appliedRange) const;
    bool decoderView() const { return decoderView_; }
    bool decoderSettings() const { return decoderSettings_; }
    bool decoderSplit() const { return decoderView_ && !decoderSettings_ && !decoderDetail_ && decoderSplit_; }
    bool decoderDetail() const { return decoderView_ && decoderDetail_; }
    bool decoderDetailAvailable() const { return decoderView_ && !decoderSettings_ && !decoderDetail_; }
    void openDecoderDetail();
    unsigned decoderRows() const { return decoderSplit() ? 4 : DecoderRows; }
    int decoderWaveStart(int span) const;
    bool decoderAnnotations() const { return decoderAnnotations_; }
    bool annotationView() const {
        return decoderAnnotations_ && timeView() && count_ && !decoderView_ && !measurementMenu_ &&
               !triggerMenu_ && !cursorMenu_ && !counterMenu_ && !settingsPanel();
    }
    unsigned decoderRow() const { return decoderRow_; }
    unsigned decoderPageStart() const;
    unsigned decoderScroll() const;
    unsigned decoderSelection() const;
    unsigned serialFieldCount() const;
    SerialField serialField(unsigned row) const;
    const SerialSettings &serialSettings() const { return serialSettings_; }
    bool decodeHeldCapture(SerialEvents &events, const SerialSettings &settings, unsigned cursor) const;
    const SerialEvents &decoded() const;
    const SerialEvents &decodedAnnotations() const;
    enum class BaudStatus : uint8_t { Idle, NeedsHold, NoRate, ShortCapture, Ambiguous, Ready, Applied };
    BaudStatus baudStatus() const { return baudStatus_; }
    uint32_t baudHint() const { return baudHint_; }
    bool waveformAa() const { return waveformAa_; }
    void configureWaveformAa(bool enabled);
    ScopePreferences acquisitionPreferences() const;
    bool restoreAcquisitionPreferences(const ScopePreferences &settings);
    bool resetSettings();
    FactoryCalibration::Policy factoryPolicy() const { return factoryPolicy_; }
    void configureFactoryPolicy(FactoryCalibration::Policy policy) { factoryPolicy_ = policy; }
    TraceStyle traceStyle() const { return traceStyle_; }
    TraceInterpolation traceInterpolation() const { return traceInterpolation_; }
    void restoreDisplayPreferences(bool aa, TraceStyle style, TraceInterpolation interpolation, bool window) {
        waveformAa_ = aa;
        traceStyle_ = style;
        traceInterpolation_ = interpolation;
        measurementViewport_ = window;
    }
    View view() const { return view_; }
    bool xy() const { return view_ == View::XY; }
    bool spectrum() const { return view_ == View::Spectrum; }
    bool spectrumOverlay() const { return view_ == View::SpectrumOverlay; }
    bool timeView() const { return view_ == View::Time || spectrumOverlay(); }
    SpectrumWindow spectrumWindow() const { return fft_.window; }
    bool spectrumLinear() const { return fft_.linear; }
    bool spectrumFullRate() const { return fft_.fullRate; }
    bool spectrumRemoveDc() const { return fft_.removeDc; }
    unsigned spectrumAverageShift() const { return fft_.averaging * 2; }
    unsigned spectrumCenterSample() const {
        if (triggered()) return unsigned(edgeIndex_);
        return recordFromAdc_ && count_ ? (count_ - 1) * recordPretriggerPermille_ / 1000 : count_ / 2;
    }
    unsigned spectrumChannel() const { return displayedChannels() == 3 ? fft_.channel : firstDisplayedChannel(); }
    unsigned spectrumFullScale() const { return recordFullScale_[spectrumChannel()]; }
    int32_t recordMinimumSample(unsigned channel) const { return recordFromAdc_ ? recordClipMin_[channel] : INT16_MIN; }
    int32_t recordMaximumSample(unsigned channel) const { return recordFromAdc_ ? recordClipMax_[channel] : INT16_MAX; }
    unsigned recordFourCodes(unsigned channel) const { return recordFromAdc_ ? (recordFullScale_[channel] + 16) / 32 : 4; }
    CursorMode spectrumCursorMode() const { return spectrumCursorMode_; }
    int spectrumCursor(unsigned line) const { return spectrumCursors_[line]; }
    unsigned selectedSpectrumCursor() const { return spectrumCursor_; }
    bool spectrumRangeEditing() const { return spectrumRangeEditing_; }
    unsigned spectrumZoom() const { return spectrumZoom_; }
    unsigned spectrumFirstBin(unsigned last, unsigned span) const {
        return std::min(unsigned(spectrumPan_) * last / SpectrumRangeUnits, last - span);
    }
    bool pairedRecord() const { return count_ && recordChannels_ == 3; }
    Math math() const { return math_.mode; }
    bool mathRemoveDc() const { return math_.removeDc; }
    bool mathAvailable() const { return displayedChannels() == 3 && voltage(0) == voltage(1); }
    bool showsMath() const { return timeView() && math_.mode != Math::Off && mathAvailable(); }
    unsigned traceCount() const { return showsMath() ? 3 : displayedChannels() == 3 ? 2 : 1; }
    template<unsigned Length> void copyMath(int32_t (&values)[Length]) const { copyMath(values, Length); }
    bool rollAuto() const { return rollAuto_; }
    bool rolling() const;
    bool recordRolling() const { return recordRolling_; }
    bool cursorMenu() const { return cursorMenu_; }
    bool canResumeCursors() const {
        return timeView() && cursors_.mode != CursorMode::Off && control_ != Control::Cursor;
    }
    CursorMode cursorMode() const { return cursors_.mode; }
    bool timeCursors() const { return cursors_.mode == CursorMode::Time || cursors_.mode == CursorMode::Both; }
    bool levelCursors() const { return cursors_.mode == CursorMode::Level || cursors_.mode == CursorMode::Both; }
    unsigned cursorChannel() const { return displayedChannels() == 3 ? cursors_.channel : firstDisplayedChannel(); }
    unsigned selectedCursor() const { return selectedCursor_; }
    int cursorPosition(unsigned line) const;
    uint64_t cursorDeltaNs() const;
    int cursorDeltaLevel() const;
    // Time plots retain fractional samples through projection and cursor readout.
    static constexpr int SampleBits = 8, SampleUnit = 1 << SampleBits;
    struct TimeWindow {
        int64_t start, span; // in SampleUnit fractions
        int first() const { return int(start >> SampleBits); }
        int end() const { return int((start + span) >> SampleBits); }
        int column(int64_t position) const {
            return span ? int(((position - start) * PlotColumns + span / 2) / span) : 0;
        }
    };
    TimeWindow timeWindow() const;
    uint64_t displayedTimePerDivNs() const { return timeDistanceNs(timeWindow().span * (PlotColumns / 10)); }
    int64_t triggerPosition() const;
    int recordTriggerValue() const {
        if (!triggered()) return 0;
        return recordEdgeTrigger_ ? recordTriggerLevel_ : sample(unsigned(edgeIndex_), recordTriggerChannel_);
    }
    int viewSamples() const;
    int viewStart(int span) const;
    bool measurementsVisible() const { return readouts_.visible; }
    unsigned measurementChannel() const { return displayedChannels() == 3 ? measurementChannel_ : firstDisplayedChannel(); }
    unsigned analyzeRow() const { return analyzeRow_; }
    bool analyzeMeasurementsPage() const { return analyzeRow_ < WaveformRow; }
    bool extraReadings() const {
        for (const auto &channel : readouts_.slots)
            if (channel[2] != Measurement::Off || channel[3] != Measurement::Off) return true;
        return false;
    }
    bool twoReadingRows() const { return readouts_.twoRows && displayedChannels() == 3; }
    bool readingPages() const {
        return readouts_.visible && !readouts_.twoRows && displayedChannels() == 3 && extraReadings() &&
               !spectrum() && !annotationView() && (xy() || cursorMode() == CursorMode::Off);
    }
    unsigned measurementPage() const { return readouts_.secondPage && extraReadings(); }
    bool measurementViewport() const { return measurementViewport_; }
    unsigned gridBrightness() const { return gridBrightness_; }
    ScopePreferences::GridStyle gridStyle() const { return gridStyle_; }
    ScopePreferences::Reduction traceReduction() const { return traceReduction_; }
    bool showZeroMarkers() const { return !(hiddenPlotLabels_ & ScopePreferences::HideZero); }
    bool showTriggerMarkers() const { return !(hiddenPlotLabels_ & ScopePreferences::HideTrigger); }
    bool showScaleLabels() const { return !(hiddenPlotLabels_ & ScopePreferences::HideScale); }
    unsigned traceBrightness(unsigned channel) const { return traceBrightness_[channel]; }
    ScopePreferences::PlotColors plotColors() const { return plotColors_; }
    using PlotColor = ScopePreferences::PlotColor;
    const ScopePreferences::PlotOverrides &plotOverrides() const { return plotOverrides_; }
    bool plotColorMenu() const { return measurementMenu_ && editingPlotColors_; }
    PlotColor selectedPlotColor() const { return selectedPlotColor_; }
    unsigned plotColorComponent() const { return plotColorComponent_; }
    uint16_t plotColor(PlotColor role) const;
    bool peakHold() const { return peakHold_; }
    uint32_t peakHoldRevision() const { return peakHoldRevision_; }
    Measurement measurement(unsigned channel, unsigned slot) const { return readouts_.slots[channel][slot]; }
    unsigned triggerMenuRow() const { return triggerMenuRow_; }
    unsigned triggerFieldCount() const;
    TriggerField triggerField(unsigned row) const;
    int lowTrigger() const { return triggerLow_[triggerChannel_]; }
    int highTrigger() const { return triggerHigh_[triggerChannel_]; }
    unsigned pretrigger() const { return (pretriggerPermille_ + 5) / 10; }
    unsigned pretriggerPermille() const { return pretriggerPermille_; }
    bool triggered() const { return edgeIndex_ >= 0; }
    int edgeIndex() const { return edgeIndex_; }
    unsigned recordTriggerChannel() const { return recordTriggerChannel_; }
    unsigned recordPretrigger() const { return (recordPretriggerPermille_ + 5) / 10; }
    unsigned lastRecordSample() const { return lastRecordSample_; }
    unsigned lastRecordLag() const { return lastRecordLag_; }
    unsigned interleaveBlockLag() const { return interleaveBlockLag_; }
    bool voltage(unsigned channel) const { return input_ == Input::Off || adcGain_[channel] != 0; }
    Input input() const { return input_; }
    Control control() const { return control_; }
    uint32_t revision() const { return revision_; }
    uint32_t recordRevision() const { return recordRevision_; }
    uint32_t triggerEvents() const { return triggerEvents_; }
    uint32_t recordStream() const { return recordStream_; }
    uint32_t recordFingerprint() const;
    uint32_t decoderSettingsFingerprint() const;
    uint64_t recordTimestampUs() const;
    uint32_t decoderRevision() const { return decoderRevision_; }
    uint32_t layoutRevision() const { return layoutRevision_; }
    bool triggerPending() const { return !running_ && count_ && triggerEdited_; }
    uint32_t triggerRevision() const { return triggerRevision_; }
    unsigned count() const { return count_; }
    uint32_t periodNs() const { return periodNs_; }
    SamplePeriod recordPeriod() const { return recordPeriod_; }
    SamplePeriod acquisitionPeriod() const;
    WaveformMeasurements measureRecord(unsigned channel, uint16_t requested) const;
    // Updates only requested channels present in the capture.
    void measureRecord(const uint16_t (&requested)[2], WaveformMeasurements (&values)[2]) const;
    void measureRecord(const uint16_t (&requested)[2], WaveformMeasurements (&values)[2], unsigned first, unsigned end) const;
    // Valid while the current capture and its calibration are unchanged.
    using PackedRecord = PackedAdcRecord;
    PackedRecord packedRecord() const;
    int recordAdcMultiplier(unsigned channel) const { return recordMultiplier_[channel]; }
    int recordAdcZero(unsigned channel) const { return recordZero_[channel]; }
    bool copyRawRecord(RawScopeRecord &record) const;
    bool borrowRawRecord(RawScopeRecord &record);
    void releaseRawRecord(RawScopeRecord &record);
    // Copy part of the current raw record. The caller keeps its revision stable between slices.
    unsigned copyRawRecordSlice(RawScopeRecord &record, unsigned first, unsigned maximum) const;
    const int32_t *channelSamples(unsigned channel) const {
        return channelSamples(channel, 0, count_);
    }
#if defined(__ARM_ARCH_7EM__)
    // Firmware records remain packed. Only the host builds have an expanded view.
    const int32_t *channelSamples(unsigned, unsigned, unsigned) const { return nullptr; }
#else
    // Returns the base of the record. Only indices in [first, end) are materialized.
    const int32_t *channelSamples(unsigned channel, unsigned first, unsigned end) const {
        if (pendingAdc_ && first < end) convertRecordAdc(first, end);
        return storage_.samples[channel];
    }
#endif
    int sample(unsigned index, unsigned channel = 0) const {
        if (const auto packed = packedRecord()) return packed.lookup[channel][uint8_t(packed.raw(index) >> (8 * channel))];
        if (const auto *values = channelSamples(channel, index, index + 1)) return values[index];
        return 0;
    }
    int unitsPerDiv(unsigned channel = 0) const;
    unsigned analogRange(unsigned channel) const;
    unsigned acquisitionRange(unsigned channel) const;
    uint64_t nanosecondsPerDiv() const;
    uint64_t acquisitionTimebaseNs() const;
    int microsecondsPerDiv() const { return int(nanosecondsPerDiv() / 1000); }
    int acquisitionTimebase() const { return int(acquisitionTimebaseNs() / 1000); }
    int offset(unsigned channel = 0) const { return channel == MathTrace ? math_.offset : offset_[channel]; }
    int pan() const { return pan_; }
    int triggerLevel() const;
private:
    friend class ScopeMeasurementCache;
    static constexpr unsigned DedicatedRecord = MaximumRollDepth;
    void copyMath(int32_t *values, unsigned capacity) const;
    void prepareAdc();
    void measureRecord(const uint16_t (&requested)[2], WaveformMeasurements (&values)[2], unsigned first, unsigned end,
                       ScopeMeasurementCache::RollHistogram *roll) const;
    bool updateRollHistogram(ScopeMeasurementCache::RollHistogram &cache, const PackedRecord &record,
                             unsigned channels, unsigned first, unsigned end, bool arithmetic) const;
#if !defined(__ARM_ARCH_7EM__)
    void convertRecordAdc(unsigned first, unsigned end) const;
#endif
    void copyRecordCounters(RawScopeRecord &record) const;
    void completeRawRecord(RawScopeRecord &record) const;
    void materializeBorrowedRecord(unsigned maximum = MaximumUsbDepth);
    void preserveBorrowedHistory(unsigned incoming, bool preserveDisplay);
    bool borrowSharesHistoryRecord() const;
    unsigned burstRecordTarget(unsigned depth, bool sliced);
    uint16_t *burstRecordBuffer(unsigned origin) const {
        return origin == DedicatedRecord ? storage_.record : storage_.history + origin;
    }
    void captureMetadata(ScopeTimeStamp completed, uint32_t msEpoch, bool hasTimerStamp, RawScopeRecord *remote);
    void captureCounters(uint32_t recordMs, unsigned channels, CounterReading (&readings)[2],
                         CounterWindow (&windows)[2]) const;
    PackedRecord rawAdcRecord() const;
    auto recordAdcLookup() const {
        return recordUsesSavedLookup_ ? savedAdcLookup_ : adcLookup_;
    }
    int32_t recordAdcLevel(unsigned channel, int code) const;
    void preserveRecordAdc(unsigned incoming) {
        if (!incoming || !rawAdcValid_ || !recordInHistory_) return;
        const unsigned distance = storage_.distance(write_, recordAdcOrigin_);
        const bool retain = pendingAdc_ || retainRaw_ || !running_;
        // A restart can put the write head inside a wrapped record's tail.
        if (distance <= storage_.historyWords - count_ && incoming <= distance) {
            constexpr unsigned CopyRatio = 8;
            static_assert(CopyRatio * (CaptureCopyLead - FastDmaBlock) >= PreviousStreamingDepth);
            // Back up deep records over several blocks before the ring can overwrite them.
            constexpr unsigned DeepCopyWindow = MaximumRollDepth - MaximumStreamingDepth - FastDmaBlock;
            constexpr unsigned DeepCopyRatio = (MaximumStreamingDepth + DeepCopyWindow - 1) / DeepCopyWindow;
            if (retain && count_ > MaximumDepth && distance - incoming <= CaptureCopyLead)
                savePackedRecord(incoming * (count_ > PreviousStreamingDepth ? DeepCopyRatio : CopyRatio));
            return;
        }
        if (retain) savePackedRecord(count_);
        else rawAdcValid_ = false;
    }
    void savePackedRecord(unsigned maximum);
    void changeRunning(bool running);
    void changeTimebase(int index);
    void changeRecordDepth(unsigned index);
    unsigned maximumDepthIndex(unsigned capacity) const;
    void stepRecordDepth(int direction);
    void triggerChanged(bool wasRolling);
    bool changeChannelEnabled(unsigned channel, bool enabled);
    void changeChannelCoupling(unsigned channel, bool ac);
    void changeProbe(unsigned channel, unsigned index);
    void frontendChanged();
    bool captureSettingsBusy() const;
    void beginInterleaveVerifyTone();
    void acceptInterleaveVerifyTone();
    bool installTrainedInterleaveFir();
    bool validAnalogPosition(unsigned channel, unsigned position) const;
    void configureAdcTrigger(SamplePeriod period);
    void measureInterleaveOffset(const BurstSamples &samples);
    unsigned interleaveFrontEnd() const;
    void rebuildInterleaveGain();
    void bindInterleaveMatchIdentity();
    void addInterleaveCalibrationWord(uint16_t pair);
    void finishInterleaveCalibration();
    void setInterleaveCalibration(InterleaveCalibration status);
    int32_t adcZeroAtPosition(unsigned channel, unsigned range, unsigned position) const;
    unsigned findAdcTriggerCode(const uint16_t *block, unsigned first, unsigned end, bool arm) const;
    void copyAdcHistory(const uint16_t *block, unsigned count);
    template<class Sample>
    unsigned ingestAdcSamples(const Sample *block, unsigned count, SamplePeriod period, unsigned decimation,
                              bool interleaved = false, int8_t interleaveShift = InterleaveOffsets::Missing,
                              unsigned interleaveGainPpm = InterleaveUnityPpm, int32_t interleaveSkewPs = 0,
                              unsigned interleaveWords = 0, uint32_t interleaveFir = 0);
    unsigned ingestDeskewedAdc(uint16_t *block, unsigned words, SamplePeriod period, int8_t shift,
                                unsigned gain, InterleaveSkew skew);
    unsigned ingestFilteredAdc(uint16_t *block, unsigned words, SamplePeriod period, int8_t shift,
                               const InterleaveFir &filter);
    unsigned scanEdgeBlock(const uint16_t *block, unsigned count, SamplePeriod period, unsigned depth,
                             unsigned beforeEdge, unsigned waitSamples);
    unsigned ingestDecimatedEdgeBlock(const uint16_t *block, unsigned count, SamplePeriod period, unsigned depth,
                                      unsigned beforeEdge, unsigned waitSamples, unsigned decimation, unsigned retained);
    void publishAdc(unsigned origin, uint32_t periodNs, SamplePeriod period, int edge, unsigned count, bool rolling = false);
    void publishRecord(uint32_t periodNs, SamplePeriod period, bool demo, int edge, unsigned count, bool rolling,
                       bool interleaved = false, bool interleaveCalibrated = false);
    void clearRecord();
    void setAutoSetup(AutoSetup state);
    unsigned timeIndex(uint64_t microseconds) const;
    int minimumTimeIndex() const;
    bool burstDepthAvailable() const;
    bool applyAutoCounterHint();
    bool evaluateAutoSetup(SamplePeriod period);
    void updateTriggerField(TriggerField field, int direction, unsigned repeats = 0);
    void redrawTrigger(bool viewChanged = false);
    void centerTriggerView();
    void setTriggerMidpoint();
    void triggerInputLimits(unsigned channel, int &low, int &high) const;
    void moveCursor(Key key, unsigned repeats);
    void movePan(Key key, unsigned repeats);
    void centerView(int center);
    void beginHeldView();
    unsigned adjustableChannels() const {
        // A frozen record can predate a channel switch. Prefer traces that
        // are both displayed and enabled, otherwise retain the recorded input.
        const unsigned common = displayedChannels() & enabledChannels();
        return common ? common : displayedChannels();
    }
    void pinTimeCursors();
    void resetRecordEdits();
    int64_t cursorSample(unsigned pixel) const;
    uint64_t timeDistanceNs(uint64_t distance) const;
    void restoreHeldView();
    void leaveRecordOverview();
    void leaveZoom();
    int64_t spanAtZoom(int zoom) const;
    int viewSamplesAtZoom(int zoom) const;
    int64_t windowStart(int64_t span) const;
    bool boundedTimeView(int span) const;
    bool saveReference();
    void clearReference();
    void decoderKey(Key key);
    void moveDecoderSelection(int step);
    void toggleExport(ExportKind kind, bool disk = false);
    bool requestDecoderExport();
    bool exportReady(ExportKind kind) const;
    void transferKey(Key key);
    bool prepareTransfer();
    bool appendTransferSamples(TransferPoint &point, TransferVector *vector = nullptr);
    void impedanceKey(Key key);
    void beginImpedanceMeasurement(uint32_t referenceMilliohms = 0);
    void armSweepCapture(uint32_t now);
    void settleSweepTone(uint32_t frequencyMilliHz, uint32_t now);
    void setSweepState(SweepState state);
    bool jumpSweepMarker(bool forward);
    struct SweepGrid {
        double logSpan = 0;
        uint32_t endMilliHz = 0;
        uint32_t finalLogPosition = 0;
        uint16_t pointCount = 0;
        uint8_t start = 0, fixedStop = 0, density = 0;
        bool atLimit = false;

        void prepare();
        uint32_t startMilliHz() const;
        unsigned maximumStart() const;
        unsigned size() const;
        uint32_t target(unsigned index) const;
        unsigned logPosition(unsigned index) const;
        uint8_t plotColumn(unsigned index) const;
    private:
        unsigned sizeForSpan(double span) const;
    };
    SweepGrid pendingSweepGrid() const;
    SweepGrid shownSweepGrid() const;
    bool showSweepRun() const { return sweepOwnsCapture_ || (sweepMeasured_ && !sweepEditing()); }
    const ScopePreferences::Sweep &shownSweepSettings() const { return showSweepRun() ? sweepRun_ : sweep_; }
    void finishSweep(Generator &generator, SweepState state);
    bool adjustSweepRanges(const TransferPoint &point);
    void counterKey(Key key);
    void adjustSerial(SerialField field, int direction);
    unsigned protocolSerialFieldCount() const;
    friend class ScopeCsv;
    friend class ScopeDiskExport;
    friend class ScopeRawExport;
    SerialInput serialInput() const;
    const SerialEvents &decodeWindow(unsigned first, unsigned end, unsigned firstEvent = 0, unsigned uartStart = 1) const;
    void baudAction();
    void resetTriggerLevels();
    void rememberTriggerLevels(unsigned channel);
#if defined(__ARM_ARCH_7EM__)
    Storage &storage_;
#else
    mutable Storage storage_{};
#endif
    unsigned recordAdcOrigin_ = 0;
    unsigned savedRecordSamples_ = 0;
    RawScopeRecord *borrowedRecord_ = nullptr;
    unsigned borrowedCopied_ = 0;
    bool recordInHistory_ = false, recordFromAdc_ = false, rawAdcValid_ = false;
    bool recordUsesSavedLookup_ = false;
    mutable bool pendingAdc_ = false;
#if !defined(__ARM_ARCH_7EM__)
    mutable unsigned convertedFirst_ = 0, convertedEnd_ = 0;
#endif
    int32_t adcLookup_[2][256];
    int32_t savedAdcLookup_[2][256];
    uint32_t revision_ = 0, recordRevision_ = 0, layoutRevision_ = 0, triggerRevision_ = 0;
    mutable uint32_t mathSumsRecord_ = ~0u;
    mutable unsigned mathSumsFirst_ = 0, mathSumsEnd_ = 0;
    mutable int64_t mathSums_[2]{};
    uint32_t triggerEvents_ = 0;
    uint32_t periodNs_ = 0, streamPeriodNs_ = 0;
    unsigned streamAutoWaitSamples_ = 0;
    SamplePeriod streamPeriod_, recordPeriod_;
    bool streamInterleaved_ = false;
    int8_t streamInterleaveShift_ = InterleaveOffsets::Missing;
    unsigned streamInterleaveGainPpm_ = InterleaveUnityPpm;
    int32_t streamInterleaveSkewPs_ = 0;
    uint32_t streamInterleaveFir_ = 0;
    uint16_t interleaveTail_[InterleaveFir::Radius]{};
    unsigned interleaveTailCount_ = 0, interleaveBlockLag_ = 0;
    uint64_t recordTimebaseNs_ = 0;
    unsigned count_ = 0;
    int gain_[2]{6, 6}, rawGain_[2]{3, 3}, offset_[2]{}, triggerLevel_[2]{};
    int triggerLow_[2]{-250, -250}, triggerHigh_[2]{250, 250};
    ScopePreferences::TriggerLevels savedTriggerLevels_[2];
    uint16_t adcGain_[2]{};
    ScopeGainProfile gainProfile_;
    ScopeZeroProfile zeroProfile_;
    int adcScale_[FactoryCalibration::Channels][FactoryCalibration::Ranges]{};
    bool nominalAdcScale_ = false;
    int adcMultiplier_[2]{-1, -1};
    unsigned adcFullScale_[2]{};
    int recordMultiplier_[2]{};
    int32_t adcZero_[2]{}, recordZero_[2]{};
    const FactoryCalibration *analogFactory_ = nullptr;
    const ScopePwmProfile *analogPwm_ = nullptr;
    uint8_t analogPosition_[2]{FactoryCalibration::CenterPosition, FactoryCalibration::CenterPosition};
    uint8_t appliedAnalogPosition_[2]{FactoryCalibration::CenterPosition, FactoryCalibration::CenterPosition};
    uint8_t recordAnalogPosition_[2]{FactoryCalibration::CenterPosition, FactoryCalibration::CenterPosition};
    uint16_t recordMillivoltsDiv_[2]{};
    uint16_t recordFactoryIdentity_[2]{};
    uint16_t recordProbe_[2]{1, 1};
    int32_t referenceLookup_[256];
    const bool fastTimebase_ = false, retainRaw_ = false, enableBurst_ = true, splitBurst_ = false, fastAdc280_ = false;
    const uint32_t burstTimerHz_ = 200000000;
    unsigned sampleDivider_ = 0;
    bool recordRate_ = false;
    int time_ = int(timeIndex(500)), pan_ = 0;
    bool centeredTriggerView_ = false, lockTrigger_ = true;
    int zoom_ = 1; // Positive magnification, or negative denominator for fractional zoom.
    AcquisitionPage acquisitionPage_ = AcquisitionPage::Capture, acquisitionFilesReturn_ = AcquisitionPage::Capture;
    uint8_t acquisitionCaptureRow_ = 0, acquisitionControlsRow_ = 0;
    bool interleaveMatchMenu_ = false, interleaveSkewSelected_ = false;
    bool interleaveProfilesMenu_ = false, interleaveProfileConfirm_ = false;
    uint8_t interleaveProfileRow_ = 0;
    static constexpr unsigned InterleaveTonesMHz[] = {2, 6, 12, 17, 24, 31, 39, 42, 54, 60, 66};
    uint8_t interleaveToneIndex_ = 1;
    InterleaveTone interleaveTone_;
    uint32_t interleaveToneRecord_ = 0;
    static constexpr unsigned InterleaveVerifyTonesMHz[] = {6, 17, 31, 42, 60};
    static constexpr unsigned InterleaveTrainingTonesMHz[] = {2, 12, 24, 39, 54, 66};
    struct InterleaveVerifySetup {
        SamplePeriod period;
        uint64_t timebase = 0;
        unsigned depth = 0, rangeMv = 0, probe = 0;
        int multiplier = 0, zero = 0;
        int position = 0, shift = 0;
        uint16_t factory = 0;
        bool burst = false;
        bool matches(const InterleaveVerifySetup &other) const;
    } interleaveVerifySetup_;
    int16_t interleaveVerifyBefore_[5]{}, interleaveVerifyImprovement_[5]{};
    uint32_t interleaveVerifyRecord_ = 0, interleaveVerifyGainPpm_ = 0, interleaveVerifyFir_ = 0;
    int16_t interleaveVerifySkewPs_ = 0, interleaveVerifyMedianTenths_ = 0;
    InterleaveVerify interleaveVerify_ = InterleaveVerify::Off;
    InterleaveVerifyIssue interleaveVerifyIssue_ = InterleaveVerifyIssue::None;
    uint8_t interleaveVerifyIndex_ = 0;
    bool interleaveVerifyDeteriorated_ = false;
    bool interleavePreviewing_ = false;
    struct HeldView {
        int pan, offset[2], rawGain[2], mathGain[2], mathOffset;
        int zoom;
        bool active = false;
    } heldView_{};
    // Positions in 1/(PlotColumns * SampleUnit) of a sample, independent of display rounding.
    int64_t cursorSamples_[2]{};
    bool cursorsPinned_ = false, triggerEdited_ = false;
    int frozenTime_ = -1, frozenPan_ = 0, frozenZoom_ = 1;
    uint8_t traceAverageIndex_ = 0;
    BurstRate burstRate_ = autoBurstAvailable() ? BurstRate::Auto : BurstRate::Off;
    bool dacStreaming_ = false;
    bool burstOverlapEnabled_ = true, fastAdcRepairEnabled_ = true;
    InterleaveMode interleaveMode_ = InterleaveMode::Off;
    bool recordInterleaved_ = false, recordInterleaveCalibrated_ = false;
    bool recordInterleaveHighFirst_ = false;
    bool recordBurst_ = false;
    int8_t recordInterleaveShift_ = 0;
    unsigned recordInterleaveGainPpm_ = InterleaveUnityPpm;
    int32_t recordInterleaveSkewPs_ = 0;
    uint32_t recordInterleaveFir_ = 0;
    uint8_t interleaveGainCodes_[256]{};
    InterleaveMatchPreferences interleaveMatch_;
    int16_t interleaveSkewQ15_ = 0;
    InterleaveCalibration interleaveCalibration_ = InterleaveCalibration::Idle;
    InterleaveOffsets interleaveOffsets_;
    SamplePeriod interleaveCalibrationPeriod_;
    bool interleaveCalibrationBurst_ = false;
    uint32_t interleaveCalibrationAt_ = 0, interleaveCalibrationStream_ = 0, interleaveCalibrationTimeout_ = 5000;
    static constexpr unsigned StreamCalibrationWords = 128;
    struct InterleaveMoments { int32_t sum; uint32_t squares, rails; } interleaveMoments_[2]{};
    unsigned interleaveCalibrationBursts_ = 0, interleaveCalibrationWords_ = 0;
    bool interleaveBurstMeasured_ = false;
    unsigned burstCursor_ = 0;
    unsigned burstCopyStart_ = 0, burstCopied_ = 0;
    int burstCopyEdge_ = -1;
    unsigned burstCopyOrigin_ = DedicatedRecord;
    RawScopeRecord *burstCopySnapshot_ = nullptr;
    SamplePeriod burstPeriod_;
    uint32_t traceAverageRevision_ = 0, recordStream_ = 0, adcStreamGeneration_ = 0;
    uint64_t adcWords_ = 0, rollSamples_ = 0;
    uint32_t progressSequence_ = 0;
    unsigned overviewSample_ = 0;
    bool recordOverview_ = false;
    bool classicAuto_ = false;
    bool resetZoomOnly_ = false;
    bool reversePan_ = false;
    bool swapChannels_ = false;
    ScopePreferences::Persistence persistence_ = ScopePreferences::Persistence::Off;
    uint32_t persistenceRevision_ = 0;
    uint8_t gridBrightness_ = 100;
    ScopePreferences::GridStyle gridStyle_ = ScopePreferences::GridStyle::Major;
    ScopePreferences::Reduction traceReduction_ = ScopePreferences::Reduction::Peak;
    uint8_t hiddenPlotLabels_ = 0;
    ScopePreferences::PlotColors plotColors_ = ScopePreferences::PlotColors::Current;
    ScopePreferences::PlotOverrides plotOverrides_;
    PlotColor selectedPlotColor_ = PlotColor::Background;
    uint8_t plotColorComponent_ = 0;
    bool editingPlotColors_ = false;
    uint8_t traceBrightness_[2]{100, 100};
    ScopePreferences::Density density_[2]{};
    uint8_t densityColor_[2]{};
    bool peakHold_ = false;
    uint32_t peakHoldRevision_ = 0;
    bool faceLayoutSetup_ = false;
    uint8_t faceLayoutRow_ = 0, faceLayoutOrder_ = 0;
    FactoryCalibration::Policy factoryPolicy_ = FactoryCalibration::Policy::Auto;
    unsigned selectedChannel_ = 0, triggerChannel_ = 0;
    unsigned pretriggerPermille_ = 500, recordPretriggerPermille_ = 500, write_ = 0, historySize_ = 0, sinceFrame_ = 0;
    unsigned lastRecordSample_ = 0, lastRecordLag_ = 0;
    unsigned forcedStreamSample_ = 0;
    uint32_t forcedStreamSequence_ = 0;
    RawScopeRecord *forceSnapshot_ = nullptr;
    unsigned nextInput_ = 0, inputDecimation_ = 1;
    int edgeIndex_ = -1, postRemaining_ = -1;
    uint8_t recordTriggerChannel_ = 0;
    int recordTriggerLevel_ = 0;
    bool recordEdgeTrigger_ = false;
    Control control_ = Control::Scale, zoomReturn_ = Control::Scale, traceControl_ = Control::Scale;
    Input input_ = Input::Off;
    InputFault inputFault_ = InputFault::Unknown;
    TriggerMode triggerMode_ = TriggerMode::Auto;
    TriggerQualification trigger_;
    ScopeTrigger qualifier_;
    ScopeTrigger::EdgeAction edgeActions_[256];
    int16_t edgeArmCode_ = -129, edgeCrossCode_ = 128;
    int16_t transitionFinishCode_ = 128;
    unsigned triggerMenuRow_ = 0;
    ScopePreferences::Readouts readouts_;
    PanelPage panelPage_ = PanelPage::None;
    uint8_t panelSelection_ = 0, pickerSlot_ = 0;
    bool panelChild_ = false, generatorSweep_ = false, sweepScopeWasActive_ = false;
    unsigned measurementChannel_ = 0, analyzeRow_ = 0;
    bool active_ = false, running_ = true, demo_ = false, dual_ = false;
    unsigned enabledChannels_ = 3, recordChannels_ = 0;
    bool blockedChannelToggle_ = false;
    bool triggerMenu_ = false;
    bool measurementMenu_ = false, waveformAa_ = ScopePreferences::DefaultWaveformAa, measurementViewport_ = false;
    bool analyzeToolsMenu_ = false;
    TraceStyle traceStyle_ = TraceStyle::Vectors;
    TraceInterpolation traceInterpolation_ = DefaultTraceInterpolation;
    bool rollAuto_ = true, recordRolling_ = false;
    View view_ = View::Time;
    ScopePreferences::FftOptions fft_;
    CursorMode spectrumCursorMode_ = CursorMode::Time;
    unsigned spectrumCursor_ = 0;
    int spectrumCursors_[4]{PlotColumns / 4, PlotColumns * 3 / 4, PlotRows / 4, PlotRows * 3 / 4};
    static constexpr int SpectrumRangeUnits = 256, SpectrumMaxZoom = 4;
    uint8_t spectrumZoom_ = 0, spectrumPan_ = 0;
    bool spectrumRangeEditing_ = false;
    unsigned recordFullScale_[2]{128, 128};
    int32_t recordClipMin_[2]{}, recordClipMax_[2]{};
    ScopePreferences::MathOptions math_;
    Reference reference_;
    uint32_t referenceRevision_ = 0;
    unsigned referenceSource_ = 0;
    bool referenceVisible_ = false;
    bool cursorMenu_ = false;
    bool channelMenu_ = false, channelAnalogEdit_ = false, blockedAnalogPosition_ = false;
    bool channelDensityEdit_ = false;
    bool coarseAnalogStep_ = false;
    uint8_t channelEditRow_ = 0;
    ChannelSetting channelSetting_ = ChannelSetting::Coupling;
    bool probeMenu_ = false;
    uint8_t probeChoice_ = 0, probeChannel_ = 0;
    bool acquisitionMenu_ = false;
    bool transferPanel_ = false;
    struct FullRecordFrequency {
        uint64_t milliHz = 0;
        uint32_t revision = 0;
        bool valid = false;
    };
    mutable FullRecordFrequency fullRecordCh1_;
    uint32_t transferRecord_ = 0;
    uint8_t transferProbes_[2]{};
    bool transferBound_ = false;
    TransferPoint transferPoint_;
    TransferVector transferResponse_;
    TransferTone transferTone_;
    uint8_t impedanceReference_ = 6; // 100 ohms in the 1-2-5 sequence starting at 1 ohm.
    struct ImpedancePoint {
        TransferVector response;
        uint32_t frequencyMilliHz = 0, nominalHz = 0;
        uint8_t ordinal = 0;
        bool calibrated = false;
    };
    ImpedancePoint impedancePoints_[ScopePreferences::Sweep::Slots]{};
    struct ImpedanceFailure {
        uint32_t frequencyMilliHz;
        TransferStatus status;
        uint8_t ordinal;
    };
    ImpedanceFailure impedanceFailures_[2 * ScopePreferences::Sweep::Slots]{};
    uint32_t impedanceRunId_ = 0, impedanceRemoteReference_ = 0;
    uint8_t impedanceFailureCount_ = 0;
    struct ImpedanceRangePair {
        uint16_t probe[2]{};
        uint8_t range[2]{};
    };
    ImpedanceRangePair impedanceRangeHistory_[2][ScopePreferences::Sweep::Slots]{};
    struct ImpedanceCalibrationPoint {
        TransferVector response; // Physical CH2 / CH1, measured at the same node.
        SamplePeriod period;
        uint32_t frequencyMilliHz = 0, excitationMilliHz = 0;
        uint16_t probe[2]{};
        uint8_t range[2]{}, position[2]{};
        int multiplier[2]{};
    };
    using ImpedanceCalibration = std::array<ImpedanceCalibrationPoint, ScopePreferences::Sweep::Slots>;
    ImpedanceCalibration impedanceCalibration_[2]{}, impedancePendingCalibration_[2]{};
    const ImpedanceCalibrationPoint *impedancePreferredCal_ = nullptr;
    void prepareImpedanceTone();
    void prepareImpedancePass(const Generator &generator);
    bool impedanceSweepPwm() const { return impedanceCalibrating() ? impedanceCalPwm_ : impedancePwm_; }
    unsigned nextImpedanceTone() const;
    unsigned impedancePwmBins() const;
    bool advanceImpedanceTone(Generator &generator);
    bool serviceImpedancePwm(Generator &generator, uint32_t now);
    void saveImpedancePoint(TransferStatus status, TransferVector response, uint32_t frequencyMilliHz, unsigned nominalHz);
    void recordImpedanceCalibration(TransferVector response, uint32_t frequencyMilliHz);
    const ImpedanceCalibrationPoint *findImpedanceCalibration(uint32_t frequencyMilliHz) const;
    bool matchesImpedanceCalibration(const ImpedanceCalibrationPoint &point) const;
    bool correctImpedanceResponse(TransferVector &response, uint32_t frequencyMilliHz) const;
    TransferStatus impedanceFailure_ = TransferStatus::NoFrame;
    ImpedanceSetting impedanceSetting_ = ImpedanceSetting::Measure;
    bool impedanceMode_ = false, impedanceFromGenerator_ = false, impedanceWasRunning_ = false;
    enum class ImpedancePage : uint8_t { Main, Wiring, WiringCalibration, Advanced, Calibration,
                                        ReferencePicker, ReferencePresets, ReferenceEditor };
    void impedanceReferenceKey(Key key);
    ImpedancePage impedancePage_ = ImpedancePage::Main;
    ImpedanceGraph impedanceGraph_ = ImpedanceGraph::Both;
    bool impedanceSweeping_ = true, impedancePwm_ = false;
    bool impedanceCalFixedRanges_ = false, impedanceCalRangeTried_ = false;
    bool impedanceCalPwm_ = false;
    unsigned impedanceCalCount_[2]{};
    SweepState impedanceBeforeCalibration_ = SweepState::Idle;
    static constexpr uint8_t ImpedanceAutoStart = 75;
    static constexpr unsigned ImpedanceAverages[]{1, 3, 5, 10, 20, 50, 100};
    uint8_t impedanceStart_ = 9, impedanceStop_ = 15; // 1 kHz through 100 kHz.
    uint8_t impedanceDrive_ = 0, impedanceAverage_ = 2; // Drive 0 = Auto.
    uint8_t impedanceAutoDrive_ = ImpedanceAutoStart;
    ImpedanceReferenceProfiles impedanceReferences_;
    uint32_t impedanceReferenceDraft_ = 0;
    uint8_t impedanceReferenceRow_ = 0, impedanceReferenceDigit_ = 3;
    uint8_t impedanceTone_ = 0, impedanceEndTone_ = 0, impedanceMeasured_ = 0, impedanceSkipped_ = 0, impedancePoint_ = 0;
    uint8_t sweepSavedTriggerChannel_ = 0;
    uint8_t impedanceSource_ = 2, impedanceRunSource_ = 2; // Physical input index, or 2 for Auto.
    unsigned impedanceFittedSource_ = 0;
    struct ImpedancePwmBin {
        TransferVector sum;
        TransferStatus status = TransferStatus::NoFrame;
        unsigned records = 0;
    };
    std::array<ImpedancePwmBin, 5> impedancePwmAverages_{};
    unsigned impedancePwmBin_ = 0;

    bool sweepPage_ = false, sweepResultsPage_ = false, sweepCancel_ = false, sweepEditing_ = false;
    BodeResults sweepResults_;
    SweepSetting sweepSetting_ = SweepSetting::Start;
    SweepView sweepView_ = SweepView::Both;
    SweepState sweepState_ = SweepState::Idle;
    SweepState sweepLastState_ = SweepState::Idle;
    ScopePreferences::Sweep sweep_, sweepRun_;
    SweepGrid sweepRunGrid_;
    uint32_t sweepLimitMilliHz_ = 50000000;
    uint8_t sweepLastFixedStep_ = 14;
    unsigned sweepMeasured_ = 0;
    int16_t sweepGainLow_ = -60, sweepGainHigh_ = 60;
    unsigned sweepCursors_[2]{}, sweepSelectedCursor_ = 1;
    BodeMarker sweepCursorMarkers_[2]{};
    unsigned sweepRanges_[2]{}, sweepRangeFloors_[2]{}, sweepRangeRetries_ = 0;
    unsigned sweepRecords_ = 0;
    TransferVector sweepSum_;
    uint32_t sweepAt_ = 0, sweepRecord_ = 0, sweepResultsRevision_ = 0, sweepFrequencyMilliHz_ = 0;
    int sweepSavedTime_ = 0;
    uint8_t sweepSavedDepth_ = 0;
    TriggerMode sweepSavedMode_ = TriggerMode::Auto;
    TriggerQualification sweepSavedTrigger_;
    bool sweepSavedRoll_ = false, sweepOwnsCapture_ = false;
    ExportStatus exportStatus_ = ExportStatus::Idle;
    ExportKind exportKind_ = ExportKind::Waveform;
    bool serialExportAvailable_ = true;
    bool exportToDisk_ = false, remoteDecoderExport_ = false, gzipCaptures_ = false, exportGzip_ = false;
    CaptureBrowser captureBrowser_;
    uint32_t exportSequence_ = 0, exportRecord_ = 0, exportDecoder_ = 0;
    uint8_t depthIndex_ = 2, extraHistory_ = ScopePreferences::DefaultExtraHistory;
    unsigned streamAutoDepth_ = 0;
    bool streamAutoDepthLimited_ = false;
    unsigned depthForScreen(uint64_t screenSamples, unsigned capacity) const;
    uint64_t burstScreenSamples() const;
    uint64_t heldStreamScreenSamples() const;
    uint64_t screenSamples(SamplePeriod period) const;
    unsigned capturedDepth_ = Capacity;
    bool ac_[2]{}, recordAc_[2]{}, inverted_[2]{};
    uint8_t probe_[2]{};
    bool counterMenu_ = false;
    unsigned counterRow_ = 0, counterSource_ = 0, counterAverage_ = 0;
    bool counterTimed_ = false, counterFallback_ = false, counterEstimate_ = false;
    TopReadout topReadout_ = TopReadout::Off;
    ScopeRateWindow rateWindow_;
    int16_t counterPpm_[2]{};
    CounterReading counterReadings_[2]{};
    CounterWindow counterWindows_[2]{};
    CounterReading recordCounters_[2]{};
    CounterWindow recordCounterWindows_[2]{};
    uint32_t counterCaptureMs_ = 0;
    uint32_t captureEndUs_ = 0;
    uint32_t captureMsEpoch_ = 0;
    bool captureTimerStamped_ = false;
    bool decoderView_ = false, decoderSettings_ = false, decoderAnnotations_ = false, decoderSplit_ = false;
    unsigned decoderRow_ = 0, decoderSelection_ = 0;
    unsigned decoderPageStart_ = 0;
    bool decoderDetail_ = false;
    uint32_t decoderRevision_ = 0, decoderPageRecord_ = 0, decoderPageOptions_ = 0;
    uint32_t baudHint_ = 0, baudRecord_ = 0;
    BaudStatus baudStatus_ = BaudStatus::Idle;
    SerialSettings serialSettings_;
    mutable SerialEvents serialEvents_;
    mutable uint32_t decodedRecord_ = 0, decodedOptions_ = 0;
    mutable unsigned decodedFirstEvent_ = 0;
    ScopePreferences::Cursors cursors_;
    unsigned selectedCursor_ = 0;
    AutoSetup autoSetup_ = AutoSetup::Idle;
    enum class AutoCounter : uint8_t { Idle, Waiting, Verify, Finished };
    AutoCounter autoCounter_ = AutoCounter::Idle;
    CounterReading autoCounterHint_;
    uint32_t autoNow_ = 0, autoCounterAt_ = 0;
    unsigned autoCounterChannel_ = 0;
    int autoCounterCode_ = 0;
    uint32_t autoAt_ = 0;
    unsigned autoGain_[2]{}, autoTime_ = 0, autoSurveyTime_ = 0, autoAttempts_ = 0;
    bool autoTimed_ = false, autoClock_ = false;
};
// Streams one held record without buffering a second copy of its samples.
class ScopeCsv {
public:
    static constexpr unsigned Capacity = 104;
    bool begin(const Scope &scope, Scope::ExportKind kind = Scope::ExportKind::Waveform, bool decoderSummary = false);
    bool matches(const Scope &scope) const;
    unsigned next(const Scope &scope, char (&line)[Capacity]);
    unsigned nextDecoderSize(const Scope &scope);
    void setUartPages(SerialUartPages &pages) { uartPages_ = &pages; uartScope_ = nullptr; }
    const SerialEvents &summarizeDecoder(const Scope &scope);
    unsigned countDecoderClipped(const Scope &scope, unsigned first, unsigned end) const;

private:
    template<bool Write> unsigned nextRow(const Scope &scope, char *line);
    bool prepareUartPages(const Scope &scope);
    void nextDecoderPage(const Scope &scope, unsigned first);
    uint32_t record_ = 0, decoderRevision_ = 0;
    unsigned count_ = 0, index_ = 0, channels_ = 0, pageStart_ = 0;
    unsigned decoderMetadataRow_ = 0;
    int anchor_ = 0, ratios_[2]{};
    SamplePeriod period_;
    uint64_t timestampStep_ = 0;
    uint64_t decoderTimestampUs_ = 0;
    unsigned timestampShift_ = 0, timestampDivisor_ = 0;
    bool header_ = false;
    bool summaryPending_ = false;
    bool useUartPages_ = false;
    SerialUartPages *uartPages_ = nullptr;
    const Scope *uartScope_ = nullptr;
    uint32_t uartRecord_ = 0, uartOptions_ = 0;
    Scope::ExportKind kind_ = Scope::ExportKind::Waveform;
    SerialProtocol protocol_ = SerialProtocol::Uart;
    SerialEvents events_;
};

// An immutable USB snapshot keeps both ADC lanes and their acquisition metadata together.
struct RawScopeRecord {
    uint16_t samples[Scope::MaximumUsbDepth];
    PackedAdcRecord borrowed;
    PackedAdcRecord packed() const { return borrowed ? borrowed : PackedAdcRecord{samples, nullptr, count}; }
    unsigned count = 0, channels = 0;
    uint32_t sequence = 0;
    uint32_t generation = 0, fingerprint = 0;
    SamplePeriod period;
    int trigger = -1;
    unsigned gain[2]{}, probe[2]{};
    int32_t zero[2]{}; // Signed ADC code in 1/256-code units, including analog position.
    uint8_t analogPosition[2]{FactoryCalibration::CenterPosition, FactoryCalibration::CenterPosition};
    uint16_t millivoltsPerDiv[2]{};
    CounterReading counters[2]{};
    CounterWindow counterWindows[2]{};
    uint32_t captureEndMs = 0;
    uint32_t captureEndUs = 0;
    uint64_t timestampUs = 0; // First sample on the board's clock.
    bool acCoupled[2]{};
    bool captureTimerStamped = false, interleaved = false;
    bool interleaveCalibrated = false, interleaveHighFirst = false;
    int8_t interleaveShift = 0;
    unsigned interleaveGainPpm = Scope::InterleaveUnityPpm;
    int32_t interleaveSkewPs = 0;
    uint32_t interleaveFir = 0;
};

}
