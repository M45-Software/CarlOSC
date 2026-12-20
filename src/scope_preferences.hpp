// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "calibration.hpp"
#include "scope_measurements.hpp"
#include "scope_trigger.hpp"
#include "spectrum.hpp"

namespace carl {
struct ImpedanceReferenceProfiles {
    static constexpr unsigned Count = 4, PresetCount = 18, DefaultPreset = 12;
    static constexpr uint32_t Minimum = 1000, Maximum = 500000000;
    std::array<uint32_t, Count> milliohms{};
    uint8_t selected = 0, preset = DefaultPreset; // Profile numbers are 1-based. Zero selects the preset.

    static constexpr uint32_t presetValue(unsigned index) {
        constexpr uint32_t Decades[]{1000, 10000, 100000, 1000000, 10000000, 100000000};
        constexpr unsigned Steps[]{1, 2, 5};
        return Decades[index / std::size(Steps)] * Steps[index % std::size(Steps)];
    }
    uint32_t value() const { return selected ? milliohms[selected - 1] : presetValue(preset); }
    bool valid() const {
        for (const auto value : milliohms)
            if (value && (value < Minimum || value > Maximum)) return false;
        return preset < PresetCount && selected <= Count && (!selected || milliohms[selected - 1]);
    }
    bool operator==(const ImpedanceReferenceProfiles &other) const {
        return milliohms == other.milliohms && selected == other.selected && preset == other.preset;
    }
};
struct InterleaveOffsets {
    static constexpr int8_t Missing = 127;
    int8_t shift[2]{Missing, Missing};
    uint16_t factoryIdentity = 0;
    int8_t shift280 = Missing, shift280Fast = Missing;
    int8_t shift360 = Missing, shift360Loaded = Missing;

    bool any() const {
        return shift[0] != Missing || shift[1] != Missing || shift280 != Missing || shift280Fast != Missing ||
               shift360 != Missing || shift360Loaded != Missing;
    }
    bool valid() const {
        return validShift(shift[0]) && validShift(shift[1]) && validShift(shift280) && validShift(shift280Fast) &&
               validShift(shift360) && validShift(shift360Loaded) &&
               (any() || factoryIdentity == 0);
    }
    bool matches(const FactoryCalibration &factory) const {
        return factory.hasScale(0) && factory.identity() == factoryIdentity;
    }
    bool operator==(const InterleaveOffsets &other) const {
        return shift[0] == other.shift[0] && shift[1] == other.shift[1] && shift280 == other.shift280 &&
               shift280Fast == other.shift280Fast && shift360 == other.shift360 && shift360Loaded == other.shift360Loaded &&
               factoryIdentity == other.factoryIdentity;
    }

private:
    static bool validShift(int8_t code) { return code == Missing || (code >= -16 && code <= 16); }
};

struct InterleaveSetup {
    SamplePeriod period;
    uint32_t frontEnd = 0;
    int8_t offset = 0;

    bool valid() const {
        return period.ticks && period.hz && (frontEnd >> 17) == 0 &&
               (frontEnd & 255) < FactoryCalibration::Ranges &&
               ((frontEnd >> 8) & 255) <= FactoryCalibration::MaximumPosition && offset >= -16 && offset <= 16;
    }
    bool operator==(const InterleaveSetup &other) const {
        return !(period != other.period) && frontEnd == other.frontEnd && offset == other.offset;
    }
};

struct InterleaveFir {
    static constexpr unsigned Radius = 4, Taps = 2 * Radius + 1;
    static constexpr int Unity = 32768, MaximumNorm = Unity / 4;
    alignas(4) int16_t taps[Taps]{};
    int16_t zeroQ8 = 0;
    bool valid() const;
    bool operator==(const InterleaveFir &other) const;
    uint32_t signature() const;
    struct Kernel {
        const InterleaveFir *filter = nullptr;
        int32_t biasQ8 = 0;
        int8_t shift = 0;
        explicit operator bool() const { return filter != nullptr; }
        uint8_t apply(const uint16_t (&window)[Radius + 1]) const;
    };
    Kernel kernel(int8_t shift) const;
};

struct InterleaveFirProfile {
    InterleaveSetup setup;
    InterleaveFir filter;
    uint16_t factoryIdentity = 0;
    bool burst = false;

    bool any() const { return setup.period.hz != 0; }
    bool valid() const {
        return any() ? setup.valid() && !(setup.frontEnd & (1u << 16)) && filter.valid() :
                       *this == InterleaveFirProfile{};
    }
    bool matches(const FactoryCalibration &factory) const {
        return any() && factory.hasScale(0) && factory.identity() == factoryIdentity;
    }
    bool operator==(const InterleaveFirProfile &other) const {
        return setup == other.setup && filter == other.filter && factoryIdentity == other.factoryIdentity && burst == other.burst;
    }
};

struct InterleaveFirProfiles {
    static constexpr unsigned Capacity = 4;
    InterleaveFirProfile entries[Capacity];

    const InterleaveFirProfile *find(const InterleaveSetup &setup, bool burst) const;
    bool save(const InterleaveFirProfile &profile);
    bool remove(const InterleaveSetup &setup, bool burst);
    void retain(const FactoryCalibration &factory);
    unsigned count() const;
    bool any() const;
    bool valid() const;
    bool operator==(const InterleaveFirProfiles &other) const;
};

struct InterleaveMatchPreferences {
    static constexpr unsigned UnityPpm = 1000000;
    SamplePeriod streamPeriod;
    int8_t streamShift = InterleaveOffsets::Missing;
    uint16_t factoryIdentity = 0;
    InterleaveSetup gainSetup, skewSetup;
    unsigned gainPpm = UnityPpm, skewGainPpm = UnityPpm;
    int16_t gainZeroQ8 = 0;
    int32_t skewPs = 0;

    static int skewLimitPs(SamplePeriod period) {
        if (!period.hz) return 0;
        return uint64_t(period.ticks) * 50000000 >= period.hz ? 5000 :
               int(uint64_t(period.ticks) * 250000000000ull / period.hz);
    }

    static int16_t skewFraction(SamplePeriod period, int32_t ps) {
        constexpr uint64_t PicosecondsPerSecond = 1000000000000ull;
        if (!period.ticks || !period.hz || ps < -5000 || ps > 5000 ||
            period.ticks > UINT64_MAX / PicosecondsPerSecond) return 0;
        const auto denominator = uint64_t(period.ticks) * PicosecondsPerSecond;
        const auto numerator = uint64_t(ps < 0 ? -ps : ps) * period.hz;
        if (numerator * 4 > denominator) return 0;
        const int fraction = int((numerator * 32768 + denominator / 2) / denominator);
        return int16_t(ps < 0 ? -fraction : fraction);
    }

    bool any() const { return streamShift != InterleaveOffsets::Missing || gainPpm != UnityPpm || skewPs != 0; }
    bool valid() const {
        if (streamShift == InterleaveOffsets::Missing ? streamPeriod != SamplePeriod{} :
            !streamPeriod.ticks || !streamPeriod.hz || streamShift < -16 || streamShift > 16) return false;
        if (gainPpm == UnityPpm ? !(gainSetup == InterleaveSetup{}) || gainZeroQ8 != 0 :
            !gainSetup.valid() || gainPpm < 800000 || gainPpm > 1200000 || gainZeroQ8 > 127 * 256) return false;
        if (skewPs ? !skewSetup.valid() || !skewFraction(skewSetup.period, skewPs) ||
            skewGainPpm < 800000 || skewGainPpm > 1200000 : !(skewSetup == InterleaveSetup{}) || skewGainPpm != UnityPpm)
            return false;
        return any() || factoryIdentity == 0;
    }
    bool matches(const FactoryCalibration &factory) const {
        return factory.hasScale(0) && factory.identity() == factoryIdentity;
    }
    bool operator==(const InterleaveMatchPreferences &other) const {
        return !(streamPeriod != other.streamPeriod) && streamShift == other.streamShift && factoryIdentity == other.factoryIdentity &&
               gainSetup == other.gainSetup && gainPpm == other.gainPpm && gainZeroQ8 == other.gainZeroQ8 &&
               skewSetup == other.skewSetup && skewGainPpm == other.skewGainPpm && skewPs == other.skewPs;
    }
};

struct ScopePreferences {
    static constexpr bool DefaultWaveformAa = true;
    enum FaceBlock : uint8_t { Waveform, Measurements, SoftKeys };
    static constexpr FaceBlock FaceOrders[][3] = {
        {Waveform, Measurements, SoftKeys}, {Waveform, SoftKeys, Measurements},
        {Measurements, Waveform, SoftKeys}, {Measurements, SoftKeys, Waveform},
        {SoftKeys, Waveform, Measurements}, {SoftKeys, Measurements, Waveform},
    };
    static constexpr unsigned FaceOrderCount = sizeof FaceOrders / sizeof FaceOrders[0];
    static constexpr unsigned fixedFooterOrder(unsigned order) {
        // Retain the relative waveform and measurement order from older settings.
        return order == 2 || order == 3 || order == 5 ? 2 : 0;
    }
    // Keep the saved values of the three assignable shortcuts. The former Cursors value is now Off.
    enum class PlotColors : uint8_t { Current, HighContrast, Daylight, Amber, Count };
    enum class PlotColor : uint8_t {
        Background, Grid, Channel1, Channel2, Math, Reference, Cursor, Trigger, Fft,
        Panel, Text, Secondary, Selection, Readout, TagText, Count
    };
    struct PlotOverrides {
        static constexpr unsigned Count = unsigned(PlotColor::Count);
        static constexpr unsigned PlotCount = unsigned(PlotColor::Panel);
        static constexpr unsigned PlotMask = (1u << PlotCount) - 1;
        uint16_t values[Count]{};
        uint16_t mask = 0;
        bool has(PlotColor role) const { return mask & (1u << unsigned(role)); }
        uint16_t get(PlotColor role, uint16_t fallback) const { return has(role) ? values[unsigned(role)] : fallback; }
        void set(PlotColor role, uint16_t value) {
            values[unsigned(role)] = value;
            mask |= uint16_t(1u << unsigned(role));
        }
        void reset(PlotColor role) {
            values[unsigned(role)] = 0;
            mask &= uint16_t(~(1u << unsigned(role)));
        }
        bool valid() const {
            if (mask >> Count) return false;
            for (unsigned i = 0; i < Count; ++i)
                if (!(mask & (1u << i)) && values[i]) return false;
            return true;
        }
        bool operator==(const PlotOverrides &other) const {
            if (mask != other.mask) return false;
            for (unsigned i = 0; i < Count; ++i)
                if (values[i] != other.values[i]) return false;
            return true;
        }
    };
    enum class GridStyle : uint8_t { Major, Full, Axes, None, Count };
    enum class Reduction : uint8_t { Peak, Mean, Adaptive, Count };
    enum HiddenPlotLabel : uint8_t { HideZero = 1, HideTrigger = 2, HideScale = 4, HiddenPlotLabels = HideZero | HideTrigger | HideScale };
    enum class View : uint8_t { Time, XY, SpectrumOverlay, Spectrum, Count };
    enum class CursorMode : uint8_t { Off, Time, Level, Both };
    struct Viewport {
        static constexpr int MaximumZoom = 256, MaximumZoomOut = 64;
        int32_t zoom = 1, pan = 0;
        bool lockTrigger = true;
        bool valid() const {
            if (!zoom || zoom < -MaximumZoomOut || zoom > MaximumZoom || zoom == -1 ||
                pan < INT32_MIN / 2 || pan > INT32_MAX / 2) return false;
            const auto factor = unsigned(zoom < 0 ? -zoom : zoom);
            return !(factor & (factor - 1));
        }
        bool operator==(const Viewport &other) const {
            return zoom == other.zoom && pan == other.pan && lockTrigger == other.lockTrigger;
        }
    };
    enum class MathMode : uint8_t { Off, Add, Subtract };
    struct MathOptions {
        static constexpr int CountScales[] = {4, 8, 16, 32, 64, 128, 256};
        static constexpr int VoltageScales[] = {20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000};
        static constexpr int CountScaleCount = sizeof CountScales / sizeof *CountScales;
        static constexpr int VoltageScaleCount = sizeof VoltageScales / sizeof *VoltageScales;
        int gain[2]{4, 5}, offset = 0;
        MathMode mode = MathMode::Off;
        bool removeDc = false;
        bool valid() const {
            return mode <= MathMode::Subtract && gain[0] >= 0 && gain[0] < CountScaleCount &&
                   gain[1] >= 0 && gain[1] < VoltageScaleCount && offset >= -12 && offset <= 12;
        }
        bool operator==(const MathOptions &other) const {
            return mode == other.mode && removeDc == other.removeDc && gain[0] == other.gain[0] &&
                   gain[1] == other.gain[1] && offset == other.offset;
        }
    };
    struct TriggerLevels {
        enum class Units : uint8_t { Default, Counts, Millivolts };
        // The bound also keeps the largest supported probe multiplier in signed 32-bit range.
        static constexpr int MaximumMillivolts = 200000;
        int32_t edge = 0, low = 0, high = 0;
        Units units = Units::Default;
        bool valid() const {
            if (units == Units::Default) return !edge && !low && !high;
            if (units > Units::Millivolts || low >= high) return false;
            const int minimum = units == Units::Counts ? -128 : -MaximumMillivolts;
            const int maximum = units == Units::Counts ? 127 : MaximumMillivolts;
            return edge >= minimum && edge <= maximum && low >= minimum && high <= maximum;
        }
        bool operator==(const TriggerLevels &other) const {
            return units == other.units && edge == other.edge && low == other.low && high == other.high;
        }
    };
    struct Readouts {
        static constexpr unsigned Slots = 4, DefaultAveraging = 5, DefaultRefresh = 2;
        static constexpr unsigned AveragingCodeBias = 2; // Retain the original on-disk averaging codes.
        static constexpr unsigned RefreshCodeBias = 4; // Zero on disk still means one second.
        static constexpr unsigned IntervalsMs[]{0, 100, 250, 500, 1000, 2000, 3000, 5000, 10000};
        Measurement slots[2][Slots]{
            {Measurement::Frequency, Measurement::PeakToPeak, Measurement::Off, Measurement::Off},
            {Measurement::Frequency, Measurement::PeakToPeak, Measurement::Off, Measurement::Off},
        };
        bool visible = true, secondPage = false, twoRows = false;
        uint8_t averaging = DefaultAveraging, refresh = DefaultRefresh;
        bool valid() const {
            if (averaging >= std::size(IntervalsMs) || refresh >= std::size(IntervalsMs)) return false;
            for (const auto &channel : slots)
                for (auto value : channel)
                    if (value >= Measurement::Count) return false;
            return true;
        }
        bool operator==(const Readouts &other) const {
            if (visible != other.visible || secondPage != other.secondPage || twoRows != other.twoRows ||
                averaging != other.averaging ||
                refresh != other.refresh) return false;
            for (unsigned channel = 0; channel < 2; ++channel)
                for (unsigned slot = 0; slot < Slots; ++slot)
                    if (slots[channel][slot] != other.slots[channel][slot]) return false;
            return true;
        }
    };
    static constexpr int PlotColumns = 270, PlotRows = 144;
    struct Cursors {
        CursorMode mode = CursorMode::Off;
        uint8_t channel = 0;
        uint16_t position[4]{PlotColumns / 4, 3 * PlotColumns / 4, PlotRows / 4, 3 * PlotRows / 4};
        bool valid() const {
            return mode <= CursorMode::Both && channel < 2 && position[0] <= PlotColumns && position[1] <= PlotColumns &&
                   position[2] <= PlotRows && position[3] <= PlotRows;
        }
        bool operator==(const Cursors &other) const {
            return mode == other.mode && channel == other.channel && position[0] == other.position[0] &&
                   position[1] == other.position[1] && position[2] == other.position[2] && position[3] == other.position[3];
        }
    };
    struct FftOptions {
        SpectrumWindow window = SpectrumWindow::Hann;
        uint8_t channel = 0;
        bool linear = false, fullRate = false, removeDc = true;
        uint8_t averaging = 0;
        bool operator==(const FftOptions &other) const {
            return window == other.window && channel == other.channel && linear == other.linear &&
                   fullRate == other.fullRate && removeDc == other.removeDc && averaging == other.averaging;
        }
    };
    enum class Persistence : uint8_t { Off, Ms250, Ms500, Second, FiveSeconds, TenSeconds, Infinite, Count };
    static constexpr uint16_t PersistenceMs[]{0, 250, 500, 1000, 5000, 10000, 0};
    Persistence persistence = Persistence::Off;
    enum class Density : uint8_t { Off, Colors, Mono, Count };
    static constexpr unsigned DensityColors = 6;
    struct Channel {
        uint8_t range = 6, probe = 0;
        int8_t offset = 0;
        bool enabled = true, ac = false, inverted = false;
        uint8_t analogPosition = FactoryCalibration::CenterPosition;
        uint8_t traceBrightness = 100;
        Density density = Density::Off;
        uint8_t densityColor = 0;
        bool operator==(const Channel &other) const {
            return range == other.range && probe == other.probe && offset == other.offset &&
                   enabled == other.enabled && ac == other.ac && inverted == other.inverted &&
                   analogPosition == other.analogPosition && traceBrightness == other.traceBrightness &&
                   density == other.density && densityColor == other.densityColor;
        }
    };
    struct Counter {
        enum class Readout : uint8_t { Off, Frames, Samples, Count };
        int16_t ppm = 0, fastPpm = 0;
        uint8_t source = 0, average = 0;
        bool timed = false, fallback = false;
        Readout readout = Readout::Off;
        bool valid() const {
            return ppm >= -1000 && ppm <= 1000 && ppm % 10 == 0 &&
                   fastPpm >= -1000 && fastPpm <= 1000 && fastPpm % 10 == 0 &&
                   source <= 3 && average <= 2 && readout < Readout::Count;
        }
        bool operator==(const Counter &other) const {
            return ppm == other.ppm && fastPpm == other.fastPpm && source == other.source && average == other.average &&
                   timed == other.timed && fallback == other.fallback && readout == other.readout;
        }
    };
    struct Sweep {
        enum class Drive : uint8_t { FromGenerator, Dedicated, Low, High, Custom, Count };
        static constexpr unsigned Frequencies[]{1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000,
                                                 20000, 50000, 100000, 200000};
        static constexpr unsigned Averages[]{1, 3, 5, 10};
        static constexpr unsigned SettleMs[]{0, 20, 50, 60, 100, 200, 500, 1000, 2000};
        static constexpr unsigned PointsPerDecade[]{0, 5, 10, 20, 50}; // Zero selects the 1–2–5 grid.
        static constexpr unsigned Slots = sizeof Frequencies / sizeof *Frequencies;
        static constexpr unsigned Limit = Slots;
        static constexpr unsigned MaximumPoints = 256;
        uint8_t start = 6, stop = 12, averages = 0, settle = 3;
        Drive drive = Drive::Custom;
        uint16_t low = 1600, high = 2400;
        uint8_t density = 0;
        bool valid() const {
            return start < stop && stop <= Limit && averages < sizeof Averages / sizeof *Averages &&
                   settle < sizeof SettleMs / sizeof *SettleMs && drive < Drive::Count && low < high && high <= 4095 &&
                   density < sizeof PointsPerDecade / sizeof *PointsPerDecade;
        }
        bool operator==(const Sweep &other) const {
            return start == other.start && stop == other.stop && averages == other.averages && settle == other.settle &&
                   drive == other.drive && low == other.low && high == other.high && density == other.density;
        }
    };
    uint64_t timebaseNs = 500000;
    Channel channel[2];
    TriggerQualification trigger;
    TriggerLevels triggerLevels[2];
    uint16_t pretriggerPermille = 500;
    // Two-bit disk codes 0, 1 and 2 retain the original Off and fixed rates.
    static constexpr uint8_t AutoBurst = 3;
    static constexpr uint8_t AutoDepth = 16, DefaultExtraHistory = 2;
    static constexpr unsigned ExtraHistoryPercent[]{0, 25, 50, 100, 200};
    static ScopePreferences factoryDefaults();
    uint8_t depth = 2, mode = 0, source = 0, burst = AutoBurst, averaging = 0;
    uint8_t extraHistory = DefaultExtraHistory;
    bool roll = true, classicAuto = false;
    bool resetZoomOnly = false;
    uint8_t gridBrightness = 100;
    GridStyle gridStyle = GridStyle::Major;
    Reduction reduction = Reduction::Peak;
    uint8_t hiddenPlotLabels = 0;
    PlotColors plotColors = PlotColors::Current;
    PlotOverrides plotOverrides;
    View view = View::Time;
    Viewport viewport;
    FftOptions fft;
    Cursors cursors;
    Readouts readouts;
    MathOptions math;
    bool peakHold = false, counterEstimate = false, recordRate = false;
    FactoryCalibration::Policy factoryPolicy = FactoryCalibration::Policy::Auto;
    bool reversePan = false;
    bool swapChannels = false;
    uint8_t layout = 0;
    Counter counter;
    InterleaveOffsets interleave;
    InterleaveMatchPreferences interleaveMatch;
    InterleaveFirProfiles interleaveFir;
    Sweep sweep;

    bool valid() const;
    bool operator==(const ScopePreferences &other) const {
        return timebaseNs == other.timebaseNs && channel[0] == other.channel[0] && channel[1] == other.channel[1] &&
               trigger.type == other.trigger.type && trigger.condition == other.trigger.condition &&
               trigger.minimumNs == other.trigger.minimumNs && trigger.maximumNs == other.trigger.maximumNs &&
               trigger.rising == other.trigger.rising && trigger.reject == other.trigger.reject &&
               triggerLevels[0] == other.triggerLevels[0] && triggerLevels[1] == other.triggerLevels[1] &&
               depth == other.depth && extraHistory == other.extraHistory && mode == other.mode && source == other.source && pretriggerPermille == other.pretriggerPermille &&
               burst == other.burst && averaging == other.averaging && roll == other.roll && classicAuto == other.classicAuto &&
               factoryPolicy == other.factoryPolicy && resetZoomOnly == other.resetZoomOnly &&
               gridBrightness == other.gridBrightness && gridStyle == other.gridStyle && reduction == other.reduction &&
               hiddenPlotLabels == other.hiddenPlotLabels &&
               plotColors == other.plotColors && plotOverrides == other.plotOverrides && peakHold == other.peakHold &&
               view == other.view && viewport == other.viewport && fft == other.fft &&
               cursors == other.cursors && readouts == other.readouts && math == other.math &&
               counterEstimate == other.counterEstimate && recordRate == other.recordRate && reversePan == other.reversePan &&
               layout == other.layout && swapChannels == other.swapChannels && persistence == other.persistence &&
               counter == other.counter && interleave == other.interleave && interleaveMatch == other.interleaveMatch &&
               interleaveFir == other.interleaveFir && sweep == other.sweep;
    }
};
}
