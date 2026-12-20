// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "battery.hpp"
#include "generator.hpp"
#include "meter.hpp"
#include "scope.hpp"

namespace carl {
inline constexpr int Width = 320, Height = 240;
inline constexpr int ScopeColumns = Scope::PlotColumns;
inline constexpr int MeterTrendColumns = 270;
struct MeterTrendCache {
    uint16_t columns[MeterTrendColumns]{};
    Statistic minimum, average, maximum;
    bool flat = false;
};
struct MeterTrendProjection {
    uint8_t rows[Meter::TrendCapacity];
    uint64_t minimum = 0, maximum = 0;
    uint32_t revision = 0;
    unsigned first = 0, count = 0;

    unsigned slot(unsigned index) const {
        const unsigned at = first + index;
        return at >= Meter::TrendCapacity ? at - Meter::TrendCapacity : at;
    }
};
void draw(uint16_t *pixels, const Meter &meter, uint32_t now, BatteryState battery = {});
struct TraceAverage;
void drawScope(uint16_t *pixels, const Scope &scope, TraceAverage *average = nullptr, UiColors colors = {},
               BatteryState battery = {}, bool statusTint = true);
void drawGenerator(uint16_t *pixels, const Generator &generator, BatteryState battery = {});
class PanelFeedback {
public:
    static constexpr unsigned ButtonHold = 1000;
    static unsigned holdDuration(Key key, const PowerSettings &settings) {
        return key <= Key::F4 || key == Key::Menu || key == Key::Mode ? settings.fkeyHoldMs() : ButtonHold;
    }
    void instrumentSwitched(uint32_t now) {
        if (modeTipShown_) return;
        modeTipShown_ = modeTipActive_ = true;
        modeTipAt_ = now;
    }
    const char *instrumentTip(uint32_t now) {
        if (now - modeTipAt_ >= 2000) modeTipActive_ = false;
        return modeTipActive_ ? "HOLD MODE FOR INSTRUMENTS" : nullptr;
    }
    void scopeRange(Scope &scope, bool held, bool cancel = false);
    void scopeKey(Scope &scope, Key key, unsigned repeats, uint32_t now);
    const char *scopeHint(const Scope &scope, bool visible, uint32_t now);
private:
    char adjustment_[48]{}, waiting_[48]{};
    uint32_t editedAt_ = 0, waitAt_ = 0, events_ = 0, triggerRevision_ = 0;
    uint32_t modeTipAt_ = 0;
    bool tracking_ = false, modeTipShown_ = false, modeTipActive_ = false;
};

struct HoldPrompt {
    Key key = Key::Count;
    const char *action = nullptr;
    unsigned step = 0;

    explicit operator bool() const { return step != 0; }
    bool operator==(const HoldPrompt &other) const {
        return key == other.key && action == other.action && step == other.step;
    }
    static HoldPrompt preview(Key key, const char *action, uint32_t elapsed, unsigned duration);
};

class ScreenshotViewer;
constexpr UiColors displayUiColors(UiColors selected, bool forceLight) {
    return forceLight ? UiColors{UiTheme::Light} : selected;
}
void drawStorageRecovery(uint16_t *pixels, const char *title, const char *const *lines, unsigned count,
                         const char *keys = nullptr, bool warning = false);
void drawStartupSplash(uint16_t *clearedPixels);
void drawFlashDetection(uint16_t *pixels);
void drawLcdFps(uint16_t *pixels, int fps, unsigned coreMHz = 0);
void drawScreenshotViewer(uint16_t *pixels, const ScreenshotViewer &viewer, const PowerSettings &settings = {},
                          UiColors colors = {}, BatteryState battery = {}, bool usbConnected = false, bool lowBatteryMode = false);

struct XYMask {
    static constexpr int Rows = Scope::PlotRows + 1, WordsPerRow = (ScopeColumns + 8) / 8;
    static constexpr int OccupancyWords = (WordsPerRow + 31) / 32;
    uint32_t occupied[Rows][OccupancyWords]{};
    // A word is only initialized or read while its occupied bit is set.
    uint32_t words[Rows][WordsPerRow];
    template<bool Smooth> void sample(int x, int y, unsigned coverage);
};
// Each LCD buffer only needs to remember which pixels must be cleared on its next render.
struct XYFootprint {
    uint32_t occupied[XYMask::Rows][XYMask::OccupancyWords]{};
    uint8_t pixels[XYMask::Rows][XYMask::WordsPerRow];
};
struct ScopePalette {
    static constexpr unsigned GridKinds = 5;
    uint32_t key = 0;
    uint16_t channelTheme = 0, paperTint = 0;
    ScopePreferences::PlotOverrides overrides;
    const uint8_t *gridColumns, *gridRows;
    const uint16_t *markedGridColumns;
    const uint8_t *gridShades[GridKinds];
    uint16_t colors[4];
    uint16_t channels[3];
    uint16_t columns[GridKinds][Scope::PlotRows + 1];
    uint16_t trace[16][16][4]; // Grid shades are contiguous for a fixed pair of trace coverages.
    uint16_t effects[4][4][4]; // Peak hold and persistence intensities.
    unsigned paper(int x, int y) const { return gridShades[gridColumns[x]][y]; }
};
struct PeakHold {
    struct Column { uint16_t channels[2]; };
    struct Pass { Column *envelope, *previous; };
    bool prepare(const Scope &scope);
    Column envelope[ScopeColumns];
    uint32_t transform[20];
    bool valid = false;
};
struct TracePersistence {
    // Eight rows per word. Each row stores two bits of age for each input.
    static constexpr unsigned WordsPerColumn = (Scope::PlotRows + 8) / 8;
    static constexpr unsigned MaskWords = (Scope::PlotRows + 32) / 32;
    uint32_t ages[ScopeColumns][WordsPerColumn];
    uint32_t painted[2][ScopeColumns][MaskWords];
    uint32_t transform[20];
    uint32_t stream = 0, record = 0, tickAt = 0;
    bool valid = false, seenRecord = false, ghosts = false, running = false;
    uint8_t ageDirty[ScopeColumns]; // One pending shade change bit per LCD buffer.
    uint16_t occlusion[2][ScopeColumns][3];
    bool prepare(const Scope &scope, uint32_t now);
    unsigned fadeSteps(const Scope &scope, uint32_t now) const;
};
struct TraceDensity {
    // One four-bit level per input. Ungraded inputs can keep their normal trail in the same byte.
    uint8_t levels[ScopeColumns][Scope::PlotRows + 1];
    uint8_t first[ScopeColumns], last[ScopeColumns];
    // Each LCD buffer keeps its own mask of history bands that need repainting.
    uint8_t pending[2][ScopeColumns];
    uint32_t transform[20];
    int triggerLevel = 0;
    uint32_t record = 0, densityAt = 0, trailAt = 0;
    uint32_t rng = 0x4d8a239bu;
    uint8_t mask = 0, trigger = 0;
    bool valid = false, running = false, trail = false;
    bool prepare(const Scope &scope, unsigned enabled, uint32_t now);
};
using XYPointBitmap = uint32_t[(UINT16_MAX + 1u) / 32];

struct SpectrumCache {
    Spectrum data;
    uint32_t revision = 0;
    uint32_t stream = 0;
    unsigned channel = 0;
    unsigned averageShift = 0, fullScale = 0;
    SpectrumWindow window = SpectrumWindow::Rectangular;
    bool fullRate = false, removeDc = true;
    unsigned firstSample = 0;
    const Spectrum &get(const Scope &scope);
};

struct TraceAverage {
    enum class Action : uint8_t { Seed, Add, Reuse };
    Action begin(const Scope &scope, int first, int span);
    int value(unsigned column, unsigned channel, Action action, int64_t sum, unsigned count, unsigned weight);
    void reset() { valid_ = false; }

private:
    // A mean of int32 samples needs 40 bits in Q8. Keep the low words
    // aligned and store the signed high bytes separately.
    uint32_t levelLow_[ScopeColumns][3];
    int8_t levelHigh_[ScopeColumns][3];
    SamplePeriod period_;
    int first_ = 0, span_ = 0, edge_ = -1;
    unsigned count_ = 0, channels_ = 0;
    uint32_t record_ = 0, stream_ = 0, setting_ = 0;
    Scope::Math math_ = Scope::Math::Off;
    TraceInterpolation interpolation_ = TraceInterpolation::Linear;
    int probe_[2]{1, 1};
    bool valid_ = false, mathAc_ = false;
};

struct AdcProjection {
    // Time view packs the projected row and calibrated level rank. X–Y
    // uses the same buffers for signed, unclipped subpixel coordinates.
    static constexpr unsigned RowBits = 12, RowMask = (1u << RowBits) - 1;
    int32_t rows[2][256];
    int units[2]{}, zero[2]{}, multiplier[2]{};
    int adcZero[2]{};
    bool smooth[2]{}, split[2]{}, xy[2]{};
};

struct ReferenceProjection {
    uint32_t revision = 0;
    int zero = 0, units = 0, liveProbe = 0;
    uint8_t rows[256]{};
};

struct SpectrumOverlay {
    int cursors[4]{-1, -1, -1, -1};
    unsigned selected = 0, count = 0;
    unsigned firstSample = 0, sourceSamples = 0, recordSamples = 0;
    unsigned firstBin = 0, lastBin = 0;
    bool filtered = false;
    char labels[8][12]{};
};

struct SerialTable {
    struct Row { char cell[4][12]{}; };
    Row rows[Scope::DecoderRows]{};
    unsigned first = 0, count = 0, selected = 0, pageStart = 0;
    bool slow = false, truncated = false, missing = false, uncalibrated = false, needsDc = false, running = false;
};

struct SerialDetail {
    SerialEvents::Event event{};
    SamplePeriod period;
    unsigned selected = 0, count = 0;
    bool more = false;
    bool operator==(const SerialDetail &other) const {
        return selected == other.selected && count == other.count && more == other.more && !(period != other.period) &&
               event.sample == other.event.sample && event.value == other.event.value && event.kind == other.event.kind &&
               event.flags == other.event.flags && event.detail == other.event.detail;
    }
};

enum class ScopeCaptureBadge : uint8_t { None, Wait, Triggered, Auto, Hold, Roll };

struct ScopeTriggerMark {
    int16_t column = -1, row = -1;
    uint16_t ink = 0;
    bool guide = false;
    uint16_t backing[16 + 12 + Scope::PlotRows / 6]{};

    bool samePosition(const ScopeTriggerMark &other) const {
        return column == other.column && row == other.row && ink == other.ink && guide == other.guide;
    }
};

struct ScopeTopBar {
    Scope::TopReadout mode = Scope::TopReadout::Off;
    ScopeFrameRates rates;
    SamplePeriod samplePeriod;
    bool operator==(const ScopeTopBar &other) const {
        return mode == other.mode && rates == other.rates && !(samplePeriod != other.samplePeriod);
    }
};

struct StartupNotice {
    const char *reset = nullptr, *storage = nullptr;
    explicit operator bool() const { return reset || storage; }
};
// Original pixels beneath each scanline of the analog needle, one cache per LCD buffer.
struct MeterNeedleBacking {
    static constexpr int MaxRows = 72;
    struct Row { uint16_t x, pixels[3]; };
    Row rows[MaxRows];
    int top = 0, count = 0;
};

class Display {
public:
    void invalidate() {
        referenceProjection_.units = 0;
        for (auto &frame : frames_) {
            frame.valid = false;
            frame.powerHoldStep = 0;
            frame.holdPrompt = {};
            frame.startupDialog = false;
            frame.screenshot = false;
            frame.voltagePhase = 0;
        }
    }
    struct Presentation {
        uint32_t scopeRecordRevision = 0;
        bool scopeRecord = false;
        bool scopeProjection = false;
        bool scopeUnchangedRecord = false;
        bool meterSample = false;
        bool meterRefined = false;
        bool meterEstimate = false;
    };
    // Update the writable buffer and report whether it should replace the other buffer.
    bool update(uint16_t *pixels, unsigned back, const Meter &meter, const Scope &scope, uint32_t now,
                const Generator *generator = nullptr, Presentation *presentation = nullptr,
                PowerWarning powerWarning = PowerWarning::None,
                BatteryState battery = {}, const char *notice = nullptr, unsigned powerHoldStep = 0,
                StartupNotice startup = {}, bool probeOutput = false, bool voltageWarning = false, bool usbConnected = false,
                bool lowBatteryMode = false, HoldPrompt holdPrompt = {}, const ScreenshotViewer *viewer = nullptr);

private:
    bool batteryColorByPercent_ = false, lowBatteryMode_ = false, alternatingRows_ = true, scopeStatusTint_ = true;
    UiColors uiColors_{};
    struct MeterFrame {
        Reading reading;
        Statistic displayNumber;
        MeterStatistics stats;
        MeterDial dial;
        Statistic charge, zeroReference;
        PreferredPart part;
        DiodeHint diode = DiodeHint::None;
        int16_t probeCandidate = -1;
        uint32_t statisticsRevision = 0, holdSetupRevision = 0, powerSetupRevision = 0, displayRevision = 0;
        MeterHoldPhase holdPhase = MeterHoldPhase::Idle;
        bool blockedFunction = false;
        uint8_t holdSeconds = 0;
        int16_t junctionDeciC = 0;
        JunctionSource junctionSource = JunctionSource::Manual;
        TemperatureUnit temperatureUnit = TemperatureUnit::Celsius;
        bool live = false, changing = false, error = false, hold = false, relative = false;
        bool info = false, statsVisible = false, trendVisible = false, trendSamples = false, dialVisible = false;
        bool barVisible = false, barScaleUnit = true, largeReadout = false;
        bool shortHint = false;
        bool sharedStatsUnit = false;
        bool rangeStepping = false;
        bool serialOutput = false, serialBlocked = false;
    };
    struct GeneratorPlot {
        uint32_t samplesRevision = 0;
        uint16_t low = 0, high = 0, duty = 0, point = 0;
        uint8_t top = 0;
        GeneratorWave wave = GeneratorWave::Count;
        Generator::OutputState output = Generator::OutputState::Off;
        bool pwm = false;
        bool operator==(const GeneratorPlot &other) const {
            return samplesRevision == other.samplesRevision && low == other.low && high == other.high &&
                   duty == other.duty && point == other.point && top == other.top && wave == other.wave && pwm == other.pwm && output == other.output;
        }
    };
    struct GeneratorFrequency {
        uint32_t frequency = 0, actual = 0;
        Generator::Parameter parameter = Generator::Parameter::QuickHigh;
        bool editing = false, enabled = false;
    };
    struct Frame {
        MeterFrame meter;
        PowerWarning powerWarning = PowerWarning::None;
        bool startupDialog = false, screenshot = false;
        uint32_t screenshotRevision = 0;
        uint8_t powerHoldStep = 0, voltagePhase = 0;
        HoldPrompt holdPrompt;
        char notice[56]{};
        BatteryState battery;
        uint32_t scopeRevision = 0, scopeLayout = 0, scopeRecord = 0, rotationRevision = 0;
        bool panelMenu = false;
        unsigned acquisitionCount = 0;
        unsigned generatorRevision = 0;
        GeneratorPlot generatorPlot;
        GeneratorFrequency generatorFrequency;
        bool valid = false, scope = false, generator = false, demo = false, captured = false, scopeWaveform = false;
        bool rotationMenu = false, clearHistoryPending = false, meterRecording = false, generatorOutput = false;
        bool historyCleared = false, probeOutput = false, usbConnected = false, batteryPercent = true;
        bool lightTheme = false, lowBatteryMode = false;
        ScopeReadouts readouts;
        ScopeTopBar topBar;
        SpectrumOverlay spectrum;
        SerialTable serial;
        SerialDetail detail;
        char counter[24]{};
        int cursorLines[4]{-1, -1, -1, -1};
        unsigned cursorSelection = 4;
        unsigned overviewSample = 0;
        int64_t referenceStart = 0, referenceSpan = 0;
        uint64_t cursorTime = 0;
        int cursorLevel = 0;
        int triggerLevel = 0;
        ScopeTriggerMark triggerMark;
        ScopeCaptureBadge captureBadge = ScopeCaptureBadge::None;
        int16_t triggerRow = -1;
        int16_t normalTraceAge = -2;
        uint16_t pretrigger = 0;
    };
    Frame frames_[2]{};
    uint32_t seenRecord_ = 0, seenRecordAt_ = 0;
    bool seenRecordValid_ = false;
    MeterStatistics meterStats_;
    MeterTrendCache trend_[2];
    MeterNeedleBacking needles_[2];
    MeterTrendProjection trendProjection_;
    uint32_t meterStatsRevision_ = 0;
    ScopeMeasurementCache measurements_;
    SpectrumCache spectrum_;
    TraceAverage traceAverage_;
    AdcProjection adcProjection_;
    ReferenceProjection referenceProjection_;
    ScopePalette scopePalette_;
    struct TimePlotPixels {
        uint32_t traces[2][ScopeColumns][Scope::MathTrace + 1];
        uint32_t references[2][ScopeColumns];
        uint32_t spectrumTrace[2][ScopeColumns];
    };
    struct XYPlotScratch { XYPointBitmap seen; };
    // The bitmap is temporary and uses the same memory as the Time and FFT pixel caches.
    union PlotPixels {
        TimePlotPixels time;
        XYPlotScratch xy;
        PlotPixels() {}
    } plotPixels_;
    static_assert(sizeof(XYPointBitmap) <= sizeof(TimePlotPixels));
    // Initialize the plot workspace on the first scope frame.
    enum class PlotWorkspace : uint8_t { Empty, Time, XY };
    PlotWorkspace plotWorkspace_ = PlotWorkspace::Empty;
    struct XYHistory {
        XYMask trace;
        XYFootprint frames[2];
    };
    struct TimeHistory {
        struct Trails {
            TracePersistence persistence;
            PeakHold::Column previousPeaks[2][ScopeColumns];
        };
        PeakHold peak;
        union {
            Trails trails;
            TraceDensity density;
        };
        TimeHistory() : trails{} {}
    };
    union ScopeHistory {
        XYHistory xy;
        TimeHistory time;
        ScopeHistory() {}
    } history_;
    bool densityWorkspace_ = false;
    static_assert(sizeof(XYHistory) <= sizeof(TimeHistory));
};
}
