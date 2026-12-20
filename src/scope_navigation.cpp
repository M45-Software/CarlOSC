// SPDX-License-Identifier: MPL-2.0
#include "scope.hpp"

namespace carl {
namespace {
using Page = Scope::PanelPage;
enum Item {
    Info,
    Cursors,
    MathPage,
    Decoders,
    Files,
    Impedance,
    Channel,
    Slot1,
    Slot2,
    Slot3,
    Slot4,
    Footer,
    TwoRows,
    StatsAveraging,
    StatsRefresh,
    Region,
    Counter,
    Header,
    PlotView,
    Operation,
    AcMath,
    FftSource,
    FftRate,
    Window,
    FftDc,
    FftAveraging,
    GainPhase,
    WaveFiles,
    RefSource,
    RefSave,
    RefShow,
    RefClear,
    Capture,
    Display,
    Controls,
    Depth,
    ExtraHistory,
    Averaging,
    Roll,
    Stream,
    Advanced,
    Burst,
    Overlap,
    Repair,
    InterleaveSetting,
    ZeroAdc,
    Match,
    Grid,
    GridLight,
    Trace1,
    Trace2,
    Smoothing,
    Interpolation,
    Style,
    Reduction,
    Persistence,
    Peak,
    Paper,
    ZeroMarker,
    TriggerMarker,
    ScaleLabel,
    AutoKey,
    F2Hold,
    Pan,
    Anchor,
    ChannelOrder
};
struct Row {
    Item item;
    const char *label, *help;
};
constexpr Row analyze[]{{Info, "MEASUREMENTS", "CHOOSE THE READINGS SHOWN ON SCREEN."},
                        {Cursors, "CURSORS", "MEASURE BETWEEN TWO POINTS."},
                        {MathPage, "MATH", "CHOOSE FFT, X-Y OR CHANNEL MATH."},
                        {Decoders, "DECODERS", "READ PROTOCOL EVENTS AND EXPORT CSV."},
                        {Files, "LOAD/SAVE", "WAVEFORM FILES AND REFERENCE TRACES."},
                        {Impedance, "IMPEDANCE", "MEASURE INDUCTANCE AND ESR WITH A REF RESISTOR."}};
static_assert(analyze[Scope::ImpedanceRow].item == Impedance);
constexpr Row info[]{{Channel, "CHANNEL", "CHOOSE WHICH CHANNEL TO EDIT."},
                     {Slot1, "READING 1", "CHOOSE THE FIRST MEASUREMENT."},
                     {Slot2, "READING 2", "CHOOSE THE SECOND MEASUREMENT."},
                     {Slot3, "READING 3", "CHOOSE THE THIRD MEASUREMENT."},
                     {Slot4, "READING 4", "CHOOSE THE FOURTH MEASUREMENT."},
                     {TwoRows, "TWO ROWS", "SHOW ALL EIGHT READINGS WITH TWO CHANNELS. OFF USES REL TO PAGE."},
                     {Footer, "SHOW READINGS", "SHOW MEASUREMENTS BELOW THE PLOT."},
                     {Region, "MEASURE OVER", "USE THE VISIBLE TRACE OR FULL RECORD."},
                     {Counter, "FREQ COUNTER", "SET THE FREQUENCY SOURCE AND METHOD."},
                     {Header, "TOP READOUT", "SHOW SAMPLE RATE OR FRAME RATES."}};
static_assert(info[1].item == Slot1 && info[4].item == Slot4);
constexpr const char *readingHelp[]{
    "LEAVE THIS READING EMPTY.",
    "CYCLES PER SECOND FROM THE CAPTURED TRACE.",
    "TIME FOR ONE COMPLETE CYCLE.",
    "DIFFERENCE BETWEEN THE HIGHEST AND LOWEST SAMPLES.",
    "ROOT MEAN SQUARE INCLUDING THE DC OFFSET.",
    "ROOT MEAN SQUARE AFTER REMOVING THE DC OFFSET.",
    "AVERAGE OF THE SAMPLES.",
    "LOWEST SAMPLE.",
    "HIGHEST SAMPLE.",
    "PERCENT OF EACH CYCLE SPENT HIGH.",
    "COUNT PULSES IN THE MEASURED REGION.",
    "DIFFERENCE BETWEEN THE TOP AND BOTTOM LEVELS.",
    "TYPICAL HIGH LEVEL.",
    "TYPICAL LOW LEVEL.",
    "FREQUENCY FROM THE HARDWARE COUNTER."
};
static_assert(std::size(readingHelp) == unsigned(Measurement::Count));
constexpr Row math[]{{PlotView, "PLOT VIEW", "SELECT TIME, SPECTRUM OR X-Y."},
                     {Operation, "CHANNEL MATH", "ADD OR SUBTRACT THE TWO CHANNELS."},
                     {AcMath, "REMOVE MATH DC", "REMOVE THE DC LEVEL FROM CHANNEL MATH."},
                     {FftSource, "FFT SOURCE", "SELECT THE INPUT FOR BOTH FFT VIEWS. A SINGLE TRACE USES ITS OWN INPUT."},
                     {FftRate, "FFT SAMPLES", "CHOOSE THE DATA USED FOR THE FFT."},
                     {Window, "FFT WINDOW", "CHOOSE HOW TO WEIGHT THE FFT SAMPLES."},
                     {FftDc, "REMOVE FFT DC", "REMOVE THE MEAN BEFORE THE FFT."},
                     {FftAveraging, "FFT AVERAGING", "SMOOTH THE SPECTRUM ACROSS CAPTURES."},
                     {GainPhase, "GAIN & PHASE", "COMPARE A HELD CH2 TONE WITH CH1."}};
constexpr Row files[]{{WaveFiles, "WAVEFORM FILES", "BROWSE, SAVE OR EXPORT A CAPTURE."},
                      {RefSource, "REF SOURCE", "SELECT A CHANNEL TO COPY."},
                      {RefSave, "SAVE REFERENCE", "COPY THE TRACE FOR LATER COMPARISON."},
                      {RefShow, "SHOW REFERENCE", "OVERLAY THE STORED REFERENCE TRACE."},
                      {RefClear, "CLEAR REFERENCE", "REMOVE THE STORED REFERENCE TRACE."}};
constexpr Row settings[]{{Capture, "CAPTURE", "SET RECORD DEPTH, AVERAGING AND RATE."},
                         {Display, "DISPLAY", "SET GRID, TRACE AND PERSISTENCE."},
                         {Controls, "CONTROLS", "SET SCOPE BUTTON AND PAN BEHAVIOR."}};
constexpr Row capture[]{{Depth, "RECORD DEPTH", "AUTO COVERS THE VISIBLE TIME SPAN."},
                        {ExtraHistory, "EXTRA HISTORY", "KEEP MORE SAMPLES FOR PANNING IN HOLD."},
                        {Averaging, "TRACE AVERAGES", "AVERAGE REPEATED TRACES FOR DISPLAY."},
                        {Roll, "ROLL", "SCROLL AT SLOW TIMEBASES."},
                        {Stream, "STREAM RATE", "SET THE STREAMING SAMPLE TARGET."},
                        {Advanced, "ADVANCED", "BURST RATES AND ADC CALIBRATION."}};
constexpr Row advanced[]{{Burst, "BURST RATE", "FAST CAPTURE AT 2 US/DIV OR FASTER."},
                         {Overlap, "BURST OVERLAP", "OVERLAP BURST CAPTURE AND DISPLAY."},
                         {Repair, "ADC REPAIR", "CORRECT FAST ADC ARTIFACTS."},
                         {InterleaveSetting, "INTERLEAVE", "COMBINE ADC LANES FOR ONE CHANNEL."},
                         {ZeroAdc, "ADC ZERO", "GROUND CH1 FOR OFFSET CALIBRATION."},
                         {Match, "ADC MATCH", "OPEN INTERLEAVE CALIBRATION TOOLS."}};
constexpr Row display[]{{Grid, "GRID STYLE", "CHOOSE THE SCOPE GRID."},
                        {GridLight, "GRID BRIGHTNESS", "ADJUST GRID INTENSITY."},
                        {Trace1, "CH1 BRIGHTNESS", "ADJUST CHANNEL 1 INTENSITY."},
                        {Trace2, "CH2 BRIGHTNESS", "ADJUST CHANNEL 2 INTENSITY."},
                        {StatsAveraging, "STATS AVERAGING", "SMOOTH LIVE WAVEFORM READINGS IN THE FOOTER."},
                        {StatsRefresh, "STATS UPDATE", "SET HOW OFTEN THE FOOTER CAN CHANGE."},
                        {Smoothing, "SMOOTHING", "ANTIALIAS WAVEFORM EDGES."},
                        {Interpolation, "INTERPOLATION", "JOIN SAMPLES WITH LINES OR CURVES."},
                        {Style, "TRACE STYLE", "SHOW VECTORS, POINTS OR ENVELOPES."},
                        {Reduction, "REDUCTION", "COMBINE SAMPLES IN EACH COLUMN."},
                        {Persistence, "PERSISTENCE", "KEEP PAST TRACES ON THE PLOT."},
                        {Peak, "PEAK HOLD", "KEEP THE PEAK TRACE ENVELOPE."},
                        {Paper, "PLOT PALETTE", "CHOOSE THE SCOPE GRID AND PAPER."},
                        {ZeroMarker, "ZERO MARKERS", "SHOW EACH TRACE ZERO LEVEL."},
                        {TriggerMarker, "TRIGGER MARKERS", "SHOW THE TRIGGER LEVEL AND POSITION."},
                        {ScaleLabel, "SCALE LABELS", "SHOW VOLTAGE AND TIME SCALES."}};
constexpr Row controls[]{{AutoKey, "AUTO KEY", "CHOOSE THE AUTO-SETUP BEHAVIOR."},
                         {F2Hold, "HOLD F2", "CHOOSE HOW MUCH OF THE VIEW RESETS."},
                         {Pan, "PAN DIRECTION", "CHOOSE WHICH WAY THE RECORD MOVES."},
                         {Anchor, "TRIGGER ANCHOR", "ANCHOR THE VIEW TO TRIGGER OR START."},
                         {ChannelOrder, "CHANNEL LABELS", "CHOOSE WHICH INPUT IS SHOWN AS CH1."}};
struct List {
    const Row *rows;
    unsigned count;
    const char *title;
};
template <size_t N> constexpr List list(const Row (&rows)[N], const char *title) {
    return {rows, N, title};
}
constexpr List pages[]{{nullptr, 0, ""},
                       list(analyze, "ANALYZE"),
                       list(info, "MEASUREMENTS"),
                       list(math, "MATH"),
                       list(files, "LOAD/SAVE"),
                       {nullptr, unsigned(Measurement::Count), "READING"},
                       list(settings, "SCOPE SETUP"),
                       list(capture, "CAPTURE"),
                       list(advanced, "ADVANCED"),
                       list(display, "DISPLAY"),
                       list(controls, "CONTROLS")};
const Row &panelEntry(Page page, unsigned index, bool automatic) {
    if (page == Page::Capture && !automatic && index) ++index;
    return pages[unsigned(page)].rows[index];
}

const char *decimal(char *buffer, unsigned value, bool percent = false) {
    char *end = buffer;
    do {
        *end++ = char('0' + value % 10);
        value /= 10;
    } while (value);
    std::reverse(buffer, end);
    if (percent) *end++ = '%';
    *end = 0;
    return buffer;
}
} // namespace

bool Scope::readingSlotSelected() const {
    if (panelPage_ != Page::Info) return false;
    const auto item = info[panelSelection_].item;
    return item >= Slot1 && item <= Slot4;
}

unsigned Scope::panelRows() const {
    const auto count = pages[unsigned(panelPage_)].count;
    return panelPage_ == Page::Capture ? count - unsigned(!burstAvailable()) - unsigned(!autoRecordDepth()) : count;
}
const char *Scope::panelTitle() const {
    if (panelPage_ == Page::Reading) return info[1 + pickerSlot_].label;
    return pages[unsigned(panelPage_)].title;
}
const char *Scope::panelLabel(unsigned row) const {
    if (panelPage_ == Page::Reading) return measurementName(Measurement(row));
    return panelEntry(panelPage_, row, autoRecordDepth()).label;
}
const char *Scope::panelHelp() const {
    if (panelPage_ == Page::Reading) return readingHelp[panelSelection_];
    if (panelPage_ == Page::Analyze && panelSelection_ == 1 && xy()) return "CURSORS NEED A TIME OR FFT PLOT.";
    const auto &entry = panelEntry(panelPage_, panelSelection_, autoRecordDepth());
    if (entry.item == Depth && autoDepthLimited()) return "CAPTURE MEMORY CANNOT FILL THIS SCREEN.";
    if (readingSlotSelected() || entry.item == TwoRows || entry.item == Footer) {
        if (spectrum()) return "RETURN TO THE TIME PLOT TO SEE CHANNEL READINGS.";
        if (timeView() && decoderAnnotations()) return "TURN OFF DECODER ANNOTATIONS TO SEE READINGS.";
        if (timeView() && cursorMode() != CursorMode::Off)
            return canResumeCursors() ? "ON PLOT HOLD F1 TO MOVE LINES. HOLD F1 AGAIN TO SHOW READINGS." :
                                        "CURSORS REPLACE READINGS. HOLD F1 ON THE PLOT TO HIDE CURSORS.";
        if (!readouts_.visible && entry.item != Footer) return "TURN ON SHOW READINGS TO SEE THESE VALUES.";
    }
    if ((entry.item == Slot3 || entry.item == Slot4) && displayedChannels() == 3 && !readouts_.twoRows)
        return "REL SWITCHES PAGES ON THE PLOT. TWO ROWS SHOWS BOTH AT ONCE.";
    if (readingSlotSelected())
        return "PICK A READING FROM THE LIST OR CYCLE THROUGH WITH LEFT AND RIGHT.";
    return entry.help;
}
void Scope::openPanel(Page page, unsigned row) {
    panelPage_ = page;
    panelSelection_ = uint8_t(std::min(row, page == Page::None ? 0u : panelRows() - 1));
    panelChild_ = false;
    ++layoutRevision_;
    ++revision_;
}

Scope::PanelValue Scope::panelValue(unsigned row, char *number) const {
    if (panelPage_ == Page::Reading)
        return measurement(measurementChannel(), pickerSlot_) == Measurement(row) ? "CURRENT" : nullptr;
    const auto item = panelEntry(panelPage_, row, autoRecordDepth()).item;
    static constexpr const char *views[]{"TIME", "X-Y", "TIME + FFT", "FFT"};
    static constexpr const char *windows[]{"RECTANGULAR", "HANN", "HAMMING", "BLACKMAN"};
    static constexpr const char *headers[]{"OFF", "FRAME RATES", "SAMPLE RATE"};
    static constexpr const char *grids[]{"MAJOR", "FULL", "AXES", "NONE"};
    static constexpr const char *styles[]{"VECTORS", "POINTS", "ENVELOPE"};
    static constexpr const char *interpolations[]{"LINEAR", "SPLINE", "SINC"};
    static constexpr const char *reductions[]{"PEAK", "MEAN", "AUTO"};
    static constexpr const char *persistence[]{"OFF", "250 MS", "500 MS", "1 S", "5 S", "10 S", "INFINITE"};
    static constexpr const char *papers[]{"CURRENT", "HIGH CONTRAST", "DAYLIGHT", "AMBER"};
    switch (item) {
    case Cursors: return xy() ? "UNAVAILABLE" : nullptr;
    case Channel: return displayChannel(measurementChannel()) ? "CH2" : "CH1";
    case Slot1:
    case Slot2:
    case Slot3:
    case Slot4: return measurementName(measurement(measurementChannel(), item - Slot1));
    case TwoRows: return PanelValue(readouts_.twoRows);
    case Footer: return PanelValue(readouts_.visible);
    case StatsAveraging:
    case StatsRefresh: {
        constexpr const char *Labels[]{"OFF", "100 MS", "250 MS", "500 MS", "1 S", "2 S", "3 S", "5 S", "10 S"};
        static_assert(std::size(Labels) == std::size(ScopePreferences::Readouts::IntervalsMs));
        if (item == StatsRefresh && !readouts_.refresh) return "LIVE";
        return Labels[item == StatsAveraging ? readouts_.averaging : readouts_.refresh];
    }
    case Region: return measurementViewport_ ? "VISIBLE" : "FULL RECORD";
    case Header: return headers[unsigned(topReadout_)];
    case PlotView: return views[unsigned(view_)];
    case Operation:
        return math_.mode == Math::Off
                   ? "OFF"
                   : math_.mode == Math::Add ? "CH1 + CH2" : swapChannels_ ? "CH2 - CH1" : "CH1 - CH2";
    case AcMath: return PanelValue(math_.removeDc);
    case FftSource: return displayChannel(spectrumChannel()) ? "CH2" : "CH1";
    case FftRate: return fft_.fullRate ? "FULL RATE" : "FULL RECORD";
    case FftDc: return PanelValue(fft_.removeDc);
    case Window: return windows[unsigned(fft_.window)];
    case FftAveraging: {
        constexpr const char *Averages[]{"OFF", "4", "16", "64"};
        return Averages[fft_.averaging];
    }
    case RefSource:
        return displayChannel(displayedChannels() == 3 ? referenceSource_ : firstDisplayedChannel()) ? "CH2" : "CH1";
    case RefSave: return !count_ ? "NO CAPTURE" : reference_.count ? "STORED" : "READY";
    case RefShow: return reference_.count ? PanelValue(referenceVisible_) : PanelValue("EMPTY");
    case Depth:
        if (!autoRecordDepth()) return decimal(number, recordDepth());
        std::memcpy(number, "AUTO ", 5);
        decimal(number + 5, recordDepth());
        return number;
    case ExtraHistory: return extraHistoryLabel();
    case Averaging: return decimal(number, traceAverages());
    case Roll: return PanelValue(rollAuto_, "OFF", "AUTO");
    case Stream: return recordRate_ ? "RECORD" : "SCREEN";
    case Burst: return burstRate_ == BurstRate::Auto ? "AUTO" : burstRate_ == BurstRate::Off ? "OFF" : decimal(number, burstRateMsps(burstRate_));
    case Overlap: return PanelValue(burstOverlapEnabled_);
    case Repair: return fastAdcRepairAvailable() ? PanelValue(fastAdcRepairEnabled_) : PanelValue("UNAVAILABLE");
    case InterleaveSetting:
        return interleaveMode_ == InterleaveMode::Off ? "OFF" : interleaveMode_ == InterleaveMode::On ? "ON" : "AUTO";
    case ZeroAdc: {
        static constexpr const char *states[]{"READY", "RUNNING", "DONE",        "NOISY",    "CLIPPED",
                                              "LIMIT", "TIMEOUT", "INTERRUPTED", "CANCELLED"};
        if (interleaveCalibration_ == InterleaveCalibration::Idle && !interleaveCalibrationReady())
            return "UNAVAILABLE";
        return states[unsigned(interleaveCalibration_)];
    }
    case ZeroMarker: return PanelValue(showZeroMarkers());
    case TriggerMarker: return PanelValue(showTriggerMarkers());
    case ScaleLabel: return PanelValue(showScaleLabels());
    case ChannelOrder: return swapChannels_ ? "SWAPPED" : "NORMAL";
    case Grid: return grids[unsigned(gridStyle_)];
    case GridLight: return decimal(number, gridBrightness_, true);
    case Trace1:
    case Trace2: return decimal(number, traceBrightness_[displayChannel(item == Trace2)], true);
    case Smoothing: return PanelValue(waveformAa_);
    case Interpolation: return interpolations[unsigned(traceInterpolation_)];
    case Style: return styles[unsigned(traceStyle_)];
    case Reduction: return reductions[unsigned(traceReduction_)];
    case Persistence: return persistence[unsigned(persistence_)];
    case Peak: return PanelValue(peakHold_);
    case Paper: return papers[unsigned(plotColors_)];
    case AutoKey: return classicAuto_ ? "CLASSIC" : "QUICK";
    case F2Hold: return rehomeLabel();
    case Pan: return reversePan_ ? "REVERSE" : "NORMAL";
    case Anchor: return lockTrigger_ ? "TRIGGER" : "RECORD START";
    default: return nullptr;
    }
}

bool Scope::openGeneratorSweep() {
    sweepScopeWasActive_ = active_;
    if (settingsPanel() || recordOverview_ || captureSettingsBusy() || captureBrowser_.active() || !selectScreen(true))
        return false;
    openPanel(Page::None);
    measurementMenu_ = cursorMenu_ = decoderView_ = triggerMenu_ = counterMenu_ = false;
    transferPanel_ = sweepPage_ = generatorSweep_ = true;
    sweepResultsPage_ = false;
    setExportStatus(ExportStatus::Idle);
    return true;
}

bool Scope::openImpedanceMode(bool fromGenerator) {
    const bool wasRunning = running_;
    if (!openGeneratorSweep()) return false;
    impedanceMode_ = true;
    impedanceFromGenerator_ = fromGenerator;
    impedanceWasRunning_ = wasRunning;
    // Give the board front end a chance to power up when entering from Meter.
    if (!dual_ && !running_) changeRunning(true);
    impedanceMeasured_ = impedanceSkipped_ = impedancePoint_ = impedanceFailureCount_ = 0;
    impedanceRemoteReference_ = 0;
    impedancePage_ = ImpedancePage::Main;
    impedanceSetting_ = ImpedanceSetting::Measure;
    sweepCancel_ = false;
    setSweepState(SweepState::Idle);
    return true;
}

void Scope::leaveGeneratorSweep() {
    generatorSweep_ = transferPanel_ = measurementMenu_ = sweepPage_ = false;
    if (impedanceMode_) {
        impedanceMode_ = false;
        if (sweepScopeWasActive_ && impedanceWasRunning_ != running_) changeRunning(impedanceWasRunning_);
    }
    if (!sweepScopeWasActive_)
        selectScreen(false);
    ++layoutRevision_;
    ++revision_;
}

void Scope::panelKey(Key button, unsigned repeats, uint32_t now) {
    if (panelChild_) {
        // Each editor owns its nested pages and any active file operation.
        if (transferPanel_ && button == Key::F2)
            return;
        if (acquisitionMenu_ && acquisitionPage_ == AcquisitionPage::Files && !captureBrowser_.active() &&
            (button == Key::F4 || button == Key::Mode)) {
            acquisitionMenu_ = false;
            setExportStatus(ExportStatus::Idle);
        } else
            key(button, repeats, now);
        if (panelPage_ == Page::Advanced && !interleaveMatchMenu_)
            acquisitionMenu_ = false;
        if (!cursorMenu_ && !decoderView_ && !counterMenu_ && !transferPanel_ && !acquisitionMenu_ &&
            !captureBrowser_.active()) {
            // Applying cursors or annotations takes the operator back to the trace.
            const bool trace = (panelPage_ == Page::Analyze && panelSelection_ == 1 &&
                                (control_ == Control::Cursor || (spectrum() && spectrumCursorMode_ != CursorMode::Off))) ||
                               (panelPage_ == Page::Analyze && panelSelection_ == 3 && button == Key::F3);
            measurementMenu_ = analyzeToolsMenu_ = false;
            openPanel(trace ? Page::None : panelPage_, trace ? 0 : panelSelection_);
        }
        return;
    }
    if (button == Key::F4 || button == Key::Mode) {
        switch (panelPage_) {
        case Page::Reading: return openPanel(Page::Info, 1 + pickerSlot_);
        case Page::Info: return openPanel(Page::Analyze, 0);
        case Page::Math: return openPanel(Page::Analyze, 2);
        case Page::Files: return openPanel(Page::Analyze, 4);
        case Page::Capture: return openPanel(Page::Setup, 0);
        case Page::Advanced: return openPanel(Page::Capture, 4 + unsigned(autoRecordDepth()));
        case Page::Display: return openPanel(Page::Setup, 1);
        case Page::Controls: return openPanel(Page::Setup, 2);
        default: return openPanel(Page::None);
        }
    }
    if (button == Key::Up || button == Key::Down) {
        const auto next = menuSelection(button, panelSelection_, 0, panelRows());
        if (next == panelSelection_) return;
        panelSelection_ = uint8_t(next);
        ++layoutRevision_;
        ++revision_;
        return;
    }
    if (button != Key::Left && button != Key::Right && button != Key::Menu)
        return;
    if (panelPage_ == Page::Reading) {
        if (button == Key::Menu) {
            readouts_.slots[measurementChannel()][pickerSlot_] = Measurement(panelSelection_);
            readouts_.secondPage = pickerSlot_ >= 2 && extraReadings();
            openPanel(Page::Info, 1 + pickerSlot_);
        }
        return;
    }
    char value[16];
    if (!panelValue(panelSelection_, value).text && button != Key::Menu)
        return;
    const bool right = button != Key::Left;
    const int step = right ? 1 : -1;
    const auto adjust = [step](auto old, int last) { return std::clamp(int(old) + step, 0, last); };
    const auto item = panelEntry(panelPage_, panelSelection_, autoRecordDepth()).item;
    switch (item) {
    case Info:
        if (right)
            openPanel(Page::Info);
        return;
    case MathPage:
        if (right)
            openPanel(Page::Math);
        return;
    case Files:
        if (right)
            openPanel(Page::Files);
        return;
    case Capture:
        if (right)
            openPanel(Page::Capture);
        return;
    case Display:
        if (right)
            openPanel(Page::Display);
        return;
    case Controls:
        if (right)
            openPanel(Page::Controls);
        return;
    case Advanced:
        if (right)
            openPanel(Page::Advanced);
        return;
    case Cursors:
        if (right && !xy())
            cursorMenu_ = panelChild_ = true;
        break;
    case Decoders:
        if (right) {
            decoderSettings_ = decoderDetail_ = false;
            decoderView_ = panelChild_ = true;
        }
        break;
    case Counter:
        if (right) {
            counterRow_ = 0;
            counterMenu_ = panelChild_ = true;
        }
        break;
    case WaveFiles:
        if (right) {
            acquisitionPage_ = AcquisitionPage::Files;
            acquisitionMenu_ = panelChild_ = true;
        }
        break;
    case Match:
        if (right) {
            acquisitionPage_ = AcquisitionPage::Capture;
            acquisitionCaptureRow_ = uint8_t(3 + unsigned(autoRecordDepth()));
            acquisitionMenu_ = panelChild_ = true;
            key(Key::Menu, 0, now);
        }
        break;
    case GainPhase:
    case Impedance:
        if (right) {
            transferPanel_ = panelChild_ = true;
            sweepPage_ = sweepResultsPage_ = false;
            prepareTransfer();
        }
        break;
    case Slot1:
    case Slot2:
    case Slot3:
    case Slot4: {
        const unsigned slot = item - Slot1;
        auto &m = readouts_.slots[measurementChannel()][slot];
        if (button == Key::Menu) {
            pickerSlot_ = uint8_t(slot);
            return openPanel(Page::Reading, unsigned(m));
        }
        m = Measurement((int(m) + step + int(Measurement::Count)) % int(Measurement::Count));
        readouts_.secondPage = slot >= 2 && extraReadings();
        break;
    }
    case Channel:
        if (displayedChannels() == 3)
            measurementChannel_ = displayChannel(right);
        break;
    case TwoRows: readouts_.twoRows = right; break;
    case Footer: readouts_.visible = right; break;
    case StatsAveraging:
        readouts_.averaging = uint8_t(adjust(readouts_.averaging, int(std::size(ScopePreferences::Readouts::IntervalsMs)) - 1));
        break;
    case StatsRefresh:
        readouts_.refresh = uint8_t(adjust(readouts_.refresh, int(std::size(ScopePreferences::Readouts::IntervalsMs)) - 1));
        break;
    case Region: measurementViewport_ = right; break;
    case Header: {
        auto next = TopReadout(adjust(topReadout_, int(TopReadout::Count) - 1));
        if (next != topReadout_)
            rateWindow_ = {};
        topReadout_ = next;
        break;
    }
    case PlotView: {
        const unsigned count = unsigned(Scope::View::Count);
        const unsigned delta = right ? 1 : count - 1;
        auto next = Scope::View((unsigned(view_) + delta) % count);
        if (next == Scope::View::XY && enabledChannels() != 3)
            next = Scope::View((unsigned(next) + delta) % count);
        view_ = next;
        if (!timeView()) {
            leaveZoom();
            if (control_ == Control::Cursor)
                control_ = Control::Scale;
            if (selectedChannel_ == MathTrace)
                selectedChannel_ = firstDisplayedChannel();
        }
        break;
    }
    case Operation:
        math_.mode = Math(adjust(math_.mode, 2));
        if (!showsMath() && selectedChannel_ == MathTrace)
            selectedChannel_ = firstDisplayedChannel();
        break;
    case AcMath: math_.removeDc = right; break;
    case FftSource:
        if (displayedChannels() == 3) fft_.channel = displayChannel(right);
        break;
    case FftRate: fft_.fullRate = right; break;
    case FftDc: fft_.removeDc = right; break;
    case Window: fft_.window = SpectrumWindow(adjust(fft_.window, 3)); break;
    case FftAveraging: fft_.averaging = uint8_t(adjust(fft_.averaging, 3)); break;
    case RefSource:
        if (displayedChannels() == 3)
            referenceSource_ = displayChannel(right);
        break;
    case RefSave:
        if (right)
            saveReference();
        break;
    case RefShow: referenceVisible_ = reference_.count && right; break;
    case RefClear:
        if (right)
            clearReference();
        break;
    case Depth: stepRecordDepth(step); return;
    case ExtraHistory:
        configureAutoRecordDepth(unsigned(adjust(extraHistory_, int(std::size(ScopePreferences::ExtraHistoryPercent)) - 1)));
        return;
    case Averaging:
        traceAverageIndex_ = uint8_t(adjust(traceAverageIndex_, 3));
        ++traceAverageRevision_;
        break;
    case Roll: configureRoll(right); break;
    case Stream: configureRecordRate(right); break;
    case Burst: configureBurstRate(BurstRate(adjust(burstRate_, int(burstMenuMaximum())))); break;
    case Overlap: configureBurstOverlap(right); break;
    case Repair: configureFastAdcRepair(right); break;
    case InterleaveSetting: configureInterleave(InterleaveMode(adjust(interleaveMode_, 2))); break;
    case ZeroAdc:
        if (right && interleaveCalibrationReady())
            startInterleaveCalibration(now);
        if (!right && interleaveCalibration_ == InterleaveCalibration::Running)
            cancelInterleaveCalibration();
        break;
    case ZeroMarker:
    case TriggerMarker:
    case ScaleLabel: {
        const auto mask = item == ZeroMarker
                              ? ScopePreferences::HideZero
                              : item == TriggerMarker ? ScopePreferences::HideTrigger : ScopePreferences::HideScale;
        if (right)
            hiddenPlotLabels_ &= ~mask;
        else
            hiddenPlotLabels_ |= mask;
        break;
    }
    case ChannelOrder: swapChannels_ = right; break;
    case Grid: gridStyle_ = ScopePreferences::GridStyle(adjust(gridStyle_, 3)); break;
    case GridLight: gridBrightness_ = uint8_t(std::clamp(int(gridBrightness_) + 10 * step, 0, 100)); break;
    case Trace1:
    case Trace2: {
        auto &brightness = traceBrightness_[displayChannel(item == Trace2)];
        brightness = uint8_t(std::clamp(int(brightness) + 10 * step, 10, 100));
        break;
    }
    case Smoothing: configureWaveformAa(right); break;
    case Interpolation: traceInterpolation_ = TraceInterpolation(adjust(traceInterpolation_, 2)); break;
    case Style: traceStyle_ = TraceStyle(adjust(traceStyle_, 2)); break;
    case Reduction: traceReduction_ = ScopePreferences::Reduction(adjust(traceReduction_, 2)); break;
    case Persistence:
        persistence_ = ScopePreferences::Persistence(adjust(persistence_, 6));
        ++persistenceRevision_;
        break;
    case Peak:
        peakHold_ = right;
        ++peakHoldRevision_;
        break;
    case Paper: plotColors_ = ScopePreferences::PlotColors(adjust(plotColors_, 3)); break;
    case AutoKey: classicAuto_ = right; break;
    case F2Hold: resetZoomOnly_ = right; break;
    case Pan: reversePan_ = right; break;
    case Anchor:
        pinTimeCursors();
        lockTrigger_ = !right;
        centeredTriggerView_ = false;
        break;
    }
    ++layoutRevision_;
    ++revision_;
}
} // namespace carl
