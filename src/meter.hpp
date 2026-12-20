// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter_log_settings.hpp"
#include "meter_preferences.hpp"
#include "power.hpp"
#include <algorithm>
#include <cstdint>

namespace carl {

class MeterLogView;
class MeterLinkWatchdog {
public:
    enum class Action : uint8_t { None, PowerOff, PowerOn };
    Action poll(uint32_t now, bool supervise, bool transmitting);
    void packet(uint32_t now) { lastPacket_ = now; retries_ = 0; }
    bool off() const { return off_; }

private:
    uint32_t lastPacket_ = 0, offAt_ = 0;
    unsigned retries_ = 0;
    bool supervised_ = false, off_ = false;
};
enum class Unit : uint8_t { Volt, Millivolt, Ohm, Kiloohm, Megaohm, Amp, Milliamp, Microamp,
                            Farad, Millifarad, Microfarad, Nanofarad, Microvolt, Celsius, Fahrenheit, Picofarad, Kelvin };
// At the meter’s 0.1-degree resolution, round the exact 273.15 K offset up.
inline constexpr int KelvinOffsetTenths = 2732;
inline const char *temperatureKeyLabel(TemperatureUnit unit) {
    constexpr const char *Labels[]{"TEMP C", "TEMP F", "TEMP K"};
    static_assert(std::size(Labels) == unsigned(TemperatureUnit::Count));
    return Labels[unsigned(unit)];
}
enum class ReadingState : uint8_t { Waiting, Number, Overload };
enum class Key : uint8_t { F1, F2, F3, F4, Power, Range, Hold, Mode, Up, Down, Left, Right, Menu, Count };

// Settings lists stop at their first and last row.
inline constexpr unsigned menuSelection(Key key, unsigned row, unsigned first, unsigned end) {
    if (key == Key::Up && row > first) return row - 1;
    if (key == Key::Down && row + 1 < end) return row + 1;
    return row;
}

inline constexpr uint32_t KeyDebounceMs = 24;
enum class RangeGesture : uint8_t { Press, TapRelease, Hold, LateRelease };
enum class MeterHoldPhase : uint8_t { Idle, Delay, Waiting, Locked };
enum class MeterLogState : uint8_t { Idle, NoSignal, NoDisk, Starting, Recording, Saving, Saved, Error };

struct MeterFrequency {
    uint16_t counts = 0;
    uint8_t decimals = 0;
    bool kilo = false;
    bool operator!=(const MeterFrequency &other) const {
        return counts != other.counts || decimals != other.decimals || kilo != other.kilo;
    }
};

struct Reading {
    Function function = Function::Other;
    Unit unit = Unit::Volt;
    ReadingState state = ReadingState::Waiting;
    int32_t counts = 0;
    MeterFrequency frequency;
    uint8_t decimals = 0;
    bool autoRange = false;
    bool chipHold = false;
    bool chipRelative = false;
    bool diodeBeeper = false;
    bool negativeOverload = false;
    bool estimate = false;
    bool manualRange = false;
};

struct PreferredPart {
    uint16_t significand = 0;
    int8_t exponent = 0;
    int16_t deviation = 0; // Signed hundredths of a percent from nominal.
    bool operator!=(const PreferredPart &other) const {
        return significand != other.significand || exponent != other.exponent || deviation != other.deviation;
    }
};

PreferredPart preferredPart(const Reading &reading, bool relative);
unsigned measuredResistorToleranceBand(PreferredPart part);
PreferredPart preferredInductor(double henries);

enum class DiodeHint : uint8_t { None, LowDrop, Silicon, Led, Unusual };
DiodeHint diodeHint(const Reading &reading, bool relative);

enum class ComponentKind : uint8_t { Resistor, Capacitor, Inductor, Count };
struct ComponentCodes {
    enum class Input : uint8_t { Value, Smd3, Smd4, Bands4, Bands5, Count };
    ComponentKind kind = ComponentKind::Resistor;
    Input input = Input::Value;
    uint16_t digits = 100;
    int8_t multiplier = 2;
    static constexpr uint8_t TwentyPercent = 12; // No matching band in the displayed examples.
    uint8_t row = 0, tolerance = 0;
    bool threeDigits() const {
        return kind == ComponentKind::Resistor && (input == Input::Value || input == Input::Smd4 || input == Input::Bands5);
    }
    unsigned rowCount() const { return 6 + threeDigits(); }
    bool bandsInput() const { return input == Input::Bands4 || input == Input::Bands5; }
    PreferredPart value() const;
    void key(Key key);
};

struct BatteryEstimate {
    enum class Type : uint8_t { Auto, LiIon, FloodedLead, Alkaline, NiMH, Alkaline9V, Coin, Count };
    struct Result {
        unsigned matches = 0, cells = 0, millivoltsPerCell = 0;
        Type type = Type::Auto;
        int percent = 0, spread = 0;
        bool below = false, aboveRested = false;
    };
    Type type = Type::Auto;
    uint8_t cells = 0, row = 0;
    Result estimate(unsigned packMillivolts) const;
};

struct VoltageReference {
    bool ac = false;
    uint8_t row = 0, reference = 0, margin = 5;
    Function function() const { return ac ? Function::Ac : Function::Dc; }
    unsigned count() const;
    unsigned nominalMillivolts(int64_t measuredMicrovolts) const;
};

struct MeterResult {
    enum class Status : uint8_t { Ok = 0, NoData = 1, Overload = 6, Stale = 7, NoReading = 14 };
    Reading reading;
    uint64_t timestampUs = 0;
    uint32_t sequence = 0;
    int range = -1;
    Status status = Status::NoData;
};

struct Statistic {
    int32_t counts = 0;
    uint8_t decimals = 0;
    Unit unit = Unit::Volt;
    bool operator!=(const Statistic &other) const {
        return counts != other.counts || decimals != other.decimals || unit != other.unit;
    }
};

class MeterActivity {
public:
    bool observe(const Reading &reading);
    void reset() { function_ = Function::Other; fullScale_ = 0; }

private:
    Function function_ = Function::Other;
    Unit unit_ = Unit::Volt;
    uint8_t decimals_ = 0;
    bool peerRelative_ = false;
    int32_t fullScale_ = 0, threshold_ = 0;
    int32_t reference_ = 0;
};

struct MeterStatistics {
    Statistic values[3]{};
    uint32_t count = 0;
    bool averageReady = false;
};

struct MeterStatisticsSnapshot {
    int64_t minimum = 0, maximum = 0, average = 0;
    uint32_t count = 0, averageRemainder = 0;
    unsigned decimals = 0;
    Unit unit = Unit::Volt;
    bool relative = false;
};

struct MeterDial {
    static constexpr int Steps = 100;
    int32_t low = 0, high = 25000;
    int mark = -1;
    Unit unit = Unit::Volt;
    uint8_t decimals = 0, divisions = 5;
    bool scaleKnown = false;
    bool sameScale(const MeterDial &other) const {
        return low == other.low && high == other.high && unit == other.unit &&
               decimals == other.decimals && divisions == other.divisions && scaleKnown == other.scaleKnown;
    }
    bool operator!=(const MeterDial &other) const {
        return !sameScale(other) || mark != other.mark;
    }
};

class PacketStream {
public:
    static constexpr unsigned FrameBytes = 18;
    bool push(uint8_t byte, Reading &reading);
    // Enough queued bytes for a candidate, before validating its checksum.
    bool mayComplete(unsigned queued) const { return queued >= FrameBytes - used_; }
    // The validated frame is available immediately after push returns true.
    const uint8_t (&frame() const)[FrameBytes] { return bytes_; }
    void reset() { used_ = 0; rejected_ = false; }
    bool rejected() const { return rejected_; }
private:
    bool finishFrame(Reading &reading);
    uint8_t bytes_[FrameBytes]{};
    uint8_t validated_[FrameBytes]{};
    Reading validatedReading_;
    unsigned used_ = 0;
    uint16_t lastChecksum_ = 256;
    bool rejected_ = false;
};

class MeterCharge {
public:
    static bool supported(Function function);
    void observe(const Reading &reading, uint32_t now, bool confirmed);
    void interrupt() { linked_ = false; }
    Statistic display() const { return shown_; }

private:
    void updateDisplay();
    int64_t nanoAmpHours_ = 0, previousCurrent_ = 0;
    int32_t remainder_ = 0;
    uint32_t previousAt_ = 0;
    Function function_ = Function::Other;
    Statistic shown_{0, 3, Unit::Milliamp};
    bool linked_ = false;
};

// Tracks controller autorange changes independently of acquisition and panel timing.
class MeterRangeTiming {
public:
    bool observe(const Reading &reading, uint32_t packetAt);
    bool presented(bool estimate, uint32_t &packetAt);
    void reset() { *this = {}; }

private:
    Function function_ = Function::Other;
    Unit unit_ = Unit::Volt;
    uint8_t decimals_ = 0;
    uint32_t changedAt_ = 0;
    bool haveScale_ = false, awaitingEstimate_ = false, awaitingRefinement_ = false;
};

class MeterSerialFeed {
public:
    static constexpr unsigned Capacity = 48;
    void push(const Reading &reading, uint32_t at);
    unsigned take(uint32_t now, char (&line)[Capacity]);
    void discard() { pending_ = false; }

private:
    Reading reading_{};
    uint32_t measurementSequence_ = 0;
    uint32_t receivedAt_ = 0, sentAt_ = 0;
    bool pending_ = false, sent_ = false;
};

class Meter {
public:
    static constexpr unsigned instrumentCount() { return unsigned(InstrumentScreen::Count); }
    static constexpr bool instrumentAvailable(InstrumentScreen screen) { return screen < InstrumentScreen::Count; }
    unsigned instrumentPickerCount() const;
    InstrumentScreen instrumentPickerChoice(unsigned row) const;
    unsigned instrumentPickerRow(InstrumentScreen screen) const;
    using HoldSetting = MeterHoldTiming::Field;
    static constexpr unsigned HoldSettingCount = MeterHoldTiming::Count;
    static constexpr uint32_t RangeQualifyMs = 50, RangeTapMs = 500, RangeHoldMs = 2000;
    static constexpr unsigned TrendCapacity = 260;
    void receive(const Reading &reading, uint32_t now) { receive(reading, now, now * 1000u); }
    void receive(const Reading &reading, uint32_t now, uint32_t nowUs);
    void key(Key key, uint32_t now, unsigned repeats = 0);
    bool favoriteHoldAvailable(Key key) const {
        return key <= Key::F4 && active_ && !info_ && !rotationMenu_ && !clearHistoryPending_;
    }
    void editFavorite(Key key);
    Function favorite(unsigned slot) const { return favorites_[slot]; }
    FavoriteCycle favoriteCycle(unsigned slot) const;
    const FavoriteCycle &editingCycle() const { return editingCycle_; }
    Key activeFavorite() const;
    const char *favoriteLabel(unsigned slot) const;
    Function favoriteTapTarget(Key key) const;
    Key favoriteKey() const { return favoriteKey_; }
    static constexpr unsigned FavoriteRows = (unsigned(Function::Other) + 1) / 2;
    Function functionChoice() const { return functionChoice_; }
    bool takeScreenCapsRequest() {
        const bool requested = screenCapsRequested_;
        screenCapsRequested_ = false;
        return requested;
    }
    void rangeKey(RangeGesture gesture, uint32_t now);
    void service(uint32_t now, bool (*send)(uint8_t));
    bool configureFunction(Function function, uint32_t now);
    MeterSelection selectionPreference() const { return selectionPreference_; }
    void restoreSelection(MeterSelection selection, uint32_t now);
    bool configureHold(bool enabled, uint32_t now);
    void configureHoldMode(MeterHoldMode mode);
    bool configureHoldSetting(HoldSetting field, unsigned value);
    bool armHold(uint32_t now);
    bool configureRelative(bool enabled, uint32_t now);
    enum class RangeResult : uint8_t { Idle, Busy, Complete, Failed };
    int rangeIndex(uint32_t now) const;
    bool configureRange(unsigned index, uint32_t now);
    bool configureAutorange(bool automatic, uint32_t now);
    RangeResult rangeResult() const { return remoteRangeResult_; }
    bool rangeStepping() const { return panelRangeStep_ && remoteRangeResult_ == RangeResult::Busy; }
    bool panelRangePending() const { return range_ != RangeState::Idle || rangeStepping(); }
    uint32_t measurementSequence() const { return measurementSequence_; }
    uint32_t displayedSequence() const { return hold_ ? frozenSequence_ : shownSequence_; }
    bool packetHold(uint32_t now) const { return live(now) && latest_.chipHold; }
    bool functionLockedByHold(uint32_t now) const { return hold_ || packetHold(now); }
    bool showBlockedFunction(uint32_t now) const { return holdBlockedFunction_ && now - holdBlockedAt_ < 2500; }
    bool holdBlockedFunction() const { return holdBlockedFunction_; }
    Reading display(uint32_t now) const;
    MeterResult result(uint32_t now) const;
    Reading sessionReading() const;
    void setActive(bool active);
    void showReading();
    void openSetup(InstrumentScreen owner);
    InstrumentScreen setupInstrument() const { return setupInstrument_; }
    const InstrumentRotations &rotations() const { return rotations_; }
    void restoreRotations(const InstrumentRotations &settings);
    void openInstrumentPicker(InstrumentScreen current);
    bool instrumentPicker() const { return instrumentPicker_; }
    InstrumentScreen instrumentChoice() const { return instrumentChoice_; }
    void openRotations();
    void closeRotations();
    void rotationKey(Key key);
    bool rotationMenu() const { return rotationMenu_; }
    bool editingScreens() const { return editingScreens_; }
    unsigned rotationRow() const { return editingScreens_ ? screenRotationRow_ : functionRotationRow_; }
    uint32_t rotationRevision() const { return rotationRevision_; }
    void resetLink(uint32_t now);
    void interruptInput() {
        charge_.interrupt();
        holdSize_ = 0;
        resetSettledAverage();
    }
    Statistic charge() const { return charge_.display(); }
    Function selected() const { return target_; }
    bool live(uint32_t now) const { return received_ && now - receivedAt_ < 1800; }
    bool changing() const { return selecting_; }
    bool failed() const { return timedOut_; }
    bool held() const { return hold_; }
    MeterHoldMode holdMode() const { return holdMode_; }
    MeterHoldPhase holdPhase() const { return holdPhase_; }
    bool holdSetup() const { return holdSetup_; }
    bool powerSetup() const { return powerSetup_; }
    const MeterAppearance *faceAppearance() const {
        if (outdoorMode_ || !uiColors_.custom() || info_ || rotationMenu_) return nullptr;
        return hybridAppearance_ ? &hybridMeterAppearance() : appearance_.mask || appearance_.bold ? &appearance_ : nullptr;
    }
    bool logSetup() const { return logSetup_; }
    unsigned logField() const { return logField_; }
    uint32_t displayRevision() const;
    void attachLogView(MeterLogView &view) { logView_ = &view; }
    const MeterLogView *logView() const { return logView_; }
    const MeterLogSettings &logSettings() const { return logSettings_; }
    void restoreLogSettings(const MeterLogSettings &settings) {
        if (settings.valid()) { logSettings_ = settings; ++displayRevision_; }
    }
    MeterLogState logState() const { return logState_; }
    void setLogState(MeterLogState state) {
        if (state != logState_) { logState_ = state; ++displayRevision_; }
    }
    bool takeLogAction() { const bool pending = logAction_; logAction_ = false; return pending; }
    bool batteryTrim() const { return batteryTrim_; }
    enum PowerRow : unsigned { BrightnessRow, DimAfterRow, DimByRow, DisplaySleepRow, PowerOffRow, WakeOnInputRow,
                                BatteryDisplayRow, BatteryColorRow, LowBatteryModeRow,
                                PowerSaverRow, OvervoltRow, LowShutdownRow, BatteryTrimRow, RestoreSessionRow,
                                PowerHoldRow, FkeyHoldRow, PowerRowCount };
    enum class PowerGroup : uint8_t { DisplayIdle, Battery, Session, Buttons, Count };
    static constexpr unsigned PowerGroupStarts[]{0, BatteryDisplayRow, RestoreSessionRow, PowerHoldRow, PowerRowCount};
    static_assert(std::size(PowerGroupStarts) == unsigned(PowerGroup::Count) + 1);
    bool powerCategories() const { return powerCategories_; }
    PowerGroup powerGroup() const { return powerGroup_; }
    static constexpr unsigned powerGroupCount() { return unsigned(PowerGroup::Buttons); }
    unsigned powerField() const { return powerField_; }
    const PowerSettings &powerSettings() const { return powerSettings_; }
    bool powerSaverAvailable() const { return powerSaverAvailable_; }
    void setPowerSaverAvailable(bool available) { powerSaverAvailable_ = available; }
    void allowUsbControllerSetup() { usbControllerSetup_ = true; }
    void allowUsbDebugSetup() { usbControllerSetup_ = usbDebugSetup_ = true; }
    bool usbControllerSetup() const { return usbControllerSetup_; }
    bool usbDebugSetup() const { return usbDebugSetup_; }
    bool usbDebugConfirm() const { return usbDebugConfirm_; }
    void configureUsbIdentity(bool compatible) {
        if (powerSettings_.compatibleUsbIdentity == compatible) return;
        powerSettings_.compatibleUsbIdentity = compatible;
        ++powerSetupRevision_;
    }
    enum class IdlePowerField : uint8_t { OffMinutes, DimSeconds, DimPercent, SleepMinutes };
    bool configureIdlePower(IdlePowerField field, unsigned value);
    bool configurePowerHold(unsigned milliseconds);
    bool takeIdlePowerChange() {
        const bool changed = idlePowerChanged_;
        idlePowerChanged_ = false;
        return changed;
    }
    void restoreDisplayPreferences(const PowerSettings &settings) { powerSettings_ = settings; }
    MeterPreferences uiPreferences() const {
        return {view_, holdMode_, junctionSource_, temperatureUnit_, manualJunctionDeciC_, barScaleUnit_,
                hybridAppearance_, appearance_, favorites_, cycles_, probeZero_, highDetail_, largeReadout_, uiColors_, typeK_, hideTrailingZeros_};
    }
    void restoreUiPreferences(const MeterPreferences &settings);
    uint32_t powerSetupRevision() const { return powerSetupRevision_; }
    uint32_t holdSetupRevision() const { return holdSetupRevision_; }
    bool holdRowVisible(unsigned row) const;
    unsigned holdField() const { return holdField_; }
    unsigned holdSetting(unsigned field) const { return holdTiming_.values[field]; }
    const MeterHoldTiming &holdTiming() const { return holdTiming_; }
    void restoreHoldTiming(const MeterHoldTiming &timing) { if (timing.valid()) holdTiming_ = timing; }
    unsigned holdSeconds(uint32_t now) const;
    uint32_t holdRemainingMs(uint32_t now) const;
    uint32_t holdCaptures() const { return holdCaptures_; }
    const Reading *relativeReference() const { return relative_ ? &reference_ : nullptr; }
    bool clearHistoryPending() const { return clearHistoryPending_; }
    bool historyCleared(uint32_t now) const { return showHistoryCleared_ && now - historyClearedAt_ < 1600; }
    bool relative() const { return relative_; }
    bool relativeActive(uint32_t now) const { return relative_ || (live(now) && latest_.chipRelative); }
    bool info() const { return info_; }
    enum class SetupPage : uint8_t { Menu, Controls, ProbeZero, Colors, SettingsReset, Restarting, Session, TypeKCalibration, Help, Background, ComponentCodes, BatteryEstimate, VoltageReference, ThemePreview, ThemeRgb, StorageFormat, DebugConnection };
    const char *settingShortcut(Key key) const;
    bool dimTest(uint32_t now) const { return dimTestActive_ && now - dimTestAt_ < 1500; }
    // Contiguous rows in each list. Count also identifies the top-level menu.
    enum class SetupItem : uint8_t {
        Controls, Hold, Power, Buttons, Colors, FilesOutput, Misc, Help,
        Log, Serial, ScreenCaps, FormatStorage, SettingsReset, DebugConnection, Count
    };
    static constexpr bool setupToggle(SetupItem item) {
        return item == SetupItem::Serial;
    }
    struct SetupList {
        SetupItem first, end, hidden = SetupItem::Count;
        unsigned size() const { return unsigned(end) - unsigned(first) - unsigned(hidden < end); }
        unsigned index(SetupItem item) const { return unsigned(item) - unsigned(first) - unsigned(hidden < item); }
        SetupItem item(unsigned row) const {
            const unsigned id = unsigned(first) + row;
            return SetupItem(id + unsigned(id >= unsigned(hidden)));
        }
    };
    static constexpr SetupItem setupParent(SetupItem item) {
        if (item >= SetupItem::SettingsReset && item < SetupItem::Count) return SetupItem::Misc;
        return item >= SetupItem::Log && item < SetupItem::Count ? SetupItem::FilesOutput : SetupItem::Count;
    }
    SetupList setupList(SetupItem parent) const {
        const bool meter = setupInstrument_ == InstrumentScreen::Meter;
        if (parent == SetupItem::FilesOutput)
            return {meter ? SetupItem::Log : SetupItem::ScreenCaps, SetupItem::SettingsReset};
        if (parent == SetupItem::Misc)
            return {SetupItem::SettingsReset, usbControllerSetup_ ? SetupItem::Count : SetupItem::DebugConnection};
        return {SetupItem::Controls, SetupItem::Log, meter ? SetupItem::Count : SetupItem::Hold};
    }
    enum class ControlField : uint8_t { BarUnit, Serial, Source, Junction, Unit, LargeReadout, Precision, TrimZeros, ClearHistory, ProbeZero, Profile, Calibrate };
    bool editingManualJunction() const {
        return info_ && setupPage_ == SetupPage::Controls && target_ == Function::Temperature &&
               controlField(controlRow()) == ControlField::Junction && junctionSource_ == JunctionSource::Manual;
    }
    bool repeatTemperatureArrow() const {
        return editingManualJunction() || (info_ && setupPage_ == SetupPage::TypeKCalibration);
    }
    unsigned controlCount() const;
    ControlField controlField(unsigned row) const;
    unsigned controlRow() const { return std::min<unsigned>(controlRow_, controlCount() - 1); }
    const TypeKProfiles &typeKProfiles() const { return typeK_; }
    bool typeKSecondPoint() const { return typeKSecond_; }
    int typeKReference() const { return typeKReference_; }
    int typeKCandidate(uint32_t now) const;
    int probeZero() const { return probeZero_; }
    int probeZeroCandidate(uint32_t now) const;
    SetupPage setupPage() const { return setupPage_; }
    InstrumentScreen instrumentTool() const;
    void openInstrumentTool(InstrumentScreen screen);
    const ComponentCodes &componentCodes() const { return componentCodes_; }
    bool voltageToolOpen() const { return info_ && (setupPage_ == SetupPage::BatteryEstimate || setupPage_ == SetupPage::VoltageReference); }
    const BatteryEstimate &batteryEstimate() const { return batteryEstimate_; }
    const VoltageReference &voltageReference() const { return voltageReference_; }
    Reading voltageToolReading(Function function, uint32_t now) const;
    SessionOptions sessionOptions() const { return sessionOptions_; }
    void restoreSessionOptions(SessionOptions options) { sessionOptions_ = options; }
    unsigned sessionRow() const { return sessionRow_; }
    bool storageFormatOpen() const { return info_ && setupPage_ == SetupPage::StorageFormat; }
    bool storageFormatRequested() const { return storageFormatOpen() && storageFormatRequested_; }
    const char *storageFormatIssue() const { return storageFormatIssue_; }
    void confirmStorageFormat();
    void blockStorageFormat(const char *reason);
    const char *settingsResetIssue() const { return settingsResetIssue_; }
    void blockSettingsReset(const char *reason);
    void resetSettings(InstrumentScreen owner);
    uint32_t settingsResetRevision() const { return settingsResetRevision_; }
    unsigned helpTopic() const { return helpTopic_; }
    unsigned helpFirst() const { return helpFirst_; }
    unsigned setupRow() const { return setupRow_; }
    bool serialOutput() const { return serialOutput_; }
    bool serialBlocked() const { return serialBlocked_; }
    void setSerialBlocked(bool blocked) { serialBlocked_ = blocked; }
    MeterView view() const { return view_; }
    bool barScaleUnit() const { return barScaleUnit_; }
    bool largeReadout() const { return largeReadout_; }
    bool highDetail() const { return (largeReadout_ && view_ == MeterView::Digits) || highDetail_; }
    bool fullReadoutDetail() const { return view_ == MeterView::Trend || highDetail(); }
    bool hideTrailingZeros() const { return hideTrailingZeros_; }
    bool statisticsVisible() const { return view_ == MeterView::Digits || view_ == MeterView::Analog; }
    unsigned trendCount() const { return trendCount_; }
    int64_t trendValue(unsigned index) const { return trendValues_[trendIndex(index)]; }
    struct TrendExtrema { unsigned low = 0, high = 0; };
    TrendExtrema trendExtrema() const;
    Statistic trendLabel(unsigned index) const;
    Statistic trendAverage(TrendExtrema extrema) const;
    uint64_t trendSampleStep(unsigned index) const;
    uint32_t statisticsRevision() const { return statisticsRevision_; }
    MeterStatistics statistics() const;
    MeterStatisticsSnapshot statisticsSnapshot() const;
    MeterStatistics settledStatistics() const;
    void resetStatistics();
    void clearHistory(uint32_t now);
    bool outdoorMode() const { return outdoorMode_; }
    void toggleOutdoorMode(uint32_t now) {
        outdoorMode_ = !outdoorMode_;
        outdoorNotice_ = true;
        outdoorChangedAt_ = now;
        ++displayRevision_;
    }
    const char *outdoorNotice(uint32_t now) {
        if (now - outdoorChangedAt_ >= 1800) outdoorNotice_ = false;
        return outdoorNotice_ ? (outdoorMode_ ? "OUTDOOR ON" : "OUTDOOR OFF") : nullptr;
    }
    PowerSettings displayPowerSettings() const {
        auto settings = powerSettings_;
        if (outdoorMode_) settings.brightness = 100;
        return settings;
    }
    UiColors uiColors() const { return uiColors_; }
    static constexpr unsigned ThemeAlternatingRows = 1, ThemeScopeTintRow = 2, ThemeBackgroundRow = 3, ThemeFirstRoleRow = 4;
    static constexpr unsigned ThemeAlternateRow = ThemeFirstRoleRow + unsigned(UiRole::Count);
    static constexpr unsigned ThemeFirstBadgeRow = ThemeAlternateRow + 1;
    static constexpr unsigned ThemeLastBadgeRow = ThemeFirstBadgeRow + unsigned(ScopeBadgeColor::Count) - 1;
    unsigned colorRow() const { return colorRow_; }
    ThemeRgbColor themeRgbColor() const { return themeRgbColor_; }
    unsigned backgroundComponent() const { return backgroundComponent_; }
    uint16_t draftBackground() const { return draftBackground_; }
    TemperatureUnit temperatureUnit() const { return temperatureUnit_; }
    static constexpr int NoJunction = MeterPreferences::NoManualJunction;
    int manualJunctionDeciC() const { return manualJunctionDeciC_; }
    bool configureManualJunction(int deciC);
    void configureTemperatureUnit(TemperatureUnit unit);
    int junctionDeciC() const;
    int displayedJunctionDeciC() const;
    JunctionSource junctionSource() const { return junctionSource_; }
    void setMcuJunction(bool startup, int deciC);
private:
    void selectFromPanel(Function function, uint32_t now);
    void stepFunction(int direction, uint32_t now);
    InstrumentRotations rotations_;
    uint32_t rotationRevision_ = 0;
    uint8_t functionRotationRow_ = 0, screenRotationRow_ = 0;
    bool rotationMenu_ = false, editingScreens_ = false, instrumentPicker_ = false;
    InstrumentScreen instrumentChoice_ = InstrumentScreen::Meter;
    void editLog(Key key);
    MeterLogSettings logSettings_;
    MeterLogView *logView_ = nullptr;
    MeterLogState logState_ = MeterLogState::Idle;
    uint32_t displayRevision_ = 0;
    uint8_t logField_ = 0;
    bool logSetup_ = false, logAction_ = false;
    enum class RangeState : uint8_t { Idle, Press, Down, Release, Auto };
    enum class RemoteRangeState : uint8_t { Idle, Press, Release, Confirm };
    bool requestRemoteRange(int target, uint32_t now, bool panelStep = false);
    bool serviceRemoteRange(uint32_t now, bool (*send)(uint8_t));
    bool select(Function function, uint32_t now, bool explicitSelection = true);
    void rememberSelection();
    void serviceRange(uint32_t now, bool (*send)(uint8_t));
    int64_t statisticsOffset(int exponent) const;
    void observeStatistics(const Reading &reading, uint32_t now);
    void resetSettledAverage();
    void observeSettledAverage(Statistic format, int64_t value, int64_t quantum, int64_t offset, uint32_t now);
    struct Average {
        void add(Statistic next, int64_t value);
        Statistic format{};
        int64_t mean = 0;
        uint32_t count = 0, remainder = 0;
    };
    MeterStatistics statistics(const Average &average) const;
    Statistic trendValueLabel(unsigned index, int64_t value) const;
    unsigned trendIndex(unsigned index) const {
        const unsigned at = trendNext_ + TrendCapacity - trendCount_ + index;
        return at >= TrendCapacity ? at - TrendCapacity : at;
    }
    void updateTemperature();
    void editControl(ControlField field, int step, uint32_t now);
    void defaultSelectedSetting();
    void temperatureSettingsChanged();
    void editHold(Key key);
    void cancelHold();
    bool releasePeer(uint8_t key, uint32_t now);
    void holdKey(uint32_t now);
    void startHold(uint32_t now);
    void freeze(const Reading &reading);
    void observeHold(const Reading &reading, uint32_t now);
    Reading liveDisplay(uint32_t now) const;
    Reading applyRelative(Reading reading) const;
    struct Extremum {
        Statistic format;
        int64_t value = 0;
    };
    Reading latest_{}, lastConfirmed_{}, frozen_{}, frozenAbsolute_{}, reference_{};
    Reading temperature_{};
    MeterCharge charge_;
    MeterPreferences::Favorites favorites_ = MeterPreferences::DefaultFavorites;
    MeterPreferences::Cycles cycles_{};
    int16_t probeZero_ = MeterPreferences::DefaultProbeZero;
    void setProbeZero(int16_t value);
    FavoriteCycle editingCycle_;
    Key lastFavorite_ = Key::Count;
    Key favoriteKey_ = Key::Count;
    Function functionChoice_ = Function::Dc;
    bool active_ = true;
    bool serialOutput_ = false, serialBlocked_ = false;
    Function target_ = Function::Dc;
    MeterSelection selectionPreference_;
    bool restoreRange_ = false;
    uint32_t restoreAfterSequence_ = 0;
    uint32_t measurementSequence_ = 0;
    uint32_t packetSequence_ = 0, shownSequence_ = 0, frozenSequence_ = 0;
    uint32_t packetEpoch_ = 0;
    uint64_t shownAtUs_ = 0, frozenAtUs_ = 0;
    static constexpr int AutomaticRange = -2, AnyManualRange = -1;
    RemoteRangeState remoteRangeState_ = RemoteRangeState::Idle;
    RangeResult remoteRangeResult_ = RangeResult::Idle;
    Function remoteRangeFunction_ = Function::Other;
    int remoteRangeGoal_ = AnyManualRange, remoteRangeBefore_ = -1;
    unsigned remoteRangeAttempts_ = 0;
    uint32_t remoteRangeStarted_ = 0, remoteRangePress_ = 0, remoteRangeSequence_ = 0;
    bool remoteRangeWasAuto_ = false, panelRangeStep_ = false;
    uint32_t receivedAt_ = 0, selectedAt_ = 0, sentAt_ = 0, rangeAt_ = 0, rangeSentAt_ = 0;
    RangeState range_ = RangeState::Idle;
    Function origin_ = Function::Other;
    uint8_t functionKeySent_ = 0;
    uint8_t attempts_ = 0;
    uint8_t pendingKey_ = 0;
    uint8_t peerReleases_ = 0;
    uint32_t peerReleaseAt_[2]{};
    bool received_ = false, selecting_ = true, timedOut_ = false, awaitingFunction_ = false;
    bool waitingLinkPacket_ = true, restoringFunction_ = false;
    bool hold_ = false, relative_ = false, info_ = false;
    SetupPage setupPage_ = SetupPage::Menu;
    InstrumentScreen setupInstrument_ = InstrumentScreen::Meter;
    SessionOptions sessionOptions_;
    unsigned sessionRow_ = 0;
    const char *settingsResetIssue_ = nullptr;
    const char *storageFormatIssue_ = nullptr;
    bool storageFormatRequested_ = false;
    uint32_t settingsResetRevision_ = 0;
    uint8_t setupRow_ = 0, controlRow_ = 0, helpTopic_ = 0, helpFirst_ = 0;
    ComponentCodes componentCodes_;
    BatteryEstimate batteryEstimate_;
    VoltageReference voltageReference_;
    bool screenCapsRequested_ = false;
    MeterHoldMode holdMode_ = MeterHoldMode::Manual;
    MeterHoldPhase holdPhase_ = MeterHoldPhase::Idle;
    uint32_t holdBlockedAt_ = 0;
    bool holdSetup_ = false, holdPeerRelative_ = false, holdBlockedFunction_ = false;
    PowerSettings powerSettings_;
    bool usbControllerSetup_ = false, usbDebugSetup_ = false, usbDebugConfirm_ = false, powerSaverAvailable_ = true;
    PowerGroup powerGroup_ = PowerGroup::DisplayIdle;
    bool powerCategories_ = true, powerSetup_ = false, batteryTrim_ = false, idlePowerChanged_ = false;
    bool dimTestActive_ = false;
    uint32_t dimTestAt_ = 0;
    uint8_t powerField_ = 0, trimParentRow_ = 0;
    uint32_t powerSetupRevision_ = 0;
    uint8_t holdField_ = 0, holdNext_ = 0, holdSize_ = 0;
    MeterHoldTiming holdTiming_;
    uint32_t holdSetupRevision_ = 0, holdArmedAt_ = 0, holdLastAt_ = 0, holdCaptures_ = 0;
    struct HoldPoint { uint32_t at; int32_t counts; };
    HoldPoint holdWindow_[64];
    Statistic holdFormat_;
    Extremum minimum_, maximum_;
    Average average_, settledAverage_;
    int64_t settleLow_ = 0, settleHigh_ = 0, settleBand_ = 0;
    uint32_t settleSince_ = 0, statisticsRevision_ = 0;
    uint8_t settleSamples_ = 0;
    int64_t trendValues_[TrendCapacity];
    uint8_t trendFormats_[TrendCapacity];
    unsigned trendNext_ = 0, trendCount_ = 0;
    mutable TrendExtrema trendExtrema_;
    mutable unsigned trendExtremaCount_ = 0;
    mutable uint32_t trendExtremaRevision_ = 0;
    bool clearHistoryPending_ = false;
    bool showHistoryCleared_ = false;
    uint32_t historyClearedAt_ = 0;
    MeterView view_ = MeterView::Digits;
    bool barScaleUnit_ = true;
    bool highDetail_ = false, largeReadout_ = true, hideTrailingZeros_ = false;
    void setHighDetail(bool enabled);
    UiColors uiColors_{};
    uint32_t outdoorChangedAt_ = 0;
    bool outdoorMode_ = false, outdoorNotice_ = false;
    uint8_t colorRow_ = 0;
    uint8_t backgroundComponent_ = 0;
    uint16_t draftBackground_ = 0;
    ThemeRgbColor themeRgbColor_ = ThemeRgbColor::Background;
    bool themeRgbList_ = false;
    void editThemeRgb(ThemeRgbColor color, bool fromList);
    bool hybridAppearance_ = false;
    MeterAppearance appearance_;
    bool statisticsPeerRelative_ = false;
    void selectTypeKPoint(bool second, uint32_t now);
    bool typeKSecond_ = false;
    TypeKProfiles typeK_{};
    int16_t rawTypeK_ = TypeKProfiles::Unset, typeKReference_ = 0;
    int16_t manualJunctionDeciC_ = MeterPreferences::DefaultJunction, startupJunction_ = NoJunction, liveJunction_ = NoJunction;
    int16_t temperatureJunction_ = NoJunction, heldJunction_ = NoJunction;
    JunctionSource junctionSource_ = JunctionSource::Manual;
    TemperatureUnit temperatureUnit_ = TemperatureUnit::Celsius;
};

const char *functionName(Function function);
bool hasRanges(Function function);
Statistic meterRangeFullScale(Function function, unsigned index);
int meterReportedRange(const Reading &reading);
Statistic meterRangePacketScale(Function function, unsigned index);
int meterUnitExponent(Unit unit);
Statistic meterDisplayValue(Function function, Statistic value, bool highDetail = false, bool hideTrailingZeros = false);
const char *nominalRange(const Reading &reading);
MeterDial meterDial(const Reading &reading);
bool lowContinuityResistance(const Reading &reading, bool relative);
bool possibleShort(const Reading &reading, bool relative);
bool sameEstimatedDigits(const Reading &a, const Reading &b);
inline bool meterDigitsChanged(const Reading &before, const Reading &after) {
    if (before.state != after.state || before.estimate != after.estimate ||
        before.negativeOverload != after.negativeOverload) return true;
    return after.state == ReadingState::Number && (before.counts != after.counts || before.decimals != after.decimals) &&
           (!after.estimate || !sameEstimatedDigits(before, after));
}
void numberText(const Reading &reading, char (&out)[14], bool reserveSign = false);
}
