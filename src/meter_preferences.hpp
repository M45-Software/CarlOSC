// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <array>
#include <cstdint>

namespace carl {
enum class TemperatureUnit : uint8_t { Celsius, Fahrenheit, Kelvin, Count };
enum class JunctionSource : uint8_t { Manual, McuStartup, McuLive };
enum class MeterView : uint8_t { Digits, Trend, Analog, Bar, Count };
enum class MeterHoldMode : uint8_t { Manual, Delayed, Stable, Auto };
enum class Function : uint8_t { Dc, Ac, Resistance, Continuity, Diode, Capacitance,
                                MillivoltsDc, MillivoltsAc, CurrentDc, CurrentAc, MilliampsDc, MilliampsAc, Temperature, Other };
unsigned meterRangeCount(Function function);

enum class InstrumentScreen : uint8_t { Meter, Scope, Generator, Impedance, ComponentCodes, BatteryEstimate, VoltageReference, Count };
inline constexpr unsigned BenchInstrumentCount = unsigned(InstrumentScreen::ComponentCodes);
inline constexpr unsigned BenchInstrumentMask = (1u << BenchInstrumentCount) - 1;

struct SessionOptions {
    enum Item : unsigned { Mode, Meter, Scope, Generator, Count };
    static constexpr unsigned Mask = (1u << Count) - 1;
    unsigned enabled = Mask;
    bool saves(Item item) const { return enabled & (1u << item); }
    bool any() const { return enabled != 0; }
};

template<unsigned Entries>
struct ButtonRotation {
    static constexpr unsigned Count = Entries, All = (1u << Count) - 1;
    static_assert(Count > 1 && Count <= 16);
    uint8_t order[Count]{};
    uint16_t mask;

    constexpr ButtonRotation(unsigned enabled = All) : mask(uint16_t(enabled)) {
        for (unsigned i = 0; i < Count; ++i) order[i] = uint8_t(i);
    }
    constexpr bool enabled(unsigned id) const { return mask & (1u << id); }
    constexpr bool valid() const {
        if (!mask || mask > All) return false;
        unsigned seen = 0;
        for (const auto id : order) {
            if (id >= Count || (seen & (1u << id))) return false;
            seen |= 1u << id;
        }
        return true;
    }
    bool toggle(unsigned row) {
        const auto next = mask ^ (1u << order[row]);
        if (!next) return false;
        mask = uint16_t(next);
        return true;
    }
    void move(unsigned from, unsigned to) {
        const auto id = order[from];
        order[from] = order[to];
        order[to] = id;
    }
    unsigned next(unsigned current, int direction = 1) const {
        unsigned row = 0;
        while (row < Count && order[row] != current) ++row;
        if (row == Count) row = direction > 0 ? Count - 1 : 0;
        do row = direction > 0 ? (row + 1) % Count : (row + Count - 1) % Count;
        while (!enabled(order[row]));
        return order[row];
    }
    constexpr bool operator==(const ButtonRotation &other) const {
        if (mask != other.mask) return false;
        for (unsigned i = 0; i < Count; ++i)
            if (order[i] != other.order[i]) return false;
        return true;
    }
};

struct FunctionFamily {
    const char *label;
    unsigned count;
    Function modes[4];
};

inline constexpr FunctionFamily MeterFunctionFamilies[] = {
    {"VOLTS", 4, {Function::Dc, Function::Ac, Function::MillivoltsDc, Function::MillivoltsAc}},
    {"OHMS", 3, {Function::Resistance, Function::Continuity, Function::Diode}},
    {"AMPS", 4, {Function::CurrentDc, Function::CurrentAc, Function::MilliampsDc, Function::MilliampsAc}},
    {"FARADS", 1, {Function::Capacitance}},
    {"TEMP", 1, {Function::Temperature}},
};

struct InstrumentRotations {
    using Functions = ButtonRotation<unsigned(Function::Other)>;

    Functions functions = [] {
        Functions rotation;
        unsigned row = 0;
        for (const auto &family : MeterFunctionFamilies)
            for (unsigned i = 0; i < family.count; ++i)
                rotation.order[row++] = unsigned(family.modes[i]);
        return rotation;
    }();
    ButtonRotation<unsigned(InstrumentScreen::Count)> screens{BenchInstrumentMask};

    constexpr bool valid() const { return functions.valid() && screens.valid(); }
    constexpr bool operator==(const InstrumentRotations &other) const {
        return functions == other.functions && screens == other.screens;
    }
};

static_assert(InstrumentRotations{}.valid());

struct MeterSelection {
    static constexpr int UnknownRange = -1, AutoRange = -2;
    Function function = Function::Other;
    int8_t range = UnknownRange;

    bool valid() const {
        if (function > Function::Other) return false;
        if (range == UnknownRange) return true;
        const auto count = meterRangeCount(function);
        return count && (range == AutoRange || (range >= 0 && unsigned(range) < count));
    }
    bool operator==(const MeterSelection &other) const { return function == other.function && range == other.range; }
};

struct MeterHoldTiming {
    enum Field : unsigned { DelaySeconds, StableMs, BandDigits, RearmDigits, MinSamples, ZeroDigits, Count };
    struct Limit { int minimum, maximum, step; };
    static constexpr Limit Limits[Count] = {
        {1, 60, 1}, {200, 10000, 100}, {1, 100, 1}, {2, 1000, 1}, {2, 16, 1}, {0, 1000, 1}
    };
    uint16_t values[Count]{6, 1000, 5, 20, 3, 50};

    constexpr bool valid() const {
        for (unsigned i = 0; i < Count; ++i)
            if (values[i] < Limits[i].minimum || values[i] > Limits[i].maximum) return false;
        return values[RearmDigits] > values[BandDigits];
    }
    constexpr bool operator==(const MeterHoldTiming &other) const {
        for (unsigned i = 0; i < Count; ++i)
            if (values[i] != other.values[i]) return false;
        return true;
    }
};

enum class MeterColor : uint8_t {
    Background, Reading, Unit, Function, Arc, Ticks, ScaleNumbers, Needle, StatNames, Minimum, Maximum, Average,
    Range, Secondary, Mode, Details, Bar, CardActive, CardInactive, CardText, CardSelection, Count
};

struct MeterAppearance {
    static constexpr unsigned Count = unsigned(MeterColor::Count);
    static constexpr uint32_t AllColors = (1u << Count) - 1;
    uint32_t mask = 0;
    uint16_t colors[Count]{};
    uint8_t bold = 0;
    bool has(MeterColor role) const { return mask & (1u << unsigned(role)); }
    uint16_t get(MeterColor role, uint16_t fallback) const { return has(role) ? colors[unsigned(role)] : fallback; }
    void set(MeterColor role, uint16_t value) {
        colors[unsigned(role)] = value;
        mask |= 1u << unsigned(role);
    }
    void reset(MeterColor role) {
        colors[unsigned(role)] = 0;
        mask &= ~(1u << unsigned(role));
    }
    static constexpr unsigned lineBit(MeterColor role) {
        return role == MeterColor::Arc ? 1u : role == MeterColor::Ticks ? 2u : role == MeterColor::Needle ? 4u : 0u;
    }
    constexpr bool valid() const {
        if ((mask & ~AllColors) || bold > 7) return false;
        for (unsigned i = 0; i < Count; ++i)
            if (!(mask & (1u << i)) && colors[i]) return false;
        return true;
    }
    bool operator==(const MeterAppearance &other) const {
        if (mask != other.mask || bold != other.bold) return false;
        for (unsigned i = 0; i < Count; ++i)
            if (colors[i] != other.colors[i]) return false;
        return true;
    }
};

const MeterAppearance &hybridMeterAppearance();

struct FavoriteCycle {
    static constexpr unsigned Limit = 4;
    std::array<Function, Limit> modes{Function::Other, Function::Other, Function::Other, Function::Other};

    unsigned index(Function mode) const {
        for (unsigned i = 0; i < Limit; ++i) if (modes[i] == mode) return i;
        return Limit;
    }
    constexpr Function first() const {
        for (auto mode : modes) if (mode != Function::Other) return mode;
        return Function::Other;
    }
    unsigned size() const {
        unsigned count = 0;
        for (auto mode : modes) if (mode != Function::Other) ++count;
        return count;
    }
    void assign(unsigned position, Function mode) {
        const auto old = index(mode);
        if (old == position) {
            if (size() > 1) modes[position] = Function::Other;
        } else {
            if (old < Limit) modes[old] = modes[position];
            modes[position] = mode;
        }
    }
    constexpr bool valid() const {
        unsigned seen = 0;
        for (auto mode : modes) {
            if (mode == Function::Other) continue;
            if (mode > Function::Other || (seen & (1u << unsigned(mode)))) return false;
            seen |= 1u << unsigned(mode);
        }
        return true;
    }
    bool operator==(const FavoriteCycle &other) const { return modes == other.modes; }
};

enum class UiRole : uint8_t { Channel1, Channel2, Help, Default, Highlight, Important, Back, Count };
enum class ThemeRgbColor : uint8_t { Background, AlternateRow, Channel1, Channel2, Border, Secondary, HoldFill, Count };
enum class ScopeBadgeColor : uint8_t { Wait, Triggered, Auto, Hold, Roll, Count };

// Theme IDs are stored in the current settings schema.
enum class UiTheme : uint8_t { Dark, Light, Slate, Custom, Graphite, TealCrt, PocketLcd,
                               AmberCrtDark, AmberCrtLight, Vfd, BlueLcd, RedLed, Nixie, Count };
inline constexpr UiTheme DefaultUiTheme = UiTheme::Graphite;
inline constexpr UiTheme ThemeMenuOrder[]{
    DefaultUiTheme, UiTheme::Dark, UiTheme::Light, UiTheme::Slate, UiTheme::Nixie,
    UiTheme::TealCrt, UiTheme::PocketLcd, UiTheme::AmberCrtDark, UiTheme::AmberCrtLight,
    UiTheme::Vfd, UiTheme::BlueLcd, UiTheme::RedLed, UiTheme::Custom
};
static_assert(std::size(ThemeMenuOrder) == unsigned(UiTheme::Count));

struct UiColors {
    static constexpr uint32_t InheritedBackground = 0x10000;
    UiTheme theme = DefaultUiTheme, base = UiTheme::Dark;
    constexpr UiTheme palette() const { return theme == UiTheme::Custom ? base : theme; }
    constexpr bool custom() const { return theme == UiTheme::Custom; }
    constexpr bool hasBackground() const { return custom() && background != InheritedBackground; }
    uint16_t backgroundColor() const;
    uint16_t alternateRowColor() const;
    uint16_t rgbColor(ThemeRgbColor role) const;
    constexpr uint32_t rgbOverride(ThemeRgbColor role) const {
        if (role == ThemeRgbColor::Background) return background;
        if (role == ThemeRgbColor::AlternateRow) return alternateRow;
        return rgbDetails[unsigned(role) - 2];
    }
    void setRgbOverride(ThemeRgbColor role, uint32_t value) {
        if (role == ThemeRgbColor::Background) background = value;
        else if (role == ThemeRgbColor::AlternateRow) alternateRow = value;
        else rgbDetails[unsigned(role) - 2] = value;
    }
    constexpr bool hasRgbDetails() const {
        for (auto rgb : rgbDetails) if (rgb != InheritedBackground) return true;
        return false;
    }
    constexpr bool extended() const {
        return (theme != DefaultUiTheme && theme != UiTheme::Light) || base != UiTheme::Dark ||
               packed || scopeBadges || hasRgbDetails() || background != InheritedBackground || alternateRow != InheritedBackground;
    }
    constexpr bool operator==(const UiColors &other) const {
        return theme == other.theme && base == other.base && packed == other.packed &&
               background == other.background && alternateRow == other.alternateRow && scopeBadges == other.scopeBadges &&
               rgbDetails == other.rgbDetails;
    }
    // Four bits per role in the disk profile. Zero inherits the theme.
    uint32_t packed = 0;
    uint32_t background = InheritedBackground, alternateRow = InheritedBackground;
    uint16_t scopeBadges = 0;
    std::array<uint32_t, unsigned(ThemeRgbColor::Count) - 2> rgbDetails{
        InheritedBackground, InheritedBackground, InheritedBackground, InheritedBackground, InheritedBackground
    };
    static constexpr unsigned Choices = 10;
    static constexpr unsigned BadgeChoices = 8;
    static constexpr unsigned BadgeBits = 3 * unsigned(ScopeBadgeColor::Count);
    constexpr unsigned choice(UiRole role) const { return (packed >> (4 * unsigned(role))) & 15u; }
    constexpr unsigned badgeChoice(ScopeBadgeColor role) const { return (scopeBadges >> (3 * unsigned(role))) & 7u; }
    constexpr bool valid() const {
        if (theme >= UiTheme::Count || base >= UiTheme::Count || base == UiTheme::Custom || background > InheritedBackground ||
            alternateRow > InheritedBackground || scopeBadges >> BadgeBits ||
            packed >> (4 * unsigned(UiRole::Count))) return false;
        for (unsigned i = 0; i < unsigned(UiRole::Count); ++i)
            if (choice(UiRole(i)) >= Choices) return false;
        for (auto rgb : rgbDetails) if (rgb > InheritedBackground) return false;
        return true;
    }
    void step(UiRole role, int direction) {
        const unsigned shift = 4 * unsigned(role);
        const unsigned next = (int(choice(role)) + int(Choices) + direction) % int(Choices);
        packed = (packed & ~(15u << shift)) | (next << shift);
    }
    void stepBadge(ScopeBadgeColor role, int direction) {
        const unsigned shift = 3 * unsigned(role);
        const unsigned next = (int(badgeChoice(role)) + int(BadgeChoices) + direction) % int(BadgeChoices);
        scopeBadges = uint16_t((scopeBadges & ~(7u << shift)) | (next << shift));
    }
};
static_assert(unsigned(UiRole::Count) == 7 && UiColors::Choices <= 16);
static_assert(UiColors::BadgeBits == 15 && UiColors::BadgeChoices == 8);

struct TypeKProfiles {
    static constexpr int16_t Unset = INT16_MIN;
    static constexpr int MinDeciC = -2700, MaxDeciC = 13720;
    struct Probe {
        // A calibrated probe stores its first raw reading and reference offset.
        int16_t offset = Unset, firstRaw = Unset, secondRaw = Unset, secondReference = Unset;
        constexpr int reference(bool second) const {
            if (second) return secondReference;
            return firstRaw == Unset ? Unset : firstRaw + offset;
        }
        constexpr bool valid() const {
            if (offset != Unset && (offset < MinDeciC - MaxDeciC || offset > MaxDeciC - MinDeciC)) return false;
            if (firstRaw == Unset) return offset == Unset && secondRaw == Unset && secondReference == Unset;
            const int firstRef = reference(false);
            if (offset == Unset || firstRaw < MinDeciC || firstRaw > MaxDeciC ||
                firstRef < MinDeciC || firstRef > MaxDeciC) return false;
            if (secondRaw == Unset) return secondReference == Unset;
            if (secondRaw < MinDeciC || secondRaw > MaxDeciC || secondReference < MinDeciC || secondReference > MaxDeciC)
                return false;
            const int rawSpan = secondRaw - firstRaw, refSpan = secondReference - firstRef;
            return (rawSpan >= 100 && refSpan >= 100) || (rawSpan <= -100 && refSpan <= -100);
        }
        bool capture(bool second, int raw, int ref) {
            if (raw < MinDeciC || raw > MaxDeciC || ref < MinDeciC || ref > MaxDeciC) return false;
            Probe candidate = *this;
            if (second) {
                candidate.secondRaw = int16_t(raw);
                candidate.secondReference = int16_t(ref);
            } else {
                candidate.firstRaw = int16_t(raw);
                candidate.offset = int16_t(ref - raw);
            }
            if (!candidate.valid()) return false;
            *this = candidate;
            return true;
        }
        int correction(int raw) const {
            if (secondRaw == Unset) return offset == Unset ? 0 : offset;
            const int secondOffset = secondReference - secondRaw;
            int span = secondRaw - firstRaw, position = raw - firstRaw;
            if (span < 0) { span = -span; position = -position; }
            if (position <= 0) return offset;
            if (position >= span) return secondOffset;
            const int delta = position * (secondOffset - offset);
            return offset + (delta + (delta < 0 ? -span / 2 : span / 2)) / span;
        }
        bool operator==(const Probe &p) const {
            return offset == p.offset && firstRaw == p.firstRaw && secondRaw == p.secondRaw &&
                   secondReference == p.secondReference;
        }
    };
    std::array<Probe, 3> probes{};
    uint8_t active = 0;
    int correction(int raw) const { return active ? probes[active - 1].correction(raw) : 0; }
    bool hasPoints() const {
        for (const auto &p : probes) if (p.firstRaw != Unset) return true;
        return false;
    }
    constexpr bool valid() const {
        for (const auto &p : probes) if (!p.valid()) return false;
        return active <= probes.size();
    }
    bool operator==(const TypeKProfiles &other) const { return active == other.active && probes == other.probes; }
};

struct MeterPreferences {
    static constexpr int MinimumJunction = -500, MaximumJunction = 1000;
    static constexpr int16_t NoManualJunction = INT16_MIN, DefaultJunction = 250;
    static constexpr bool validJunction(int value) {
        return value == NoManualJunction || (value >= MinimumJunction && value <= MaximumJunction);
    }
    MeterView view = MeterView::Digits;
    MeterHoldMode hold = MeterHoldMode::Manual;
    JunctionSource junction = JunctionSource::Manual;
    TemperatureUnit temperatureUnit = TemperatureUnit::Celsius;
    int16_t manualJunctionDeciC = DefaultJunction;
    bool barScaleUnit = true;
    bool hybrid = false;
    MeterAppearance appearance{};
    using Favorites = std::array<Function, 4>;
    static constexpr Favorites DefaultFavorites{Function::Dc, Function::Resistance, Function::CurrentDc, Function::Capacitance};
    Favorites favorites = DefaultFavorites;
    using Cycles = std::array<FavoriteCycle, 4>;
    Cycles cycles{}; // An empty entry uses the original family cycle for that key.

    static constexpr int16_t NoProbeZero = -1, DefaultProbeZero = 5, MaxProbeZero = 1000;
    int16_t probeZero = DefaultProbeZero; // Hundredths of an ohm, the finest resistance range.

    bool highDetail = false;
    bool largeReadout = true;
    UiColors uiColors{};
    TypeKProfiles typeK{};
    bool hideTrailingZeros = false;

    constexpr bool valid() const {
        if (temperatureUnit >= TemperatureUnit::Count || !typeK.valid() || probeZero < NoProbeZero || probeZero > MaxProbeZero) return false;
        for (unsigned i = 0; i < favorites.size(); ++i) {
            if (favorites[i] >= Function::Other || !cycles[i].valid()) return false;
            const auto first = cycles[i].first();
            if (first != Function::Other && first != favorites[i]) return false;
        }
        return view < MeterView::Count && hold <= MeterHoldMode::Auto && junction <= JunctionSource::McuLive &&
               validJunction(manualJunctionDeciC) && appearance.valid() && uiColors.valid();
    }
};
}
