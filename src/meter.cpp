// SPDX-License-Identifier: MPL-2.0
#include "meter.hpp"
#include "help.hpp"
#include "meter_log_view.hpp"
#include "timing.hpp"
#include "type_k.hpp"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <iterator>

namespace carl {
namespace {
constexpr uint32_t RangeTapGapMs = 23;
constexpr uint8_t ReleaseHoldKey = 0x10, ReleaseRelativeKey = 0x30;
constexpr int64_t powers[] = {1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000,
                              10000000000LL, 100000000000LL, 1000000000000LL, 10000000000000LL};
constexpr int unitPowers[] = {0, -3, 0, 3, 6, 0, -3, -6, 0, -3, -6, -9, -6, 0, 0, -12, 0};
static_assert(std::size(unitPowers) == unsigned(Unit::Kelvin) + 1 && unsigned(Unit::Kelvin) < 32);
constexpr Unit temperatureReadingUnit(TemperatureUnit unit) {
    constexpr Unit Units[]{Unit::Celsius, Unit::Fahrenheit, Unit::Kelvin};
    return Units[unsigned(unit)];
}
int resolution(const Reading &reading) { return unitPowers[unsigned(reading.unit)] - reading.decimals; }

constexpr int resolution(const Statistic &value) { return unitPowers[unsigned(value.unit)] - value.decimals; }

int statisticsExponent(Function function) {
    // Four decimal places in the smallest unit a function can report.
    switch (function) {
    case Function::Capacitance: return -13;
    case Function::MillivoltsDc:
    case Function::MillivoltsAc:
    case Function::MilliampsDc:
    case Function::MilliampsAc: return -10;
    case Function::Diode: return -7;
    default: return -4;
    }
}

Statistic statistic(const Reading &reading) { return {reading.counts, reading.decimals, reading.unit}; }

Function meterFunction(Function target) { return target == Function::Temperature ? Function::MillivoltsDc : target; }

uint8_t functionKey(Function function) {
    switch (function) {
    case Function::Dc:
    case Function::Ac: return 0x50;
    case Function::MillivoltsDc:
    case Function::MillivoltsAc: return 0x60;
    case Function::CurrentDc:
    case Function::CurrentAc: return 0x80;
    case Function::MilliampsDc:
    case Function::MilliampsAc: return 0x90;
    default: return 0x40;
    }
}

struct OhmRange { Unit unit; uint8_t decimals; int32_t limit; const char *label; };
// ZT-703S manual, p. 33, in forward RANGE order.
constexpr OhmRange ohmRanges[] = {
    {Unit::Ohm, 2, 250, "250 @"}, {Unit::Kiloohm, 4, 2500, "2.5 k@"},
    {Unit::Kiloohm, 3, 25000, "25 k@"}, {Unit::Kiloohm, 2, 250000, "250 k@"},
    {Unit::Megaohm, 4, 2500000, "2.5 M@"}, {Unit::Megaohm, 3, 25000000, "25 M@"},
    {Unit::Megaohm, 1, 250000000, "250 M@"},
};

constexpr unsigned rangeCount(Function fn) {
    switch (fn) {
    case Function::Dc: case Function::Ac: return 4;
    case Function::Resistance: return std::size(ohmRanges);
    case Function::Capacitance: return 8;
    case Function::MillivoltsDc: case Function::MillivoltsAc:
    case Function::CurrentDc: case Function::CurrentAc:
    case Function::MilliampsDc: case Function::MilliampsAc: return 2;
    default: return 0;
    }
}

constexpr Statistic rangeFullScale(Function fn, unsigned i) {
    if (i >= rangeCount(fn)) return {};
    constexpr int counts = 25000;
    switch (fn) {
    case Function::Dc: case Function::Ac: {
        constexpr int32_t tenths[] = {25, 250, 2500};
        return {i < std::size(tenths) ? tenths[i] : fn == Function::Ac ? 7500 : 10000, 1, Unit::Volt};
    }
    case Function::Resistance: return {ohmRanges[i].limit, 0, Unit::Ohm};
    case Function::Capacitance:
        return {9999, uint8_t(3 - i % 3), i < 3 ? Unit::Nanofarad : i < 6 ? Unit::Microfarad : Unit::Millifarad};
    case Function::CurrentDc: case Function::CurrentAc: return {i ? 10000 : counts, uint8_t(i ? 3 : 4), Unit::Amp};
    case Function::MilliampsDc: case Function::MilliampsAc: return {counts, uint8_t(i ? 2 : 3), Unit::Milliamp};
    default: return {counts, uint8_t(i ? 2 : 3), Unit::Millivolt};
    }
}

constexpr unsigned RangeDecimals = 5;
constexpr unsigned RangeUnits = unsigned(Unit::Picofarad) + 1;
constexpr Statistic packetScale(Function fn, unsigned index) {
    auto scale = rangeFullScale(fn, index);
    if (fn == Function::Dc || fn == Function::Ac) scale.decimals = uint8_t(4 - index);
    if (fn == Function::Resistance) {
        const auto &range = ohmRanges[index];
        scale.unit = range.unit;
        scale.decimals = range.decimals;
    }
    return scale;
}

constexpr auto makeReportedRanges() {
    std::array<std::array<int8_t, RangeUnits * RangeDecimals>, unsigned(Function::Other)> ranges{};
    for (unsigned f = 0; f < ranges.size(); ++f) {
        auto &row = ranges[f];
        for (auto &range : row) range = -1;
        const auto fn = Function(f);
        for (unsigned i = 0; i < rangeCount(fn); ++i) {
            const auto scale = packetScale(fn, i);
            row[unsigned(scale.unit) * RangeDecimals + scale.decimals] = int8_t(i);
        }
    }
    return ranges;
}
constexpr auto ReportedRanges = makeReportedRanges();

constexpr auto makeWakeFullScales() {
    constexpr unsigned MaximumRanges = rangeCount(Function::Capacitance);
    std::array<std::array<uint32_t, MaximumRanges>, unsigned(Function::Other)> scales{};
    for (unsigned f = 0; f < scales.size(); ++f) {
        const auto fn = Function(f);
        for (unsigned i = 0; i < rangeCount(fn); ++i) {
            const auto scale = rangeFullScale(fn, i);
            const int exponent = resolution(scale) - resolution(packetScale(fn, i));
            const auto full = exponent >= 0 ? scale.counts * powers[exponent] : scale.counts / powers[-exponent];
            if (full < 10 || full > INT32_MAX / 2) return decltype(scales){};
            scales[f][i] = uint32_t(full);
        }
    }
    return scales;
}
constexpr auto WakeFullScales = makeWakeFullScales();
static_assert(WakeFullScales[unsigned(Function::Dc)][0] == 25000, "A wake range exceeds the signed delta bound");

int reportedRange(const Reading &reading) {
    const unsigned function = unsigned(reading.function), unit = unsigned(reading.unit), decimals = reading.decimals;
    if (reading.state == ReadingState::Waiting || function >= ReportedRanges.size() ||
        unit >= RangeUnits || decimals >= RangeDecimals) return -1;
    const int range = ReportedRanges[function][unit * RangeDecimals + decimals];
    if (range >= 0) return unsigned(range) < rangeCount(reading.function) ? range : -1;
    // Captured ZT703S OL packet for 25 MΩ encodes two decimal places.
    return reading.function == Function::Resistance && reading.state == ReadingState::Overload &&
           reading.unit == Unit::Megaohm && decimals == 2 ? 5 : -1;
}

constexpr uint8_t BlankDigit = 10, OverloadDigit = 11, InvalidDigit = 12;

constexpr std::array<uint8_t, 256> makeDigitTable() {
    constexpr uint8_t codes[] = {0xeb, 0x0a, 0xad, 0x8f, 0x4e, 0xc7, 0xe7, 0x8a, 0xef, 0xcf};
    std::array<uint8_t, 256> digits{};
    for (auto &value : digits) value = InvalidDigit;
    // Bit 4 is the leading sign or the decimal-point marker, independent of the segments.
    for (unsigned flag : {0u, 0x10u}) {
        for (unsigned i = 0; i < sizeof codes; ++i) digits[codes[i] | flag] = uint8_t(i);
        digits[flag] = BlankDigit;
        digits[0x61 | flag] = OverloadDigit;
    }
    return digits;
}
constexpr auto DigitCodes = makeDigitTable();

void decodeDigits(const uint8_t *frame, unsigned first, unsigned width, Reading &reading) {
    unsigned points = 0, digits = 0;
    bool gap = false, invalid = false, overload = false;
    for (unsigned place = width; place > 0; --place) {
        const uint8_t code = frame[first - (width - place)];
        if (place != width && (code & 0x10)) {
            reading.decimals = uint8_t(place);
            ++points;
        }
        const auto digit = DigitCodes[code];
        if (digit < 10) {
            invalid |= gap;
            reading.counts = reading.counts * 10 + digit;
            ++digits;
        } else if (digit == OverloadDigit) overload = true;
        else {
            gap |= digits != 0;
            invalid |= digit == InvalidDigit;
        }
    }
    const bool negative = frame[first] & 0x10;
    if (negative) reading.counts = -reading.counts;
    if (overload) {
        reading.state = ReadingState::Overload;
        reading.negativeOverload = negative;
    }
    else if (digits && !invalid && points <= 1) reading.state = ReadingState::Number;
}

Reading decode(const uint8_t *frame) {
    const uint8_t signs = frame[11], units = frame[16];
    const unsigned electrical = signs & 0x50;
    const unsigned secondary = frame[10] & 0xc0;
    const unsigned base = units & 0x47;
    const unsigned small = frame[15] & 0xc0;
    const bool milli = units & 8, micro = small == 0x80, nano = small == 0x40;
    Reading reading;
    reading.autoRange = signs & 4;
    reading.manualRange = signs & 8;
    reading.chipHold = signs & 0x80;
    reading.chipRelative = frame[10] & 0x20;
    const auto ohms = units & 0x10 ? Unit::Megaohm : units & 0x20 ? Unit::Kiloohm : Unit::Ohm;
    if ((electrical == 0x10 || electrical == 0x40) && (base == 2 || base == 1)) {
        const bool ac = electrical == 0x40;
        if (base == 2) {
            reading.function = milli || micro ? (ac ? Function::MillivoltsAc : Function::MillivoltsDc) :
                                               (ac ? Function::Ac : Function::Dc);
            reading.unit = milli ? Unit::Millivolt : micro ? Unit::Microvolt : Unit::Volt;
        } else {
            reading.function = milli || micro ? (ac ? Function::MilliampsAc : Function::MilliampsDc) :
                                               (ac ? Function::CurrentAc : Function::CurrentDc);
            reading.unit = milli ? Unit::Milliamp : micro ? Unit::Microamp : Unit::Amp;
        }
    } else if (!electrical && base == 4) {
        reading.function = Function::Capacitance;
        reading.unit = nano ? Unit::Nanofarad : micro ? Unit::Microfarad : milli ? Unit::Millifarad : Unit::Farad;
    } else if (!electrical && (secondary & 0x80) && (base == 2 || base == 0)) {
        reading.function = Function::Diode;
        reading.unit = milli ? Unit::Millivolt : Unit::Volt;
        reading.diodeBeeper = secondary == 0xc0;
    } else if (!electrical && secondary == 0x40 && (base == 0x40 || base == 0)) {
        reading.function = Function::Continuity;
        reading.unit = ohms;
    } else if (!electrical && !secondary && base == 0x40) {
        reading.function = Function::Resistance;
        reading.unit = ohms;
    } else return reading;

    decodeDigits(frame, 5, 5, reading);
    if (electrical == 0x40) {
        Reading secondaryReading;
        decodeDigits(frame, 9, 4, secondaryReading);
        if (secondaryReading.state == ReadingState::Number && secondaryReading.counts > 0)
            reading.frequency = {uint16_t(secondaryReading.counts), secondaryReading.decimals, (frame[10] & 1) != 0};
    }
    return reading;
}
}

bool PacketStream::push(uint8_t byte, Reading &reading) {
    rejected_ = !used_ && byte != 0xff;
    if (rejected_) return false;
    bytes_[used_++] = byte;
    return used_ == sizeof bytes_ && finishFrame(reading);
}

// Keep validation and decoding out of the per-byte parser's stack frame.
[[gnu::noinline]] bool PacketStream::finishFrame(Reading &reading) {
    const bool repeatedChecksum = bytes_[17] == lastChecksum_;
    // Use the checksum as a quick filter. Only a byte-for-byte match can reuse a decoded reading.
    if (repeatedChecksum && bytes_[17] == validated_[17] &&
        !std::memcmp(bytes_, validated_, sizeof bytes_ - 1)) {
        reading = validatedReading_;
        reset();
        return true;
    }

    unsigned sum = 0, erased = 0;
#if defined(__ARM_FEATURE_DSP)
    for (unsigned i = 0; i < 16; i += 4) {
        uint32_t word, lanes;
        std::memcpy(&word, bytes_ + i, sizeof word);
        // Adding one to each byte sets GE only for erased (0xff) lanes.
        asm volatile("uadd8 %0, %3, %4\n\t"
                     "sel %0, %4, %5\n\t"
                     "usada8 %1, %3, %5, %1\n\t"
                     "usada8 %2, %0, %5, %2"
                     : "=&r"(lanes), "+&r"(sum), "+&r"(erased)
                     : "r"(word), "r"(0x01010101u), "r"(0u) : "cc");
    }
#else
    for (unsigned i = 0; i < 16; ++i) {
        sum += bytes_[i];
        erased += bytes_[i] == 255;
    }
#endif
    // Fold the carries from bytes 0–15. Byte 16 is added without carry folding.
    sum = (sum & 255) + (sum >> 8);
    sum = (sum & 255) + (sum >> 8);
    sum += bytes_[16];
    erased += bytes_[16] == 255;
    if (uint8_t(sum) == bytes_[17] && erased < 11) {
        reading = decode(bytes_);
        if (repeatedChecksum) {
            validatedReading_ = reading;
            std::memcpy(validated_, bytes_, sizeof bytes_);
        }
        lastChecksum_ = bytes_[17];
        reset();
        return true;
    }

    rejected_ = true;
    unsigned start = 1;
    while (start < used_ && bytes_[start] != 255) ++start;
    used_ -= start;
    if (used_) std::memmove(bytes_, bytes_ + start, used_);
    return false;
}

bool MeterCharge::supported(Function function) {
    return function == Function::CurrentDc || function == Function::MilliampsDc;
}

void MeterCharge::observe(const Reading &reading, uint32_t now, bool confirmed) {
    if (!confirmed) {
        interrupt();
        return;
    }
    if (reading.function != function_) {
        *this = {};
        function_ = reading.function;
    }
    if (!supported(function_) || reading.state != ReadingState::Number || reading.chipHold || reading.chipRelative ||
        (reading.unit != Unit::Amp && reading.unit != Unit::Milliamp && reading.unit != Unit::Microamp) ||
        reading.decimals > 4) {
        interrupt();
        return;
    }

    // Normalize to tenths of a nanoamp. The divisor includes the trapezoid's factor of two.
    constexpr int32_t NanoAmpHour = 72000000;
    const int64_t current = int64_t(reading.counts) * powers[resolution(reading) + 10];
    const uint32_t elapsed = now - previousAt_;
    if (linked_ && elapsed <= 2000) {
        const int64_t weighted = (previousCurrent_ + current) * elapsed + remainder_;
        const int64_t delta = weighted / NanoAmpHour;
        nanoAmpHours_ += delta;
        remainder_ = int32_t(weighted % NanoAmpHour);
        if (delta) updateDisplay();
    }
    previousCurrent_ = current;
    previousAt_ = now;
    linked_ = true;
}

void MeterCharge::updateDisplay() {
    const bool negative = nanoAmpHours_ < 0;
    constexpr int64_t Limit = 9999000000000LL; // 9999 Ah, the largest four-digit display value.
    const int64_t magnitude = std::min(negative ? -nanoAmpHours_ : nanoAmpHours_, Limit);
    // Display at most four significant digits, with 0.001 mAh as the smallest increment.
    int64_t quantum = 1000;
    unsigned decimals = 3;
    while ((magnitude + quantum / 2) / quantum >= 10000) {
        quantum *= 10;
        decimals = quantum == 1000000 ? 3 : decimals - 1;
    }
    const int32_t counts = int32_t((magnitude + quantum / 2) / quantum);
    shown_ = {negative ? -counts : counts, uint8_t(decimals), quantum >= 1000000 ? Unit::Amp : Unit::Milliamp};
}

int Meter::junctionDeciC() const {
    switch (junctionSource_) {
    case JunctionSource::McuStartup: return startupJunction_;
    case JunctionSource::McuLive: return liveJunction_;
    default: return manualJunctionDeciC_;
    }
}

int Meter::displayedJunctionDeciC() const {
    if (!info_) {
        if (hold_) return heldJunction_;
        if (temperature_.chipHold && temperature_.state == ReadingState::Number) return temperatureJunction_;
    }
    return junctionDeciC();
}

void Meter::setMcuJunction(bool startup, int deciC) {
    auto &value = startup ? startupJunction_ : liveJunction_;
    if (value == deciC) return;
    value = int16_t(deciC);
    if (target_ == Function::Temperature && junctionSource_ == (startup ? JunctionSource::McuStartup : JunctionSource::McuLive) &&
        (!latest_.chipHold || temperature_.state == ReadingState::Waiting))
        updateTemperature();
}

int Meter::typeKCandidate(uint32_t now) const {
    if (target_ != Function::Temperature || selecting_ || latest_.function != Function::MillivoltsDc ||
        latest_.state != ReadingState::Number || !live(now) || functionLockedByHold(now) || relativeActive(now))
        return TypeKProfiles::Unset;
    return rawTypeK_;
}

void Meter::selectTypeKPoint(bool second, uint32_t now) {
    typeKSecond_ = second;
    const auto &probe = typeK_.probes[typeK_.active - 1];
    const int saved = probe.reference(second);
    const int raw = typeKCandidate(now);
    typeKReference_ = saved != TypeKProfiles::Unset ? saved : raw == TypeKProfiles::Unset ? 0 :
        std::clamp(raw + probe.correction(raw), TypeKProfiles::MinDeciC, TypeKProfiles::MaxDeciC);
}

void Meter::updateTemperature() {
    rawTypeK_ = TypeKProfiles::Unset;
    temperature_ = {};
    temperature_.function = Function::Temperature;
    temperature_.unit = temperatureReadingUnit(temperatureUnit_);
    temperature_.decimals = 1;
    temperature_.chipHold = latest_.chipHold;
    temperature_.chipRelative = latest_.chipRelative;
    temperature_.negativeOverload = latest_.negativeOverload;
    if (latest_.function != Function::MillivoltsDc || latest_.chipRelative) return;
    temperature_.state = latest_.state;
    if (latest_.state != ReadingState::Number) return;
    const int junction = junctionDeciC();
    if (junction == NoJunction || (latest_.unit != Unit::Millivolt && latest_.unit != Unit::Microvolt) || latest_.decimals > 4) {
        temperature_.state = ReadingState::Waiting;
        return;
    }
    const int64_t nv = int64_t(latest_.counts) * (latest_.unit == Unit::Millivolt ? 1000000 : 1000) / powers[latest_.decimals];
    int deciC;
    if (!typeKDeciC(nv, junction, deciC)) {
        temperature_.state = ReadingState::Overload;
        temperature_.negativeOverload = nv < 0;
        return;
    }
    rawTypeK_ = int16_t(deciC);
    deciC += typeK_.correction(deciC);
    if (deciC < TypeKProfiles::MinDeciC || deciC > TypeKProfiles::MaxDeciC) {
        temperature_.state = ReadingState::Overload;
        temperature_.negativeOverload = deciC < 0;
        return;
    }
    temperatureJunction_ = int16_t(junction);
    temperature_.counts = deciC;
    if (temperatureUnit_ == TemperatureUnit::Fahrenheit)
        temperature_.counts = 320 + (deciC * 9 + (deciC < 0 ? -2 : 2)) / 5;
    else if (temperatureUnit_ == TemperatureUnit::Kelvin) temperature_.counts += KelvinOffsetTenths;
}

static constexpr Meter::ControlField commonControls[]{
    Meter::ControlField::LargeReadout, Meter::ControlField::Precision, Meter::ControlField::TrimZeros,
    Meter::ControlField::ClearHistory, Meter::ControlField::ProbeZero
};

unsigned Meter::controlCount() const {
    const unsigned base = target_ == Function::Temperature ? 5 : 1;
    return base + unsigned(view_ == MeterView::Bar) + std::size(commonControls);
}

Meter::ControlField Meter::controlField(unsigned row) const {
    const unsigned start = controlCount() - std::size(commonControls);
    if (row >= start) return commonControls[std::min(row - start, unsigned(std::size(commonControls) - 1))];
    if (target_ == Function::Temperature) {
        constexpr ControlField fields[]{ControlField::Source, ControlField::Junction, ControlField::Unit,
                                        ControlField::Profile, ControlField::Calibrate};
        return row < std::size(fields) ? fields[row] : ControlField::BarUnit;
    }
    return !row && view_ == MeterView::Bar ? ControlField::BarUnit : ControlField::Serial;
}

void Meter::editControl(ControlField field, int step, uint32_t now) {
    if (field == ControlField::LargeReadout) { largeReadout_ = !largeReadout_; return; }
    if (field == ControlField::Precision) { if (!largeReadout_) setHighDetail(!highDetail_); return; }
    if (field == ControlField::TrimZeros) {
        hideTrailingZeros_ = !hideTrailingZeros_;
        ++statisticsRevision_;
        return;
    }
    if (field == ControlField::ProbeZero) { setupPage_ = SetupPage::ProbeZero; return; }
    if (field == ControlField::ClearHistory) {
        info_ = false;
        clearHistoryPending_ = true;
        showHistoryCleared_ = false;
        return;
    }
    if (field == ControlField::BarUnit) { barScaleUnit_ = !barScaleUnit_; return; }
    if (field == ControlField::Serial) { serialOutput_ = !serialOutput_; return; }
    if (hold_ || (live(now) && latest_.chipHold)) return;
    if (field == ControlField::Calibrate) {
        if (typeK_.active) {
            selectTypeKPoint(false, now);
            setupPage_ = SetupPage::TypeKCalibration;
        }
        return;
    }
    if (field == ControlField::Profile) {
        const int choices = int(typeK_.probes.size()) + 1;
        typeK_.active = uint8_t((typeK_.active + choices + step) % choices);
    }
    else if (field == ControlField::Unit) {
        constexpr int choices = int(TemperatureUnit::Count);
        temperatureUnit_ = TemperatureUnit((int(temperatureUnit_) + choices + step) % choices);
    }
    else if (field == ControlField::Source) junctionSource_ = JunctionSource((int(junctionSource_) + step + 3) % 3);
    else {
        if (junctionSource_ != JunctionSource::Manual) return;
        const int next = manualJunctionDeciC_ == NoJunction ? MeterPreferences::DefaultJunction :
            std::clamp(manualJunctionDeciC_ + step * 10,
                       MeterPreferences::MinimumJunction, MeterPreferences::MaximumJunction);
        if (next == manualJunctionDeciC_) return;
        manualJunctionDeciC_ = int16_t(next);
    }
    temperatureSettingsChanged();
}

void Meter::temperatureSettingsChanged() {
    if (target_ != Function::Temperature) return;
    holdSize_ = 0;
    relative_ = false;
    resetStatistics();
    updateTemperature();
}

bool Meter::configureManualJunction(int deciC) {
    if (!MeterPreferences::validJunction(deciC)) return false;
    if (manualJunctionDeciC_ != deciC || junctionSource_ != JunctionSource::Manual) {
        manualJunctionDeciC_ = int16_t(deciC);
        junctionSource_ = JunctionSource::Manual;
        if (target_ == Function::Temperature) cancelHold();
        temperatureSettingsChanged();
    }
    return true;
}

void Meter::configureTemperatureUnit(TemperatureUnit unit) {
    if (unit >= TemperatureUnit::Count || temperatureUnit_ == unit) return;
    temperatureUnit_ = unit;
    ++displayRevision_;
    if (target_ == Function::Temperature) cancelHold();
    temperatureSettingsChanged();
}

bool MeterActivity::observe(const Reading &reading) {
    if (reading.state != ReadingState::Number || reading.chipHold || reading.function == Function::MillivoltsDc ||
        reading.function == Function::MillivoltsAc) { reset(); return false; }
    const bool newFunction = reading.function != function_;
    const bool newRange = newFunction || reading.unit != unit_ || reading.decimals != decimals_;
    const int32_t previousThreshold = threshold_;
    if (newRange) {
        const int range = reportedRange(reading);
        if (range < 0) { reset(); return false; }
        const auto &scales = WakeFullScales;
        fullScale_ = int32_t(scales[unsigned(reading.function)][unsigned(range)]);
        threshold_ = (fullScale_ + 9) / 10;
    }
    if (fullScale_ < 10 || reading.counts > fullScale_ || reading.counts < -fullScale_) { reset(); return false; }
    const bool newReference = newFunction || reading.chipRelative != peerRelative_;
    bool changed = false;
    if (!newReference && newRange) {
        // Compare both readings in the finer unit so an auto-range step cannot hide real input activity.
        const int before = unitPowers[unsigned(unit_)] - decimals_, after = resolution(reading);
        const int common = std::min(before, after);
        const auto oldFactor = powers[before - common], newFactor = powers[after - common];
        const auto delta = reading.counts * newFactor - reference_ * oldFactor;
        const auto threshold = std::min(previousThreshold * oldFactor, threshold_ * newFactor);
        changed = delta >= threshold || delta <= -threshold;
    }
    if (newRange || newReference) {
        function_ = reading.function;
        unit_ = reading.unit;
        decimals_ = reading.decimals;
        peerRelative_ = reading.chipRelative;
        reference_ = reading.counts;
        return changed;
    }
    const int32_t delta = reading.counts - reference_;
    if (delta < threshold_ && delta > -threshold_) return false;
    reference_ = reading.counts;
    return true;
}

bool MeterRangeTiming::observe(const Reading &reading, uint32_t packetAt) {
    if (!reading.autoRange || reading.chipHold || reading.chipRelative || reading.state == ReadingState::Waiting) {
        reset();
        return false;
    }
    if (reading.function != function_) {
        reset();
        function_ = reading.function;
    }
    if (reading.state != ReadingState::Number) {
        awaitingEstimate_ = awaitingRefinement_ = false;
        return false;
    }

    const bool changed = haveScale_ && (reading.unit != unit_ || reading.decimals != decimals_);
    unit_ = reading.unit;
    decimals_ = reading.decimals;
    haveScale_ = true;
    if (changed) {
        changedAt_ = packetAt;
        awaitingEstimate_ = awaitingRefinement_ = true;
    }
    return changed;
}

bool MeterRangeTiming::presented(bool estimate, uint32_t &packetAt) {
    if (!estimate) awaitingEstimate_ = false;
    auto &pending = estimate ? awaitingEstimate_ : awaitingRefinement_;
    if (!pending) return false;
    pending = false;
    packetAt = changedAt_;
    return true;
}

void Meter::receive(const Reading &reading, uint32_t now, uint32_t nowUs) {
    if (packetSequence_ && now < receivedAt_ && receivedAt_ - now > 0x80000000u) ++packetEpoch_;
    ++packetSequence_;
    if (waitingLinkPacket_ && reading.function != Function::Other) {
        waitingLinkPacket_ = false;
        selectedAt_ = now;
    }
    // A second fresh numeric packet on the same reported AUTO range restores the full digits.
    // The displayed unit and decimal position identify the range without guessing from the value.
    const bool streamLive = live(now);
    if (!streamLive) resetSettledAverage();
    const bool confirmedRange = streamLive && !selecting_ && latest_.function == reading.function &&
                                latest_.autoRange && !latest_.chipHold && latest_.state == ReadingState::Number &&
                                latest_.unit == reading.unit && latest_.decimals == reading.decimals;
    if (!hold_ && (!reading.chipHold || !packetHold(now))) holdBlockedFunction_ = false;
    latest_ = reading;
    latest_.estimate = reading.function == target_ && hasRanges(target_) && reading.autoRange && !reading.chipHold &&
                       reading.state == ReadingState::Number && !confirmedRange;
    received_ = true;
    receivedAt_ = now;
    const auto released = [&](uint8_t key) {
        return (key == ReleaseHoldKey && !reading.chipHold) || (key == ReleaseRelativeKey && !reading.chipRelative);
    };
    peerReleases_ &= unsigned(reading.chipHold) | (unsigned(reading.chipRelative) << 1);
    if (released(pendingKey_)) pendingKey_ = 0;
    if (awaitingFunction_ && reading.function != Function::Other && reading.function != origin_ &&
        int32_t(now - sentAt_) > 0) awaitingFunction_ = false;
    const bool confirmed = reading.function == meterFunction(target_) && !awaitingFunction_;
    if (active_) charge_.observe(reading, now, confirmed);
    if (confirmed) {
        ++measurementSequence_;
        shownSequence_ = packetSequence_;
        shownAtUs_ = extendMicrosecondClock(nowUs, (uint64_t(packetEpoch_) << 32) | now);
        selecting_ = false;
        timedOut_ = false;
        restoringFunction_ = false;
        const bool typeK = target_ == Function::Temperature;
        if (typeK && (!reading.chipHold || !temperature_.chipHold || temperature_.state == ReadingState::Waiting))
            updateTemperature();
        const auto shown = sessionReading();
        lastConfirmed_ = shown;
        if (remoteRangeState_ == RemoteRangeState::Idle && range_ == RangeState::Idle) rememberSelection();
        if (!hold_ && !shown.chipHold && shown.state == ReadingState::Number) {
            if (shown.chipRelative != statisticsPeerRelative_) {
                resetStatistics();
                statisticsPeerRelative_ = shown.chipRelative;
                relative_ = false;
            }
            observeStatistics(shown, now);
        } else if (!hold_ && !shown.chipHold) resetSettledAverage();
        else settleSamples_ = 0;
        if (holdPhase_ != MeterHoldPhase::Idle) observeHold(liveDisplay(now), now);
    } else {
        holdSize_ = 0;
        if (reading.function != Function::Other && !selecting_ && !timedOut_) select(target_, now, false);
    }
}

void Meter::setActive(bool active) {
    if (active == active_) return;
    active_ = active;
    if (!active && favoriteKey_ != Key::Count) showReading();
    if (active) {
        restoreRange_ = selectionPreference_.function == target_ && selectionPreference_.range != MeterSelection::UnknownRange;
        restoreAfterSequence_ = measurementSequence_;
    }
    charge_ = {};
    if (holdPhase_ != MeterHoldPhase::Idle) cancelHold();
}

void Meter::setHighDetail(bool enabled) {
    if (enabled == highDetail_) return;
    highDetail_ = enabled;
    ++statisticsRevision_;
    ++displayRevision_;
}

void Meter::restoreUiPreferences(const MeterPreferences &settings) {
    // Boot preferences describe the controls, never a held or in-flight reading.
    if (!settings.valid()) return;
    if (favorites_ != settings.favorites || cycles_ != settings.cycles) {
        cycles_ = settings.cycles;
        lastFavorite_ = Key::Count;
        favorites_ = settings.favorites;
        ++displayRevision_;
    }
    setProbeZero(settings.probeZero);
    setHighDetail(settings.highDetail);
    if (hideTrailingZeros_ != settings.hideTrailingZeros || largeReadout_ != settings.largeReadout || view_ != settings.view) {
        ++statisticsRevision_;
        ++displayRevision_;
    }
    hideTrailingZeros_ = settings.hideTrailingZeros;
    view_ = settings.view;
    if (holdMode_ != settings.hold) {
        holdMode_ = settings.hold;
        holdField_ = 0;
        ++holdSetupRevision_;
    }
    junctionSource_ = settings.junction;
    if (temperatureUnit_ != settings.temperatureUnit) ++displayRevision_;
    temperatureUnit_ = settings.temperatureUnit;
    typeK_ = settings.typeK;
    if (!typeK_.active && setupPage_ == SetupPage::TypeKCalibration) setupPage_ = SetupPage::Controls;
    manualJunctionDeciC_ = settings.manualJunctionDeciC;
    barScaleUnit_ = settings.barScaleUnit;
    largeReadout_ = settings.largeReadout;
    if (hybridAppearance_ != settings.hybrid || !(appearance_ == settings.appearance) ||
        !(uiColors_ == settings.uiColors)) ++displayRevision_;
    uiColors_ = settings.uiColors;
    if (!uiColors_.custom()) {
        colorRow_ = 0;
        if (setupPage_ == SetupPage::Background) setupPage_ = SetupPage::Colors;
    }
    hybridAppearance_ = settings.hybrid;
    appearance_ = settings.appearance;
}

void Meter::confirmStorageFormat() {
    if (!storageFormatOpen() || storageFormatRequested_) return;
    storageFormatIssue_ = nullptr;
    storageFormatRequested_ = true;
    ++displayRevision_;
}

void Meter::blockStorageFormat(const char *reason) {
    storageFormatIssue_ = reason;
    storageFormatRequested_ = false;
    ++displayRevision_;
}

void Meter::blockSettingsReset(const char *reason) {
    info_ = true;
    setupRow_ = unsigned(SetupItem::SettingsReset);
    setupPage_ = SetupPage::SettingsReset;
    settingsResetIssue_ = reason;
    ++displayRevision_;
}

void Meter::resetSettings(InstrumentScreen owner) {
    PowerSettings power;
    power.batteryGainPermille = powerSettings_.batteryGainPermille;
    power.batteryOffsetMv = powerSettings_.batteryOffsetMv;
    restoreDisplayPreferences(power);
    MeterPreferences ui;
    ui.probeZero = probeZero_;
    ui.typeK.probes = typeK_.probes;
    restoreUiPreferences(ui);
    restoreHoldTiming({});
    restoreLogSettings({});
    restoreRotations({});
    sessionOptions_ = {};
    serialOutput_ = false;
    idlePowerChanged_ = true;
    temperatureSettingsChanged();
    showReading();
    info_ = true;
    setupInstrument_ = owner;
    setupPage_ = SetupPage::Restarting;
    ++settingsResetRevision_;
    ++displayRevision_;
}

MeterLinkWatchdog::Action MeterLinkWatchdog::poll(uint32_t now, bool supervise, bool transmitting) {
    if (supervise && !supervised_) lastPacket_ = now;
    supervised_ = supervise;
    if (off_) {
        if (now - offAt_ < 1000) return Action::None;
        off_ = false;
        lastPacket_ = now;
        return Action::PowerOn;
    }
    const uint32_t silence = now - lastPacket_, deadline = 5000u << retries_;
    // A duplicated 9600-baud key takes just over 2 ms on the wire. A stuck
    // transmitter may delay recovery briefly but must not block it forever.
    if (!supervise || silence < deadline || (transmitting && silence - deadline < 25)) return Action::None;
    retries_ = std::min(retries_ + 1, 4u);
    offAt_ = now;
    off_ = true;
    return Action::PowerOff;
}

void Meter::resetLink(uint32_t now) {
    interruptInput();
    received_ = awaitingFunction_ = timedOut_ = false;
    selecting_ = true;
    waitingLinkPacket_ = true;
    selectedAt_ = now;
    origin_ = Function::Other;
    functionKeySent_ = 0;
    attempts_ = pendingKey_ = peerReleases_ = 0;
    range_ = RangeState::Idle;
    if (remoteRangeState_ != RemoteRangeState::Idle) remoteRangeResult_ = RangeResult::Failed;
    remoteRangeState_ = RemoteRangeState::Idle;
    restoreRange_ = selectionPreference_.function == target_ && selectionPreference_.range != MeterSelection::UnknownRange;
    restoreAfterSequence_ = measurementSequence_;
}

void Meter::cancelHold() {
    hold_ = false;
    holdBlockedFunction_ = false;
    holdPhase_ = MeterHoldPhase::Idle;
    holdSize_ = 0;
}

void Meter::freeze(const Reading &reading) {
    if (!hold_) holdBlockedFunction_ = false;
    frozen_ = reading;
    frozenSequence_ = shownSequence_;
    frozenAtUs_ = shownAtUs_;
    frozenAbsolute_ = sessionReading();
    frozenAbsolute_.estimate = reading.estimate;
    if (target_ == Function::Temperature) heldJunction_ = temperatureJunction_;
    hold_ = true;
}

bool Meter::releasePeer(uint8_t key, uint32_t now) {
    const unsigned index = key == ReleaseRelativeKey;
    if ((peerReleases_ & (1u << index)) && now - peerReleaseAt_[index] < 1800) return true;
    if (pendingKey_) return pendingKey_ == key;
    pendingKey_ = key;
    return true;
}

bool Meter::configureHold(bool enabled, uint32_t now) {
    if (!active_) return false;
    if (enabled) {
        if (hold_ && holdPhase_ == MeterHoldPhase::Idle) return true;
        const auto shown = display(now);
        if (selecting_ || shown.state != ReadingState::Number) return false;
        const bool wasHeld = hold_;
        cancelHold();
        if (wasHeld) hold_ = true;
        else freeze(shown);
    } else {
        if (packetHold(now) && !releasePeer(ReleaseHoldKey, now)) return false;
        cancelHold();
    }
    return true;
}

bool Meter::configureRelative(bool enabled, uint32_t now) {
    if (!active_) return false;
    const bool peer = live(now) && latest_.chipRelative;
    if (enabled && peer) return true;
    const bool manualHold = hold_ && holdPhase_ == MeterHoldPhase::Idle;
    if (enabled && !live(now)) return false;
    if (enabled && !relative_) {
        const auto shown = manualHold ? frozenAbsolute_ : liveDisplay(now);
        if (shown.state != ReadingState::Number) return false;
        reference_ = shown;
    }
    if (!enabled && peer && !releasePeer(ReleaseRelativeKey, now)) return false;
    if (holdPhase_ != MeterHoldPhase::Idle) cancelHold();
    relative_ = enabled;
    if (manualHold) frozen_ = applyRelative(frozenAbsolute_);
    resetStatistics();
    return true;
}

void Meter::holdKey(uint32_t now) {
    if (hold_ || holdPhase_ != MeterHoldPhase::Idle) cancelHold();
    else if (packetHold(now)) releasePeer(ReleaseHoldKey, now);
    else if (holdMode_ == MeterHoldMode::Manual) {
        const auto shown = liveDisplay(now);
        if (shown.state == ReadingState::Number) freeze(shown);
    } else startHold(now);
}

void Meter::startHold(uint32_t now) {
    cancelHold();
    holdPhase_ = holdMode_ == MeterHoldMode::Delayed ? MeterHoldPhase::Delay : MeterHoldPhase::Waiting;
    holdArmedAt_ = holdLastAt_ = now;
    holdPeerRelative_ = live(now) && latest_.chipRelative;
}

bool Meter::armHold(uint32_t now) {
    if (!active_ || selecting_ || (hold_ && holdPhase_ == MeterHoldPhase::Idle) || holdMode_ == MeterHoldMode::Manual)
        return false;
    startHold(now);
    return true;
}

void Meter::configureHoldMode(MeterHoldMode mode) {
    if (mode > MeterHoldMode::Auto || mode == holdMode_) return;
    holdMode_ = mode;
    holdField_ = 0;
    if (holdPhase_ != MeterHoldPhase::Idle) cancelHold();
    ++holdSetupRevision_;
}

bool Meter::configureHoldSetting(HoldSetting field, unsigned value) {
    if (field >= HoldSettingCount || value > UINT16_MAX) return false;
    auto next = holdTiming_;
    next.values[field] = uint16_t(value);
    if (!next.valid()) return false;
    if (value != holdTiming_.values[field]) {
        holdTiming_ = next;
        if (holdPhase_ != MeterHoldPhase::Idle) cancelHold();
        ++holdSetupRevision_;
    }
    return true;
}

uint32_t Meter::holdRemainingMs(uint32_t now) const {
    if (holdPhase_ != MeterHoldPhase::Delay) return 0;
    const uint32_t elapsed = now - holdArmedAt_, delay = uint32_t(holdTiming_.values[HoldSetting::DelaySeconds]) * 1000;
    return elapsed < delay ? delay - elapsed : 0;
}

unsigned Meter::holdSeconds(uint32_t now) const {
    return (holdRemainingMs(now) + 999) / 1000;
}

bool Meter::holdRowVisible(unsigned row) const {
    if (row == 0) return true;
    switch (row - 1) {
    case HoldSetting::DelaySeconds: return holdMode_ == MeterHoldMode::Delayed;
    case HoldSetting::StableMs:
    case HoldSetting::BandDigits:
    case HoldSetting::MinSamples: return holdMode_ == MeterHoldMode::Stable || holdMode_ == MeterHoldMode::Auto;
    case HoldSetting::RearmDigits:
    case HoldSetting::ZeroDigits: return holdMode_ == MeterHoldMode::Auto;
    default: return false;
    }
}

void Meter::editHold(Key key) {
    if (key == Key::Menu || key == Key::F4) { holdSetup_ = false; ++holdSetupRevision_; return; }
    constexpr unsigned Fields = HoldSettingCount + 1;
    if (key == Key::Left || key == Key::Right) {
        do {
            holdField_ = uint8_t((holdField_ + (key == Key::Right ? 1 : Fields - 1)) % Fields);
        } while (!holdRowVisible(holdField_));
    } else if (key == Key::Down || key == Key::Up) {
        const int direction = key == Key::Up ? 1 : -1;
        if (holdField_ == 0) holdMode_ = MeterHoldMode((int(holdMode_) + direction + 4) % 4);
        else {
            const unsigned field = holdField_ - 1;
            const auto range = MeterHoldTiming::Limits[field];
            const int value = std::clamp(holdTiming_.values[field] + direction * range.step, range.minimum, range.maximum);
            if (value == holdTiming_.values[field]) return;
            holdTiming_.values[field] = uint16_t(value);
            if (field == HoldSetting::BandDigits && holdTiming_.values[HoldSetting::RearmDigits] <= value) holdTiming_.values[HoldSetting::RearmDigits] = uint16_t(value + 1);
            if (field == HoldSetting::RearmDigits && holdTiming_.values[HoldSetting::BandDigits] >= value) holdTiming_.values[HoldSetting::BandDigits] = uint16_t(value - 1);
        }
        cancelHold();
    } else return;
    ++holdSetupRevision_;
}

void Meter::observeHold(const Reading &reading, uint32_t now) {
    if (holdPhase_ == MeterHoldPhase::Locked && holdMode_ != MeterHoldMode::Auto) return;
    if (reading.chipHold || int32_t(now - holdLastAt_) <= 0) {
        if (reading.chipHold) holdSize_ = 0;
        return;
    }
    const bool automatic = holdMode_ == MeterHoldMode::Auto;
    if (now - holdLastAt_ >= 1800) holdSize_ = 0;
    holdLastAt_ = now;
    if (reading.chipRelative != holdPeerRelative_) {
        holdPeerRelative_ = reading.chipRelative;
        holdSize_ = 0;
        if (automatic && hold_) {
            hold_ = false;
            holdPhase_ = MeterHoldPhase::Waiting;
        }
    }
    if (reading.state != ReadingState::Number) {
        holdSize_ = 0;
        if (automatic) holdPhase_ = MeterHoldPhase::Waiting;
        return;
    }
    if (reading.estimate) { holdSize_ = 0; return; }
    if (holdPhase_ == MeterHoldPhase::Delay) {
        if (holdRemainingMs(now)) return;
    } else {
        if (automatic && !relative_ && !reading.chipRelative && reading.function != Function::Temperature &&
            reading.function != Function::Resistance && reading.function != Function::Continuity &&
            reading.function != Function::Diode &&
            reading.counts >= -int(holdTiming_.values[HoldSetting::ZeroDigits]) && reading.counts <= holdTiming_.values[HoldSetting::ZeroDigits]) {
            holdPhase_ = MeterHoldPhase::Waiting;
            holdSize_ = 0;
            return;
        }
        if (holdPhase_ == MeterHoldPhase::Locked) {
            const int32_t digits = holdTiming_.values[HoldSetting::RearmDigits];
            // On the same scale, delta is already a whole number of display digits.
            if (reading.unit == frozen_.unit && reading.decimals == frozen_.decimals) {
                const int64_t delta = int64_t(reading.counts) - frozen_.counts;
                if (-digits <= delta && delta <= digits) return;
            } else {
                const int prior = resolution(frozen_), current = resolution(reading), common = std::min(prior, current);
                const int64_t a = powers[prior - common], b = powers[current - common];
                const int64_t delta = int64_t(reading.counts) * b - int64_t(frozen_.counts) * a;
                const int64_t limit = (2 * digits + 1) * std::max(a, b);
                if (-limit <= 2 * delta && 2 * delta <= limit) return;
            }
            holdPhase_ = MeterHoldPhase::Waiting;
        }
        if (reading.decimals != holdFormat_.decimals || reading.unit != holdFormat_.unit) holdSize_ = 0;
        holdFormat_ = statistic(reading);
        constexpr unsigned Capacity = sizeof holdWindow_ / sizeof *holdWindow_;
        holdWindow_[holdNext_] = {now, reading.counts};
        holdNext_ = uint8_t((holdNext_ + 1) % Capacity);
        if (holdSize_ < Capacity) ++holdSize_;
        const unsigned minimum = holdTiming_.values[HoldSetting::MinSamples];
        const auto duration = holdTiming_.values[HoldSetting::StableMs];
        const unsigned oldest = (holdNext_ + Capacity - holdSize_) % Capacity;
        if (holdSize_ < minimum || now - holdWindow_[oldest].at < duration) return;
        int32_t low = reading.counts, high = low;
        const int64_t band = holdTiming_.values[HoldSetting::BandDigits];
        bool stable = false;
        for (unsigned i = 1; i <= holdSize_; ++i) {
            const auto &point = holdWindow_[(holdNext_ + Capacity - i) % Capacity];
            low = std::min(low, point.counts);
            high = std::max(high, point.counts);
            if (int64_t(high) - low > band) break;
            if (i < minimum || now - point.at < duration) continue;
            const int64_t drift = 2 * (int64_t(reading.counts) - point.counts);
            stable = -band <= drift && drift <= band;
            break;
        }
        if (!stable) return;
    }
    freeze(reading);
    ++holdCaptures_;
    holdPhase_ = MeterHoldPhase::Locked;
    holdSize_ = 0;
}

void Meter::resetStatistics() {
    average_ = {};
    resetSettledAverage();
    trendNext_ = trendCount_ = trendExtremaCount_ = 0;
    ++statisticsRevision_;
}

void Meter::clearHistory(uint32_t now) {
    resetStatistics();
    historyClearedAt_ = now;
    showHistoryCleared_ = true;
}

void Meter::Average::add(Statistic next, int64_t value) {
    if (count == UINT32_MAX) return;
    if (!count || resolution(next) > resolution(format)) format = next;
    // The mean is stored as an integer plus a remainder over the count, avoiding a growing sum.
    const int64_t samples = ++count;
    const int64_t delta = value - mean + remainder;
    if (delta == int32_t(delta) && samples <= INT32_MAX) {
        const int32_t change = int32_t(delta), divisor = int32_t(samples);
        int32_t quotient = 0, residual = change;
        // With small changes the mean often stays between two adjacent ticks.
        if (change >= divisor || change < -divisor) {
            quotient = change / divisor;
            residual = change % divisor;
        }
        mean += int64_t(quotient) - (residual < 0);
        remainder = uint32_t(residual < 0 ? residual + divisor : residual);
    } else {
        const int64_t residual = delta % samples;
        mean += delta / samples - (residual < 0);
        remainder = uint32_t(residual < 0 ? residual + samples : residual);
    }
}

void Meter::resetSettledAverage() {
    if (settledAverage_.count) {
        settledAverage_ = {};
        ++statisticsRevision_;
    }
    settleSamples_ = 0;
}

void Meter::observeSettledAverage(Statistic format, int64_t value, int64_t quantum, int64_t offset, uint32_t now) {
    const auto magnitude = [](int64_t amount) { return amount < 0 ? -amount : amount; };
    const bool temperature = target_ == Function::Temperature;
    const bool fahrenheit = format.unit == Unit::Fahrenheit;
    if (settledAverage_.count) {
        // Temperature uses equivalent limits in every unit, independent of the unit's zero.
        const int64_t limit = temperature ? (fahrenheit ? 36 : 20) * quantum :
                              std::max(16 * quantum, magnitude(settledAverage_.mean - offset) / 20);
        if (magnitude(value - settledAverage_.mean) <= limit) {
            settledAverage_.add(format, value);
            return;
        }
        resetSettledAverage();
    }
    // Require a short window with bounded spread, including a few counts of noise near zero.
    const auto low = std::min(settleLow_, value), high = std::max(settleHigh_, value);
    if (!settleSamples_ || high - low > settleBand_) {
        settleLow_ = settleHigh_ = value;
        settleBand_ = temperature ? (fahrenheit ? 9 : 5) * quantum :
                      std::max(4 * quantum, magnitude(value - offset) / 200);
        settleSince_ = now;
        settleSamples_ = 1;
        return;
    }
    settleLow_ = low;
    settleHigh_ = high;
    constexpr unsigned MinimumSamples = 3, SettleMs = 600;
    if (settleSamples_ < MinimumSamples) ++settleSamples_;
    if (settleSamples_ == MinimumSamples && now - settleSince_ >= SettleMs)
        settledAverage_.add(format, value);
}

void Meter::observeStatistics(const Reading &reading, uint32_t now) {
    const auto format = statistic(reading);
    const int exponent = statisticsExponent(target_);
    const auto quantum = powers[resolution(format) - exponent];
    const int64_t value = int64_t(reading.counts) * quantum;
    const int64_t offset = statisticsOffset(exponent);
    observeSettledAverage(format, value, quantum, offset, now);
    if (average_.count == UINT32_MAX) {
        ++statisticsRevision_;
        return;
    }
    trendValues_[trendNext_] = value - offset;
    trendFormats_[trendNext_] = uint8_t((unsigned(reading.unit) << 3) | reading.decimals);
    if (++trendNext_ == TrendCapacity) trendNext_ = 0;
    if (trendCount_ < TrendCapacity) ++trendCount_;
    if (!average_.count || value < minimum_.value) minimum_ = {format, value};
    if (!average_.count || value > maximum_.value) maximum_ = {format, value};
    average_.add(format, value);
    ++statisticsRevision_;
}

Meter::TrendExtrema Meter::trendExtrema() const {
    if (!trendCount_) return {};
    if (trendExtremaCount_ && trendExtremaRevision_ == statisticsRevision_) return trendExtrema_;
    const bool wrapped = trendExtremaCount_ == TrendCapacity && trendCount_ == TrendCapacity;
    const bool appended = trendExtremaCount_ && statisticsRevision_ - trendExtremaRevision_ == 1 &&
                          (wrapped || trendCount_ == trendExtremaCount_ + 1);
    auto [low, high] = trendExtrema_;
    if (appended && (!wrapped || (low && high) || low == high)) {
        if (wrapped) {
            // Both extrema at index zero means the entire previous history was flat.
            if (low) --low;
            if (high) --high;
        }
        const unsigned last = trendCount_ - 1;
        const auto value = trendValue(last);
        if (value < trendValue(low)) low = last;
        if (value > trendValue(high)) high = last;
    } else {
        low = high = 0;
        const unsigned first = trendIndex(0);
        const unsigned head = std::min(trendCount_, TrendCapacity - first);
        auto minimum = trendValues_[first], maximum = minimum;
        const auto visit = [&](int64_t value, unsigned i) {
            if (value < minimum) { minimum = value; low = i; }
            if (value > maximum) { maximum = value; high = i; }
        };
        // Scan the physical runs in order, keeping the first reading for ties.
        for (unsigned i = 1; i < head; ++i) visit(trendValues_[first + i], i);
        for (unsigned i = head; i < trendCount_; ++i) visit(trendValues_[i - head], i);
    }
    trendExtrema_ = {low, high};
    trendExtremaCount_ = trendCount_;
    trendExtremaRevision_ = statisticsRevision_;
    return trendExtrema_;
}

uint64_t Meter::trendSampleStep(unsigned index) const {
    const auto tag = trendFormats_[trendIndex(index)];
    const Statistic format{0, uint8_t(tag & 7), Unit(tag >> 3)};
    return powers[resolution(format) - statisticsExponent(target_)];
}

Statistic Meter::trendLabel(unsigned index) const {
    return trendValueLabel(index, trendValue(index));
}

Statistic Meter::trendAverage(TrendExtrema extrema) const {
    if (!trendCount_) return {};
    const auto low = trendValue(extrema.low), high = trendValue(extrema.high);
    if (low == high) return trendLabel(extrema.low);
    const auto magnitude = [](int64_t value) { return value < 0 ? 0 - uint64_t(value) : uint64_t(value); };
    auto largest = std::max(magnitude(low), magnitude(high));
    const uint64_t safeSample = uint64_t(INT64_MAX) / trendCount_;
    int64_t divisor = 1;
    // Reduce only when the sum at the stored resolution could overflow.
    while (largest > safeSample) {
        largest >>= 1;
        divisor *= 2;
    }
    int64_t sum = 0;
    for (unsigned i = 0; i < trendCount_; ++i)
        sum += divisor == 1 ? trendValue(i) : trendValue(i) / divisor;
    const int64_t remainder = (sum % trendCount_) * divisor;
    const int64_t rounding = remainder < 0 ? -int64_t(trendCount_ / 2) : int64_t(trendCount_ / 2);
    const auto mean = sum / trendCount_ * divisor + (remainder + rounding) / trendCount_;
    const unsigned format = trendSampleStep(extrema.low) >= trendSampleStep(extrema.high) ? extrema.low : extrema.high;
    return trendValueLabel(format, mean);
}

Statistic Meter::trendValueLabel(unsigned index, int64_t value) const {
    const auto tag = trendFormats_[trendIndex(index)];
    Statistic format{0, uint8_t(tag & 7), Unit(tag >> 3)};
    const auto reference = statistic(reference_);
    const int exponent = statisticsExponent(target_);
    auto quantum = powers[resolution(format) - exponent];
    if (relative_ && (value > 999999 * quantum || value < -999999 * quantum) &&
        resolution(reference) > resolution(format)) {
        format = reference;
        quantum = powers[resolution(format) - exponent];
    }
    format.counts = int32_t((value + (value < 0 ? -quantum / 2 : quantum / 2)) / quantum);
    return format;
}

int64_t Meter::statisticsOffset(int exponent) const {
    return relative_ && !statisticsPeerRelative_ ?
           int64_t(reference_.counts) * powers[resolution(reference_) - exponent] : 0;
}

MeterStatisticsSnapshot Meter::statisticsSnapshot() const {
    if (!average_.count) return {};
    const int exponent = statisticsExponent(target_);
    const auto offset = statisticsOffset(exponent);
    return {minimum_.value - offset, maximum_.value - offset, average_.mean - offset, average_.count, average_.remainder,
            unsigned(-exponent), average_.format.unit, relative_ || statisticsPeerRelative_};
}

MeterStatistics Meter::statistics() const { return statistics(average_); }

MeterStatistics Meter::settledStatistics() const { return statistics(settledAverage_); }

MeterStatistics Meter::statistics(const Average &average) const {
    MeterStatistics result;
    result.count = average_.count;
    result.averageReady = average.count != 0;
    if (!result.count) return result;
    const int exponent = statisticsExponent(target_);
    const Statistic reference = statistic(reference_);
    const int64_t offset = statisticsOffset(exponent);
    const auto formatValue = [&](int64_t value, Statistic format, uint32_t remainder) {
        value -= offset;
        auto quantum = powers[resolution(format) - exponent];
        if (offset && (value > 999999 * quantum || value < -999999 * quantum) &&
            resolution(reference) > resolution(format)) {
            format = reference;
            quantum = powers[resolution(format) - exponent];
        }
        // The finest range already uses the accumulator's resolution.
        if (quantum == 1) {
            const uint64_t twiceRemainder = uint64_t(remainder) * 2;
            const bool roundUp = remainder &&
                (twiceRemainder > average.count || (twiceRemainder == average.count && value >= 0));
            format.counts = int32_t(value + roundUp);
            return format;
        }
        int64_t whole, fraction;
        if (value == int32_t(value) && quantum <= INT32_MAX) {
            whole = int32_t(value) / int32_t(quantum);
            fraction = int32_t(value) % int32_t(quantum);
        } else {
            whole = value / quantum;
            fraction = value % quantum;
        }
        if (fraction < 0) { --whole; fraction += quantum; }
        // For a coarser decimal quantum, only an exact half needs the saved remainder.
        const bool roundUp = fraction > quantum / 2 || (fraction == quantum / 2 && (remainder || whole >= 0));
        format.counts = int32_t(whole + roundUp);
        return format;
    };
    result.values[0] = offset ? formatValue(minimum_.value, minimum_.format, 0) : minimum_.format;
    result.values[1] = offset ? formatValue(maximum_.value, maximum_.format, 0) : maximum_.format;
    if (result.averageReady) result.values[2] = formatValue(average.mean, average.format, average.remainder);
    return result;
}

bool Meter::configureFunction(Function function, uint32_t now) {
    return function < Function::Other && select(function, now);
}

void Meter::restoreSelection(MeterSelection selection, uint32_t now) {
    if (selection.function == Function::Other || !selection.valid() || received_) return;
    if (selection.range >= int(meterRangeCount(selection.function)))
        selection.range = MeterSelection::UnknownRange;
    selectionPreference_ = selection;
    target_ = selection.function;
    selectedAt_ = now;
    restoringFunction_ = true;
    restoreRange_ = selection.range != MeterSelection::UnknownRange;
}

void Meter::rememberSelection() {
    if (!active_ || restoreRange_ || latest_.chipHold || latest_.chipRelative) return;
    if (selectionPreference_.function != target_) selectionPreference_ = {target_};
    if (const int index = latest_.function == target_ ? reportedRange(latest_) : -1; index >= 0)
        selectionPreference_.range = int8_t(latest_.autoRange ? MeterSelection::AutoRange : index);
}

bool Meter::select(Function function, uint32_t now, bool explicitSelection) {
    if (functionLockedByHold(now)) return false;
    if (explicitSelection) restoringFunction_ = restoreRange_ = false;
    holdSize_ = 0;
    if (function != target_ || relative_) resetStatistics();
    target_ = function;
    if (range_ == RangeState::Press) range_ = RangeState::Idle;
    if (range_ == RangeState::Down)
        rangeKey(now - rangeAt_ < RangeTapMs - RangeQualifyMs ? RangeGesture::TapRelease : RangeGesture::LateRelease, now);
    pendingKey_ = 0;
    relative_ = false;
    selecting_ = awaitingFunction_ || !live(now) || latest_.function != meterFunction(target_);
    if (target_ == Function::Temperature && !selecting_) updateTemperature();
    selectedAt_ = now;
    timedOut_ = false;
    attempts_ = 0;
    return true;
}

void Meter::selectFromPanel(Function function, uint32_t now) {
    if (!select(function, now)) {
        holdBlockedAt_ = now;
        holdBlockedFunction_ = true;
        ++displayRevision_;
    }
}

void Meter::stepFunction(int direction, uint32_t now) {
    const auto next = Function(rotations_.functions.next(unsigned(target_), direction));
    if (next != target_) selectFromPanel(next, now);
}

void Meter::showReading() {
    dimTestActive_ = false;
    favoriteKey_ = Key::Count;
    clearHistoryPending_ = false;
    if (logView_) logView_->close();
    info_ = holdSetup_ = powerSetup_ = logSetup_ = batteryTrim_ = false;
    setupPage_ = SetupPage::Menu;
    setupInstrument_ = InstrumentScreen::Meter;
    closeRotations();
}

void Meter::openSetup(InstrumentScreen owner) {
    info_ = true;
    setupPage_ = SetupPage::Menu;
    setupInstrument_ = owner;
    setupRow_ = unsigned(SetupItem::Controls);
    ++displayRevision_;
}

InstrumentScreen Meter::instrumentTool() const {
    if (!info_) return InstrumentScreen::Meter;
    switch (setupPage_) {
    case SetupPage::ComponentCodes: return InstrumentScreen::ComponentCodes;
    case SetupPage::BatteryEstimate: return InstrumentScreen::BatteryEstimate;
    case SetupPage::VoltageReference: return InstrumentScreen::VoltageReference;
    default: return InstrumentScreen::Meter;
    }
}

void Meter::openInstrumentTool(InstrumentScreen screen) {
    constexpr SetupPage Pages[]{SetupPage::ComponentCodes, SetupPage::BatteryEstimate, SetupPage::VoltageReference};
    if (unsigned(screen) < BenchInstrumentCount || screen >= InstrumentScreen::Count) return;
    showReading();
    info_ = true;
    setupPage_ = Pages[unsigned(screen) - BenchInstrumentCount];
    ++displayRevision_;
}

void Meter::restoreRotations(const InstrumentRotations &settings) {
    if (!settings.valid()) return;
    rotations_ = settings;
}

unsigned Meter::instrumentPickerCount() const {
    return 1 + instrumentCount(); // Mode Order plus each available instrument.
}

InstrumentScreen Meter::instrumentPickerChoice(unsigned row) const {
    return row && row <= instrumentCount() ? InstrumentScreen(row - 1) : InstrumentScreen::Count;
}

unsigned Meter::instrumentPickerRow(InstrumentScreen screen) const {
    return instrumentAvailable(screen) ? unsigned(screen) + 1 : 0;
}

void Meter::openInstrumentPicker(InstrumentScreen current) {
    instrumentPicker_ = rotationMenu_ = true;
    instrumentChoice_ = instrumentAvailable(current) ? current : InstrumentScreen::Count;
    ++rotationRevision_;
}

void Meter::openRotations() {
    if (rotationMenu_) return;
    rotationMenu_ = true;
    ++rotationRevision_;
}

void Meter::closeRotations() {
    if (!rotationMenu_) return;
    rotationMenu_ = instrumentPicker_ = false;
    ++rotationRevision_;
}

void Meter::rotationKey(Key key) {
    if (!rotationMenu_) return;
    if (instrumentPicker_) {
        if (key == Key::Mode || key == Key::F4) { closeRotations(); return; }
        if (key == Key::Menu && instrumentChoice_ == InstrumentScreen::Count) {
            instrumentPicker_ = false;
            editingScreens_ = true;
        } else if (key == Key::Up || key == Key::Down) {
            const int current = int(instrumentPickerRow(instrumentChoice_));
            const int next = std::clamp(current + (key == Key::Down ? 1 : -1), 0, int(instrumentPickerCount()) - 1);
            if (current == next) return;
            instrumentChoice_ = instrumentPickerChoice(unsigned(next));
        } else {
            return;
        }
        ++rotationRevision_;
        return;
    }
    if (key == Key::F4 || key == Key::Mode) { closeRotations(); return; }
    if (key == Key::F2) {
        editingScreens_ = !editingScreens_;
        ++rotationRevision_;
        return;
    }
    auto &selectedRow = editingScreens_ ? screenRotationRow_ : functionRotationRow_;
    const auto edit = [&](auto &list, const auto &defaults) {
        const auto row = selectedRow;
        const unsigned last = std::size(list.order) - 1;
        switch (key) {
        case Key::Up: if (!row) return false; --selectedRow; break;
        case Key::Down: if (row == last) return false; ++selectedRow; break;
        case Key::Left: if (!row) return false; list.move(row, --selectedRow); break;
        case Key::Right: if (row == last) return false; list.move(row, ++selectedRow); break;
        case Key::F1: return list.toggle(row);
        case Key::F3: list = defaults; selectedRow = 0; break;
        default: return false;
        }
        return true;
    };
    constexpr InstrumentRotations defaults;
    if (!editingScreens_) {
        if (edit(rotations_.functions, defaults.functions)) ++rotationRevision_;
        return;
    }
    if (key == Key::F1 && !instrumentAvailable(InstrumentScreen(rotations_.screens.order[selectedRow])))
        return;
    if (edit(rotations_.screens, defaults.screens)) {
        restoreRotations(rotations_);
        ++rotationRevision_;
    }
}

uint32_t Meter::displayRevision() const { return displayRevision_ + (logView_ ? logView_->revision() : 0); }

void Meter::editLog(Key key) {
    if (key == Key::Menu || key == Key::F4) logSetup_ = false;
    else if (key == Key::F1) logAction_ = true;
    else if (key == Key::F2 && logView_ && logState_ != MeterLogState::Recording && logState_ != MeterLogState::Starting &&
             logState_ != MeterLogState::Saving) logView_->open();
    else if (key == Key::Up || key == Key::Down)
        logField_ = uint8_t(std::clamp(int(logField_) + (key == Key::Up ? -1 : 1), 0, 2));
    else if (key == Key::Left || key == Key::Right) {
        const int step = key == Key::Left ? -1 : 1;
        const auto shift = [&](uint8_t &index, unsigned count) {
            index = uint8_t(std::clamp(int(index) + step, 0, int(count) - 1));
        };
        if (!logField_) logSettings_.event = key == Key::Right;
        else if (logField_ == 2) shift(logSettings_.durationIndex, MeterLogSettings::DurationCount);
        else if (logSettings_.event) shift(logSettings_.bandIndex, MeterLogSettings::BandCount);
        else shift(logSettings_.intervalIndex, MeterLogSettings::IntervalCount);
    } else return;
    ++displayRevision_;
}

bool Meter::configureIdlePower(IdlePowerField field, unsigned value) {
    auto &settings = powerSettings_;
    uint8_t *setting = &settings.idleDim;
    unsigned encoded = value;
    if (field == IdlePowerField::DimPercent) {
        if (value > PowerSettings::FullDim || value % PowerSettings::DimStep) return false;
    } else {
        const bool powerOff = field == IdlePowerField::OffMinutes;
        const bool sleep = field == IdlePowerField::SleepMinutes;
        const auto *choices = sleep ? PowerSettings::SleepMinutes : powerOff ? PowerSettings::OffMinutes : PowerSettings::DimSeconds;
        const auto *end = choices + (sleep ? std::size(PowerSettings::SleepMinutes) :
                                     powerOff ? std::size(PowerSettings::OffMinutes) : PowerSettings::DimDelayCount);
        const auto *match = std::find(choices, end, value);
        if (match == end) return false;
        setting = sleep ? &settings.sleepDelay : powerOff ? &settings.offDelay : &settings.dimDelay;
        encoded = unsigned(match - choices);
    }
    if (*setting != encoded) {
        *setting = uint8_t(encoded);
        idlePowerChanged_ = true;
        ++powerSetupRevision_;
    }
    return true;
}

bool Meter::configurePowerHold(unsigned milliseconds) {
    const auto *begin = std::begin(PowerHold::TimesMs), *end = std::end(PowerHold::TimesMs);
    const auto *match = std::find(begin, end, milliseconds);
    if (match == end) return false;
    const auto duration = PowerHold::Duration(match - begin);
    if (powerSettings_.powerHold != duration) {
        powerSettings_.powerHold = duration;
        ++powerSetupRevision_;
    }
    return true;
}

namespace {
const FunctionFamily *familyOf(Function mode) {
    for (const auto &family : MeterFunctionFamilies)
        for (unsigned i = 0; i < family.count; ++i)
            if (family.modes[i] == mode) return &family;
    return nullptr;
}

FavoriteCycle familyCycle(Function first) {
    if (first == Function::Capacitance)
        return {{Function::Capacitance, Function::Temperature, Function::Other, Function::Other}};
    FavoriteCycle cycle;
    const auto &family = *familyOf(first);
    unsigned start = 0;
    while (family.modes[start] != first) ++start;
    for (unsigned i = 0; i < family.count; ++i)
        cycle.modes[i] = family.modes[(start + i) % family.count];
    return cycle;
}
}

FavoriteCycle Meter::favoriteCycle(unsigned slot) const {
    return cycles_[slot].first() == Function::Other ? familyCycle(favorite(slot)) : cycles_[slot];
}

Key Meter::activeFavorite() const {
    if (target_ == Function::Other) return Key::Count;
    if (lastFavorite_ <= Key::F4 && favoriteCycle(unsigned(lastFavorite_)).index(target_) < FavoriteCycle::Limit)
        return lastFavorite_;
    for (unsigned i = 0; i < favorites_.size(); ++i)
        if (favoriteCycle(i).index(target_) < FavoriteCycle::Limit) return Key(i);
    return Key::Count;
}

const char *Meter::favoriteLabel(unsigned slot) const {
    const auto function = favorite(slot);
    return function == Function::Temperature ? temperatureKeyLabel(temperatureUnit_) : familyOf(function)->label;
}

Function Meter::favoriteTapTarget(Key key) const {
    if (activeFavorite() != key) return favorite(unsigned(key));
    const auto cycle = favoriteCycle(unsigned(key));
    unsigned position = cycle.index(target_);
    do { position = (position + 1) % FavoriteCycle::Limit; } while (cycle.modes[position] == Function::Other);
    return cycle.modes[position];
}

void Meter::editFavorite(Key key) {
    if (!favoriteHoldAvailable(key)) return;
    favoriteKey_ = key;
    editingCycle_ = favoriteCycle(unsigned(key));
    functionChoice_ = favorite(unsigned(key));
    info_ = true;
    ++displayRevision_;
}

const char *Meter::settingShortcut(Key key) const {
    if (!info_ || rotationMenu_ || favoriteKey_ != Key::Count) return nullptr;
    if (powerSetup_) {
        if (powerCategories_ || batteryTrim_) return nullptr;
        if (key == Key::F3 && powerField_ == DimByRow) return "TEST";
        if (key == Key::F1 && powerField_ != BatteryTrimRow && powerField_ != RestoreSessionRow &&
            (powerField_ != PowerSaverRow || powerSaverAvailable_)) return "DEFAULT";
        return nullptr;
    }
    if (setupPage_ == SetupPage::Colors && !holdSetup_ && !logSetup_) {
        if (key == Key::F1) return "DEFAULT";
        if (key == Key::F2) return "PREVIEW";
        return nullptr;
    }
    if (key == Key::F1 && setupPage_ == SetupPage::Controls && !holdSetup_ && !logSetup_) {
        const auto field = controlField(controlRow());
        if (field == ControlField::LargeReadout || field == ControlField::TrimZeros || field == ControlField::BarUnit ||
            (field == ControlField::Precision && !largeReadout_)) return "DEFAULT";
    }
    return nullptr;
}

void Meter::editThemeRgb(ThemeRgbColor color, bool fromList) {
    themeRgbColor_ = color;
    themeRgbList_ = fromList;
    draftBackground_ = uiColors_.rgbColor(color);
    backgroundComponent_ = 0;
    setupPage_ = SetupPage::Background;
}

void Meter::defaultSelectedSetting() {
    constexpr PowerSettings defaults;
    if (powerSetup_) {
        auto &power = powerSettings_;
        switch (powerField_) {
        case BrightnessRow: power.brightness = defaults.brightness; break;
        case DimAfterRow: configureIdlePower(IdlePowerField::DimSeconds, PowerSettings::DimSeconds[defaults.dimDelay]); return;
        case DimByRow: configureIdlePower(IdlePowerField::DimPercent, defaults.idleDim); return;
        case DisplaySleepRow: configureIdlePower(IdlePowerField::SleepMinutes, PowerSettings::SleepMinutes[defaults.sleepDelay]); return;
        case PowerOffRow: configureIdlePower(IdlePowerField::OffMinutes, PowerSettings::OffMinutes[defaults.offDelay]); return;
        case WakeOnInputRow: power.wake = defaults.wake; break;
        case BatteryDisplayRow: power.batteryPercent = defaults.batteryPercent; break;
        case BatteryColorRow: power.batteryColorByPercent = defaults.batteryColorByPercent; break;
        case LowBatteryModeRow: power.lowBatteryMode = defaults.lowBatteryMode; break;
        case PowerSaverRow: power.powerSaver = defaults.powerSaver; break;
        case OvervoltRow: power.batteryLimits.warning = defaults.batteryLimits.warning; break;
        case LowShutdownRow: power.batteryLimits.lowOff = defaults.batteryLimits.lowOff; break;
        case PowerHoldRow: power.powerHold = defaults.powerHold; break;
        case FkeyHoldRow: power.fkeyHold = defaults.fkeyHold; break;
        default: return;
        }
        ++powerSetupRevision_;
    } else if (setupPage_ == SetupPage::Colors) {
        const unsigned row = colorRow_;
        if (!row) uiColors_.theme = DefaultUiTheme;
        else if (row == ThemeAlternatingRows) powerSettings_.alternatingRows = defaults.alternatingRows;
        else if (row == ThemeScopeTintRow) powerSettings_.scopeStatusTint = defaults.scopeStatusTint;
        else if (row == ThemeBackgroundRow) uiColors_.background = UiColors::InheritedBackground;
        else if (row == ThemeAlternateRow) uiColors_.alternateRow = UiColors::InheritedBackground;
        else if (row >= ThemeFirstBadgeRow) {
            const auto role = ScopeBadgeColor(row - ThemeFirstBadgeRow);
            uiColors_.stepBadge(role, -int(uiColors_.badgeChoice(role)));
        } else {
            const auto role = UiRole(row - ThemeFirstRoleRow);
            uiColors_.step(role, -int(uiColors_.choice(role)));
            if (role <= UiRole::Channel2)
                uiColors_.setRgbOverride(ThemeRgbColor(unsigned(ThemeRgbColor::Channel1) + unsigned(role)), UiColors::InheritedBackground);
        }
        ++displayRevision_;
    } else {
        constexpr MeterPreferences defaults;
        switch (controlField(controlRow())) {
        case ControlField::LargeReadout: largeReadout_ = defaults.largeReadout; break;
        case ControlField::Precision: setHighDetail(defaults.highDetail); break;
        case ControlField::TrimZeros: hideTrailingZeros_ = defaults.hideTrailingZeros; break;
        case ControlField::BarUnit: barScaleUnit_ = defaults.barScaleUnit; break;
        default: return;
        }
        ++statisticsRevision_;
        ++displayRevision_;
    }
}

void Meter::key(Key key, uint32_t now, unsigned repeats) {
    if (usbDebugConfirm_) {
        if (key != Key::F1 && key != Key::F4) return;
        usbDebugConfirm_ = false;
        if (key == Key::F1) powerSettings_.usbController = PowerSettings::UsbController::Enabled;
        ++displayRevision_;
        return;
    }
    dimTestActive_ = false;
    if (settingShortcut(key)) {
        if (key == Key::F1) defaultSelectedSetting();
        else if (key == Key::F2) {
            setupPage_ = SetupPage::ThemePreview;
            ++displayRevision_;
        } else if (key == Key::F3) {
            dimTestAt_ = now;
            dimTestActive_ = true;
        }
        return;
    }
    if (info_ && !powerSetup_ && setupPage_ == SetupPage::ThemePreview) {
        if (key == Key::F4) {
            setupPage_ = SetupPage::Colors;
            ++displayRevision_;
        }
        return;
    }
    if (favoriteKey_ != Key::Count) {
        const unsigned count = unsigned(Function::Other);
        const unsigned index = unsigned(functionChoice_);
        if (key == Key::Up || key == Key::Down)
            functionChoice_ = Function((index + (key == Key::Down ? 1 : count - 1)) % count);
        else if (key == Key::Left) functionChoice_ = Function(index % FavoriteRows);
        else if (key == Key::Right) functionChoice_ = Function(std::min(index % FavoriteRows + FavoriteRows, count - 1));
        else if (key <= Key::F4) editingCycle_.assign(unsigned(key), functionChoice_);
        else if (key == Key::Menu) {
            const auto slot = unsigned(favoriteKey_);
            const auto first = editingCycle_.first();
            favorites_[slot] = first;
            cycles_[slot] = editingCycle_ == familyCycle(first) ? FavoriteCycle{} : editingCycle_;
            lastFavorite_ = Key::Count;
            favoriteKey_ = Key::Count;
            info_ = false;
        } else return;
        ++displayRevision_;
        return;
    }
    if (rotationMenu_) { rotationKey(key); return; }
    if (clearHistoryPending_) {
        if (key == Key::F1) clearHistory(now);
        else if (key != Key::F4 && key != Key::Mode) return;
        clearHistoryPending_ = false;
        ++displayRevision_;
        return;
    }
    if (logSetup_) {
        if (logView_ && logView_->active()) logView_->key(key);
        else editLog(key);
        return;
    }
    if (powerSetup_) {
        if (powerCategories_ && !batteryTrim_ && key != Key::F1) {
            if (key == Key::Up || key == Key::Down) {
                powerGroup_ = PowerGroup(menuSelection(key, unsigned(powerGroup_), 0, powerGroupCount()));
                powerField_ = PowerGroupStarts[unsigned(powerGroup_)];
            } else if (key == Key::Menu) {
                if (powerGroup_ == PowerGroup::Session) {
                    powerSetup_ = false;
                    setupPage_ = SetupPage::Session;
                    sessionRow_ = 0;
                    ++displayRevision_;
                } else powerCategories_ = false;
            } else if (key == Key::F4) powerSetup_ = false;
            else return;
            ++powerSetupRevision_;
            return;
        }
        if (!batteryTrim_ && powerField_ == BatteryTrimRow && key == Key::Menu)
            key = Key::F1;
        if (!batteryTrim_ && powerField_ == BatteryDisplayRow &&
            (key == Key::Menu || key == Key::Left || key == Key::Right)) {
            auto &percent = powerSettings_.batteryPercent;
            percent = key == Key::Menu ? !percent : key == Key::Left;
        } else if (!batteryTrim_ && powerField_ == BatteryColorRow &&
                   (key == Key::Menu || key == Key::Left || key == Key::Right)) {
            auto &enabled = powerSettings_.batteryColorByPercent;
            enabled = key == Key::Menu ? !enabled : key == Key::Right;
        } else if (!batteryTrim_ && (powerField_ == LowBatteryModeRow || powerField_ == PowerSaverRow) &&
                   (key == Key::Menu || key == Key::Left || key == Key::Right)) {
            if (powerField_ == PowerSaverRow && !powerSaverAvailable_) return;
            auto &enabled = powerField_ == PowerSaverRow ? powerSettings_.powerSaver : powerSettings_.lowBatteryMode;
            enabled = key == Key::Menu ? !enabled : key == Key::Right;
        } else if (!batteryTrim_ && powerField_ >= OvervoltRow && powerField_ <= LowShutdownRow &&
                   (key == Key::Menu || key == Key::Left || key == Key::Right)) {
            auto &limits = powerSettings_.batteryLimits;
            const bool low = powerField_ == LowShutdownRow;
            auto &choice = low ? limits.lowOff : limits.warning;
            const int count = low ? BatteryLimits::LowCount : BatteryLimits::HighCount;
            choice = uint8_t(key == Key::Menu ? (choice + 1) % count :
                             std::clamp(choice + (key == Key::Right ? 1 : -1), 0, count - 1));
        } else if (key == Key::F4) {
            if (batteryTrim_) { batteryTrim_ = false; powerField_ = trimParentRow_; }
            else if (powerGroup_ == PowerGroup::Buttons) powerSetup_ = false;
            else { powerCategories_ = true; powerField_ = PowerGroupStarts[unsigned(powerGroup_)]; }
        } else if (key == Key::F1 && powerGroup_ != PowerGroup::Buttons) {
            if (!batteryTrim_) trimParentRow_ = powerField_;
            batteryTrim_ = !batteryTrim_;
            powerField_ = batteryTrim_ ? 0 : trimParentRow_;
        }
        else if (key == Key::Up || key == Key::Down) {
            const unsigned group = unsigned(powerGroup_);
            const unsigned first = batteryTrim_ ? 0 : PowerGroupStarts[group];
            const unsigned end = batteryTrim_ ? 2 : PowerGroupStarts[group + 1];
            powerField_ = uint8_t(menuSelection(key, powerField_, first, end));
        }
        else if (key == Key::Left || key == Key::Right) {
            const int step = key == Key::Right ? 1 : -1;
            auto &settings = powerSettings_;
            if (batteryTrim_) {
                if (!powerField_) settings.batteryGainPermille = int16_t(std::clamp(settings.batteryGainPermille + step * 10, -100, 100));
                else settings.batteryOffsetMv = int16_t(std::clamp(settings.batteryOffsetMv + step * 10, -250, 250));
            } else switch (powerField_) {
            case BrightnessRow: settings.brightness = uint8_t(std::clamp(int(settings.brightness) + step * 5, 5, 100)); break;
            case DimAfterRow: {
                constexpr int count = PowerSettings::DimDelayCount;
                const auto delay = (int(settings.dimDelay) + count + step) % count;
                configureIdlePower(IdlePowerField::DimSeconds, PowerSettings::DimSeconds[delay]);
                return;
            }
            case DimByRow:
                configureIdlePower(IdlePowerField::DimPercent,
                    unsigned(std::clamp(int(settings.idleDim) + step * int(PowerSettings::DimStep), 0, int(PowerSettings::FullDim))));
                return;
            case DisplaySleepRow: {
                constexpr int count = std::size(PowerSettings::SleepMinutes);
                const auto delay = (int(settings.sleepDelay) + count + step) % count;
                configureIdlePower(IdlePowerField::SleepMinutes, PowerSettings::SleepMinutes[delay]);
                return;
            }
            case PowerOffRow: settings.offDelay = uint8_t((settings.offDelay + 4 + step) % 4); break;
            case WakeOnInputRow: settings.wake = PowerSettings::Wake((int(settings.wake) + 4 + step) % 4); break;
            case PowerHoldRow:
                settings.powerHold = PowerHold::Duration(std::clamp(int(settings.powerHold) - step, 0,
                                                                    int(PowerHold::Duration::Count) - 1));
                break;
            case FkeyHoldRow:
                settings.fkeyHold = uint8_t(std::clamp(int(settings.fkeyHold) + step, 0, int(PowerSettings::FkeyHoldChoices) - 1));
                break;
            }
        } else return;
        ++powerSetupRevision_;
        return;
    }
    if (holdSetup_) { editHold(key); return; }
    if (info_ && setupPage_ == SetupPage::Help) {
        if (key == Key::F4) setupPage_ = SetupPage::Menu;
        else if (key == Key::Left || key == Key::Right) {
            const int next = std::clamp(int(helpTopic_) + (key == Key::Left ? -1 : 1),
                                        0, int(std::size(help::Topics)) - 1);
            if (next == helpTopic_) return;
            helpTopic_ = uint8_t(next);
            helpFirst_ = 0;
        } else if (key == Key::Up || key == Key::Down) {
            const int last = std::max(0, int(help::Topics[helpTopic_].count) - int(help::Visible));
            const int next = std::clamp(int(helpFirst_) + (key == Key::Up ? -1 : 1), 0, last);
            if (next == helpFirst_) return;
            helpFirst_ = uint8_t(next);
        } else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::DebugConnection) {
        using Controller = PowerSettings::UsbController;
        auto &controller = powerSettings_.usbController;
        if (key == Key::F4) setupPage_ = SetupPage::Menu;
        else if (key == Key::Menu || key == Key::Left || key == Key::Right) {
            if (usbDebugSetup_) {
                if (key == Key::Left || (key == Key::Menu && controller == Controller::Enabled))
                    controller = Controller::Disabled;
                else if (controller != Controller::Enabled) usbDebugConfirm_ = true;
            } else {
                const int step = key == Key::Left ? -1 : 1;
                controller = Controller((int(controller) + int(Controller::Count) + step) % int(Controller::Count));
            }
        } else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::Session) {
        if (key == Key::F4) {
            setupPage_ = SetupPage::Menu;
            powerSetup_ = true;
            ++powerSetupRevision_;
        }
        else if (key == Key::Up || key == Key::Down)
            sessionRow_ = menuSelection(key, sessionRow_, 0, unsigned(SessionOptions::Count));
        else if (key == Key::Left) sessionOptions_.enabled &= ~(1u << sessionRow_);
        else if (key == Key::Right) sessionOptions_.enabled |= 1u << sessionRow_;
        else if (key == Key::Menu) sessionOptions_.enabled ^= 1u << sessionRow_;
        else return;
        ++displayRevision_;
        return;
    }
    if (storageFormatOpen()) {
        if (key == Key::F4) {
            setupPage_ = SetupPage::Menu;
            storageFormatRequested_ = false;
            ++displayRevision_;
        }
        return;
    }
    if (info_ && setupPage_ == SetupPage::SettingsReset) {
        if (key == Key::F4) {
            setupPage_ = SetupPage::Menu;
            ++displayRevision_;
        }
        return;
    }
    if (info_ && setupPage_ == SetupPage::TypeKCalibration) {
        if (key == Key::F4) setupPage_ = SetupPage::Controls;
        else if (key == Key::F1) {
            const int raw = typeKCandidate(now);
            if (raw == TypeKProfiles::Unset || !typeK_.active) return;
            if (!typeK_.probes[typeK_.active - 1].capture(typeKSecond_, raw, typeKReference_)) return;
            temperatureSettingsChanged();
            setupPage_ = SetupPage::Controls;
        } else if (key == Key::F2) {
            if (typeK_.probes[typeK_.active - 1].firstRaw == TypeKProfiles::Unset) return;
            selectTypeKPoint(!typeKSecond_, now);
        } else if (key == Key::F3 && typeKSecond_ && typeK_.probes[typeK_.active - 1].secondRaw != TypeKProfiles::Unset) {
            auto &probe = typeK_.probes[typeK_.active - 1];
            probe.secondRaw = probe.secondReference = TypeKProfiles::Unset;
            temperatureSettingsChanged();
            setupPage_ = SetupPage::Controls;
        } else if (key == Key::Up || key == Key::Down || key == Key::Left || key == Key::Right) {
            const int delta = key == Key::Up ? 10 : key == Key::Down ? -10 : key == Key::Right ? 1 : -1;
            typeKReference_ = int16_t(std::clamp(typeKReference_ + delta, TypeKProfiles::MinDeciC, TypeKProfiles::MaxDeciC));
        } else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::ProbeZero) {
        if (key == Key::F4) {
            setupPage_ = SetupPage::Controls;
            ++displayRevision_;
        } else if (target_ != Function::Resistance) {
            if (key == Key::F2) selectFromPanel(Function::Resistance, now);
        } else if (key == Key::F1 || key == Key::Menu) {
            const int value = probeZeroCandidate(now);
            if (value >= 0) setProbeZero(int16_t(value));
        } else if (key == Key::F3 && !relative_ && !functionLockedByHold(now))
            setProbeZero(MeterPreferences::NoProbeZero);
        return;
    }
    if (info_ && setupPage_ == SetupPage::ThemeRgb) {
        if (key == Key::F4) setupPage_ = SetupPage::Colors;
        else if (key == Key::Menu) editThemeRgb(themeRgbColor_, true);
        else if (key == Key::Up || key == Key::Down)
            themeRgbColor_ = ThemeRgbColor(menuSelection(key, unsigned(themeRgbColor_), 0, unsigned(ThemeRgbColor::Count)));
        else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::Background) {
        if (key == Key::Menu || key == Key::F3 || key == Key::F4) {
            if (key == Key::F3) {
                uiColors_.setRgbOverride(themeRgbColor_, UiColors::InheritedBackground);
                if (themeRgbColor_ == ThemeRgbColor::Channel1 || themeRgbColor_ == ThemeRgbColor::Channel2) {
                    const auto role = UiRole(unsigned(themeRgbColor_) - unsigned(ThemeRgbColor::Channel1));
                    uiColors_.step(role, -int(uiColors_.choice(role)));
                }
            }
            if (key == Key::Menu && draftBackground_ != uiColors_.rgbColor(themeRgbColor_))
                uiColors_.setRgbOverride(themeRgbColor_, draftBackground_);
            setupPage_ = themeRgbList_ ? SetupPage::ThemeRgb : SetupPage::Colors;
        } else if (key == Key::Up || key == Key::Down) {
            backgroundComponent_ = uint8_t(std::clamp(int(backgroundComponent_) + (key == Key::Up ? -1 : 1), 0, 2));
        } else if (key == Key::Left || key == Key::Right) {
            constexpr unsigned shifts[]{11, 5, 0}, masks[]{31, 63, 31};
            const auto shift = shifts[backgroundComponent_], mask = masks[backgroundComponent_];
            const int old = (draftBackground_ >> shift) & mask;
            const int step = (key == Key::Right ? 1 : -1) * (repeats >= 5 ? 4 : 1);
            const unsigned next = unsigned(std::clamp(old + step, 0, int(mask)));
            draftBackground_ = uint16_t((draftBackground_ & ~(mask << shift)) | (next << shift));
        } else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::Colors) {
        if (key == Key::F4) setupPage_ = SetupPage::Menu;
        else if (key == Key::Up || key == Key::Down) {
            const int last = uiColors_.custom() ? ThemeLastBadgeRow : ThemeScopeTintRow;
            colorRow_ = uint8_t(std::clamp(int(colorRow_) + (key == Key::Up ? -1 : 1), 0, last));
        } else if (key == Key::Left || key == Key::Right || key == Key::Menu) {
            const int step = key == Key::Left ? -1 : 1;
            if (colorRow_ == 0 && key == Key::Menu && uiColors_.custom()) {
                themeRgbColor_ = ThemeRgbColor::Background;
                setupPage_ = SetupPage::ThemeRgb;
            } else if (colorRow_ == 0) {
                auto &theme = uiColors_.theme;
                const int count = int(std::size(ThemeMenuOrder));
                const int index = int(std::find(ThemeMenuOrder, ThemeMenuOrder + count, theme) - ThemeMenuOrder);
                theme = index == count ? UiTheme::Nixie : ThemeMenuOrder[(index + count + step) % count];
            } else if (colorRow_ == ThemeAlternatingRows || colorRow_ == ThemeScopeTintRow) {
                auto &enabled = colorRow_ == ThemeAlternatingRows ? powerSettings_.alternatingRows : powerSettings_.scopeStatusTint;
                enabled = key == Key::Menu ? !enabled : key == Key::Right;
            } else if (colorRow_ == ThemeBackgroundRow || colorRow_ == ThemeAlternateRow) {
                if (key != Key::Menu) return;
                editThemeRgb(colorRow_ == ThemeAlternateRow ? ThemeRgbColor::AlternateRow : ThemeRgbColor::Background, false);
            } else if (uiColors_.custom()) {
                if (colorRow_ >= ThemeFirstBadgeRow) uiColors_.stepBadge(ScopeBadgeColor(colorRow_ - ThemeFirstBadgeRow), step);
                else {
                    const auto role = UiRole(colorRow_ - ThemeFirstRoleRow);
                    uiColors_.step(role, step);
                    if (role <= UiRole::Channel2)
                        uiColors_.setRgbOverride(ThemeRgbColor(unsigned(ThemeRgbColor::Channel1) + unsigned(role)), UiColors::InheritedBackground);
                }
            }
        } else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::Controls) {
        if (key == Key::F4) setupPage_ = SetupPage::Menu;
        else if (key == Key::Up || key == Key::Down)
            controlRow_ = uint8_t(menuSelection(key, controlRow(), 0, controlCount()));
        else if (key == Key::Left || key == Key::Right || key == Key::Menu) {
            const auto field = controlField(controlRow());
            if ((field == ControlField::ClearHistory || field == ControlField::ProbeZero ||
                 field == ControlField::Calibrate) && key != Key::Menu) return;
            editControl(field, key == Key::Left ? -1 : 1, now);
        }
        else if (key == Key::Hold) holdKey(now);
        else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::ComponentCodes) {
        if (key == Key::F4) showReading();
        else componentCodes_.key(key);
        ++displayRevision_;
        return;
    }
    if (voltageToolOpen()) {
        const bool soc = setupPage_ == SetupPage::BatteryEstimate;
        auto &row = soc ? batteryEstimate_.row : voltageReference_.row;
        const auto function = soc ? Function::Dc : voltageReference_.function();
        if (key == Key::F4) showReading();
        else if (key == Key::Menu) selectFromPanel(function, now);
        else if (key == Key::Up || key == Key::Down) row = uint8_t(menuSelection(key, row, 0, soc ? 2 : 3));
        else if (key == Key::Left || key == Key::Right) {
            const int step = key == Key::Right ? 1 : -1;
            if (soc) {
                if (row == 0) batteryEstimate_.type = BatteryEstimate::Type(std::clamp(
                    int(batteryEstimate_.type) + step, 0, int(BatteryEstimate::Type::Count) - 1));
                else if (batteryEstimate_.type != BatteryEstimate::Type::Alkaline9V)
                    batteryEstimate_.cells = uint8_t(std::clamp(int(batteryEstimate_.cells) + step, 0, 24));
            } else if (row == 0) {
                voltageReference_.ac = step > 0;
                voltageReference_.reference = 0;
            } else if (row == 1) {
                voltageReference_.reference = uint8_t(std::clamp(int(voltageReference_.reference) + step, 0,
                                                                int(voltageReference_.count())));
            } else voltageReference_.margin = uint8_t(std::clamp(int(voltageReference_.margin) + step, 1, 20));
        } else return;
        ++displayRevision_;
        return;
    }
    if (info_ && setupPage_ == SetupPage::Menu) {
        const auto item = SetupItem(setupRow_);
        const auto parent = setupParent(item);
        if (setupToggle(item) && (key == Key::Left || key == Key::Right)) {
            if (item == SetupItem::Serial) serialOutput_ = key == Key::Right;
            ++displayRevision_;
            return;
        }
        if (key == Key::Up || key == Key::Down) {
            const auto list = setupList(parent);
            const auto next = unsigned(list.item(menuSelection(key, list.index(item), 0, list.size())));
            if (next != setupRow_) {
                setupRow_ = uint8_t(next);
                ++displayRevision_;
            }
            return;
        }
        if (key == Key::F4) {
            if (parent == SetupItem::Count) info_ = false;
            else setupRow_ = unsigned(parent);
            ++displayRevision_;
            return;
        }
        if (key == Key::Menu) {
            switch (item) {
            case SetupItem::FilesOutput:
            case SetupItem::Misc:
                setupRow_ = unsigned(setupList(item).first);
                break;
            case SetupItem::Power:
                powerSetup_ = powerCategories_ = true;
                powerGroup_ = PowerGroup::DisplayIdle;
                powerField_ = 0;
                break;
            case SetupItem::Buttons:
                powerSetup_ = true;
                powerCategories_ = false;
                powerGroup_ = PowerGroup::Buttons;
                powerField_ = PowerHoldRow;
                break;
            case SetupItem::Hold: holdSetup_ = true; holdField_ = 0; break;
            case SetupItem::Log: logSetup_ = true; break;
            case SetupItem::Serial: serialOutput_ = !serialOutput_; break;
            case SetupItem::Colors: setupPage_ = SetupPage::Colors; colorRow_ = 0; break;
            case SetupItem::Controls: setupPage_ = SetupPage::Controls; controlRow_ = 0; break;
            case SetupItem::ScreenCaps: screenCapsRequested_ = true; break;
            case SetupItem::FormatStorage:
                setupPage_ = SetupPage::StorageFormat;
                storageFormatIssue_ = nullptr;
                storageFormatRequested_ = false;
                break;
            case SetupItem::Help:
                helpTopic_ = helpFirst_ = 0;
                setupPage_ = SetupPage::Help;
                break;
            case SetupItem::SettingsReset:
                setupPage_ = SetupPage::SettingsReset;
                settingsResetIssue_ = nullptr;
                break;
            case SetupItem::DebugConnection:
                if (usbControllerSetup_) setupPage_ = SetupPage::DebugConnection;
                break;
            case SetupItem::Count: break;
            }
            ++displayRevision_;
        } else if (key == Key::Hold) holdKey(now);
        else if (key == Key::Power && view_ == MeterView::Bar)
            editControl(ControlField::BarUnit, 1, now);
        return;
    }
    if (key <= Key::F4) {
        const auto next = favoriteTapTarget(key);
        if (next != target_) selectFromPanel(next, now);
        if (target_ == next && lastFavorite_ != key) {
            lastFavorite_ = key;
            ++displayRevision_;
        }
        return;
    }
    switch (key) {
    case Key::Menu:
        openSetup(InstrumentScreen::Meter);
        break;
    case Key::Up:
    case Key::Down: {
        const bool detail = highDetail();
        const unsigned count = unsigned(MeterView::Count);
        view_ = MeterView((unsigned(view_) + (key == Key::Down ? 1 : count - 1)) % count);
        if (detail != highDetail()) ++statisticsRevision_;
        ++displayRevision_;
        break;
    }
    case Key::Left: stepFunction(-1, now); break;
    case Key::Mode:
    case Key::Right: stepFunction(1, now); break;
    case Key::Hold: holdKey(now); break;
    case Key::Power:
        if (holdPhase_ != MeterHoldPhase::Idle && (relative_ || !hold_)) {
            holdSize_ = 0;
            if (hold_) { hold_ = false; holdPhase_ = MeterHoldPhase::Waiting; }
        }
        if (relative_) {
            relative_ = false;
            resetStatistics();
        }
        else if (live(now) && !selecting_ && latest_.chipRelative) releasePeer(ReleaseRelativeKey, now);
        else if (!hold_ && !latest_.chipHold) {
            const auto shown = display(now);
            if (shown.state == ReadingState::Number) {
                reference_ = shown;
                relative_ = true;
                resetStatistics();
            }
        }
        break;
    default: break;
    }
}

int Meter::rangeIndex(uint32_t now) const {
    return live(now) && !selecting_ && latest_.function == target_ ? reportedRange(latest_) : -1;
}

bool Meter::requestRemoteRange(int target, uint32_t now, bool panelStep) {
    if (!active_ || hold_ || holdSetup_ || relative_ || latest_.chipHold || latest_.chipRelative ||
        range_ != RangeState::Idle || remoteRangeState_ != RemoteRangeState::Idle || rangeIndex(now) < 0) return false;
    restoreRange_ = false;
    const bool automatic = target == AutomaticRange;
    if ((automatic && latest_.autoRange) ||
        (!automatic && !latest_.autoRange && (target == AnyManualRange || target == rangeIndex(now)))) {
        remoteRangeResult_ = RangeResult::Complete;
        rememberSelection();
        return true;
    }
    holdSize_ = 0;
    remoteRangeFunction_ = target_;
    remoteRangeGoal_ = target;
    remoteRangeAttempts_ = 0;
    remoteRangeStarted_ = now;
    panelRangeStep_ = panelStep;
    remoteRangeState_ = RemoteRangeState::Press;
    remoteRangeResult_ = RangeResult::Busy;
    return true;
}

bool Meter::configureRange(unsigned index, uint32_t now) {
    return index < meterRangeCount(target_) && requestRemoteRange(int(index), now);
}

bool Meter::configureAutorange(bool automatic, uint32_t now) {
    return requestRemoteRange(automatic ? AutomaticRange : AnyManualRange, now);
}

bool Meter::serviceRemoteRange(uint32_t now, bool (*send)(uint8_t)) {
    if (remoteRangeState_ == RemoteRangeState::Idle) return false;
    const auto finish = [&](RangeResult result) {
        remoteRangeResult_ = result;
        remoteRangeState_ = RemoteRangeState::Idle;
        if (result == RangeResult::Complete) rememberSelection();
        return true;
    };
    constexpr uint32_t Deadline = 6000, Settle = 400, StepDeadline = 1500, FirstDeadline = 2500;
    constexpr uint32_t AutoGap = RangeHoldMs - RangeQualifyMs, TxGrace = 200;
    const bool cancelled = !active_ || target_ != remoteRangeFunction_ || relative_ || hold_ || latest_.chipHold ||
                           latest_.chipRelative || now - remoteRangeStarted_ >= Deadline;
    const bool automatic = remoteRangeGoal_ == AutomaticRange;
    if (remoteRangeState_ == RemoteRangeState::Release) {
        // A transmitted press owns its release even if the requested function changed.
        const uint32_t gap = automatic && !cancelled ? AutoGap : RangeTapGapMs;
        const auto elapsed = now - remoteRangePress_;
        if (elapsed < gap) return true;
        if (!send(automatic && !cancelled ? 0x22 : 0x21)) {
            if (elapsed < gap + TxGrace) return true;
            return finish(RangeResult::Failed);
        }
        if (cancelled) return finish(RangeResult::Failed);
        remoteRangeState_ = RemoteRangeState::Confirm;
        if (automatic) {
            remoteRangePress_ = now;
            remoteRangeSequence_ = measurementSequence_;
        }
        return true;
    }
    if (cancelled || (live(now) && latest_.function != Function::Other && latest_.function != remoteRangeFunction_))
        return finish(RangeResult::Failed);
    const int current = rangeIndex(now);
    if (remoteRangeState_ == RemoteRangeState::Confirm) {
        const auto elapsed = now - remoteRangePress_;
        const bool fresh = current >= 0 && measurementSequence_ != remoteRangeSequence_ &&
                           int32_t(receivedAt_ - remoteRangePress_) > 0;
        // The AUTO flag or an expected manual successor is enough to confirm a released stroke.
        const bool acknowledged = automatic ? latest_.autoRange : !latest_.autoRange &&
            (remoteRangeWasAuto_ || current == (remoteRangeBefore_ + 1) % int(meterRangeCount(remoteRangeFunction_)));
        const bool confirmed = fresh && (acknowledged || elapsed >= Settle);
        if (confirmed && (automatic ? latest_.autoRange :
                      !latest_.autoRange && (remoteRangeGoal_ == AnyManualRange || current == remoteRangeGoal_)))
            return finish(RangeResult::Complete);
        if (confirmed && !automatic && !latest_.autoRange && (remoteRangeWasAuto_ || current != remoteRangeBefore_))
            remoteRangeState_ = RemoteRangeState::Press;
        else return elapsed >= (automatic || remoteRangeWasAuto_ ? FirstDeadline : StepDeadline) ?
            finish(RangeResult::Failed) : true;
    }
    if (remoteRangeAttempts_ >= meterRangeCount(remoteRangeFunction_)) return finish(RangeResult::Failed);
    if (current >= 0 && send(0x20)) {
        ++remoteRangeAttempts_;
        remoteRangeBefore_ = current;
        remoteRangeWasAuto_ = latest_.autoRange;
        remoteRangePress_ = now;
        remoteRangeSequence_ = measurementSequence_;
        remoteRangeState_ = RemoteRangeState::Release;
    }
    return true;
}

void Meter::rangeKey(RangeGesture gesture, uint32_t now) {
    if (gesture == RangeGesture::Press) {
        if (clearHistoryPending_ || holdSetup_ || range_ != RangeState::Idle ||
            remoteRangeState_ != RemoteRangeState::Idle || !hasRanges(target_) || !live(now) ||
            selecting_ || latest_.function != target_) return;
        holdSize_ = 0;
        restoreRange_ = false;
        range_ = RangeState::Press;
    } else if (range_ == RangeState::Down) {
        if (gesture == RangeGesture::TapRelease) range_ = RangeState::Release;
        else if (gesture == RangeGesture::Hold) range_ = RangeState::Auto;
        else range_ = RangeState::Idle;
    } else if (range_ == RangeState::Press && gesture != RangeGesture::Hold) {
        range_ = RangeState::Idle; // No release byte is owed until the down byte went out.
    } else return;
    rangeAt_ = now;
}

void Meter::serviceRange(uint32_t now, bool (*send)(uint8_t)) {
    constexpr uint32_t TransferTimeout = 200, AbandonedPress = 2500;
    // The 20 starts at key-down, so its hold interval runs alongside the physical two-second gesture.
    // Preserve the meter's short gap even if a busy UART delayed the start of a tap.
    constexpr uint32_t AutoGap = RangeHoldMs - RangeQualifyMs;
    if (now - rangeAt_ >= (range_ == RangeState::Down ? AbandonedPress : TransferTimeout)) {
        range_ = RangeState::Idle;
        return;
    }
    switch (range_) {
    case RangeState::Press:
        if (send(0x20)) {
            range_ = RangeState::Down;
            rangeSentAt_ = now;
        }
        break;
    case RangeState::Release:
        if (now - rangeSentAt_ >= RangeTapGapMs && send(0x21)) range_ = RangeState::Idle;
        break;
    case RangeState::Auto:
        if (now - rangeSentAt_ >= AutoGap && send(0x22)) range_ = RangeState::Idle;
        break;
    default: break;
    }
}

void Meter::service(uint32_t now, bool (*send)(uint8_t)) {
    if (showHistoryCleared_ && !historyCleared(now)) showHistoryCleared_ = false;
    constexpr uint32_t Deadline = 6500, KeySettle = 900;
    // During startup a key sent as the meter chip comes up can be ignored.
    // Retry only after a fresh, settled report still shows the original function.
    const bool retryRestore = awaitingFunction_ && restoringFunction_ && live(now) && !latest_.chipHold &&
        latest_.state != ReadingState::Waiting && latest_.function == origin_ && origin_ != meterFunction(target_) &&
        int32_t(receivedAt_ - sentAt_) >= int32_t(KeySettle);
    if (awaitingFunction_ && (retryRestore || now - sentAt_ >= Deadline)) {
        awaitingFunction_ = false;
        if (live(now) && latest_.function == meterFunction(target_)) {
            selecting_ = false;
            timedOut_ = false;
            restoringFunction_ = false;
            if (target_ == Function::Temperature) updateTemperature();
        }
    }
    if (restoreRange_ && active_ && !selecting_ && !timedOut_ && measurementSequence_ != restoreAfterSequence_) {
        static_assert(MeterSelection::AutoRange == AutomaticRange);
        requestRemoteRange(selectionPreference_.range, now, true);
    }
    if (serviceRemoteRange(now, send)) return;
    if (range_ != RangeState::Idle) {
        serviceRange(now, send);
        return;
    }
    if (pendingKey_) {
        if (!live(now)) pendingKey_ = 0;
        else if (send(pendingKey_)) {
            const unsigned index = pendingKey_ == ReleaseRelativeKey;
            peerReleases_ |= 1u << index;
            peerReleaseAt_[index] = now;
            pendingKey_ = 0;
        }
        return;
    }
    if (!selecting_ || waitingLinkPacket_) return;
    if (now - selectedAt_ >= Deadline) {
        restoringFunction_ = false;
        selecting_ = false;
        timedOut_ = true;
        return;
    }
    // A HOLD packet may have arrived since the function was queued.
    if (!live(now) || latest_.chipHold || latest_.function == Function::Other || awaitingFunction_) return;
    const auto key = functionKey(meterFunction(target_));
    if (functionKeySent_ && now - sentAt_ < KeySettle) {
        // A confirmed function in the old key's group allows a different key.
        // Keep spacing for repeated toggles and reports that could be intermediate.
        if (key == functionKeySent_ || latest_.function == origin_ || latest_.state == ReadingState::Waiting ||
            int32_t(receivedAt_ - sentAt_) <= 0 || functionKey(latest_.function) != functionKeySent_) return;
    }
    if (attempts_ < 6 && send(key)) {
        origin_ = latest_.function;
        functionKeySent_ = key;
        sentAt_ = now;
        awaitingFunction_ = true;
        ++attempts_;
    }
}

Reading Meter::display(uint32_t now) const {
    return hold_ ? frozen_ : liveDisplay(now);
}

MeterResult Meter::result(uint32_t now) const {
    using Status = MeterResult::Status;
    MeterResult snapshot;
    snapshot.sequence = displayedSequence();
    snapshot.timestampUs = hold_ ? frozenAtUs_ : shownAtUs_;
    if (!packetSequence_ && !packetEpoch_) return snapshot;
    const bool fresh = live(now);
    snapshot.reading = fresh || hold_ ? display(now) : lastConfirmed_;
    if (fresh && selecting_ && !hold_) snapshot.reading.function = Function::Other;
    snapshot.range = reportedRange(snapshot.reading);
    if (!fresh) snapshot.status = Status::Stale;
    else if (snapshot.reading.state == ReadingState::Overload) snapshot.status = Status::Overload;
    else if (snapshot.reading.state == ReadingState::Number) snapshot.status = Status::Ok;
    else snapshot.status = Status::NoReading;
    return snapshot;
}

int Meter::probeZeroCandidate(uint32_t now) const {
    if (target_ != Function::Resistance || selecting_ || !live(now) || relative_ ||
        functionLockedByHold(now) || holdPhase_ != MeterHoldPhase::Idle || panelRangePending() ||
        latest_.function != target_ || latest_.state != ReadingState::Number || latest_.estimate ||
        latest_.chipRelative || latest_.unit != Unit::Ohm || latest_.decimals != 2 ||
        latest_.counts < 0 || latest_.counts > MeterPreferences::MaxProbeZero)
        return MeterPreferences::NoProbeZero;
    return int(latest_.counts);
}

void Meter::setProbeZero(int16_t value) {
    if (probeZero_ == value) return;
    probeZero_ = value;
    if (target_ == Function::Resistance) {
        resetStatistics();
        if (!selecting_ && latest_.function == target_) lastConfirmed_ = sessionReading();
    }
    ++displayRevision_;
}

Reading Meter::sessionReading() const {
    if (target_ == Function::Temperature && latest_.function == Function::MillivoltsDc && !selecting_)
        return temperature_;
    auto reading = latest_;
    if (probeZero_ > 0 && reading.function == Function::Resistance && reading.state == ReadingState::Number &&
        !reading.chipRelative && reading.unit >= Unit::Ohm && reading.unit <= Unit::Megaohm && reading.decimals <= 4) {
        const int shift = resolution(reading) + 2;
        const auto correction = shift < 0 ? probeZero_ * powers[-shift] :
                                (probeZero_ + powers[shift] / 2) / powers[shift];
        reading.counts -= int32_t(correction);
    }
    return reading;
}

Reading Meter::liveDisplay(uint32_t now) const {
    Reading reading;
    reading.function = target_;
    if (target_ == Function::Temperature) {
        reading.unit = temperatureReadingUnit(temperatureUnit_);
        reading.decimals = 1;
    }
    if (!live(now) || selecting_ || latest_.function != meterFunction(target_)) return reading;
    reading = sessionReading();
    if (rangeStepping() && reading.state == ReadingState::Number) reading.estimate = true;
    return applyRelative(reading);
}

Reading Meter::applyRelative(Reading reading) const {
    if (relative_ && !reading.chipRelative && reading.state == ReadingState::Number) {
        const int shift = resolution(reading) - resolution(reference_);
        int64_t relativeCounts = int64_t(reading.counts) - reference_.counts;
        if (shift < 0) {
            relativeCounts = reading.counts - int64_t(reference_.counts) * powers[-shift];
        } else if (shift > 0) {
            const int64_t units = powers[shift];
            const int64_t delta = int64_t(reading.counts) * units - reference_.counts;
            relativeCounts = (delta + (delta < 0 ? -units / 2 : units / 2)) / units;
        }
        if (relativeCounts < -99999 || relativeCounts > 99999) {
            reading.state = ReadingState::Overload;
            reading.negativeOverload = relativeCounts < 0;
        }
        else reading.counts = int32_t(relativeCounts);
    }
    return reading;
}

MeterDial meterDial(const Reading &reading) {
    MeterDial dial;
    dial.unit = reading.unit;
    dial.decimals = std::min<uint8_t>(reading.decimals, 4);
    dial.scaleKnown = reading.state != ReadingState::Waiting;
    const bool overload = reading.state == ReadingState::Overload;
    const auto magnitude = reading.counts < 0 ? -int64_t(reading.counts) : int64_t(reading.counts);
    int64_t position = magnitude;
    switch (reading.function) {
    case Function::Temperature: {
        constexpr int Bounds[] = {0, 1000, 3000, 6000, 10000, 15000, 20000, 25000, 30000};
        const auto *at = std::lower_bound(Bounds + 1, Bounds + 9, magnitude);
        const auto *end = std::min(at, Bounds + 8);
        const bool negative = overload ? reading.negativeOverload : reading.counts < 0;
        dial.low = negative ? -*end : end[-1];
        dial.high = negative ? -end[-1] : *end;
        dial.decimals = 1;
        dial.divisions = uint8_t(*end <= 1000 ? 5 : *end <= 3000 ? 4 : *end <= 6000 ? 3 :
                                 *end <= 10000 ? 4 : 5);
        position = int64_t(reading.counts) - dial.low;
        break;
    }
    case Function::Diode: {
        const int exponent = resolution(reading) + 3;
        if (exponent >= 0) position *= powers[exponent];
        else position = (position + powers[-exponent] / 2) / powers[-exponent];
        dial.high = 3300;
        dial.unit = Unit::Volt;
        dial.decimals = 3;
        dial.divisions = 3;
        break;
    }
    case Function::Capacitance: dial.high = 10000; break;
    case Function::CurrentDc:
    case Function::CurrentAc:
        if (reading.unit == Unit::Amp && dial.decimals == 3) dial.high = 10000;
        break;
    case Function::Resistance:
    case Function::Dc:
    case Function::Ac:
        if (const int range = reportedRange(reading); range >= 0) {
            const auto &scales = WakeFullScales;
            dial.high = int32_t(scales[unsigned(reading.function)][unsigned(range)]);
            if (reading.function == Function::Resistance) dial.decimals = ohmRanges[range].decimals;
        }
        break;
    default: break;
    }
    const int span = dial.high - dial.low;
    if (overload) dial.mark = reading.function == Function::Temperature && reading.negativeOverload ? 0 : MeterDial::Steps;
    else if (reading.state == ReadingState::Number) {
        // Clip to the selected dial span before narrowing.
        const int clipped = int(std::clamp<int64_t>(position, 0, span));
        dial.mark = (clipped * MeterDial::Steps + span / 2) / span;
    }
    return dial;
}

const char *functionName(Function function) {
    constexpr const char *names[] = {"DC VOLTAGE", "AC VOLTAGE", "RESISTANCE", "CONTINUITY", "DIODE", "CAPACITANCE",
                                     "DC mV", "AC mV", "DC CURRENT", "AC CURRENT", "DC mA", "AC mA", "TEMP - TYPE K", ""};
    return names[unsigned(function)];
}

int meterUnitExponent(Unit unit) { return unitPowers[unsigned(unit)]; }

static Statistic engineeringDisplayValue(Function function, Statistic value, bool highDetail) {
    const bool volts = (function == Function::Dc || function == Function::Ac) && value.unit == Unit::Volt;
    const bool amps = (function == Function::CurrentDc || function == Function::CurrentAc) && value.unit == Unit::Amp;
    if (!highDetail && (volts || amps) && (value.decimals == 3 || value.decimals == 4)) {
        const unsigned divisor = value.decimals == 3 ? 10 : 100;
        const auto magnitude = uint32_t(value.counts < 0 ? -int64_t(value.counts) : value.counts);
        const auto rounded = int32_t((magnitude + divisor / 2) / divisor);
        return {value.counts < 0 ? -rounded : rounded, 2, value.unit};
    }
    const bool resistance = function == Function::Resistance && value.unit >= Unit::Ohm && value.unit <= Unit::Megaohm;
    const bool capacitance = function == Function::Capacitance && value.unit >= Unit::Farad && value.unit <= Unit::Nanofarad;
    if (!resistance && !capacitance) return value;
    constexpr uint32_t Limit = 100000;
    const auto magnitude = uint32_t(value.counts < 0 ? -int64_t(value.counts) : value.counts);
    if (magnitude >= Limit || value.decimals > 4) return value;
    const int quantum = resolution(value);
    const int leading = quantum + (magnitude >= 10000 ? 4 : magnitude >= 1000 ? 3 :
                                   magnitude >= 100 ? 2 : magnitude >= 10 ? 1 : 0);
    // Zero uses the unit of one quantum. Capacitance tops out at microfarads on the display.
    const int base = resistance ? 0 : -12;
    const unsigned step = leading >= base + 6 ? 2 : leading >= base + 3 ? 1 : 0;
    constexpr Unit Ohms[] = {Unit::Ohm, Unit::Kiloohm, Unit::Megaohm};
    constexpr Unit Farads[] = {Unit::Picofarad, Unit::Nanofarad, Unit::Microfarad};
    const int shift = quantum - (base + int(step) * 3);
    if (shift > 0 && magnitude) {
        if (shift > 4 || magnitude >= Limit / uint32_t(powers[shift])) return value;
        value.counts *= int32_t(powers[shift]);
    }
    value.decimals = uint8_t(std::max(-shift, 0));
    value.unit = resistance ? Ohms[step] : Farads[step];
    return value;
}

Statistic meterDisplayValue(Function function, Statistic value, bool highDetail, bool hideTrailingZeros) {
    value = engineeringDisplayValue(function, value, highDetail);
    if (hideTrailingZeros) {
        while (value.decimals && value.counts % 10 == 0) {
            value.counts /= 10;
            --value.decimals;
        }
    }
    return value;
}

bool hasRanges(Function function) {
    return function != Function::Continuity && function != Function::Diode && function != Function::Temperature &&
           function != Function::Other;
}

unsigned meterRangeCount(Function fn) { return rangeCount(fn); }


Statistic meterRangeFullScale(Function fn, unsigned i) { return rangeFullScale(fn, i); }

int meterReportedRange(const Reading &reading) {
    const int reported = reportedRange(reading);
    if (reported >= 0 || reading.state != ReadingState::Overload) return reported;

    // OL can omit the decimal point. Some unit prefixes still identify a single range.
    int only = -1;
    for (unsigned i = 0; i < rangeCount(reading.function); ++i) {
        if (packetScale(reading.function, i).unit != reading.unit) continue;
        if (only >= 0) return -1;
        only = int(i);
    }
    return only;
}

Statistic meterRangePacketScale(Function fn, unsigned i) {
    return i < rangeCount(fn) ? packetScale(fn, i) : Statistic{};
}

const char *nominalRange(const Reading &reading) {
    // Match the packet's unit and decimal position to the model's specification.
    if (reading.state != ReadingState::Number || reading.decimals > 4) return "";
    constexpr const char *volts[] = {"", "", "250 V", "25 V", "2.5 V"};
    constexpr const char *millivolts[] = {"", "", "250 mV", "25 mV", ""};
    constexpr const char *milliamps[] = {"", "", "250 mA", "25 mA", ""};
    constexpr const char *nanofarads[] = {"", "999.9 nF", "99.99 nF", "9.999 nF", ""};
    constexpr const char *microfarads[] = {"", "999.9 uF", "99.99 uF", "9.999 uF", ""};
    const auto decimals = reading.decimals;
    switch (reading.unit) {
    case Unit::Volt:
        if (!hasRanges(reading.function)) return "";
        if (decimals == 1) return reading.function == Function::Ac ? "750 V" : "1000 V";
        return volts[decimals];
    case Unit::Millivolt: return hasRanges(reading.function) ? millivolts[decimals] : "";
    case Unit::Amp: return decimals == 4 ? "2.5 A" : decimals == 3 ? "10 A" : "";
    case Unit::Milliamp: return milliamps[decimals];
    case Unit::Nanofarad: return nanofarads[decimals];
    case Unit::Microfarad: return microfarads[decimals];
    case Unit::Millifarad: return decimals == 3 ? "9.999 mF" : decimals == 2 ? "99.99 mF" : "";
    case Unit::Ohm:
    case Unit::Kiloohm:
    case Unit::Megaohm:
        if (reading.function == Function::Resistance)
            if (const int range = reportedRange(reading); range >= 0) return ohmRanges[range].label;
        break;
    default: break;
    }
    return "";
}

void MeterSerialFeed::push(const Reading &reading, uint32_t at) {
    reading_ = reading;
    receivedAt_ = at;
    pending_ = true;
}

unsigned MeterSerialFeed::take(uint32_t now, char (&line)[Capacity]) {
    constexpr uint32_t Interval = 333, Stale = 1800;
    if (!pending_ || (sent_ && now - sentAt_ < Interval)) return 0;
    pending_ = false;
    if (now - receivedAt_ >= Stale || reading_.state == ReadingState::Waiting || reading_.decimals > 4) return 0;

    const char *kind;
    switch (reading_.function) {
    case Function::Dc: case Function::Ac:
    case Function::MillivoltsDc: case Function::MillivoltsAc: kind = "Voltage"; break;
    case Function::CurrentDc: case Function::CurrentAc:
    case Function::MilliampsDc: case Function::MilliampsAc: kind = "Electricity"; break;
    case Function::Resistance: kind = "Resistance"; break;
    case Function::Continuity: kind = "beep"; break;
    case Function::Diode: kind = "Diode"; break;
    case Function::Capacitance: kind = "Cap"; break;
    default: return 0;
    }
    constexpr const char *units[] = {"V", "mV", "OM", "KOM", "MOM", "A", "mA", "uA",
                                     "F", "mF", "uF", "nF", "uV"};
    static_assert(unsigned(Unit::Celsius) == sizeof units / sizeof *units);
    if (unsigned(reading_.unit) >= sizeof units / sizeof *units) return 0;
    char digits[14];
    reading_.estimate = false;
    numberText(reading_, digits);
    unsigned pos = 0;
    const auto append = [&](const char *text) {
        while (*text) line[pos++] = *text++;
    };
    append(kind);
    append(":");
    append(digits);
    append(" ");
    append(units[unsigned(reading_.unit)]);
    append("\r\n");
    line[pos] = 0;
    sentAt_ = now;
    sent_ = true;
    return pos;
}

namespace {
uint32_t numberMagnitude(const Reading &reading) {
    return reading.counts < 0 ? uint32_t(-int64_t(reading.counts)) : uint32_t(reading.counts);
}

void roundEstimate(uint32_t &value, unsigned &decimals) {
    uint32_t step = 1;
    for (uint32_t digits = value; digits >= 100; digits /= 10) step *= 10;
    value = (value + step / 2) / step * step;
    while (decimals && value % 10 == 0) {
        value /= 10;
        --decimals;
    }
}

struct DigitPairs {
    char digits[100][2]{};
    constexpr DigitPairs() {
        for (unsigned i = 0; i < 100; ++i) {
            digits[i][0] = char('0' + i / 10);
            digits[i][1] = char('0' + i % 10);
        }
    }
};
constexpr DigitPairs Pairs;
}

// Visual low-resistance guide only. The continuity packet does not report buzzer state.
bool lowContinuityResistance(const Reading &reading, bool relative) {
    if (reading.function != Function::Continuity || reading.state != ReadingState::Number ||
        reading.estimate || relative || reading.chipRelative || reading.decimals > 4 ||
        (reading.unit != Unit::Ohm && reading.unit != Unit::Kiloohm && reading.unit != Unit::Megaohm))
        return false;
    const int shift = 1 - resolution(reading); // 10 ohms
    return shift >= 0 && reading.counts > -powers[shift] && reading.counts < powers[shift];
}

bool possibleShort(const Reading &reading, bool relative) {
    if (reading.state != ReadingState::Number || reading.estimate || relative || reading.chipRelative ||
        reading.decimals > 4) return false;
    int thresholdExponent;
    if (reading.function == Function::Diode && (reading.unit == Unit::Volt || reading.unit == Unit::Millivolt))
        thresholdExponent = -2; // 10 mV
    else if (reading.function == Function::Resistance &&
             (reading.unit == Unit::Ohm || reading.unit == Unit::Kiloohm || reading.unit == Unit::Megaohm))
        thresholdExponent = 0; // 1 ohm
    else return false;
    const int shift = thresholdExponent - resolution(reading);
    if (shift < 0) return false; // The range cannot resolve the threshold.
    const auto limit = powers[shift];
    return reading.counts > -limit && reading.counts < limit;
}

DiodeHint diodeHint(const Reading &reading, bool relative) {
    if (reading.function != Function::Diode || reading.state != ReadingState::Number ||
        reading.estimate || relative || reading.chipRelative || reading.decimals > 4 ||
        (reading.unit != Unit::Volt && reading.unit != Unit::Millivolt)) return DiodeHint::None;

    // Use broad forward-drop bands with gaps where a type hint would be misleading.
    const int shift = 6 + resolution(reading);
    const int64_t uv = shift >= 0 ? int64_t(reading.counts) * powers[shift] : reading.counts / powers[-shift];
    if (uv > -10000 && uv < 10000) return DiodeHint::None; // Leave near-zero readings to the short hint.
    if (uv >= 100000 && uv <= 400000) return DiodeHint::LowDrop;
    if (uv >= 500000 && uv <= 800000) return DiodeHint::Silicon;
    if (uv >= 1500000 && uv <= 3800000) return DiodeHint::Led;
    return DiodeHint::Unusual;
}

namespace {
enum class PartKind { Capacitor, Resistor, Inductor };
PreferredPart matchPreferredPart(int32_t measured, int exponent, PartKind kind) {
    // IEC 60063 preferred values, normalized to three significant digits.
    constexpr uint16_t E12[]{100, 120, 150, 180, 220, 270, 330, 390, 470, 560, 680, 820};
    constexpr uint16_t E24[]{100, 110, 120, 130, 150, 160, 180, 200, 220, 240, 270, 300,
                             330, 360, 390, 430, 470, 510, 560, 620, 680, 750, 820, 910};
    constexpr uint16_t E96[]{100, 102, 105, 107, 110, 113, 115, 118, 121, 124, 127, 130,
                             133, 137, 140, 143, 147, 150, 154, 158, 162, 165, 169, 174,
                             178, 182, 187, 191, 196, 200, 205, 210, 215, 221, 226, 232,
                             237, 243, 249, 255, 261, 267, 274, 280, 287, 294, 301, 309,
                             316, 324, 332, 340, 348, 357, 365, 374, 383, 392, 402, 412,
                             422, 432, 442, 453, 464, 475, 487, 499, 511, 523, 536, 549,
                             562, 576, 590, 604, 619, 634, 649, 665, 681, 698, 715, 732,
                             750, 768, 787, 806, 825, 845, 866, 887, 909, 931, 953, 976};
    exponent += 3;
    while (measured < 100000) { measured *= 10; --exponent; }
    PreferredPart best;
    int64_t bestError = 0, bestNominal = 0;
    const auto consider = [&](uint16_t sig, int shift, int32_t nominal, int percent) {
        const int32_t delta = measured - nominal;
        const int64_t error = delta < 0 ? -delta : delta;
        if (error * 100 > int64_t(nominal) * percent ||
            (bestNominal && error * bestNominal >= bestError * nominal)) return;
        bestError = error;
        bestNominal = nominal;
        const int32_t hundredths = int32_t((error * 10000 + nominal / 2) / nominal);
        best = {sig, int8_t(exponent + shift), int16_t(delta < 0 ? -hundredths : hundredths)};
    };
    const auto search = [&](const auto &series, int percent) {
        const auto *end = std::end(series);
        const auto *above = std::lower_bound(std::begin(series), end, measured,
                                             [](uint16_t sig, int32_t value) { return sig * 1000 < value; });
        if (above == end) consider(series[0], 1, series[0] * 10000, percent);
        else consider(*above, 0, *above * 1000, percent);
        if (above == std::begin(series)) consider(end[-1], -1, end[-1] * 100, percent);
        else consider(above[-1], 0, above[-1] * 1000, percent);
    };
    if (kind == PartKind::Inductor) search(E12, 5);
    else search(E24, 5);
    if (kind == PartKind::Resistor) search(E96, 1);
    return best;
}
}

PreferredPart preferredPart(const Reading &reading, bool relative) {
    const bool ohms = reading.function == Function::Resistance;
    const bool caps = reading.function == Function::Capacitance;
    if ((!ohms && !caps) || reading.state != ReadingState::Number || reading.estimate || relative || reading.chipRelative ||
        reading.counts <= 0 || reading.counts >= 1000000 || reading.decimals > 4) return {};
    if (ohms && ((reading.unit != Unit::Ohm && reading.unit != Unit::Kiloohm && reading.unit != Unit::Megaohm) ||
                 possibleShort(reading, relative))) return {};
    if (caps && reading.unit != Unit::Picofarad && (reading.unit < Unit::Farad || reading.unit > Unit::Nanofarad)) return {};
    return matchPreferredPart(reading.counts, resolution(reading), ohms ? PartKind::Resistor : PartKind::Capacitor);
}

unsigned measuredResistorToleranceBand(PreferredPart part) {
    const int deviation = std::abs(int(part.deviation));
    if (deviation <= 100) return 1; // Brown, 1%.
    if (deviation <= 200) return 2; // Red, 2%.
    return 10;                    // Gold, 5%. Resistor estimates are limited to 5%.
}

PreferredPart preferredInductor(double henries) {
    if (!(henries >= 1e-12 && henries < 1e6)) return {};
    double ticks = henries * 100000;
    int exponent = -5;
    while (ticks < 100000) { ticks *= 10; --exponent; }
    while (ticks >= 1000000) { ticks /= 10; ++exponent; }
    return matchPreferredPart(int32_t(ticks + .5), exponent, PartKind::Inductor);
}

PreferredPart ComponentCodes::value() const {
    const int base = kind == ComponentKind::Capacitor ? -12 : kind == ComponentKind::Inductor ? -6 : 0;
    const bool three = threeDigits();
    return {uint16_t(three ? digits : 10 * digits), int8_t(base + multiplier - !three), 0};
}

void ComponentCodes::key(Key key) {
    if (key == Key::Up || key == Key::Down) {
        row = uint8_t(menuSelection(key, row, 0, rowCount()));
        return;
    }
    if (key != Key::Left && key != Key::Right) return;
    const int step = key == Key::Right ? 1 : -1;
    const auto wrap = [step](int value, int count) { return (value + step + count) % count; };
    const unsigned multiplierRow = 4 + threeDigits();
    if (row == 0) {
        kind = ComponentKind(wrap(int(kind), int(ComponentKind::Count)));
        input = Input::Value;
        digits = kind == ComponentKind::Resistor ? 100 : 10;
        multiplier = kind == ComponentKind::Resistor ? 2 : kind == ComponentKind::Capacitor ? 4 : 1;
        tolerance = 0;
    } else if (row == 1) {
        const bool before = threeDigits();
        do {
            input = Input(wrap(int(input), int(Input::Count)));
        } while ((kind != ComponentKind::Resistor && (input == Input::Smd4 || input == Input::Bands5)) ||
                 (kind == ComponentKind::Capacitor && bandsInput()));
        if (before != threeDigits()) {
            if (threeDigits()) { digits *= 10; --multiplier; }
            else { digits /= 10; ++multiplier; }
        }
        if (bandsInput() && (!tolerance || tolerance == TwentyPercent)) {
            if (kind == ComponentKind::Inductor) tolerance = 11;
            else tolerance = input == Input::Bands5 ? 1 : 10;
        }
    } else if (row < multiplierRow) {
        const int place = int(powers[multiplierRow - row - 1]);
        const int old = digits / place % 10;
        const int next = row == 2 ? wrap(old - 1, 9) + 1 : wrap(old, 10);
        digits = uint16_t(digits + (next - old) * place);
    } else if (row == multiplierRow) multiplier += step;
    else {
        constexpr uint8_t Resistor[]{0, 8, 7, 6, 5, 1, 2, 10, 11};
        constexpr uint8_t Capacitor[]{0, 5, 1, 2, 10, 11, TwentyPercent};
        constexpr uint8_t Inductor[]{0, 10, 11, TwentyPercent};
        const auto cycle = [&](const uint8_t *first, const uint8_t *end) {
            const int choice = int(std::find(first, end, tolerance) - first);
            tolerance = first[wrap(choice, int(end - first))];
        };
        if (kind == ComponentKind::Resistor) cycle(Resistor + bandsInput(), std::end(Resistor));
        else if (kind == ComponentKind::Capacitor) cycle(Capacitor, std::end(Capacitor));
        else if (bandsInput()) cycle(Inductor + 1, std::end(Inductor) - 1);
        else cycle(Inductor, std::end(Inductor));
    }
    const int maximum = kind == ComponentKind::Resistor ? (threeDigits() ? 8 : 9) :
                        kind == ComponentKind::Inductor && bandsInput() ? 3 : 7;
    multiplier = int8_t(std::clamp(int(multiplier), -2, maximum));
}

BatteryEstimate::Result BatteryEstimate::estimate(unsigned packMillivolts) const {
    struct Point { uint16_t mv; uint8_t percent; };
    // Rested curves from Analog Devices' DS2786 example cell and Trojan's flooded-battery OCV table.
    constexpr Point LiIon[]{{3213, 0}, {3593, 5}, {3687, 10}, {3693, 15}, {3755, 25},
                           {3799, 45}, {3832, 55}, {4040, 85}, {4177, 100}};
    constexpr Point Flooded[]{{1918, 10}, {1943, 20}, {1968, 30}, {1982, 40}, {2017, 50},
                             {2045, 60}, {2062, 70}, {2083, 80}, {2103, 90}, {2122, 100}};
    // Representative discharge curves are deliberately displayed as broad ranges.
    constexpr Point Alkaline[]{{850, 0}, {1050, 15}, {1200, 40}, {1300, 60}, {1450, 85}, {1550, 100}};
    constexpr Point NiMH[]{{900, 0}, {1100, 15}, {1200, 45}, {1300, 70}, {1400, 100}};
    constexpr Point Alkaline9V[]{{850, 0}, {1080, 25}, {1200, 45}, {1370, 75}, {1530, 100}};
    constexpr Point Coin[]{{2000, 0}, {2600, 10}, {2800, 20}, {2900, 55}, {3100, 100}};
    constexpr unsigned TypicalFlooded[]{1, 3, 4, 6, 12, 18, 24};
    Result result;
    const auto check = [&](Type candidate, unsigned series, unsigned minimum, unsigned maximum, const auto &curve, int spread = 0) {
        if (type != Type::Auto && type != candidate) return;
        if (packMillivolts < minimum * series || packMillivolts > maximum * series) return;
        if (++result.matches != 1) return;
        const unsigned mv = (packMillivolts + series / 2) / series;
        // Allow for float, absorption and equalization, including temperature compensation.
        // Voltage above the rested band is not a state-of-charge measurement.
        if (candidate == Type::FloodedLead && packMillivolts > 2150u * series) {
            result = {1, series, mv, candidate, 0, 0, false, true};
            return;
        }
        const auto *high = std::upper_bound(std::begin(curve), std::end(curve), mv,
                                            [](unsigned value, const Point &point) { return value < point.mv; });
        int percent = high == std::begin(curve) ? curve[0].percent : high[-1].percent;
        if (high != std::begin(curve) && high != std::end(curve)) {
            const auto &low = high[-1];
            percent += (mv - low.mv) * (high->percent - low.percent) / (high->mv - low.mv);
        }
        result = {1, series, mv, candidate, (percent + 2) / 5 * 5, spread, mv < curve[0].mv};
    };
    if (type == Type::Alkaline9V) {
        check(Type::Alkaline9V, 6, 800, 1700, Alkaline9V, 25);
        return result;
    }
    for (unsigned series = cells ? cells : 1; series <= (cells ? cells : 24); ++series) {
        check(Type::LiIon, series, 2800, 4250, LiIon);
        if (cells || std::find(std::begin(TypicalFlooded), std::end(TypicalFlooded), series) != std::end(TypicalFlooded))
            check(Type::FloodedLead, series, 1750, 2800, Flooded);
        if (cells || series <= 4 || type != Type::Auto) {
            check(Type::Alkaline, series, 800, 1700, Alkaline, 25);
            check(Type::NiMH, series, 900, 1500, NiMH, 35);
        }
        if (series == 6) check(Type::Alkaline9V, series, 800, 1700, Alkaline9V, 25);
        if (series == 1 || cells) check(Type::Coin, series, 2000, 3400, Coin, 35);
    }
    return result;
}

namespace {
constexpr unsigned DcReferences[]{1200, 1500, 1800, 2500, 3300, 5000, 6000, 9000, 12000, 15000,
                                  19000, 20000, 24000, 28000, 36000, 48000};
constexpr unsigned AcReferences[]{6000, 12000, 24000, 48000, 100000, 120000, 127000, 208000,
                                  220000, 230000, 240000, 277000, 400000, 415000, 480000};
}

unsigned VoltageReference::count() const { return ac ? std::size(AcReferences) : std::size(DcReferences); }

unsigned VoltageReference::nominalMillivolts(int64_t measuredMicrovolts) const {
    const auto *references = ac ? AcReferences : DcReferences;
    if (reference) return references[reference - 1];
    unsigned chosen = 0;
    int64_t best = 0;
    if (measuredMicrovolts <= 0) return 0;
    for (unsigned i = 0; i < count(); ++i) {
        const auto mv = references[i];
        const auto difference = measuredMicrovolts - int64_t(mv) * 1000;
        const auto error = difference < 0 ? -difference : difference;
        // Only suggest a reference within 12%. The user's tolerance is a separate setting.
        if (error > int64_t(mv) * 120 || (chosen && error * chosen >= best * mv)) continue;
        chosen = mv;
        best = error;
    }
    return chosen;
}

Reading Meter::voltageToolReading(Function function, uint32_t now) const {
    if (target_ != function || functionLockedByHold(now) || relativeActive(now)) return {};
    const auto reading = liveDisplay(now);
    return reading.estimate ? Reading{} : reading;
}

bool sameEstimatedDigits(const Reading &a, const Reading &b) {
    if ((a.counts < 0) != (b.counts < 0)) return false;
    auto first = numberMagnitude(a), second = numberMagnitude(b);
    unsigned firstDecimals = a.decimals, secondDecimals = b.decimals;
    roundEstimate(first, firstDecimals);
    roundEstimate(second, secondDecimals);
    return first == second && firstDecimals == secondDecimals;
}

void numberText(const Reading &reading, char (&out)[14], bool reserveSign) {
    if (reading.state != ReadingState::Number) {
        auto *at = out;
        const bool overload = reading.state == ReadingState::Overload;
        if (overload && reserveSign) *at++ = reading.negativeOverload ? '-' : ' ';
        *at++ = overload ? 'O' : '-';
        *at++ = overload ? 'L' : '-';
        *at = 0;
        return;
    }
    uint32_t value = numberMagnitude(reading);
    unsigned decimals = reading.decimals;
    if (reading.estimate) roundEstimate(value, decimals);
    decimals = std::min(decimals, 10u); // Leading zero, decimal point, sign and terminator must also fit.
    const bool negative = reading.counts < 0;
    const bool signCell = negative || reserveSign;
    if (signCell) out[0] = negative ? '-' : ' ';
    if (value < 10) {
        auto *at = out + signCell;
        if (decimals) {
            *at++ = '0';
            *at++ = '.';
            for (unsigned i = 1; i < decimals; ++i) *at++ = '0';
        }
        *at++ = char('0' + value);
        *at = 0;
        return;
    }
    // 1233/4096 approximates log10(2). Check the power-of-ten boundary to get the exact width.
    const unsigned exponent = ((32u - __builtin_clz(value)) * 1233u) >> 12;
    const unsigned digits = std::max(decimals + 1, exponent + unsigned(value >= uint32_t(powers[exponent])));
    auto *const end = out + signCell + digits;
    auto *at = end;
    for (unsigned remaining = digits; remaining > 1; remaining -= 2) {
        const auto quotient = value / 100;
        at -= 2;
        std::memcpy(at, Pairs.digits[value - 100 * quotient], 2);
        value = quotient;
    }
    if (digits & 1) *--at = char('0' + value);
    if (decimals) {
        auto *const point = end - decimals;
        std::memmove(point + 1, point, decimals);
        *point = '.';
    }
    end[decimals != 0] = 0;
}
}
