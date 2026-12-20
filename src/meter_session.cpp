// SPDX-License-Identifier: MPL-2.0
#include "meter_session.hpp"
#include <algorithm>

namespace carl {
namespace {
Function sessionFunction(Function function) {
    switch (function) {
    case Function::MillivoltsDc: return Function::Dc;
    case Function::MillivoltsAc: return Function::Ac;
    case Function::MilliampsDc: return Function::CurrentDc;
    case Function::MilliampsAc: return Function::CurrentAc;
    default: return function;
    }
}

bool compatible(Function function, Unit unit) {
    switch (function) {
    case Function::Dc: case Function::Ac: case Function::Diode:
        return unit == Unit::Volt || unit == Unit::Millivolt || unit == Unit::Microvolt;
    case Function::CurrentDc: case Function::CurrentAc:
        return unit >= Unit::Amp && unit <= Unit::Microamp;
    case Function::Continuity: case Function::Resistance:
        return unit >= Unit::Ohm && unit <= Unit::Megaohm;
    case Function::Capacitance:
        return unit >= Unit::Farad && unit <= Unit::Nanofarad;
    case Function::Temperature:
        return unit == Unit::Celsius || unit == Unit::Fahrenheit || unit == Unit::Kelvin;
    default:
        return false;
    }
}

constexpr uint32_t SilenceMs = 2000;
constexpr uint32_t MaximumMs = 7 * 24 * 60 * 60 * 1000u;

template<class Totals>
void addReading(Totals &totals, int64_t value, int64_t &remainder) {
    if (!totals.readings) {
        totals.minimum = totals.maximum = totals.average = value;
        remainder = 0;
    } else {
        totals.minimum = std::min(totals.minimum, value);
        totals.maximum = std::max(totals.maximum, value);
    }
    // Retain the exact remainder without summing every reading into an int64_t.
    const int64_t count = ++totals.readings;
    const int64_t delta = value - totals.average + remainder;
    totals.average += delta / count;
    remainder = delta % count;
}

template<class Totals>
void roundAverage(Totals &totals, int64_t remainder) {
    if (!totals.readings) return;
    const int64_t twice = 2 * remainder, count = totals.readings;
    if (twice >= count) ++totals.average;
    else if (twice <= -count) --totals.average;
}
}

bool MeterSession::start(Config config, const Reading &reading, uint32_t now) {
    if (running_ || config.intervalMs < 1000 || config.intervalMs > 600000 ||
        config.durationMs < 1000 || config.durationMs > MaximumMs || !config.bandPermille ||
        config.bandPermille > 500 || reading.state == ReadingState::Waiting) return false;
    const auto function = sessionFunction(reading.function);
    if (!compatible(function, reading.unit)) return false;
    function_ = function;
    config_ = config;
    switch (function) {
    case Function::Resistance: case Function::Continuity: exponent_ = -4; break;
    case Function::Capacitance: exponent_ = -13; break;
    case Function::Temperature: exponent_ = -1; break;
    default: exponent_ = -10; break;
    }
    relative_ = reading.chipRelative;
    running_ = true;
    ended_ = End::None;
    started_ = now;
    nextIndex_ = lastPacket_ = endedAt_ = 0;
    accumulating_ = summary_ = {};
    rowOpen_ = false;
    observe(reading, now);
    return true;
}

MeterSession::Status MeterSession::classify(const Reading &reading, int64_t &value, int64_t &quantum) const {
    if (reading.function == Function::Other) return Status::NoReading;
    if (sessionFunction(reading.function) != function_ || !compatible(function_, reading.unit) ||
        reading.chipRelative != relative_) return Status::OtherFunction;
    if (reading.chipHold) return Status::Held;
    if (reading.state == ReadingState::Overload) return Status::Overload;
    if (reading.state != ReadingState::Number || reading.decimals > 4 ||
        reading.counts < -99999 || reading.counts > 99999) return Status::NoReading;
    if (function_ == Function::Temperature) {
        // The meter rounds its local Fahrenheit display from deci-Celsius.
        if (reading.decimals != 1) return Status::NoReading;
        const int difference = reading.counts - 320;
        value = reading.counts;
        if (reading.unit == Unit::Fahrenheit) value = (5 * difference + (difference < 0 ? -4 : 4)) / 9;
        else if (reading.unit == Unit::Kelvin && !relative_) value -= KelvinOffsetTenths;
        quantum = 1;
        return Status::Ok;
    }
    const unsigned places = unsigned(meterUnitExponent(reading.unit) - reading.decimals - exponent_);
    constexpr int64_t powers[] = {1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000, 10000000000LL,
                                 100000000000LL, 1000000000000LL, 10000000000000LL};
    if (places >= sizeof powers / sizeof *powers) return Status::NoReading;
    quantum = powers[places];
    value = reading.counts * quantum;
    return Status::Ok;
}

void MeterSession::accumulate(Status status, int64_t value) {
    row_.status = std::min(row_.status, status);
    if (status == Status::Overload) { ++row_.overloads; ++accumulating_.overloads; }
    if (status != Status::Ok) return;
    if (!row_.readings) row_.first = value;
    row_.last = value;
    addReading(row_, value, remainder_);
    addReading(accumulating_, value, summaryRemainder_);
}

bool MeterSession::emit(Row row) {
    if (sink_(context_, row)) return true;
    ended_ = End::StorageFull;
    endedAt_ = row.end;
    running_ = rowOpen_ = false;
    return false;
}

bool MeterSession::finishRow(uint32_t end) {
    row_.end = end;
    roundAverage(row_, remainder_);
    nextIndex_ = row_.index + 1;
    rowOpen_ = false;
    if (!emit(row_)) return false;
    summary_ = accumulating_;
    roundAverage(summary_, summaryRemainder_);
    return true;
}

bool MeterSession::gap(uint32_t next) {
    if (next <= nextIndex_) return true;
    Row row;
    row.index = nextIndex_;
    row.start = nextIndex_ * config_.intervalMs;
    row.end = next * config_.intervalMs;
    nextIndex_ = next;
    return emit(row);
}

void MeterSession::advance(uint32_t at) {
    if (!rowOpen_) return;
    if (config_.mode == Mode::Interval) {
        if (at >= row_.start + config_.intervalMs) finishRow(row_.start + config_.intervalMs);
        return;
    }
    if (row_.status == Status::NoData || at - lastPacket_ <= SilenceMs) return;
    const auto start = lastPacket_ + SilenceMs;
    if (!finishRow(start)) return;
    row_ = {};
    row_.index = nextIndex_;
    row_.start = start;
    row_.trigger = Trigger::State;
    rowOpen_ = true;
}

void MeterSession::observe(const Reading &reading, uint32_t now) {
    if (!running_) return;
    const uint32_t at = now - started_;
    if (at >= config_.durationMs) { finish(config_.durationMs, End::Duration); return; }
    advance(at);
    if (!running_) return;
    lastPacket_ = at;
    int64_t value = 0, quantum = 0;
    const auto status = classify(reading, value, quantum);
    if (config_.mode == Mode::Interval) {
        if (!rowOpen_) {
            const auto index = at / config_.intervalMs;
            if (!gap(index)) return;
            row_ = {};
            row_.index = index;
            row_.start = index * config_.intervalMs;
            rowOpen_ = true;
        }
    } else {
        Trigger trigger = Trigger::None;
        if (!rowOpen_) trigger = Trigger::Start;
        else if (status != row_.status) trigger = status == Status::Ok ? Trigger::Resume : Trigger::State;
        else if (status == Status::Ok) {
            const auto magnitude = row_.first < 0 ? -row_.first : row_.first;
            const auto band = std::max(magnitude * config_.bandPermille / 1000, 5 * referenceQuantum_);
            if (value < row_.first - band || value > row_.first + band) trigger = Trigger::Deviation;
        }
        if (trigger != Trigger::None) {
            if (rowOpen_ && !finishRow(at)) return;
            row_ = {};
            row_.index = nextIndex_;
            row_.start = at;
            row_.trigger = trigger;
            if (trigger == Trigger::Deviation) ++accumulating_.deviations;
            referenceQuantum_ = quantum;
            rowOpen_ = true;
        }
    }
    accumulate(status, value);
}

void MeterSession::poll(uint32_t now) {
    if (!running_) return;
    const uint32_t at = now - started_;
    if (at >= config_.durationMs) finish(config_.durationMs, End::Duration);
    else advance(at);
}

void MeterSession::finish(uint32_t at, End reason) {
    advance(at);
    if (!running_ || (rowOpen_ && !finishRow(at))) return;
    if (config_.mode == Mode::Interval && !gap(at / config_.intervalMs)) return;
    ended_ = reason;
    endedAt_ = at;
    running_ = false;
}

void MeterSession::stop(uint32_t now, End reason) {
    if (!running_) return;
    const uint32_t at = now - started_;
    if (at >= config_.durationMs) finish(config_.durationMs, End::Duration);
    else finish(at, reason);
}

char *meterSessionDecimal(char *out, int64_t value, unsigned decimals) {
    uint64_t magnitude = uint64_t(value);
    if (value < 0) { *out++ = '-'; magnitude = 0 - magnitude; }
    while (decimals && magnitude % 10 == 0) { magnitude /= 10; --decimals; }
    char digits[20];
    unsigned count = 0;
    do {
        digits[count++] = char('0' + magnitude % 10);
        magnitude /= 10;
    } while (magnitude || count <= decimals);
    while (count) {
        *out++ = digits[--count];
        if (decimals && count == decimals) *out++ = '.';
    }
    return out;
}

const char *meterSessionEndName(MeterSession::End reason) {
    constexpr const char *Names[] = {"none", "manual", "duration", "mode_change", "storage_full", "shutdown"};
    return Names[unsigned(reason)];
}

unsigned meterSessionCsv(char (&text)[MeterSessionLineBytes], const MeterSession::Row &row, int exponent, bool crlf) {
    constexpr const char *Statuses[] = {"ok", "overload", "held", "no_reading", "other_function", "no_data"};
    constexpr const char *Triggers[] = {"", "start", "deviation", "state", "resume"};
    auto *out = meterSessionDecimal(text, row.index);
    *out++ = ',';
    out = meterSessionDecimal(out, row.start, 3);
    *out++ = ',';
    out = meterSessionDecimal(out, row.end, 3);
    for (auto *field : {Statuses[unsigned(row.status)], Triggers[unsigned(row.trigger)]}) {
        *out++ = ',';
        while (*field) *out++ = *field++;
    }
    *out++ = ',';
    out = meterSessionDecimal(out, row.readings);
    for (const auto value : {row.first, row.last, row.minimum, row.maximum, row.average}) {
        *out++ = ',';
        if (row.readings) out = meterSessionDecimal(out, value, unsigned(-exponent));
    }
    *out++ = ',';
    out = meterSessionDecimal(out, row.overloads);
    if (crlf) *out++ = '\r';
    *out++ = '\n';
    *out = 0;
    return unsigned(out - text);
}
}
