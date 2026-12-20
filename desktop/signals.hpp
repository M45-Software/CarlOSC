// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "screen.hpp"
#include <algorithm>
#include <cmath>

namespace sim {
using namespace carl;
constexpr uint32_t ClockHz = 64000000;

struct Input {
    const char *label;
    double initial, minimum, maximum, step;
    unsigned digits;
};

inline Input meterInput(Function f) {
    switch (f) {
    case Function::Ac:          return {"AC input (V RMS)", 1.2, 0, 800, .1, 4};
    case Function::Resistance:  return {"Resistance (Ω)", 4712, 0, 300e6, 100, 2};
    case Function::Continuity:  return {"Continuity (Ω)", 2, 0, 200, 1, 2};
    case Function::Diode:       return {"Diode drop (V)", .65, 0, 3, .01, 3};
    case Function::Capacitance: return {"Capacitance (nF)", 47, 0, 1e7, 1, 3};
    case Function::CurrentDc:   return {"DC current (A)", .25, -12, 12, .1, 4};
    case Function::CurrentAc:   return {"AC current (A RMS)", .25, 0, 12, .1, 4};
    case Function::MilliampsDc: return {"DC current (mA)", 12, -300, 300, 1, 3};
    case Function::MilliampsAc: return {"AC current (mA RMS)", 12, 0, 300, 1, 3};
    case Function::MillivoltsDc:return {"DC input (mV)", 10, -300, 300, 1, 3};
    case Function::MillivoltsAc:return {"AC input (mV RMS)", 10, 0, 300, 1, 3};
    case Function::Temperature: return {"Thermocouple input (mV)", 1, -6, 55, .1, 3};
    default:                    return {"DC input (V)", 12.345, -1100, 1100, .1, 4};
    }
}

// Number of input units per reported unit. The input controls use ohms and nF.
inline double inputFactor(Unit unit) {
    switch (unit) {
    case Unit::Kiloohm: case Unit::Microfarad: return 1e3;
    case Unit::Megaohm: case Unit::Millifarad: return 1e6;
    default: return 1;
    }
}

class MeterSource {
public:

    void command(uint8_t value) {
        if (value == 0x22) automatic = true;
        if (value == 0x21 && meterRangeCount(function)) {
            if (!automatic) range = (range + 1) % meterRangeCount(function);
            automatic = false;
        }
    }
    Reading sample(Function selected, double input) {
        const Function next = selected == Function::Temperature ? Function::MillivoltsDc : selected;
        if (next != function) {
            function = next;
            range = 0;
            automatic = true;
        }
        Reading reading;
        reading.function = function;
        reading.state = ReadingState::Number;
        const unsigned ranges = meterRangeCount(function);
        if (ranges) {
            const auto limit = [&](unsigned index) {
                auto scale = meterRangeFullScale(function, index);
                return scale.counts * inputFactor(scale.unit) / std::pow(10, scale.decimals);
            };
            if (automatic) {
                range = 0;
                while (range + 1 < ranges && std::abs(input) > limit(range)) ++range;
            }
            const auto format = meterRangePacketScale(function, range);
            reading.unit = format.unit;
            reading.decimals = format.decimals;
            reading.autoRange = automatic;
            reading.manualRange = !automatic;
            if (std::abs(input) > limit(range)) {
                reading.state = ReadingState::Overload;
                reading.negativeOverload = input < 0;
                return reading;
            }
        } else {
            reading.unit = function == Function::Continuity ? Unit::Ohm : Unit::Volt;
            reading.decimals = function == Function::Continuity ? 2 : 3;
        }
        reading.counts = std::lround(input * std::pow(10, reading.decimals) / inputFactor(reading.unit));
        if (function == Function::Ac || function == Function::CurrentAc ||
            function == Function::MillivoltsAc || function == Function::MilliampsAc)
            reading.frequency = {600, 1, false};
        return reading;
    }
private:
    Function function = Function::Other;
    unsigned range = 0;
    bool automatic = true;
};

class ScopeSource {
public:
    // Frequency in hertz, peak amplitude and DC offset in volts.
    double inputs[2][3]{{1000, 2, 0}, {1000, 1, 0}};

    void advance(Scope &scope, uint32_t now, uint32_t clockHz = ClockHz) {
        scope.serviceAutoSetup(now);
        if (!scope.acquiring()) return;
        const auto ticks = uint32_t(scope.streamingAdcPlan(clockHz).effectiveTicks());
        if (!ticks) return;
        double step[2], gain[2];
        for (unsigned ch = 0; ch < 2; ++ch) {
            step[ch] = inputs[ch][0] * ticks / clockHz;
            gain[ch] = 3200000.0 / 120 / ScopeVoltageRanges[scope.acquisitionRange(ch)];
        }
        uint16_t samples[Scope::Capacity];
        for (auto &sample : samples) {
            sample = 0;
            for (unsigned ch = 0; ch < 2; ++ch) {
                const double wave = ch == 0 ? std::sin(phase[ch] * 6.283185307179586) :
                                    phase[ch] < .5 ? 1 : -1;
                const double volts = inputs[ch][1] * wave + inputs[ch][2];
                sample |= uint16_t(uint8_t(std::clamp(std::lround(gain[ch] * volts), -127L, 127L))) << (8 * ch);
                phase[ch] += step[ch];
                phase[ch] -= std::floor(phase[ch]);
            }
        }
        scope.ingestAdc(samples, Scope::Capacity, {ticks, clockHz});
    }
private:
    double phase[2]{};
};
}
