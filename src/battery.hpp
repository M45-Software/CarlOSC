// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "power.hpp"
#include <cstdint>

namespace carl {
struct BatteryState {
    uint16_t millivolts = 0;
    uint8_t percent = 0;
    bool valid = false, low = false, external = false, charged = false;
    bool charging() const { return external && !charged; }
    bool operator==(const BatteryState &b) const {
        return millivolts == b.millivolts && percent == b.percent && valid == b.valid &&
               low == b.low && external == b.external && charged == b.charged;
    }
};

class LowBatteryMode {
public:
    static constexpr unsigned EnterPercent = 20, ExitPercent = 25, QualifyMs = 5000;
    static constexpr unsigned BrightnessLimit = 15, RefreshMs = 200;

    bool active() const { return state_ == State::Active; }

    void poll(bool enabled, const BatteryState &battery, uint32_t now) {
        if (!enabled || !battery.valid || battery.external || battery.percent >= ExitPercent) state_ = State::Off;
        else if (!active()) {
            if (battery.percent > EnterPercent) state_ = State::Off;
            else if (state_ == State::Off) {
                state_ = State::Qualifying;
                since_ = now;
            } else if (now - since_ >= QualifyMs) state_ = State::Active;
        }
    }

    unsigned brightness(unsigned requested) const {
        return active() && requested > BrightnessLimit ? BrightnessLimit : requested;
    }

    bool refreshDue(uint32_t now, uint32_t previous, bool urgent) const {
        return !active() || urgent || now - previous >= RefreshMs;
    }

private:
    enum class State { Off, Qualifying, Active } state_ = State::Off;
    uint32_t since_ = 0;
};

class HighVoltageWarning {
public:
    static constexpr unsigned QualifyMs = 30000;
    bool visible() const { return state_ == State::Warning; }

    void poll(unsigned limit, unsigned millivolts, bool holdDown, uint32_t now) {
        if (limit != limit_) { state_ = State::Idle; limit_ = limit; }
        if (!limit) { state_ = State::Idle; return; }
        if (visible()) {
            if (millivolts <= limit) {
                state_ = State::Idle;
                return;
            }
            if (!holdDown) gesture_ = Gesture::Ready;
            else if (gesture_ == Gesture::Ready) {
                gesture_ = Gesture::Holding;
                since_ = now;
            } else if (gesture_ == Gesture::Holding && now - since_ >= 3000) {
                state_ = State::Dismissed;
            }
            return;
        }
        if (state_ == State::Dismissed) {
            if (millivolts && millivolts <= limit) state_ = State::Idle;
            return;
        }
        if (millivolts <= limit) state_ = State::Idle;
        else if (state_ == State::Idle) {
            state_ = State::Timing;
            since_ = now;
        } else if (now - since_ >= QualifyMs) {
            state_ = State::Warning;
            gesture_ = holdDown ? Gesture::WaitRelease : Gesture::Ready;
        }
    }

private:
    enum class State { Idle, Timing, Warning, Dismissed } state_ = State::Idle;
    enum class Gesture { WaitRelease, Ready, Holding } gesture_ = Gesture::Ready;
    unsigned limit_ = 0;
    uint32_t since_ = 0;
};

class BatteryGauge {
public:
    const BatteryState &state() const { return state_; }
    bool externalKnown() const { return externalKnown_; }

    void trim(int gainPermille, int offsetMv) {
        if (gainPermille < -100 || gainPermille > 100 || offsetMv < -250 || offsetMv > 250) return;
        if (gain_ == gainPermille && offset_ == offsetMv) return;
        gain_ = int16_t(gainPermille);
        offset_ = int16_t(offsetMv);
        if (state_.valid) show(true);
    }

    void digital(bool external, bool chargeHigh) {
        const unsigned pins = unsigned(external) | (unsigned(chargeHigh) << 1);
        if (pins != pins_) { pins_ = pins; stable_ = 0; }
        if (stable_ < 11 && ++stable_ == 11) {
            externalKnown_ = true;
            if (state_.external != external) count_ = sum_ = lowWindows_ = clearWindows_ = 0;
            state_.external = external;
            state_.charged = external && chargeHigh;
            if (external) state_.low = false;
        }
    }

    // Protection uses the filtered measurement before the display's 20 mV deadband.
    unsigned factoryMv() const { return state_.valid ? unsigned((filtered_ + 8) / 16) : 0; }
    unsigned shutdownMv() const {
        // Use the two-second window directly at the discharge floor so the slower filter cannot delay shutdown.
        return state_.valid && windowMv_ <= BatteryLimits::MinLowMv ? windowMv_ : factoryMv();
    }
    unsigned trimmedMv() const {
        return state_.valid ? unsigned((int(factoryMv()) * (1000 + gain_) + 500) / 1000 + offset_) : 0;
    }

    void sample(unsigned raw, unsigned lowLimit = BatteryLimits{}.lowMv()) {
        if (raw > 4095) { invalidate(); return; }
        sum_ += raw;
        if (++count_ < 20) return;
        const uint32_t mv = (sum_ * 5000 + 41660) / (4166 * 20);
        count_ = sum_ = 0;
        if (mv < 2000 || mv > 4650) { invalidate(); return; }
        windowMv_ = uint16_t(mv);
        const bool first = !state_.valid;
        if (first) filtered_ = int32_t(mv * 16);
        else filtered_ += (int32_t(mv * 16) - filtered_) / 4;
        state_.valid = true;
        show(first);
        if (!state_.external) {
            lowWindows_ = mv < lowLimit ? lowWindows_ + unsigned(lowWindows_ < 3) : 0;
            clearWindows_ = mv >= lowLimit + 40 ? clearWindows_ + unsigned(clearWindows_ < 3) : 0;
            if (lowWindows_ == 3) state_.low = true;
            else if (clearWindows_ == 3) state_.low = false;
        }
    }

    void invalidate() {
        state_.valid = state_.low = false;
        count_ = sum_ = lowWindows_ = clearWindows_ = 0;
    }

private:
    void show(bool first) {
        const unsigned shown = trimmedMv();
        if (first || shown >= state_.millivolts + 20u || shown + 20u <= state_.millivolts) {
            state_.millivolts = uint16_t(shown);
            state_.percent = percent(shown);
        }
    }

    static uint8_t percent(uint32_t mv) {
        // Rebase OpenOSC's measured ZT703S curve to 3.10 V using the low-rate P28A and NCR18650B discharge tails.
        constexpr uint16_t Volts[] = {3100, 3150, 3200, 3250, 3300, 3350, 3400, 3450, 3500, 3550, 3600,
                                      3650, 3700, 3750, 3800, 3850, 3900, 3950, 4000, 4050, 4120};
        constexpr uint8_t Percents[] = {0, 1, 3, 5, 7, 10, 15, 21, 28, 36, 43,
                                        48, 55, 59, 65, 71, 76, 82, 91, 97, 100};
        if (mv <= Volts[0]) return 0;
        for (unsigned i = 1; i < sizeof Volts / sizeof *Volts; ++i)
            if (mv < Volts[i]) return uint8_t(Percents[i - 1] +
                (mv - Volts[i - 1]) * (Percents[i] - Percents[i - 1]) / (Volts[i] - Volts[i - 1]));
        return 100;
    }

    BatteryState state_;
    unsigned pins_ = 0, stable_ = 0, count_ = 0, sum_ = 0, lowWindows_ = 0, clearWindows_ = 0;
    uint16_t windowMv_ = 0;
    int32_t filtered_ = 0;
    int16_t gain_ = 0, offset_ = 0;
    bool externalKnown_ = false;
};

class BatteryShutdownPolicy {
public:
    struct State { PowerWarning warning = PowerWarning::None; bool powerOff = false; };
    State poll(const BatteryLimits &limits, unsigned factoryMv, bool external, uint32_t now) {
        if (!external && factoryMv && factoryMv <= BatteryLimits::MinLowMv) {
            limit_ = 0;
            return {PowerWarning::LowBattery, true};
        }
        const unsigned low = limits.lowMv();
        const bool below = !external && factoryMv && factoryMv < low;
        const unsigned limit = below ? low : 0;
        if (limit != limit_) { limit_ = limit; began_ = now; }
        const auto elapsed = now - began_;
        if (!limit || elapsed < HighVoltageWarning::QualifyMs) return {};
        return {PowerWarning::LowBattery,
                elapsed >= HighVoltageWarning::QualifyMs + 10000};
    }
private:
    unsigned limit_ = 0;
    uint32_t began_ = 0;
};
}
