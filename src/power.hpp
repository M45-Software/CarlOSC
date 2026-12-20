// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
enum class PowerWarning : uint8_t { None, Idle, LowBattery };

struct PowerHold {
    enum class Duration : uint8_t { TwoSeconds, HalfSecond, QuarterSecond, Count };
    static constexpr uint32_t TimesMs[] = {2000, 500, 250};
    static constexpr auto DefaultDuration = Duration::HalfSecond;
    static constexpr unsigned DefaultMs = TimesMs[unsigned(DefaultDuration)];
    static constexpr unsigned Steps = 20;

    static constexpr unsigned PreviewDelayMs = 200;

    // Zero leaves the instrument on screen. The final step is held while shutdown saves finish.
    static constexpr unsigned progress(uint32_t elapsed, unsigned duration) {
        if (elapsed >= duration) return Steps;
        if (elapsed < PreviewDelayMs) return 0;
        return 1 + (elapsed - PreviewDelayMs) * (Steps - 1) / (duration - PreviewDelayMs);
    }
};

struct BatteryLimits {
    static constexpr unsigned StepMv = 10;
    static constexpr unsigned MinLowMv = 2500, MaxLowMv = 3500;
    static constexpr unsigned MinHighMv = 4100, MaxHighMv = 4240;
    static constexpr unsigned LowCount = (MaxLowMv - MinLowMv) / StepMv + 1;
    static constexpr unsigned HighCount = (MaxHighMv - MinHighMv) / StepMv + 2;
    static constexpr uint8_t DefaultWarning = (4200 - MinHighMv) / StepMv + 1;
    static constexpr uint8_t DefaultLow = (3100 - MinLowMv) / StepMv;
    uint8_t warning = DefaultWarning, lowOff = DefaultLow;
    constexpr bool valid() const { return warning < HighCount && lowOff < LowCount; }
    constexpr unsigned highMv() const { return warning ? MinHighMv + (warning - 1u) * StepMv : 0; }
    constexpr unsigned lowMv() const { return MinLowMv + lowOff * StepMv; }
};

struct PowerSettings {
    enum class Wake : uint8_t { Off, Meter, Scope, Both };
    enum class UsbController : uint8_t { Enabled, Disabled, Auto, Count };
    static constexpr unsigned DimSeconds[] = {0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300};
    static constexpr unsigned DimDelayCount = sizeof DimSeconds / sizeof DimSeconds[0];
    static constexpr unsigned DefaultDimDelay = 4;
    static_assert(DimSeconds[DefaultDimDelay] == 120);
    static constexpr unsigned SleepMinutes[] = {0, 1, 2, 5, 10, 15, 30, 60};
    static constexpr unsigned DefaultSleepDelay = 4;
    static_assert(SleepMinutes[DefaultSleepDelay] == 10);
    static constexpr unsigned OffMinutes[] = {0, 15, 30, 60};
    static constexpr unsigned DimStep = 5, FullDim = 100;
    uint8_t brightness = 65, idleDim = 80, dimDelay = DefaultDimDelay, offDelay = 2;
    uint8_t sleepDelay = DefaultSleepDelay;
    int16_t batteryGainPermille = 0, batteryOffsetMv = 0;
    Wake wake = Wake::Both;
    PowerHold::Duration powerHold = PowerHold::DefaultDuration;
    bool compatibleUsbIdentity = false;
    UsbController usbController = UsbController::Disabled;
    BatteryLimits batteryLimits{};
    bool batteryPercent = true;
    bool batteryColorByPercent = false;
    bool lowBatteryMode = true;
    bool powerSaver = true;
    bool alternatingRows = true;
    bool scopeStatusTint = true;
    // F1–F4, MENU and MODE holds, in 250 ms steps from 0.25 to 2 seconds.
    static constexpr unsigned FkeyHoldStepMs = 250, FkeyHoldChoices = 8, DefaultFkeyHold = 1;
    uint8_t fkeyHold = DefaultFkeyHold;
    unsigned fkeyHoldMs() const { return (unsigned(fkeyHold) + 1) * FkeyHoldStepMs; }
    unsigned powerHoldMs() const { return PowerHold::TimesMs[unsigned(powerHold)]; }
    bool meterWake() const { return wake == Wake::Meter || wake == Wake::Both; }
    bool scopeWake() const { return wake == Wake::Scope || wake == Wake::Both; }
    unsigned dimmedBrightness() const {
        if (idleDim == FullDim) return 0;
        const unsigned level = (brightness * (FullDim - idleDim) + FullDim / 2) / FullDim;
        return level ? level : 1;
    }
};

class IdlePower {
public:
    struct State { unsigned brightness; bool warning, powerOff; };
    bool dark() const { return dark_; }
    void activity(uint32_t now) { lightAt_ = offAt_ = now; dark_ = false; }

    State poll(const PowerSettings &settings, uint32_t now, bool inhibitPowerOff, bool keepLit = false) {
        if (inhibitPowerOff) offAt_ = now;
        const uint32_t timeout = PowerSettings::OffMinutes[settings.offDelay] * 60000u;
        const uint32_t elapsed = now - offAt_;
        const bool warning = timeout && elapsed >= timeout - 20000;
        const uint32_t dim = PowerSettings::DimSeconds[settings.dimDelay] * 1000u;
        const uint32_t sleep = PowerSettings::SleepMinutes[settings.sleepDelay] * 60000u;
        const uint32_t idle = now - lightAt_;
        unsigned brightness = settings.brightness;
        if (!warning && !keepLit) {
            if (sleep && idle >= sleep) brightness = 0;
            else if (dim && idle >= dim) brightness = settings.dimmedBrightness();
        }
        dark_ = !brightness;
        return {brightness, warning, timeout && elapsed >= timeout};
    }

private:
    uint32_t lightAt_ = 0, offAt_ = 0;
    bool dark_ = false;
};
}
