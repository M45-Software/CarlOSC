// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
enum class CounterStatus : uint8_t { Waiting, Measured, Approximate, NoSignal, Unavailable, Timed };
enum class CounterQuality : uint8_t { Uncertain, Clean, Changing, Filtered, Unverified };

struct CounterReading {
    uint64_t millihertz = 0;
    CounterStatus status = CounterStatus::Waiting;
    CounterQuality quality = CounterQuality::Uncertain;
    uint8_t filter = 0;
    bool hasFrequency() const {
        return millihertz && (status == CounterStatus::Measured || status == CounterStatus::Approximate ||
                              status == CounterStatus::Timed);
    }
};

struct CounterWindow {
    uint32_t endMs = 0, durationMs = 0;
};

struct CounterCount { uint32_t edges = 0, us = 0; };

// Two raw counts bracket three progressively stronger ETR filter settings.
class CounterValidation {
public:
    static constexpr unsigned Steps = 5;
    void begin(CounterCount raw) { windows_[0] = raw; step_ = 1; }
    void cancel() { step_ = 0; }
    bool active() const { return step_ > 0 && step_ < Steps; }
    unsigned filter() const { return step_ < 4 ? step_ : 0; }
    bool append(CounterCount count) {
        if (!active() || !count.us) return false;
        windows_[step_++] = count;
        return step_ == Steps;
    }
    CounterReading reading(uint32_t clockHz) const;

private:
    CounterCount windows_[Steps]{};
    unsigned step_ = 0;
};

class FrequencyGate {
public:
    void begin(uint32_t edges, uint32_t nowUs, unsigned averages);
    bool observe(uint32_t edges, uint32_t nowUs, unsigned minimumEdges = 8);
    CounterReading reading() const { return reading_; }
    uint32_t windowUs() const { return us_; }
    CounterCount lastWindow() const { return lastWindow_; }

private:
    struct Interval { uint32_t edges, us; };
    Interval history_[10]{};
    uint64_t edges_ = 0;
    uint32_t us_ = 0, began_ = 0, baseline_ = 0, gateUs_ = 50000;
    unsigned capacity_ = 1, size_ = 0, next_ = 0;
    CounterReading reading_;
    CounterCount lastWindow_;
};

class EdgeFrequency {
public:
    void begin(uint32_t clockHz, uint32_t ticks, unsigned averages);
    void edge(uint32_t ticks);
    CounterReading reading(uint32_t ticks);
    uint32_t lastEdge() const { return last_; }
    uint64_t windowTicks() const { return sum_; }

private:
    uint32_t timeout() const;
    uint32_t intervals_[10]{};
    uint32_t clockHz_ = 0, last_ = 0, lastPeriod_ = 0, limit_ = 0;
    uint64_t sum_ = 0, millihertz_ = 0;
    unsigned capacity_ = 1, size_ = 0, next_ = 0;
    CounterQuality quality_ = CounterQuality::Uncertain;
    bool seen_ = false, expired_ = false, newPeriod_ = false;
};

uint16_t comparatorDacCode(int adcCode);
CounterReading correctCounterClock(CounterReading reading, int ppm);
}
