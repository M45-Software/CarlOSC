// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
enum class TriggerType : uint8_t { Edge, PulseWidth, Runt, Transition };
enum class TriggerCondition : uint8_t { Less, Greater, Inside, Outside, Any };

struct SamplePeriod {
    uint32_t ticks = 0, hz = 0;
    constexpr SamplePeriod() = default;
    constexpr SamplePeriod(uint32_t nanoseconds) : ticks(nanoseconds), hz(1000000000) {}
    constexpr SamplePeriod(uint32_t timerTicks, uint32_t timerHz) : ticks(timerTicks), hz(timerHz) {}
    bool operator!=(SamplePeriod other) const { return ticks != other.ticks || hz != other.hz; }
};

struct TriggerQualification {
    TriggerType type = TriggerType::Edge;
    TriggerCondition condition = TriggerCondition::Less;
    static constexpr uint32_t MaximumTimeNs = 1000000000;
    uint32_t minimumNs = 100000, maximumNs = 1000000;
    bool rising = true, reject = true;
};

class ScopeTrigger {
public:
    enum class EdgeAction : uint8_t { Ignore, Arm, Cross };
    EdgeAction classifyEdge(int value) const {
        const int sample = rising_ ? value : -value;
        return sample <= armAt_ ? EdgeAction::Arm : sample >= enter_ ? EdgeAction::Cross : EdgeAction::Ignore;
    }
    bool edgeArmed() const { return armed_; }
    bool idle() const { return phase_ == Phase::Idle; }
    bool canSkipActiveRun() const {
        return phase_ == Phase::Tracking && (type_ != TriggerType::Runt || reachedRail_);
    }
    // Stay on the active side of the first threshold and, for rise/fall, before the second.
    void advanceActiveRun(uint32_t count) { elapsed_ += count > UINT32_MAX - elapsed_ ? UINT32_MAX - elapsed_ : count; }
    // Age of the first sample in the current return across the trigger level.
    int returnAge() const { return phase_ == Phase::Returning ? returnAge_ : -1; }
    void setEdgeArmed(bool armed) { armed_ = armed; }
    void reset();
    void configure(const TriggerQualification &settings, int level, int low, int high,
                   int lowest, int highest, int hysteresis, SamplePeriod period);
    // Returns -1 until qualified. A nonnegative result is the crossing's age in samples.
    int feed(int value);
    int feedEdge(int value) {
        const int sample = rising_ ? value : -value;
        if (sample <= armAt_) armed_ = true;
        if (!armed_ || sample < enter_) return -1;
        armed_ = false;
        return 0;
    }

private:
    enum class Phase : uint8_t { Idle, Tracking, Returning };
    struct Limit {
        uint32_t whole = 0;
        bool fraction = false;
        bool less(uint32_t measured) const { return measured < whole + unsigned(fraction); }
        bool greater(uint32_t measured) const { return measured > whole; }
    };
    bool qualifies(uint32_t duration) const;

    uint32_t elapsed_ = 0, returnedAt_ = 0;
    int returnAge_ = 0;
    Limit minimum_, maximum_;
    int enter_ = 0, finish_ = 0, armAt_ = -1, rail_ = 127;
    TriggerType type_ = TriggerType::Edge;
    TriggerCondition condition_ = TriggerCondition::Less;
    Phase phase_ = Phase::Idle;
    bool rising_ = true, armed_ = false, reachedRail_ = false;
};
}
