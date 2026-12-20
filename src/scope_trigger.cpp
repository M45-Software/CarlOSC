// SPDX-License-Identifier: MPL-2.0
#include "scope_trigger.hpp"
#include <algorithm>
#include <limits>

namespace carl {
void ScopeTrigger::configure(const TriggerQualification &settings, int level, int low, int high,
                             int lowest, int highest, int hysteresis, SamplePeriod period) {
    rising_ = settings.rising;
    type_ = settings.type;
    condition_ = settings.condition;
    if (type_ == TriggerType::Edge || type_ == TriggerType::PulseWidth) low = high = level;
    enter_ = rising_ ? low : -high;
    finish_ = rising_ ? high : -low;
    rail_ = rising_ ? highest : -lowest;
    const int base = rising_ ? lowest : -highest;
    armAt_ = std::min(enter_ - 1, std::max(base, enter_ - (settings.reject ? std::max(1, hysteresis) : 1)));
    const auto limit = [period](uint32_t ns) {
        if (!period.ticks || !period.hz) return Limit{};
        const uint64_t numerator = uint64_t(ns) * period.hz;
        const uint64_t divisor = uint64_t(period.ticks) * 1000000000;
        return Limit{uint32_t(numerator / divisor), numerator % divisor != 0};
    };
    if (type_ != TriggerType::Edge) {
        minimum_ = limit(settings.minimumNs);
        maximum_ = limit(settings.maximumNs);
    }
    reset();
}

void ScopeTrigger::reset() {
    phase_ = Phase::Idle;
    armed_ = reachedRail_ = false;
    elapsed_ = returnedAt_ = 0;
    returnAge_ = 0;
}

bool ScopeTrigger::qualifies(uint32_t duration) const {
    switch (condition_) {
    case TriggerCondition::Less: return maximum_.less(duration);
    case TriggerCondition::Greater: return minimum_.greater(duration);
    case TriggerCondition::Inside: return minimum_.greater(duration) && maximum_.less(duration);
    case TriggerCondition::Outside: return minimum_.less(duration) || maximum_.greater(duration);
    case TriggerCondition::Any: return true;
    }
    return false;
}

int ScopeTrigger::feed(int value) {
    if (type_ == TriggerType::Edge) return feedEdge(value);
    const int sample = rising_ ? value : -value;
    if (phase_ == Phase::Idle) {
        if (sample <= armAt_) armed_ = true;
        if (!armed_ || sample < enter_) return -1;
        armed_ = false;
        elapsed_ = 0;
        reachedRail_ = sample >= finish_ || sample >= rail_;
        if (type_ == TriggerType::Transition && sample >= finish_)
            return qualifies(0) ? 0 : -1;
        phase_ = Phase::Tracking;
        return -1;
    }

    if (elapsed_ != std::numeric_limits<uint32_t>::max()) ++elapsed_;
    if (sample >= enter_) {
        if (type_ == TriggerType::Transition && sample >= finish_) {
            phase_ = Phase::Idle;
            return qualifies(elapsed_) ? 0 : -1;
        }
        if (phase_ == Phase::Returning) phase_ = Phase::Tracking;
        reachedRail_ = reachedRail_ || sample >= finish_ || sample >= rail_;
        return -1;
    }

    if (type_ == TriggerType::Transition) {
        phase_ = Phase::Idle;
        armed_ = sample <= armAt_;
        return -1;
    }
    if (phase_ == Phase::Tracking) {
        returnedAt_ = elapsed_;
        returnAge_ = 0;
        phase_ = Phase::Returning;
    } else if (returnAge_ != std::numeric_limits<int>::max()) ++returnAge_;
    if (sample > armAt_) return -1;
    phase_ = Phase::Idle;
    armed_ = true;
    if ((type_ == TriggerType::Runt && reachedRail_) || !qualifies(returnedAt_)) return -1;
    return returnAge_;
}
}
