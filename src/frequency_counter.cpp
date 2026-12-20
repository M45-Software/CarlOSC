// SPDX-License-Identifier: MPL-2.0
#include "frequency_counter.hpp"
#include <algorithm>

namespace carl {
namespace {
constexpr uint32_t MinGateUs = 50000, MaxGateUs = 1000000;
constexpr uint32_t TargetEdges = 64;
constexpr uint32_t FastGateUs = 20000, FastGateEdges = 128;

uint64_t frequency(uint64_t edges, uint32_t us) {
    const uint64_t whole = edges / us;
    return whole * 1000000000 + ((edges % us) * 1000000000 + us / 2) / us;
}

bool agree(uint64_t a, uint64_t b, uint32_t shortestUs, unsigned relativeDivisor) {
    if (!a || !b) return a == b;
    const auto high = std::max(a, b), low = std::min(a, b);
    return high - low <= std::max<uint64_t>(high / relativeDivisor, 3000000000u / shortestUs);
}
}

CounterReading CounterValidation::reading(uint32_t clockHz) const {
    if (step_ != Steps || !windows_[0].us) return {};
    uint64_t rates[Steps];
    for (unsigned i = 0; i < Steps; ++i) rates[i] = frequency(windows_[i].edges, windows_[i].us);
    const auto first = rates[0], last = rates[4], high = std::max(first, last), low = std::min(first, last);
    const auto make = [](uint64_t rate, uint64_t edges, CounterQuality quality, uint8_t filter = 0) {
        const auto status = !edges ? CounterStatus::NoSignal : edges < TargetEdges ? CounterStatus::Approximate : CounterStatus::Measured;
        return CounterReading{rate, status, quality, filter};
    };
    const uint64_t rawEdges = uint64_t(windows_[0].edges) + windows_[4].edges;
    const uint32_t rawUs = windows_[0].us + windows_[4].us;
    if (low && high - low <= low / 2) {
        for (unsigned i = 1; i <= 2; ++i) {
            const auto a = windows_[i], b = windows_[i + 1];
            // Both filters must be wide enough to pass the unfiltered rate at 50% duty.
            if (!clockHz || high * (4u << i) > uint64_t(clockHz) * 1000 || !rates[i] || !rates[i + 1] ||
                !agree(rates[i], rates[i + 1], std::min(a.us, b.us), 5000)) continue;
            const uint64_t edges = uint64_t(a.edges) + b.edges;
            const uint32_t us = a.us + b.us;
            const auto rate = frequency(edges, us);
            if (low > rate && !agree(low, rate, std::min({windows_[0].us, windows_[4].us, us}), 5000))
                return make(rate, edges, CounterQuality::Filtered, uint8_t(i));
        }
    }
    if (!agree(first, last, std::min(windows_[0].us, windows_[4].us), 50) ||
        (!rawEdges && (rates[1] || rates[2] || rates[3])))
        return make(last, windows_[4].edges, CounterQuality::Changing);
    const auto raw = frequency(rawEdges, rawUs);
    const uint64_t kernel = uint64_t(clockHz) * 1000;
    auto quality = CounterQuality::Uncertain;
    if (!clockHz || 4 * raw <= kernel) {
        if (agree(raw, rates[1], std::min(rawUs, windows_[1].us), 5000)) quality = CounterQuality::Clean;
        else if (clockHz && 6 * raw > kernel) quality = CounterQuality::Unverified;
    }
    return make(raw, rawEdges, quality);
}

void FrequencyGate::begin(uint32_t edges, uint32_t nowUs, unsigned averages) {
    baseline_ = edges;
    began_ = nowUs;
    gateUs_ = MinGateUs;
    capacity_ = std::clamp(averages, 1u, 10u);
    size_ = next_ = us_ = 0;
    edges_ = 0;
    reading_ = {};
    lastWindow_ = {};
}

bool FrequencyGate::observe(uint32_t edges, uint32_t nowUs, unsigned minimumEdges) {
    const uint32_t elapsed = nowUs - began_, count = edges - baseline_;
    const bool fast = elapsed >= FastGateUs && count >= std::max<uint32_t>(FastGateEdges, minimumEdges);
    if (!fast && (elapsed < MinGateUs || (elapsed < gateUs_ && count < TargetEdges) ||
                  (count < minimumEdges && elapsed < MaxGateUs)))
        return false;
    if (elapsed > 2 * MaxGateUs) {
        begin(edges, nowUs, capacity_);
        return true;
    }
    if (!count) {
        begin(edges, nowUs, capacity_);
        reading_ = {0, CounterStatus::NoSignal, CounterQuality::Clean};
        lastWindow_ = {0, elapsed};
        return true;
    }
    began_ = nowUs;
    baseline_ = edges;
    lastWindow_ = {count, elapsed};
    gateUs_ = uint32_t(std::clamp<uint64_t>(uint64_t(elapsed) * TargetEdges / count, MinGateUs, MaxGateUs));
    if (size_ == capacity_) {
        edges_ -= history_[next_].edges;
        us_ -= history_[next_].us;
    } else ++size_;
    history_[next_] = {count, elapsed};
    if (++next_ == capacity_) next_ = 0;
    edges_ += count;
    us_ += elapsed;
    reading_ = {frequency(edges_, us_),
                edges_ < TargetEdges ? CounterStatus::Approximate : CounterStatus::Measured};
    return true;
}

void EdgeFrequency::begin(uint32_t clockHz, uint32_t ticks, unsigned averages) {
    clockHz_ = clockHz;
    last_ = ticks;
    lastPeriod_ = 0;
    limit_ = uint32_t(std::min<uint64_t>(uint64_t(clockHz) * 10, UINT32_MAX / 2));
    capacity_ = std::clamp(averages, 1u, 10u);
    size_ = next_ = 0;
    sum_ = 0;
    seen_ = expired_ = newPeriod_ = false;
    quality_ = CounterQuality::Uncertain;
}

uint32_t EdgeFrequency::timeout() const {
    return !lastPeriod_ ? limit_ : uint32_t(std::clamp<uint64_t>(
        uint64_t(lastPeriod_) * 2, std::min(clockHz_ / 2, limit_), limit_));
}

void EdgeFrequency::edge(uint32_t ticks) {
    const uint32_t elapsed = ticks - last_;
    if (!seen_ || expired_ || elapsed > timeout()) {
        size_ = next_ = 0;
        sum_ = 0;
        lastPeriod_ = 0;
        quality_ = CounterQuality::Uncertain;
        last_ = ticks;
        seen_ = true;
        expired_ = false;
        return;
    }
    if (!elapsed) return;
    if (lastPeriod_) {
        const auto shortest = std::min(lastPeriod_, elapsed), longest = std::max(lastPeriod_, elapsed);
        const auto difference = longest - shortest;
        // Keep periods on either side of a frequency step out of the same average.
        if (difference > std::max<uint32_t>(2, longest / 8)) {
            size_ = next_ = 0;
            sum_ = 0;
            quality_ = CounterQuality::Changing;
        } else quality_ = difference <= std::max<uint32_t>(2, longest / 50) ? CounterQuality::Clean : CounterQuality::Uncertain;
    }
    last_ = ticks;
    lastPeriod_ = elapsed;
    if (size_ == capacity_) sum_ -= intervals_[next_];
    else ++size_;
    intervals_[next_] = elapsed;
    sum_ += elapsed;
    newPeriod_ = true;
    if (++next_ == capacity_) next_ = 0;
}

CounterReading EdgeFrequency::reading(uint32_t ticks) {
    if (!clockHz_) return {0, CounterStatus::Unavailable};
    // Keep the timeout latched while the free-running hardware timer wraps.
    expired_ = expired_ || ticks - last_ > timeout();
    if (expired_) return {0, CounterStatus::NoSignal};
    if (!size_) return {};
    if (newPeriod_) {
        millihertz_ = (uint64_t(clockHz_) * size_ * 1000 + sum_ / 2) / sum_;
        newPeriod_ = false;
    }
    return {millihertz_, CounterStatus::Timed, quality_, 3};
}

uint16_t comparatorDacCode(int adcCode) {
    // PA4 comparator reference from the ZT703S factory mapping documented by OpenOSC.
    constexpr int Scale = 824, Step = 20 * Scale;
    constexpr int Millivolts[] = {1570, 1480, 1360, 1275, 1170, 1025, 950, 830, 750};
    const int y = std::clamp(80 * Scale - std::clamp(adcCode, -128, 127) * 625, 0, 160 * Scale);
    const unsigned index = unsigned(std::min(7, y / Step));
    const int voltage = Millivolts[index] +
                        (Millivolts[index + 1] - Millivolts[index]) * (y - int(index) * Step) / Step;
    return uint16_t(voltage * 4096 / 2500);
}

CounterReading correctCounterClock(CounterReading reading, int ppm) {
    if (!ppm) return reading;
    const uint64_t multiplier = uint64_t(1000000 + ppm);
    const auto frequency = reading.millihertz;
    reading.millihertz = frequency / 1000000 * multiplier +
                         ((frequency % 1000000) * multiplier + 500000) / 1000000;
    return reading;
}
}
