// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "scope_trigger.hpp"
#include <cstdint>

namespace carl {
struct LatencyTiming { uint32_t count, lastMs, maxMs; };

inline uint64_t extendMicrosecondClock(uint32_t us, uint64_t nearMs) {
    // The two clocks can start at different times. Choose the nearest timer epoch.
    const auto coarse = int64_t(nearMs * 1000);
    const auto exact = coarse + int32_t(us - uint32_t(coarse));
    return exact >= 0 ? uint64_t(exact) : us;
}

struct ScopeTimeStamp {
    uint32_t ms = 0, us = 0;

    // timerHz is the active, nonzero acquisition timer rate.
    ScopeTimeStamp before(uint64_t timerTicks, uint32_t timerHz) const {
        constexpr uint32_t MicrosPerSecond = 1000000;
        if (!timerTicks) return *this;
        if (timerHz % MicrosPerSecond == 0) {
            const uint32_t ticksPerMicrosecond = timerHz / MicrosPerSecond;
            if (timerTicks <= UINT32_MAX) {
                const uint32_t elapsedUs = uint32_t(timerTicks) / ticksPerMicrosecond;
                return {ms - elapsedUs / 1000, us - elapsedUs};
            }
            const auto elapsedUs = timerTicks / ticksPerMicrosecond;
            return {ms - uint32_t(elapsedUs / 1000), us - uint32_t(elapsedUs)};
        }
        const auto elapsedUs = timerTicks * MicrosPerSecond / timerHz;
        return {ms - uint32_t(elapsedUs / 1000), us - uint32_t(elapsedUs)};
    }
};

struct KeyContactSample {
    ScopeTimeStamp changed;
    uint32_t physicalChangedMs = 0;
    bool down = false;

    uint32_t debounceRemaining(uint32_t now, uint32_t interval) const {
        const uint32_t elapsed = now - changed.ms;
        return elapsed < interval ? interval - elapsed : 0;
    }

    void observe(bool physicalDown, ScopeTimeStamp physicalEdge, bool injected, bool wasInjected, ScopeTimeStamp now) {
        const bool effectiveDown = physicalDown || injected;
        const bool newPhysicalEdge = physicalEdge.ms != physicalChangedMs;
        physicalChangedMs = physicalEdge.ms;
        const bool physical = newPhysicalEdge && !injected && !wasInjected;
        if (down != effectiveDown || physical) {
            down = effectiveDown;
            changed = physical ? physicalEdge : now;
        }
    }
};

class KeyDebounceDeadline {
public:
    void include(uint32_t now, uint32_t remaining) {
        if (!remaining || (pending_ && remaining >= next_ - now)) return;
        next_ = now + remaining;
        pending_ = true;
    }
    bool due(uint32_t now) const { return pending_ && int32_t(now - next_) >= 0; }

private:
    uint32_t next_ = 0;
    bool pending_ = false;
};

struct PresentationLatencyStages {
    uint32_t count, lastCaptureToSubmitUs, maxCaptureToSubmitUs;
    uint32_t lastSubmitToLatchUs, maxSubmitToLatchUs, lastCaptureToLatchUs, maxCaptureToLatchUs;

    bool record(ScopeTimeStamp capture, uint32_t submitUs, ScopeTimeStamp latch) volatile {
        // A held record can outlast the 32-bit microsecond timer. Leave one
        // millisecond of slack for the coarse timestamps used for this check.
        if (latch.ms - capture.ms >= UINT32_MAX / 1000 - 1) return false;
        const auto captureToSubmit = submitUs - capture.us;
        const auto submitToLatch = latch.us - submitUs;
        const auto captureToLatch = latch.us - capture.us;
        if (submitToLatch > captureToLatch || captureToSubmit != captureToLatch - submitToLatch) return false;
        ++count;
        lastCaptureToSubmitUs = captureToSubmit;
        lastSubmitToLatchUs = submitToLatch;
        lastCaptureToLatchUs = captureToLatch;
        if (captureToSubmit > maxCaptureToSubmitUs) maxCaptureToSubmitUs = captureToSubmit;
        if (submitToLatch > maxSubmitToLatchUs) maxSubmitToLatchUs = submitToLatch;
        if (captureToLatch > maxCaptureToLatchUs) maxCaptureToLatchUs = captureToLatch;
        return true;
    }
};

using ScopeLatencyStages = PresentationLatencyStages;

struct PresentationFrameTiming {
    uint32_t sequence, sourceUs, submitUs, latchUs;
};

struct ScopeFrameRates {
    uint16_t captures = 0, waveforms = 0;
    bool operator==(const ScopeFrameRates &other) const {
        return captures == other.captures && waveforms == other.waveforms;
    }
};

class ScopeRateWindow {
public:
    ScopeFrameRates rates() const { return rates_; }
    void sample(uint32_t now, uint32_t captures, uint32_t waveforms, bool enabled) {
        if (!enabled) {
            if (active_) {
                active_ = false;
                rates_ = {};
            }
            return;
        }
        const uint32_t elapsed = now - since_;
        if (active_ && elapsed < 1000) return;
        if (active_) {
            const auto rate = [elapsed](uint32_t count) {
                const auto value = (uint64_t(count) * 1000 + elapsed / 2) / elapsed;
                return uint16_t(value > 9999 ? 9999 : value);
            };
            rates_ = {rate(captures - captures_), rate(waveforms - waveforms_)};
        }
        active_ = true;
        since_ = now;
        captures_ = captures;
        waveforms_ = waveforms;
    }

private:
    ScopeFrameRates rates_;
    uint32_t since_ = 0, captures_ = 0, waveforms_ = 0;
    bool active_ = false;
};

class ScopePresentationTiming {
public:
    void captured(uint32_t revision, ScopeTimeStamp completed) {
        revision_ = revision;
        completed_ = completed;
        pending_ = true;
    }

    bool pending(uint32_t revision) const { return pending_ && revision == revision_; }

    void unchanged(uint32_t revision) {
        if (pending(revision)) pending_ = false;
    }

    bool submitted(uint32_t revision, ScopeTimeStamp &completed) {
        if (!pending(revision)) return false;
        completed = completed_;
        pending_ = false;
        return true;
    }

private:
    uint32_t revision_ = 0;
    ScopeTimeStamp completed_;
    bool pending_ = false;
};

enum class ClockBoot : uint8_t { Unknown, Hsi, Recovery, Bench, HandoffRejected, PllRollback, PllFallback, GuardedFallback, Standalone, Count };

// The existing fields are also read over SWD. Append new fields to preserve their offsets.
struct CarlOscTiming {
    uint32_t coreHz, meterPackets, scopeRecords, dmaFaults, lastDmaFlags, factoryCalibrationFormat;
    uint32_t dmaBlocks, dmaDroppedBlocks;
    uint32_t submittedFrames, latchedFrames, lastDrawCycles, maxDrawCycles;
    uint32_t lastSwapMs, maxSwapMs, lastScopeDrawMs, lastMeterDrawMs;
    uint32_t lastLatchMs, lastKey, coalescedKeys;
    LatencyTiming keyToLatch, scopeToLatch, meterToLatch, meterFunctionToLatch;
    uint32_t adcTimerHz, adcTimerTicks, adcBlockSamples, adcDecimation, adcRecordDepth;
    uint32_t dmaPeakQueuedBlocks;
    uint32_t meterAutoRangeChanges;
    LatencyTiming meterRangeEstimateToLatch, meterRangeRefinedToLatch;
    uint32_t dmaDrainYields, dmaMaxDrainCycles;
    uint32_t scopeBursts, scopeBurstSamples;
    uint32_t lastBurstProcessingCycles, maxBurstProcessingCycles, burstProcessingYields;
    uint32_t scopeProjections;
    uint64_t elapsedCycles, drawCycles;
    uint32_t meterLinkPowerCycles;
    ScopeLatencyStages scopeLatencyUs;
    uint32_t dmaDisplayYields;
    uint32_t burstImmediateRearms;
    PresentationLatencyStages meterLatencyUs;
    static constexpr unsigned FrameHistory = 64;
    PresentationFrameTiming scopeFrames[FrameHistory];
    PresentationFrameTiming meterFrames[FrameHistory];
    PresentationLatencyStages keyLatencyUs;
    uint32_t burstOverlappedFills;
    uint32_t dacStarts, dacLiveRetunes;
    uint32_t meterLatePackets;
    uint32_t adcBusGlitchesRepaired, lastAdcBusRepairCycles, maxAdcBusRepairCycles;
    uint32_t clockRequestedHz;
    ClockBoot clockBoot;
};

struct BootTiming {
    enum Stage : unsigned { Start, Mounted, Settings, Guard, Clocks, Data, Display, View, Frame, Crc, Nor, Disk, Fat,
                           MeterPower, MeterPacket, UsbPrepared, UsbAttached, Count };
    static constexpr unsigned CommonFields = Fat + 1;
    uint32_t at[Count]{};
    uint32_t reached = 0;

    void mark(Stage stage, uint32_t now) {
        if (has(stage)) return;
        at[stage] = now;
        reached |= 1u << stage;
    }
    bool has(unsigned stage) const { return reached & (1u << stage); }
};

class StallHistory {
public:
    struct Entry { uint32_t at, ms; bool frame; };
    static constexpr unsigned Capacity = 8;
    static constexpr unsigned PassMs = 50, GapMs = 1000;

    void pass(uint32_t start, uint32_t end) {
        if (end - start >= PassMs) add(start, end - start, false);
    }

    void scope(uint32_t now, bool expecting, uint32_t plan, uint32_t records, SamplePeriod period, unsigned depth) {
        if (expecting && tracking_ && plan == plan_) {
            if (records == records_) return;
            const auto gap = now - scopeAt_;
            if (gap >= GapMs && period.hz && period.ticks && depth) {
                const auto allowance = (uint64_t(depth) * period.ticks * 2000 + period.hz - 1) / period.hz;
                if (gap >= GapMs + allowance) add(scopeAt_, gap, true);
            }
        }
        tracking_ = expecting;
        scopeAt_ = now;
        plan_ = plan;
        records_ = records;
    }

    uint64_t count() const { return count_; }
    uint32_t longest() const { return longest_; }
    unsigned kept() const { return count_ < Capacity ? unsigned(count_) : Capacity; }
    const Entry &entry(unsigned index) const { return entries_[(count_ - kept() + index) % Capacity]; }

private:
    void add(uint32_t at, uint32_t ms, bool frame) {
        entries_[count_ % Capacity] = {at, ms, frame};
        ++count_;
        if (ms > longest_) longest_ = ms;
    }

    Entry entries_[Capacity]{};
    uint64_t count_ = 0;
    uint32_t longest_ = 0, scopeAt_ = 0, plan_ = 0, records_ = 0;
    bool tracking_ = false;
};
}
