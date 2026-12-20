// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
class UsbAutoController {
public:
    struct Link {
        bool externalKnown, external, onBus, host, remote;
    };

    void start(uint32_t now, bool probe) {
        *this = {};
        state_ = probe ? State::Probe : State::Off;
        changedAt_ = now;
    }

    bool poll(uint32_t now, Link link) {
        const bool rose = link.externalKnown && externalKnown_ && link.external && !external_;
        if (link.externalKnown) {
            externalKnown_ = true;
            external_ = link.external;
            if (!external_) failures_ = 0;
        }
        if (state_ == State::Off) {
            constexpr uint32_t RetryDelay[]{30000, 60000, 120000};
            const auto retryDelay = RetryDelay[failures_ ? failures_ - 1 : 0];
            if (!rose && !link.remote && (!external_ || now - changedAt_ < retryDelay)) return false;
            if (rose) failures_ = 0;
            state_ = State::Probe;
            changedAt_ = now;
        }
        if (link.host) {
            state_ = State::Host;
            failures_ = 0;
        }
        if (state_ == State::Host) {
            if (external_ || link.host || link.remote) changedAt_ = now;
            else if (now - changedAt_ >= 5000) end(now);
        } else {
            if (onBus_ != link.onBus || rose || link.remote) changedAt_ = now;
            onBus_ = link.onBus;
            if (rose) failures_ = 0;
            if (now - changedAt_ >= (onBus_ ? 5000u : 30000u)) {
                // The first missed probe schedules the 30-second retry.
                if (external_ && failures_ < 3) ++failures_;
                end(now);
            }
        }
        return state_ != State::Off;
    }

private:
    enum class State : uint8_t { Off, Probe, Host };
    void end(uint32_t now) {
        state_ = State::Off;
        onBus_ = false;
        changedAt_ = now;
    }

    State state_ = State::Off;
    uint32_t changedAt_ = 0;
    uint8_t failures_ = 0;
    bool externalKnown_ = false, external_ = false, onBus_ = false;
};

class UsbFrameActivity {
public:
    void reset(uint32_t now, unsigned frame) {
        sampledAt_ = provenAt_ = now;
        frame_ = frame & FrameMask;
        proofs_ = 0;
    }

    bool sample(uint32_t now, unsigned frame) {
        const auto elapsed = now - sampledAt_;
        if (elapsed >= 4) {
            frame &= FrameMask;
            const auto advance = (frame - frame_) & FrameMask;
            // A full-speed host advances one frame per millisecond. Require
            // two credible spans so an isolated frame or bus reset is insufficient.
            if (elapsed <= 1000 && advance + 2 >= elapsed && advance <= elapsed + 2) {
                if (proofs_ < 2) ++proofs_;
                provenAt_ = now;
            } else if (elapsed > 1000 || now - provenAt_ >= 100) proofs_ = 0;
            sampledAt_ = now;
            frame_ = frame;
        }
        return proofs_ >= 2 && now - provenAt_ < 100;
    }

private:
    static constexpr unsigned FrameMask = 2047;
    unsigned frame_ = 0;
    uint32_t sampledAt_ = 0, provenAt_ = 0;
    uint8_t proofs_ = 0;
};
}
