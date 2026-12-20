// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter.hpp"

namespace carl {
// Interpret all four debounced contacts together. After an overlap, releasing
// one side must not turn the remaining contact into a new tap or repeat.
class ArrowPad {
public:
    static constexpr unsigned bit(Key key) { return 1u << unsigned(key); }
    static constexpr unsigned Vertical = (1u << unsigned(Key::Up)) | (1u << unsigned(Key::Down));
    static constexpr unsigned Horizontal = (1u << unsigned(Key::Left)) | (1u << unsigned(Key::Right));
    static constexpr unsigned Mask = Vertical | Horizontal;
    static constexpr uint32_t OutdoorHoldMs = 1000;
    struct Action {
        Key key = Key::Count;
        unsigned repeats = 0;
        bool toggleOutdoor = false;
    };

    Action poll(unsigned down, unsigned repeatable, uint32_t now, bool enabled = true) {
        down &= Mask;
        Action action;
        if (enabled && state_ == State::Single && down != prior_ && !(down & prior_) && !sent_)
            action.key = singleKey_;
        if (!down) {
            state_ = State::Idle;
        } else if (!enabled) {
            state_ = State::Blocked;
        } else if (state_ == State::Chord) {
            if (down != Vertical) state_ = State::Blocked;
            else if (now - started_ >= OutdoorHoldMs) {
                state_ = State::Blocked;
                action.toggleOutdoor = true;
            }
        } else if (state_ != State::Blocked) {
            if (down & (down - 1)) {
                state_ = down == Vertical ? State::Chord : State::Blocked;
                started_ = now;
            } else if (state_ != State::Single || down != prior_) {
                state_ = State::Single;
                singleKey_ = Key(__builtin_ctz(down));
                next_ = now + 400;
                repeats_ = 0;
                sent_ = false;
            } else if (int32_t(now - next_) >= 0 && (!sent_ || (repeatable & down))) {
                action.key = singleKey_;
                action.repeats = repeats_;
                if (repeats_ < 255) ++repeats_;
                sent_ = true;
                next_ = now + 80;
            }
        }
        prior_ = down;
        return action;
    }

private:
    enum class State { Idle, Single, Chord, Blocked };
    State state_ = State::Idle;
    Key singleKey_ = Key::Count;
    unsigned prior_ = 0, repeats_ = 0;
    uint32_t started_ = 0, next_ = 0;
    bool sent_ = false;
};
}
