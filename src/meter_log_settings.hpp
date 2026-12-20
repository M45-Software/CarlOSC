// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {

struct MeterLogSettings {
    // These indices are stored in the preferences journal. Keep their assigned values.
    static constexpr unsigned IntervalCount = 9, DurationCount = 12, BandCount = 9;

    constexpr unsigned interval() const {
        if (intervalIndex < 4) return step125(intervalIndex);
        if (intervalIndex == 4) return Minute / 2;
        return Minute * step125(intervalIndex - 5);
    }

    constexpr unsigned duration() const {
        constexpr unsigned Minutes[] = {1, 5, 10, 30};
        constexpr unsigned Hours[] = {1, 2, 4, 8, 12};
        constexpr unsigned Days[] = {1, 2, 7};
        if (durationIndex < 4) return Minute * Minutes[durationIndex];
        if (durationIndex < 9) return Hour * Hours[durationIndex - 4];
        return Day * Days[durationIndex - 9];
    }

    constexpr unsigned band() const { return step125(bandIndex); }
    bool valid() const { return intervalIndex < IntervalCount && durationIndex < DurationCount && bandIndex < BandCount; }
    uint8_t intervalIndex = 0, durationIndex = 4, bandIndex = 5;
    bool event = false;

private:
    static constexpr unsigned Minute = 60, Hour = 60 * Minute, Day = 24 * Hour;

    static constexpr unsigned step125(unsigned index) {
        constexpr unsigned Steps[] = {1, 2, 5};
        constexpr unsigned Decades[] = {1, 10, 100};
        return Steps[index % 3] * Decades[index / 3];
    }
};

}
