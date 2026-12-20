// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

namespace carl {
struct StackWatermark {
    static constexpr uint32_t Fill = 0x7ac391e5;
    const volatile uint32_t *floor = nullptr;
    const volatile uint32_t *top = nullptr;

    unsigned capacity() const { return reinterpret_cast<uintptr_t>(top) - reinterpret_cast<uintptr_t>(floor); }
    unsigned untouched() const {
        auto *at = floor;
        while (at != top && *at == Fill) ++at;
        return reinterpret_cast<uintptr_t>(at) - reinterpret_cast<uintptr_t>(floor);
    }
};
}
