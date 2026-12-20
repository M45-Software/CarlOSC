// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
enum class TraceInterpolation : uint8_t { Linear, Spline, Sinc, Count };
inline constexpr auto DefaultTraceInterpolation = TraceInterpolation::Sinc;
inline constexpr unsigned TracePhases = 64;

struct TraceKernel {
    const int16_t *weights;
    unsigned count;
    bool reverse;
};

// Coefficients use Q14 and sum to one. Phases run from the current sample to the next.
TraceKernel traceKernel(TraceInterpolation mode, unsigned phase);
int32_t traceWeighted(const int32_t *samples, TraceKernel kernel);
}
