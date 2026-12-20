// SPDX-License-Identifier: MPL-2.0
#include "trace_interpolation.hpp"
#include <algorithm>

namespace carl {
namespace {
constexpr int Scale = 16384;
constexpr unsigned Half = TracePhases / 2;

// Normalized eight-tap Lanczos (sinc(x) * sinc(x/4)), phases 0 through 1/2.
// Reversing the taps supplies phases 33 through 64. Keep the table in flash.
constexpr int16_t SincWeights[Half + 1][8] = {
    {0, 0, 0, 16384, 0, 0, 0, 0},
    {-25, 80, -226, 16377, 235, -83, 26, 0},
    {-49, 158, -443, 16356, 478, -168, 53, -1},
    {-71, 232, -651, 16319, 730, -255, 82, -2},
    {-93, 304, -850, 16271, 990, -345, 111, -4},
    {-113, 373, -1040, 16207, 1257, -436, 142, -6},
    {-132, 438, -1220, 16130, 1533, -529, 173, -9},
    {-149, 501, -1390, 16038, 1815, -623, 205, -13},
    {-165, 560, -1551, 15933, 2105, -719, 238, -17},
    {-180, 615, -1703, 15817, 2401, -816, 271, -21},
    {-193, 668, -1845, 15685, 2703, -913, 305, -26},
    {-205, 717, -1977, 15540, 3012, -1011, 339, -31},
    {-216, 762, -2100, 15385, 3326, -1110, 374, -37},
    {-226, 804, -2213, 15216, 3646, -1208, 409, -44},
    {-234, 842, -2316, 15034, 3970, -1307, 445, -50},
    {-241, 877, -2410, 14841, 4299, -1405, 480, -57},
    {-247, 908, -2495, 14638, 4631, -1502, 516, -65},
    {-251, 936, -2571, 14422, 4968, -1598, 551, -73},
    {-255, 961, -2638, 14196, 5308, -1693, 586, -81},
    {-257, 982, -2695, 13960, 5650, -1786, 620, -90},
    {-258, 1000, -2744, 13711, 5995, -1877, 655, -98},
    {-258, 1014, -2785, 13458, 6341, -1967, 688, -107},
    {-258, 1025, -2816, 13193, 6689, -2053, 721, -117},
    {-256, 1034, -2840, 12919, 7038, -2138, 753, -126},
    {-253, 1039, -2856, 12635, 7388, -2218, 784, -135},
    {-250, 1041, -2863, 12347, 7737, -2296, 813, -145},
    {-246, 1040, -2864, 12050, 8086, -2370, 842, -154},
    {-241, 1036, -2857, 11746, 8434, -2440, 869, -163},
    {-235, 1030, -2842, 11435, 8780, -2506, 894, -172},
    {-229, 1021, -2821, 11119, 9124, -2567, 918, -181},
    {-222, 1009, -2794, 10797, 9466, -2623, 941, -190},
    {-215, 995, -2760, 10472, 9804, -2674, 961, -199},
    {-207, 979, -2720, 10140, 10140, -2720, 979, -207},
};

struct SplineTable {
    int16_t weights[Half + 1][4]{};
    constexpr SplineTable() {
        constexpr int p = TracePhases, divisor = 2 * p * p * p / Scale;
        const auto round = [](int n) { return (n + (n < 0 ? -divisor / 2 : divisor / 2)) / divisor; };
        for (int t = 0; t <= int(Half); ++t) {
            const int t2 = t * t, t3 = t2 * t;
            weights[t][0] = int16_t(round(-t * p * p + 2 * t2 * p - t3));
            weights[t][2] = int16_t(round(t * p * p + 4 * t2 * p - 3 * t3));
            weights[t][3] = int16_t(round(-t2 * p + t3));
            weights[t][1] = int16_t(Scale - weights[t][0] - weights[t][2] - weights[t][3]);
        }
    }
};
constexpr SplineTable Spline;

template<unsigned Count, bool Reverse>
int64_t weightedSum(const int32_t *samples, const int16_t *weights) {
    int64_t sum = 0;
#pragma GCC unroll 8
    for (unsigned i = 0; i < Count; ++i)
        sum += int64_t(samples[i]) * weights[Reverse ? Count - 1 - i : i];
    return sum;
}
}

TraceKernel traceKernel(TraceInterpolation mode, unsigned phase) {
    const bool reverse = phase > Half;
    const auto index = reverse ? TracePhases - phase : phase;
    if (mode == TraceInterpolation::Spline) return {Spline.weights[index], 4, reverse};
    return {SincWeights[index], 8, reverse};
}

int32_t traceWeighted(const int32_t *samples, TraceKernel kernel) {
    if (!kernel.count) return 0;
    const auto *weights = kernel.weights;
    const int64_t sum = kernel.count == 4 ?
        (kernel.reverse ? weightedSum<4, true>(samples, weights) : weightedSum<4, false>(samples, weights)) :
        (kernel.reverse ? weightedSum<8, true>(samples, weights) : weightedSum<8, false>(samples, weights));
    const auto rounded = (sum + (sum < 0 ? -Scale / 2 : Scale / 2)) / Scale;
    return int32_t(std::clamp<int64_t>(rounded, INT32_MIN, INT32_MAX));
}
}
