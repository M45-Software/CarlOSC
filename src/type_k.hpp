// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
bool typeKDeciC(int64_t probeNv, int junctionDeciC, int &temperature);
bool dieTemperatureDeciC(uint16_t sensor, uint16_t reference, uint16_t factoryReference,
                         uint16_t cal30, uint16_t cal130, int &temperature);
}
