// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
using FlashRead = bool (*)(uint32_t address, uint8_t *data, unsigned bytes);
using FlashWrite = bool (*)(void *context, uint32_t address, const uint8_t *data, unsigned bytes);

// Writes commit to flash before returning. A readable partition is formatted in place.
const char *formatFileStorage(FlashRead read, FlashWrite write, void *context, uint32_t capacity,
                              uint32_t factoryVolumeBytes, bool restoreFactoryCapacity);
}
