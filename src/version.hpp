// SPDX-License-Identifier: MPL-2.0
#pragma once

#define CARLOSC_VERSION "0.8.1"
#ifndef CARLOSC_REVISION
#define CARLOSC_REVISION ""
#endif

namespace carl {
inline constexpr char FirmwareVersion[] = CARLOSC_VERSION;
inline constexpr unsigned FirmwareBuild = 1;
inline constexpr char FirmwareRevision[] = CARLOSC_REVISION;
}
