// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
enum class BootStage : uint32_t { Startup, CoreClock, Board, PanelClock, Storage, Meter, Display, Running };
enum class ResetIssue : uint32_t { None, Exception, CoreClock, PanelClock, Watchdog };

// The fixed SRAM4 address and field order are part of the SWD diagnostic interface.
struct ResetReport {
    uint32_t signature, entryResetFlags;
    BootStage stage;
    ResetIssue issue;
    BootStage failedStage;
    uint32_t failureResetFlags, exception, cfsr, hfsr, mmfar, bfar;
    uint32_t unconfirmed, awaitingReset, logOffset, pc, lr;
};
inline constexpr uint32_t CrashLogNew = UINT32_MAX, CrashLogSaved = UINT32_MAX - 1;
extern "C" volatile ResetReport carlosc_reset_report;
[[noreturn]] void resetAfterIssue(ResetIssue issue);
}
