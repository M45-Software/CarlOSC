// SPDX-License-Identifier: MPL-2.0
// ZT703S wiring and DTM0660 link cross-checked against bve/OpenOSC.
#include "stm32h7b0xx.h"
#include "awg_storage.hpp"
#include "arrow_pad.hpp"
#include "screenshot.hpp"
#include "screenshot_viewer.hpp"
#include "calibration.hpp"
#include "reset_report.hpp"
#include "instrument_navigation.hpp"
#include "preferences.hpp"
#include "nor_preferences.hpp"
#include "nor_write_batch.hpp"
#include "storage_recovery.hpp"
#include "meter_log.hpp"
#include "meter_log_view.hpp"
#include "scope_disk_export.hpp"
#include "screen.hpp"
#include "timing.hpp"
#include "type_k.hpp"
#if defined(CARLOSC_USB_BENCH)
#include "usb_controller.hpp"
#include "usb_transport.hpp"
#endif
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <utility>
#include <initializer_list>
#include <new>

#if defined(CARLOSC_STANDALONE) && !defined(CARLOSC_RECOVERY_ONLY) && !defined(CARLOSC_CLOCK_BENCH)
#define CARLOSC_DYNAMIC_CLOCK
#endif

extern "C" {
volatile carl::CarlOscTiming carlosc_timing;
carl::BootTiming carlosc_boot_timing;
// Keep the infrequently written history out of the DTCM rendering stack budget.
volatile carl::PresentationFrameTiming carlosc_key_frames[carl::CarlOscTiming::FrameHistory]
    __attribute__((section(".framebuffer")));
#if defined(CARLOSC_USB_BENCH)
extern uint32_t _bssEnd, _stack;
#endif
}

namespace {
using carl::Key;

constexpr char RecoveryModel[] = "ZT703S";
constexpr const char *ReinstallPackage = "COPY THE REGULAR ZOYI-703S-FW-V143.ZTK";
constexpr uint16_t BootPowerControlWord = 0x1600;

constexpr unsigned ChargeStatusPin = 11;

volatile uint32_t &preferenceRegister(unsigned word) {
    static_assert(offsetof(TAMP_TypeDef, BKP31R) - offsetof(TAMP_TypeDef, BKP22R) ==
                  (carl::PreferenceJournal::Words - 1) * sizeof(uint32_t));
    return *reinterpret_cast<volatile uint32_t *>(TAMP_BASE + offsetof(TAMP_TypeDef, BKP22R) + word * sizeof(uint32_t));
}

uint32_t readPreference(unsigned word) { return preferenceRegister(word); }

bool writeBackupRegister(volatile uint32_t &slot, uint32_t value) {
    const bool locked = !(PWR->CR1 & PWR_CR1_DBP);
    if (locked) {
        PWR->CR1 |= PWR_CR1_DBP;
        for (unsigned i = 0; i < 32 && !(PWR->CR1 & PWR_CR1_DBP); ++i) __NOP();
    }
    const bool unlocked = PWR->CR1 & PWR_CR1_DBP;
    if (unlocked) slot = value;
    __DSB();
    const bool written = unlocked && slot == value;
    if (locked) PWR->CR1 &= ~PWR_CR1_DBP;
    return written;
}

bool writePreference(unsigned word, uint32_t value) { return writeBackupRegister(preferenceRegister(word), value); }

#if defined(CARLOSC_BENCH_CLOCK_360)
constexpr uint32_t ClockGuardMarker = 0x434c0330;
bool armClockGuard() {
    RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN;
    __DSB();
    return TAMP->BKP21R == 0 && writeBackupRegister(TAMP->BKP21R, ClockGuardMarker);
}

void clearClockGuard() {
    if (TAMP->BKP21R == ClockGuardMarker) writeBackupRegister(TAMP->BKP21R, 0);
}
#endif
using DmaQueue = carl::Scope::DmaQueue;
volatile uint32_t milliseconds, millisecondEpoch;
volatile uint8_t rxHead, rxTail;
volatile bool rxError;
struct RxByte { uint8_t value; uint32_t arrivedAt, arrivedUs; };
RxByte rx[128];
volatile uint32_t reloadSequence, reloadAt, reloadUs;
uint32_t hsiHz, coreHz;
constexpr uint32_t RecoveryCoreHz = 200000000, Bench280Hz = 280000000, Bench360Hz = 360000000;
#if defined(CARLOSC_DYNAMIC_CLOCK)
bool restoreSysTickPeriod;
#endif
#if defined(CARLOSC_BENCH_CLOCK_360)
constexpr uint32_t BenchCoreHz = Bench360Hz;
#else
constexpr uint32_t BenchCoreHz = Bench280Hz;
#endif
uint16_t pixels[2][carl::Width * carl::Height] __attribute__((section(".framebuffer"), aligned(64)));
alignas(carl::NorWriteBatch) uint8_t logWriterStorage[sizeof(carl::NorWriteBatch)] __attribute__((section(".framebuffer")));
alignas(carl::MeterLog) uint8_t meterLogStorage[sizeof(carl::MeterLog)] __attribute__((section(".framebuffer")));
// The log and scope export serialize their use of the disk and its CSV buffer.
#if defined(CARLOSC_USB_BENCH)
char diskCsvBuffer[carl::NorWriteBatch::BlockBytes] __attribute__((section(".usb_state")));
#else
char diskCsvBuffer[carl::NorWriteBatch::BlockBytes] __attribute__((section(".cpu_itcm")));
#endif
// Leave DTCM for the main frame and the renderer. These objects are CPU-owned.
alignas(carl::ZlibWorkspace) uint8_t diskCodecStorage[sizeof(carl::ZlibWorkspace)] __attribute__((section(".cpu_itcm")));
char captureGzipInput[carl::ScopeDiskExport::GzipInputBytes] __attribute__((section(".cpu_itcm")));
alignas(carl::Meter) uint8_t meterStorage[sizeof(carl::Meter)] __attribute__((section(".cpu_itcm")));
alignas(carl::InterleaveTrainer) uint8_t firTrainerStorage[sizeof(carl::InterleaveTrainer)] __attribute__((section(".cpu_itcm")));
alignas(carl::Scope) uint8_t scopeState[sizeof(carl::Scope)] __attribute__((section(".cpu_sram4")));
alignas(carl::Generator) uint8_t generatorStorage[sizeof(carl::Generator)] __attribute__((section(".cpu_sram4")));
#if defined(CARLOSC_USB_BENCH)
alignas(carl::AwgStorage) uint8_t awgStorage[sizeof(carl::AwgStorage)] __attribute__((section(".usb_state")));
#else
// File I/O uses polled SPI, so the filesystem workspace can live outside AXI.
alignas(carl::AwgStorage) uint8_t awgStorage[sizeof(carl::AwgStorage)] __attribute__((section(".cpu_sram4")));
#endif
// The saved-log parser and plot are CPU-owned. Keep AXI SRAM available to the capture buffers.
alignas(carl::MeterLogView) uint8_t meterLogViewStorage[sizeof(carl::MeterLogView)];
#if defined(CARLOSC_USB_BENCH)
alignas(carl::RawScopeRecord) uint8_t waveStorage[sizeof(carl::RawScopeRecord)] __attribute__((section(".usb_state")));
// The parser and response staging are CPU-owned. Leave AXI for acquisition and snapshots.
alignas(carl::ScpiInstrument) uint8_t scpiStorage[sizeof(carl::ScpiInstrument)] __attribute__((section(".cpu_sram4")));
#if defined(CARLOSC_USB_DEBUG)
carl::DebugSession debugSession __attribute__((section(".usb_state"))){};
#else
carl::SerialUartPages usbUartPages __attribute__((section(".usb_state")));
#endif
alignas(carl::usb::Transport) uint8_t usbStorage[sizeof(carl::usb::Transport)] __attribute__((section(".usb_state")));
#endif
#if !defined(CARLOSC_SCOPE_BURST)
alignas(64) uint8_t screenHead[carl::ScreenSnapshot::HeadBytes] __attribute__((section(".usb_screen")));
#endif
#if !defined(CARLOSC_SCOPE_BURST) || defined(CARLOSC_USB_BENCH)
alignas(64) uint8_t screenTail[carl::ScreenSnapshot::TailBytes] __attribute__((section(".usb_state")));
#endif
alignas(carl::ScreenshotViewer) uint8_t screenshotViewerStorage[sizeof(carl::ScreenshotViewer)] __attribute__((section(".cpu_itcm")));
unsigned front;
// DMA writes these buffers with D-cache disabled. The consumer checks slot
// ownership across its copy, with a compiler and memory barrier on both sides.
constexpr unsigned ScopeDmaWords = DmaQueue::Slots * carl::Scope::DmaBlock;
#if !defined(CARLOSC_SCOPE_BURST) || defined(CARLOSC_USB_BENCH)
alignas(64) uint16_t scopeSamples[ScopeDmaWords] __attribute__((section(".scope_dma")));
#endif
#if defined(CARLOSC_USB_BENCH)
// Keep the file workspaces in AXI SRAM alongside the USB snapshot and controller.
constexpr unsigned ScopeRecordDepth = carl::Scope::MaximumDepth;
#elif defined(CARLOSC_SCOPE_BURST)
// Keep the split-bank DMA arena available at every configured timebase.
constexpr unsigned ScopeRecordDepth = carl::Scope::MaximumSplitDepth;
#else
constexpr unsigned ScopeRecordDepth = carl::Scope::MaximumStreamingDepth;
#endif
#if !defined(CARLOSC_USB_BENCH) && !defined(CARLOSC_SCOPE_BURST)
constexpr unsigned ScopeReferenceDepth = carl::Scope::MaximumRollDepth;
#else
constexpr unsigned ScopeReferenceDepth = ScopeRecordDepth;
#endif
alignas(64) uint16_t scopeHistory[carl::Scope::captureHistoryWords(ScopeRecordDepth, ScopeReferenceDepth)]
    __attribute__((section(".scope_records")));
alignas(64) uint16_t scopeRecord[ScopeRecordDepth] __attribute__((section(".scope_records")));
alignas(64) uint8_t scopeReference[ScopeReferenceDepth] __attribute__((section(".scope_records")));
alignas(carl::Scope::Storage) uint8_t scopeStorageBuffer[sizeof(carl::Scope::Storage)] __attribute__((section(".scope_records")));
#if defined(CARLOSC_SCOPE_BURST)
using BurstPlan = carl::Scope::BurstPlan;
constexpr unsigned BurstLaneWords = BurstPlan::OrdinaryLaneTransfers;
// Two lanes per SRAM bank, one from each DMA controller. This keeps burst writes off AXI SRAM.
alignas(64) uint16_t burstSamples[BurstPlan::Lanes * BurstLaneWords] __attribute__((section(".scope_burst")));
#if !defined(CARLOSC_USB_BENCH)
constexpr bool SplitBurst = true;
constexpr unsigned SplitLaneWords = BurstPlan::SplitLaneTransfers;
static_assert(SplitLaneWords == 2 * BurstLaneWords && SplitLaneWords <= UINT16_MAX);
alignas(64) uint16_t burstSamplesAxi[2 * SplitLaneWords] __attribute__((section(".scope_burst_axi")));
// Streaming owns the first half of AXI burst memory. A pending screenshot
// uses the second half and blocks split bursts that would write there.
static_assert(ScopeDmaWords <= SplitLaneWords);
static_assert(carl::ScreenSnapshot::TailBytes <= SplitLaneWords * sizeof(uint16_t));
constexpr auto *scopeSamples = burstSamplesAxi;
#else
constexpr bool SplitBurst = false;
#endif
using BurstLanes = std::array<uint16_t *, BurstPlan::Lanes>;

constexpr BurstLanes burstDestinations(BurstPlan plan, unsigned slot) {
#if !defined(CARLOSC_USB_BENCH)
    // One full lane in each AHB bank and two full lanes in AXI SRAM.
    if (plan.usesSplitBanks(SplitBurst)) {
        const unsigned offset = slot * (SplitLaneWords / 2);
        return {burstSamples + offset, burstSamplesAxi + offset, burstSamplesAxi + SplitLaneWords + offset,
                burstSamples + SplitLaneWords + offset};
    }
#else
    (void)plan;
#endif
    auto *const first = burstSamples + slot * (BurstLaneWords / 2);
    return {first, first + BurstLaneWords, first + 2 * BurstLaneWords, first + 3 * BurstLaneWords};
}
#if !defined(CARLOSC_USB_BENCH)
constexpr auto DeepInterleave = BurstPlan::forDepth(ScopeRecordDepth, BurstPlan::Rate50Ticks, true);
static_assert(DeepInterleave.samples() == 2 * ScopeRecordDepth && DeepInterleave.transfers <= SplitLaneWords);
static_assert(DeepInterleave.usesSplitBanks(SplitBurst) && !DeepInterleave.fitsOverlap(SplitBurst));
static_assert([] {
    constexpr auto plan = BurstPlan::forDepth(carl::Scope::MaximumBurstDepth, BurstPlan::Rate50Ticks);
    constexpr auto first = burstDestinations(plan, 0), second = burstDestinations(plan, 1);
    for (unsigned lane = 0; lane < BurstPlan::Lanes; ++lane)
        if (second[lane] - first[lane] != plan.transfers) return false;
    return true;
}(), "Split burst slots must fit side by side in each lane");
#endif
volatile bool burstWake;
volatile uint32_t burstWakeAt, burstWakeUs;
#endif
volatile uint32_t scopeDmaSequence, scopeDmaError;
volatile uint32_t scopeDmaDoneMs[DmaQueue::Slots], scopeDmaLastCycle, scopeDmaCycleLimit;
volatile uint32_t scopeDmaDoneUs[DmaQueue::Slots];
volatile unsigned scopeDmaSlots = DmaQueue::Slots, scopeDmaStride = carl::Scope::DmaBlock;
volatile uint32_t counterWraps;
constexpr unsigned EdgeQueueSize = 64;
constexpr uint32_t FastEdgeHz = 5000, ResumeTimedMilliHz = 4000000;
volatile uint32_t edgeStamps[EdgeQueueSize], edgeMinTicks, lastEdgeStamp;
volatile unsigned edgeHead, edgeTail;
volatile bool edgeSeen, edgeFallback;
constexpr uint32_t ScopeDmaErrors = DMA_LISR_FEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_TEIF0;
constexpr uint32_t ScopeDmaFlags = ScopeDmaErrors | DMA_LISR_HTIF0 | DMA_LISR_TCIF0;
constexpr uint32_t ScopeDmaMissedTarget = 1u << 31;
constexpr uint32_t Tim1Compare2Request = 12; // STM32H7B0 DMAMUX1 TIM1_CH2.
constexpr uint32_t Dac2Channel1Request = 17; // STM32H7B0 DMAMUX2 DAC2_CH1.
constexpr uint32_t MillisecondTick = 1000;
constexpr uint32_t ScreenshotHold = 700;
constexpr uint32_t ScopeAutoHold = 2000;
constexpr uint32_t AnalogSettleMs = 50, DmaDrainBudgetHz = 2000;
constexpr uint32_t Pin(unsigned bit) { return 1U << bit; }

struct TimingEvent {
    uint32_t at = 0;
    bool pending = false;
};

struct KeyTiming {
    TimingEvent key, function;
    carl::KeyDebounceDeadline debounce;
    uint32_t keyUs = 0;
    Key last = Key::Count;
    unsigned powerHoldStep = 0;
    unsigned powerHoldDuration = carl::PowerHold::DefaultMs;
    bool prioritizeFrame = false;
    bool screenshotRequested = false;
    carl::HoldPrompt holdPrompt;
    carl::PanelFeedback feedback;
};

struct PresentedFrame {
    TimingEvent key, scope, meter, function, rangeEstimate, rangeRefined;
    uint32_t keyUs = 0, scopeUs = 0, meterUs = 0;
    uint32_t scopeSequence = 0, meterSequence = 0;
    Key lastKey = Key::Count;
};

void recordLatency(volatile carl::LatencyTiming &timing, TimingEvent event, uint32_t latchAt) {
    if (!event.pending) return;
    const auto elapsed = latchAt - event.at;
    ++timing.count;
    timing.lastMs = elapsed;
    if (elapsed > timing.maxMs) timing.maxMs = elapsed;
}

bool stageCrashReport(carl::AwgStorage &storage, carl::NorWriteBatch &writer) {
    auto &report = carl::carlosc_reset_report;
    char line[192];
    const char *const reasons[] = {"none", "cpu-fault", "core-clock", "display-clock", "watchdog"};
    const char *const stages[] = {"startup", "core-clock", "board", "display-clock", "storage", "meter", "display", "running"};
    const unsigned reason = unsigned(report.issue), stage = unsigned(report.failedStage);
    char *out = line;
    const auto append = [&](const char *s) { while (*s) *out++ = *s++; };
    append("issue=");
    append(reason < std::size(reasons) ? reasons[reason] : "unknown");
    append(" stage=");
    append(stage < std::size(stages) ? stages[stage] : "unknown");
    const auto field = [&](const char *name, uint32_t value) {
        while (*name) *out++ = *name++;
        for (int shift = 28; shift >= 0; shift -= 4) *out++ = "0123456789ABCDEF"[(value >> shift) & 15];
    };
    field(" reset=", report.failureResetFlags);
    field(" exception=", report.exception);
    field(" pc=", report.pc);
    field(" lr=", report.lr);
    field(" cfsr=", report.cfsr);
    field(" hfsr=", report.hfsr);
    field(" mmfar=", report.mmfar);
    field(" bfar=", report.bfar);
    *out++ = '\n';
    return storage.stageCrashLog(writer, line, unsigned(out - line), report.logOffset);
}

void feed(uint32_t now) {
    static uint32_t lastFeed;
    if (now == lastFeed) return;
    // A stalled SysTick must not keep the watchdog alive from a timed wait.
    IWDG1->KR = 0xaaaa;
    lastFeed = now;
}

void watchdog() {
    IWDG1->KR = 0xcccc;
    IWDG1->KR = 0xaaaa;
    IWDG1->KR = 0x5555;
    IWDG1->PR = 6;                  // LSI / 256.
    IWDG1->RLR = 499;
    for (unsigned i = 0; i < 100000 && IWDG1->SR; ++i) __NOP();
    IWDG1->WINR = 0xfff;
    for (unsigned i = 0; i < 100000 && IWDG1->SR; ++i) __NOP();
    IWDG1->KR = 0xaaaa;
}

void waitMs(uint32_t ms) {
    const uint32_t start = milliseconds;
    for (uint32_t now = start; now - start < ms; now = milliseconds) feed(now);
}

void gpio(GPIO_TypeDef *port, unsigned pin, unsigned mode, unsigned pull = 0, unsigned af = 0) {
    const unsigned shift = 2 * pin, alt = 4 * (pin % 8);
    port->PUPDR = (port->PUPDR & ~(3U << shift)) | (pull << shift);
    port->OTYPER &= ~Pin(pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << shift)) | ((mode == 2 ? 3U : 0U) << shift);
    port->AFR[pin / 8] = (port->AFR[pin / 8] & ~(15U << alt)) | (af << alt);
    port->MODER = (port->MODER & ~(3U << shift)) | (mode << shift);
}

const char *norTransferError = nullptr;

bool awgNorTransfer(const uint8_t *command, unsigned header, uint8_t *data, unsigned size) {
    SPI4->CR1 = SPI_CR1_SSI;
    SPI4->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC;
    SPI4->CR2 = header + size;
    SPI4->CR1 |= SPI_CR1_SPE;
    GPIOE->BSRR = Pin(4) << 16;
    SPI4->CR1 |= SPI_CR1_CSTART;
    const auto started = milliseconds;
    const auto wait = [&](uint32_t flag) {
        while (!(SPI4->SR & flag)) {
            if (milliseconds - started < 20) continue;
            if (SPI4->SR & SPI_SR_MODF) norTransferError = "FLASH SPI MODE FAULT.";
            else if (!(SPI4->CFG2 & SPI_CFG2_MASTER)) norTransferError = "FLASH SPI MASTER MODE FAILED.";
            else if (flag == SPI_SR_TXP) norTransferError = "FLASH SPI TRANSMIT TIMED OUT.";
            else if (flag == SPI_SR_RXP) norTransferError = "FLASH SPI RECEIVE TIMED OUT.";
            else norTransferError = "FLASH SPI END OF TRANSFER TIMED OUT.";
            return false;
        }
        return true;
    };
    auto *const sendByte = reinterpret_cast<volatile uint8_t *>(&SPI4->TXDR);
    auto *const readByte = reinterpret_cast<volatile uint8_t *>(&SPI4->RXDR);
    bool ok = true;
    for (unsigned i = 0; i < header + size; ++i) {
        if (!wait(SPI_SR_TXP)) { ok = false; break; }
        *sendByte = i < header ? command[i] : 0xff;
        if (!wait(SPI_SR_RXP)) { ok = false; break; }
        const auto value = *readByte;
        if (i >= header) data[i - header] = value;
    }
    ok = ok && wait(SPI_SR_EOT);
    GPIOE->BSRR = Pin(4);
    SPI4->CR1 = SPI_CR1_SSI;
    return ok;
}

bool settingsNorSfdp(uint32_t address, uint8_t *data, unsigned size) {
    const uint8_t command[] = {0x5a, uint8_t(address >> 16), uint8_t(address >> 8), uint8_t(address), 0};
    return awgNorTransfer(command, sizeof command, data, size);
}

bool settingsNorStatus(uint8_t &status) {
    constexpr uint8_t ReadStatus = 0x05;
    return awgNorTransfer(&ReadStatus, 1, &status, 1);
}

uint32_t awgNorBytes = 0;
bool useBootNorCapacity = false;

carl::StorageNorProbe probeNor(uint32_t budgetMs) {
    RCC->APB2ENR |= RCC_APB2ENR_SPI4EN;
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI4RST;
    __DSB();
    RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI4RST;
    RCC->CDCCIP1R = (RCC->CDCCIP1R & ~RCC_CDCCIP1R_SPI45SEL) |
                    RCC_CDCCIP1R_SPI45SEL_0 | RCC_CDCCIP1R_SPI45SEL_1; // HSI.
    GPIOE->BSRR = Pin(4);
    gpio(GPIOE, 4, 1);
    for (unsigned pin : {2U, 5U, 6U}) gpio(GPIOE, pin, 2, 0, 5);
    SPI4->CFG1 = (2U << SPI_CFG1_MBR_Pos) | 7; // Divide by eight, eight-bit frames.
    // The internal select must already be inactive when requesting master mode (RM0455).
    SPI4->CR1 = SPI_CR1_SSI;
    SPI4->CFG2 = SPI_CFG2_SSM;
    SPI4->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_CPOL | SPI_CFG2_CPHA | SPI_CFG2_AFCNTR;
    const auto readId = [](uint8_t (&id)[3]) {
        constexpr uint8_t command = 0x9f;
        return awgNorTransfer(&command, 1, id, sizeof id);
    };
    return carl::probeStorageNor(settingsNorStatus, readId, settingsNorSfdp,
                                 [] { return uint32_t(milliseconds); }, waitMs, budgetMs);
}

uint32_t awgNorCapacity() {
    if (!useBootNorCapacity) awgNorBytes = probeNor(0).bytes;
    return awgNorBytes;
}

bool awgNorRead(uint32_t address, uint8_t *data, unsigned size) {
    if (address > awgNorBytes || size > awgNorBytes - address) return false;
    const bool wide = awgNorBytes > 0x1000000;
    // A dedicated four-byte read avoids altering the NOR addressing mode Recovery uses.
    while (size) {
        const unsigned addressBytes = wide ? 4 : 3;
        uint8_t command[5] = {uint8_t(wide ? 0x13 : 0x03)};
        for (unsigned i = 0; i < addressBytes; ++i) command[addressBytes - i] = uint8_t(address >> (8 * i));
        const unsigned chunk = size < 4096 ? size : 4096;
        if (!awgNorTransfer(command, addressBytes + 1, data, chunk)) return false;
        data += chunk;
        address += chunk;
        size -= chunk;
    }
    return true;
}

carl::NorPreferences::Status settingsNorPoll() {
    using Status = carl::NorPreferences::Status;
    uint8_t status;
    if (!settingsNorStatus(status)) return Status::Fault;
    return status & 1 ? Status::Busy : Status::Ready;
}

bool settingsNorCommand(const uint8_t *command, unsigned size) {
    constexpr uint8_t WriteEnable = 0x06;
    uint8_t status;
    return settingsNorPoll() == carl::NorPreferences::Status::Ready &&
           awgNorTransfer(&WriteEnable, 1, nullptr, 0) && settingsNorStatus(status) && (status & 3) == 2 &&
           awgNorTransfer(command, size, nullptr, 0);
}

bool settingsNorWrite(uint32_t address, const uint8_t *record, unsigned size) {
    constexpr unsigned Block = carl::NorWriteBatch::BlockBytes, Page = carl::NorWriteBatch::PageBytes;
    const unsigned footprint = record ? size : Block;
    if (address % (record ? Page : Block) || address >= awgNorBytes || awgNorBytes - address < footprint ||
        (record && (!size || size > Page))) return false;
    const unsigned addressBytes = awgNorBytes > 0x1000000 ? 4 : 3;
    const uint8_t opcode = record ? (addressBytes == 4 ? 0x12 : 0x02) : (addressBytes == 4 ? 0x21 : 0x20);
    uint8_t command[5 + Page] = {opcode};
    for (unsigned i = 0; i < addressBytes; ++i) command[addressBytes - i] = uint8_t(address >> (8 * i));
    if (record) std::memcpy(command + addressBytes + 1, record, size);
    return settingsNorCommand(command, addressBytes + 1 + size);
}

bool settingsNorErase(uint32_t address) { return settingsNorWrite(address, nullptr, 0); }

bool settingsNorProgram(uint32_t address, const uint8_t *record, unsigned size) {
    return record && settingsNorWrite(address, record, size);
}

carl::NorWriteBatch::Status logNorPoll() {
    using Log = carl::NorWriteBatch::Status;
    using Preference = carl::NorPreferences::Status;
    const auto status = settingsNorPoll();
    return status == Preference::Ready ? Log::Ready : status == Preference::Busy ? Log::Busy : Log::Fault;
}

void writeLatch(uint16_t word) {
    const uint32_t interrupts = __get_PRIMASK();
    __disable_irq();
    // Preserve the pulse widths when running on the faster Recovery clock.
    const unsigned delay = std::max<unsigned>(16, coreHz / 4000000);
    for (unsigned i = 16; i > 0; --i) {
        GPIOE->BSRR = Pin(7) << 16 | ((word & Pin(i - 1)) ? Pin(1) : Pin(1) << 16);
        for (unsigned n = 0; n < delay; ++n) __NOP();
        GPIOE->BSRR = Pin(7);
        for (unsigned n = 0; n < delay; ++n) __NOP();
    }
    GPIOE->BSRR = (Pin(7) << 16) | Pin(3);
    for (unsigned n = 0; n < delay; ++n) __NOP();
    GPIOE->BSRR = Pin(3) << 16;
    __set_PRIMASK(interrupts);
}

constexpr uint16_t MeterPowerBit = 0x2000;
uint16_t latchWord;
bool meterPowerAllowed = true;

void latch(uint16_t word) {
    latchWord = word;
    writeLatch(meterPowerAllowed ? word : uint16_t(word & ~MeterPowerBit));
}

void allowMeterPower(bool enabled) {
    meterPowerAllowed = enabled;
    latch(latchWord);
}

enum KeyPort : uint8_t { KeyPortA, KeyPortB, KeyPortC };
GPIO_TypeDef *const keyPorts[] = {GPIOA, GPIOB, GPIOC};
struct Contact { KeyPort port; uint8_t pin; };
constexpr auto PowerContact = Contact{KeyPortC, 10};
constexpr Contact keypad[] = {
    {KeyPortC, 2}, {KeyPortC, 3}, {KeyPortC, 5}, {KeyPortB, 4}, PowerContact,
    {KeyPortB, 2}, {KeyPortA, 2}, {KeyPortA, 0}, {KeyPortB, 3}, {KeyPortB, 6},
    {KeyPortC, 1}, {KeyPortB, 14}, {KeyPortB, 7}
};
static_assert(sizeof keypad / sizeof *keypad == unsigned(Key::Count));
constexpr unsigned KeyCount = unsigned(Key::Count);
constexpr unsigned PowerKey = 1u << unsigned(Key::Power);
volatile unsigned keyContactMask, keyContactRevision;
volatile bool keyContactsReady;
volatile uint32_t keyEdgeMs[KeyCount], keyEdgeUs[KeyCount];

template<std::size_t... Index>
unsigned packKeyContacts(const uint32_t (&ports)[3], std::index_sequence<Index...>) {
    return (... | (((ports[keypad[Index].port] >> keypad[Index].pin) & 1u) << Index));
}

unsigned readKeyContacts() {
    // Pin positions are constant. Read each volatile port once before packing its key bits.
    const uint32_t ports[]{GPIOA->IDR, GPIOB->IDR, GPIOC->IDR};
    const auto high = packKeyContacts(ports, std::make_index_sequence<KeyCount>{});
    return high ^ ((1u << KeyCount) - 1u - PowerKey);
}

#if defined(CARLOSC_CLOCK_BENCH)
unsigned bootClockArrows;

unsigned readBootClockArrows() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN;
    __DSB();
    unsigned down = 0;
    for (const auto key : {Key::Left, Key::Right}) {
        const auto contact = keypad[unsigned(key)];
        auto *const port = keyPorts[contact.port];
        gpio(port, contact.pin, 0, 1);
        if (!(port->IDR & Pin(contact.pin))) down |= carl::ArrowPad::bit(key);
    }
    return down;
}
#endif

struct KeySnapshot {
    carl::ScopeTimeStamp edges[KeyCount];
    uint32_t now = 0;
    unsigned down = 0, revision = UINT32_MAX;
};

void sampleKeyContacts(KeySnapshot &sample) {
    // SysTick finishes publishing every edge before foreground execution resumes.
    do {
        sample.now = milliseconds;
        const auto revision = keyContactRevision;
        if (sample.revision != revision) {
            sample.down = keyContactMask;
            for (unsigned i = 0; i < KeyCount; ++i) sample.edges[i] = {keyEdgeMs[i], keyEdgeUs[i]};
            sample.revision = revision;
        }
    } while (sample.now != milliseconds);
}

bool stopGeneratorOutput() {
    gpio(GPIOA, 6, 3);
    TIM6->CR1 = TIM13->CR1 = 0;
    TIM13->CCER = 0;
    DAC2->CR = 0;
    BDMA2_Channel0->CCR &= ~BDMA_CCR_EN;
    for (unsigned wait = 0; wait < 10000 && (BDMA2_Channel0->CCR & BDMA_CCR_EN); ++wait) __NOP();
    BDMA2->IFCR = BDMA_IFCR_CGIF0;
    __DSB();
    return !(BDMA2_Channel0->CCR & BDMA_CCR_EN);
}

void stopJackSerialHardware() {
    gpio(GPIOC, 6, 3);
    if (!(RCC->APB2ENR & RCC_APB2ENR_USART6EN)) return;
    USART6->CR1 = 0;
    RCC->APB2ENR &= ~RCC_APB2ENR_USART6EN;
}

#if defined(CARLOSC_USB_BENCH)
constexpr uint32_t RecoveryVectors = 0x08020000, RecoveryLimit = 0x08040000;

bool recoveryLoaderPresent() {
#if defined(CARLOSC_STANDALONE)
    // The application itself occupies this slot in the standalone image.
    return false;
#else
    const auto *vectors = reinterpret_cast<const volatile uint32_t *>(RecoveryVectors);
    const uint32_t stack = vectors[0], entry = vectors[1];
    return stack == 0x2001ff00 && (entry & 1) && entry >= RecoveryVectors && entry < RecoveryLimit;
#endif
}

[[noreturn]] void enterRecovery() {
    constexpr uint32_t RecoveryMagic = 0x52454356;
    auto *request = reinterpret_cast<volatile uint32_t *>(0x2001ffc0);
    request[0] = RecoveryMagic;
    request[1] = ~RecoveryMagic;
    // The factory reset handler can clear retained DTCM before Recovery runs.
    __disable_irq();
    SysTick->CTRL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    for (unsigned i = 0; i < 8; ++i) {
        NVIC->ICER[i] = UINT32_MAX;
        NVIC->ICPR[i] = UINT32_MAX;
    }
    const auto *vectors = reinterpret_cast<const volatile uint32_t *>(RecoveryVectors);
    const uint32_t stack = vectors[0], entry = vectors[1];
    SCB->VTOR = RecoveryVectors;
    __DSB();
    __ISB();
    asm volatile("msr control, %0\nmsr basepri, %0\nmsr faultmask, %0\n"
                 "msr msp, %1\ncpsie i\nbx %2" :: "r"(0), "r"(stack), "r"(entry) : "memory");
    __builtin_unreachable();
}

#endif

[[noreturn]] void finishShutdown(bool restart = false) {
    stopJackSerialHardware();
    stopGeneratorOutput();
#if defined(CARLOSC_SCOPE_BURST)
    if (RCC->APB1LENR & RCC_APB1LENR_TIM3EN) TIM3->SMCR = TIM3->CR1 = 0;
#endif
    if (RCC->APB2ENR & RCC_APB2ENR_TIM1EN) {
        TIM1->DIER = 0;
        TIM1->CR1 = TIM1->CCER = 0;
    }
    if (RCC->APB2ENR & RCC_APB2ENR_TIM8EN) {
        TIM8->CR1 = TIM8->CCER = 0;
    }
    TIM15->CCR1 = 0;
    LTDC->IER = 0;
    LTDC->GCR = 0;
#if defined(CARLOSC_BENCH_CLOCK_360)
    // Keep the guard armed through startup and use, including watchdog resets.
    clearClockGuard();
#endif
    if (restart) NVIC_SystemReset();
    latch(0);
    const uint32_t start = milliseconds;
    uint32_t pressed = start;
    bool released = false;
    for (;;) {
        const uint32_t now = milliseconds;
        feed(now);
        const bool down = keyPorts[PowerContact.port]->IDR & Pin(PowerContact.pin);
        if (!down) { released = true; pressed = now; }
        else if (released && now - pressed >= 2000u) NVIC_SystemReset();
    }
}

bool keys(carl::Meter &meter, carl::Scope &scope, carl::Generator &generator, carl::ScreenshotViewer &viewer,
          const KeySnapshot &contacts, KeyTiming &timing,
          carl::IdlePower &power, bool &shutdown, carl::StartupNotice &startup, bool voltageModal,
          Key injected = Key::Count, bool remote = false) {
    using carl::RangeGesture;
    enum class Action : uint8_t { Tap, Hold, Cancel };
    struct Debounce {
        carl::KeyContactSample contact;
        uint32_t downAt;
        bool stable, inhibited, rangeHoldSent, rangeQualified, meterRange, longPressPending;
        bool scopeRange, cancelAuto;
    };
    static Debounce debounce[unsigned(Key::Count)]{};
    static bool initial = true, wasRemote = false, suppressRelativeTap = false;
    static carl::ArrowPad arrows;
    static Key previousInjected = Key::Count;
    static unsigned scannedRevision;
    static bool settled;
    if (settled && contacts.revision == scannedRevision && injected == Key::Count &&
        !remote && !wasRemote && !startup && !voltageModal && !shutdown) return false;

    // Keep scanning through the debounced release, even after the raw mask goes to zero.
    bool active = contacts.down || injected != Key::Count;
    const uint32_t now = contacts.now;
    const carl::ScopeTimeStamp observed{now, TIM5->CNT};
    timing.debounce = {};
    carl::HoldPrompt holdPrompt;
    if (remote) injected = Key::Count;
    bool leaveRemote = false;
    if (wasRemote != remote) power.activity(now);
    const auto sharedSetup = [&] { return carl::sharedSetupVisible(meter, scope, &generator); };
    const auto scopeKeys = [&] { return scope.active() && !generator.active() && !sharedSetup(); };
    const auto setupList = [&] {
        return ((!scope.active() && !generator.active()) || sharedSetup()) && meter.info();
    };
    const auto meterSetup = [&] {
        return meter.rotationMenu() ||
               (((!scope.active() && !generator.active()) || sharedSetup()) &&
                (meter.favoriteKey() != Key::Count || meter.holdSetup() || meter.powerSetup() || meter.logSetup()));
    };
    const auto meterControls = [&]() {
        return unsigned(meter.info()) | (unsigned(meter.held()) << 1) | (unsigned(meter.relative()) << 2) |
               (unsigned(meter.statisticsVisible()) << 4) |
               (unsigned(meter.changing()) << 6) |
               (uint32_t(uint16_t(meter.junctionDeciC())) << 8) |
               (unsigned(meter.temperatureUnit()) << 26) |
               (unsigned(meter.junctionSource()) << 24) |
               (unsigned(meter.serialOutput()) << 28) | (unsigned(meter.holdPhase()) << 29) |
               (uint32_t(meter.rangeStepping()) << 31);
    };
    const bool modal = startup || voltageModal;
    const auto dispatch = [&](Key key, uint32_t at, uint32_t atUs, Action action = Action::Tap, unsigned repeats = 0) {
        const auto viewBefore = viewer.revision();
        const auto scopeBefore = scope.revision();
        const auto generatorBefore = generator.revision();
        const auto function = meter.selected();
        const auto meterView = meter.view();
        const auto barScaleUnit = meter.barScaleUnit();
        const auto controls = meterControls();
        const auto stats = meter.statisticsRevision();
        const auto holdConfig = meter.holdSetupRevision();
        const auto powerConfig = meter.powerSetupRevision();
        const auto meterDisplay = meter.displayRevision();
        const auto rotations = meter.rotationRevision();
        if (key == Key::Menu && action == Action::Hold && viewer.active()) {
            viewer.close();
            if (!viewer.active()) carl::exitMenusOnHold(key, true, meter, scope, generator, now);
        } else if (carl::exitMenusOnHold(key, action == Action::Hold, meter, scope, generator, now)) {
            // A hold exits without dispatching the corresponding tap.
        } else if (!viewer.active() && !scope.active() && !generator.active() && meter.favoriteKey() != Key::Count) {
            meter.key(key, now, repeats);
        } else if (meter.instrumentPicker()) {
            carl::instrumentPickerKey(key, meter, scope, generator, now);
        } else if (meter.rotationMenu()) {
            if (key == Key::Menu) {
                const auto row = meter.rotationRow();
                const auto &lists = meter.rotations();
                if (meter.editingScreens()) {
                    const auto target = carl::InstrumentScreen(lists.screens.order[row]);
                    carl::selectInstrument(target, meter, scope, generator, now);
                } else if (!meter.functionLockedByHold(now) &&
                           carl::selectInstrument(carl::InstrumentScreen::Meter, scope, generator) &&
                           meter.configureFunction(carl::Function(lists.functions.order[row]), now)) meter.showReading();
            } else meter.rotationKey(key);
        } else if (!viewer.active() && carl::settingsResetKey(key, action == Action::Hold, meter, scope, generator, now)) {
            // The confirmation owns the panel until it closes.
        } else if (!viewer.active() && carl::instrumentPanelKey(key, action == Action::Hold, meter, scope, generator, now, repeats)) {
            if (meter.takeScreenCapsRequest()) viewer.open();
        } else if ((key <= Key::F4 || key == Key::Menu) && action == Action::Hold) {
            if (!viewer.active() && !generator.active()) {
                if (key == Key::Menu) scope.openDecoderDetail();
                else if (!scope.active()) meter.editFavorite(key);
                else scope.softkeyHold(key);
            }
        } else if (viewer.active()) viewer.key(key);
        else if (key == Key::Mode && action == Action::Hold) meter.openInstrumentPicker(carl::currentInstrument(meter, scope, generator));
        else if (key == Key::Mode && meter.instrumentTool() == carl::InstrumentScreen::Meter && (meter.info() || meter.clearHistoryPending()) &&
                 !scope.active() && !generator.active()) meter.key(Key::F4, now);
        else if (key == Key::Mode && scope.active() && !generator.active() && !scope.impedanceMode() &&
                 (!scope.plotView() || scope.decoderView() || scope.recordOverview() || scope.captureBrowser().active()))
            scope.key(key, 0, now);
        else if (key == Key::Mode) {
            if (carl::cycleInstrument(meter, scope, generator, now)) timing.feedback.instrumentSwitched(now);
        }
        else if (generator.active()) generator.key(key);
        else if (key == Key::Range && scope.active()) timing.feedback.scopeRange(scope, action == Action::Hold, action == Action::Cancel);
        else if (scope.active()) timing.feedback.scopeKey(scope, key, repeats, now);
        else {
            meter.key(key, now, repeats);
            if (meter.takeScreenCapsRequest()) viewer.open();
        }
        if (viewBefore == viewer.revision() && scopeBefore == scope.revision() && generatorBefore == generator.revision() &&
            function == meter.selected() && meterView == meter.view() && barScaleUnit == meter.barScaleUnit() &&
            controls == meterControls() && stats == meter.statisticsRevision() &&
            holdConfig == meter.holdSetupRevision() && powerConfig == meter.powerSetupRevision() &&
            meterDisplay == meter.displayRevision() && rotations == meter.rotationRevision()) return;
        if (timing.key.pending) ++carlosc_timing.coalescedKeys;
        timing.key = {at, true};
        timing.keyUs = atUs;
        timing.last = key;
        timing.prioritizeFrame = true;
        if (function != meter.selected()) timing.function = {at, true};
    };
    unsigned arrowMask = 0;
    bool inhibitArrows = modal || remote || shutdown;
    for (unsigned i = 0; i < unsigned(Key::Count); ++i) {
        const auto key = Key(i);
        const auto holdDuration = carl::PanelFeedback::holdDuration(key, meter.powerSettings());
        const bool physicalDown = contacts.down & (1u << i);
        const bool localFormat = key == Key::F1 && meter.storageFormatOpen();
        const bool injectedDown = injected == key && !localFormat;
        const bool down = injectedDown || physicalDown;
        auto &d = debounce[i];
        active |= d.stable;
        if (key == Key::Power && (remote || modal) && (down || d.stable)) suppressRelativeTap = true;
        if (initial || (key != Key::Power && wasRemote != remote))
            d = {{observed, contacts.edges[i].ms, physicalDown}, now, physicalDown, physicalDown,
                 false, false, false, false, false, false};
#if defined(CARLOSC_CLOCK_BENCH)
        if (initial && down && (bootClockArrows & carl::ArrowPad::bit(key))) d.inhibited = true;
#endif
        if (d.scopeRange && !scopeKeys()) d.scopeRange = false;
        d.contact.observe(physicalDown, contacts.edges[i], injectedDown, previousInjected == key && !localFormat, observed);
        const auto edge = d.contact.changed;
        if (key >= Key::Up && key <= Key::Right) {
            const auto remaining = d.contact.debounceRemaining(now, carl::KeyDebounceMs);
            if (d.stable != down) {
                timing.debounce.include(now, remaining);
                if (!remaining) {
                    d.stable = down;
                    d.inhibited = down && (power.dark() || inhibitArrows);
                }
            }
            if (d.stable) {
                arrowMask |= carl::ArrowPad::bit(key);
                inhibitArrows |= d.inhibited;
                if (!modal && !remote && !shutdown) power.activity(now);
            }
            continue;
        }
        if (modal && key != Key::Power) {
            if (voltageModal) {
                if (d.rangeQualified) meter.rangeKey(RangeGesture::LateRelease, now);
                d.rangeQualified = d.meterRange = d.scopeRange = d.longPressPending = false;
                if (d.stable) d.inhibited = true;
            }
            const auto remaining = d.contact.debounceRemaining(now, carl::KeyDebounceMs);
            if (down != d.stable) {
                timing.debounce.include(now, remaining);
                if (!remaining) {
                    d.stable = down;
                    if (down) {
                        const bool wakeOnly = power.dark();
                        power.activity(now);
                        if (!voltageModal && !wakeOnly && key == Key::F1 && !d.inhibited) {
                            startup = {};
                            carl::carlosc_reset_report.unconfirmed = 0;
                            timing.prioritizeFrame = true;
                        }
                    }
                    d.inhibited = down;
                }
            }
            continue;
        }
        if (remote && key != Key::Power && key != Key::Menu) continue;
        const auto remaining = d.contact.debounceRemaining(now, carl::KeyDebounceMs);
        if (d.stable != down) timing.debounce.include(now, remaining);
        if (remote && key != Key::Power) {
            if (d.stable != down && !remaining) {
                d.stable = down;
                if (down) d.downAt = edge.ms;
                else d.inhibited = false;
            }
            leaveRemote = down && d.stable && !d.inhibited && now - d.downAt >= carl::PanelFeedback::ButtonHold;
            continue;
        }
        if (d.stable != down && !remaining) {
            d.stable = down;
            if (down) {
                const bool wakeOnly = power.dark();
                power.activity(now);
                if (wakeOnly) {
                    d.inhibited = true;
                    continue;
                }
                if (!viewer.active() && !scope.active() && !generator.active() && meter.favoriteKey() != Key::Count &&
                    key != Key::Power && key != Key::Menu && key < Key::Up) {
                    dispatch(key, edge.ms, edge.us);
                    d.inhibited = true;
                    continue;
                }
                d.downAt = key == Key::Range || key == Key::Mode || key == Key::Power ? edge.ms : now;
                if (key == Key::Power) timing.powerHoldDuration = meter.powerSettings().powerHoldMs();
                d.rangeHoldSent = d.rangeQualified = false;
                d.meterRange = key == Key::Range && !meter.rotationMenu() && !scope.active() && !generator.active();
                d.scopeRange = key == Key::Range && !meter.rotationMenu() && scopeKeys();
                d.cancelAuto = d.scopeRange && scope.autoSetup() == carl::Scope::AutoSetup::Searching;
                const bool softkeyGesture = localFormat || key == Key::Menu || (!meter.rotationMenu() && !viewer.active() && !sharedSetup() &&
                    (generator.active() ? generator.hasSoftkeyHold(key) :
                     ((!scope.active() && meter.favoriteHoldAvailable(key)) ||
                      (key <= Key::F4 && scope.softkeyHoldAvailable(key)) ||
                      (key == Key::Menu && scope.decoderDetailAvailable()))));
                if (softkeyGesture) d.downAt = edge.ms;
                if (key == Key::Hold || (key == Key::Mode && !viewer.active()) || softkeyGesture)
                    d.longPressPending = true;
                else if (key != Key::Power && (key != Key::Range || generator.active() || sharedSetup())) dispatch(key, edge.ms, edge.us);
            } else if (d.inhibited) d.inhibited = false;
            else if (key == Key::Hold && d.longPressPending) {
                d.longPressPending = false;
                if (edge.ms - d.downAt >= ScreenshotHold) timing.screenshotRequested = true;
                else dispatch(key, edge.ms, edge.us);
            } else if (key == Key::Mode && d.longPressPending) {
                d.longPressPending = false;
                const auto elapsed = edge.ms - d.downAt;
                if (elapsed >= holdDuration && !meter.rotationMenu())
                    dispatch(key, edge.ms, edge.us, Action::Hold);
                else dispatch(key, edge.ms, edge.us);
            } else if ((key <= Key::F4 || key == Key::Menu) && d.longPressPending) {
                d.longPressPending = false;
                const bool held = edge.ms - d.downAt >= holdDuration;
                dispatch(key, held ? d.downAt + holdDuration : edge.ms, held ? TIM5->CNT : edge.us,
                         held ? Action::Hold : Action::Tap);
            } else if (key == Key::Range && d.scopeRange && !d.rangeHoldSent) {
                const bool held = edge.ms - d.downAt >= ScopeAutoHold;
                if (!held || !d.cancelAuto)
                    dispatch(key, held ? d.downAt + ScopeAutoHold : edge.ms, held ? TIM5->CNT : edge.us,
                             held ? Action::Hold : d.cancelAuto ? Action::Cancel : Action::Tap);
            } else if (key == Key::Range && d.rangeQualified) {
                const bool tapped = edge.ms - d.downAt < carl::Meter::RangeTapMs;
                meter.rangeKey(tapped ? RangeGesture::TapRelease : RangeGesture::LateRelease, now);
            } else if (key == Key::Power) {
                const auto step = carl::PowerHold::progress(edge.ms - d.downAt, timing.powerHoldDuration);
                if (!step && !shutdown && !remote && !suppressRelativeTap) dispatch(key, edge.ms, edge.us);
            }
        }
        if (key == Key::Power) {
            if (!down && !d.stable) suppressRelativeTap = false;
            unsigned step = 0;
            if (shutdown) step = carl::PowerHold::Steps;
            else if (down && d.stable && !d.inhibited)
                step = carl::PowerHold::progress(now - d.downAt, timing.powerHoldDuration);
            if (step != timing.powerHoldStep) {
                timing.powerHoldStep = step;
                timing.prioritizeFrame = true;
            }
            if (step == carl::PowerHold::Steps) shutdown = true;
        }
        if (d.inhibited || !d.stable || !down) continue;
        power.activity(now);
        if (key == Key::Hold && d.longPressPending && now - d.downAt >= ScreenshotHold) {
            d.longPressPending = false;
            timing.screenshotRequested = true;
        }
        if ((key <= Key::F4 || key == Key::Menu) && d.longPressPending && now - d.downAt >= holdDuration) {
            d.longPressPending = false;
            dispatch(key, d.downAt + holdDuration, TIM5->CNT, Action::Hold);
        }
        if (!holdPrompt && d.longPressPending && !viewer.active() && now - d.downAt >= carl::PowerHold::PreviewDelayMs)
            holdPrompt = carl::HoldPrompt::preview(key, carl::panelHoldAction(key, meter, scope, generator), now - d.downAt, holdDuration);
        if (d.scopeRange && !d.rangeHoldSent && now - d.downAt >= ScopeAutoHold) {
            d.rangeHoldSent = true;
            if (!d.cancelAuto) dispatch(key, d.downAt + ScopeAutoHold, TIM5->CNT, Action::Hold);
        }
        if (d.meterRange && !d.rangeHoldSent) {
            if (!d.rangeQualified && now - d.downAt >= carl::Meter::RangeQualifyMs) {
                d.rangeQualified = true;
                meter.rangeKey(RangeGesture::Press, now);
            }
            if (d.rangeQualified && now - d.downAt >= carl::Meter::RangeHoldMs) {
                d.rangeHoldSent = true;
                meter.rangeKey(RangeGesture::Hold, now);
            }
        }
    }
    unsigned repeatable = 0;
    if (scopeKeys() || meterSetup()) repeatable = carl::ArrowPad::Mask;
    else if (setupList()) {
        repeatable = carl::ArrowPad::Vertical;
        if (meter.repeatTemperatureArrow()) repeatable |= carl::ArrowPad::Horizontal;
    }
    if (!viewer.active()) repeatable |= carl::generatorRepeatingArrows(meter, scope, generator);
    const auto arrow = arrows.poll(arrowMask, repeatable, now, !inhibitArrows);
    if (arrow.toggleOutdoor) {
        meter.toggleOutdoorMode(now);
        timing.prioritizeFrame = true;
    } else if (arrow.key != Key::Count) {
        const auto stamp = debounce[unsigned(arrow.key)].contact.changed;
        const bool released = !(arrowMask & carl::ArrowPad::bit(arrow.key));
        dispatch(arrow.key, released ? stamp.ms : now, released ? stamp.us : observed.us, Action::Tap, arrow.repeats);
    }
    initial = false;
    if (!(timing.holdPrompt == holdPrompt)) {
        timing.holdPrompt = holdPrompt;
        timing.prioritizeFrame = true;
    }
    wasRemote = remote;
    previousInjected = injected;
    scannedRevision = contacts.revision;
    settled = !active && !timing.powerHoldStep;
    return leaveRemote;
}

#if defined(CARLOSC_KEEP_RECOVERY_CLOCK)
constexpr uint32_t RecoveryPllN = 80;

bool recoveryClockIs200MHz() {
    // OpenOSC v0.22.7 initializes Recovery at HSE (25 MHz) / 5 * 80 / 2,
    // VOS0, AHB / 1 and all APB buses / 2. Preserve PLL3 for the LCD.
    constexpr uint32_t Ready = RCC_CR_HSERDY | RCC_CR_PLL1RDY | RCC_CR_PLL3RDY;
    constexpr uint32_t Source = RCC_PLLCKSELR_PLLSRC_HSE | (5u << RCC_PLLCKSELR_DIVM1_Pos);
    constexpr uint32_t Divider = ((RecoveryPllN - 1) << RCC_PLL1DIVR_N1_Pos) | (1u << RCC_PLL1DIVR_P1_Pos);
    constexpr uint32_t PllMode = RCC_PLLCFGR_PLL1RGE_2 | RCC_PLLCFGR_DIVP1EN;
    return (RCC->CR & (Ready | RCC_CR_HSEBYP)) == Ready &&
        (RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL1 &&
        (RCC->PLLCKSELR & (RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM1)) == Source &&
        (RCC->PLL1DIVR & (RCC_PLL1DIVR_N1 | RCC_PLL1DIVR_P1)) == Divider &&
        (RCC->PLLCFGR & (RCC_PLLCFGR_PLL1RGE | RCC_PLLCFGR_PLL1VCOSEL | RCC_PLLCFGR_DIVP1EN)) == PllMode &&
        (RCC->PLL1FRACR & RCC_PLL1FRACR_FRACN1) == 0 &&
        (PWR->CR3 & (PWR_CR3_LDOEN | PWR_CR3_BYPASS)) == PWR_CR3_LDOEN &&
        (PWR->SRDCR & (PWR_SRDCR_VOS | PWR_SRDCR_VOSRDY)) == (PWR_SRDCR_VOS | PWR_SRDCR_VOSRDY) &&
        (FLASH->ACR & FLASH_ACR_LATENCY) >= FLASH_ACR_LATENCY_5WS &&
        (RCC->CDCFGR1 & (RCC_CDCFGR1_CDCPRE | RCC_CDCFGR1_HPRE | RCC_CDCFGR1_CDPPRE)) ==
            RCC_CDCFGR1_CDPPRE_DIV2 &&
        (RCC->CDCFGR2 & (RCC_CDCFGR2_CDPPRE1 | RCC_CDCFGR2_CDPPRE2)) ==
            (RCC_CDCFGR2_CDPPRE1_DIV2 | RCC_CDCFGR2_CDPPRE2_DIV2) &&
        (RCC->SRDCFGR & RCC_SRDCFGR_SRDPPRE) == RCC_SRDCFGR_SRDPPRE_DIV2;
}
#endif

bool selectSystemClock(uint32_t source, uint32_t status) {
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | source;
    unsigned retries = 1000000;
    while ((RCC->CFGR & (RCC_CFGR_SW | RCC_CFGR_SWS)) != (source | status) && --retries) {}
    return retries != 0;
}

#if defined(CARLOSC_BENCH_CLOCK_280) || defined(CARLOSC_BENCH_CLOCK_360) || defined(CARLOSC_STANDALONE)
constexpr uint32_t FlashTimingMask = FLASH_ACR_LATENCY | FLASH_ACR_WRHIGHFREQ;

bool setFlashTiming(uint32_t timing) {
    FLASH->ACR = (FLASH->ACR & ~FlashTimingMask) | timing;
    return (FLASH->ACR & FlashTimingMask) == timing;
}
#endif

#if defined(CARLOSC_BENCH_CLOCK_280) || defined(CARLOSC_BENCH_CLOCK_360)
// Call with HSI selected. Recovery already validated HSE/5, P=2 and the wide VCO.
bool retuneRecoveryPll1(uint32_t multiplier) {
    RCC->CR &= ~RCC_CR_PLL1ON;
    unsigned retries = 1000000;
    while ((RCC->CR & RCC_CR_PLL1RDY) && --retries) {}
    if (!retries) return false;
    const uint32_t encodedN = (multiplier - 1) << RCC_PLL1DIVR_N1_Pos;
    RCC->PLL1DIVR = (RCC->PLL1DIVR & ~RCC_PLL1DIVR_N1) | encodedN;
    if ((RCC->PLL1DIVR & RCC_PLL1DIVR_N1) != encodedN) return false;
    RCC->CR |= RCC_CR_PLL1ON;
    retries = 1000000;
    while (!(RCC->CR & RCC_CR_PLL1RDY) && --retries) {}
    return retries && selectSystemClock(RCC_CFGR_SW_PLL1, RCC_CFGR_SWS_PLL1);
}

uint32_t tryBenchClock() {
    const uint32_t recoveryFlash = FLASH->ACR & FlashTimingMask;
    constexpr uint32_t BenchPllN = BenchCoreHz / 2500000;
    static_assert(BenchPllN * 2500000 == BenchCoreHz && RecoveryPllN * 2500000 == RecoveryCoreHz);
    // RM0455 Table 16 specifies six wait states and programming delay 3 at 280 MHz in VOS0.
    // At 360 MHz use the pinned OpenOSC profile's seven wait states.
    constexpr uint32_t benchFlash = (BenchCoreHz == Bench360Hz ? FLASH_ACR_LATENCY_7WS : FLASH_ACR_LATENCY_6WS) |
                                    FLASH_ACR_WRHIGHFREQ;
    if (selectSystemClock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI) && setFlashTiming(benchFlash) &&
        retuneRecoveryPll1(BenchPllN)) return BenchCoreHz;

    // Cancel a timed-out HSI request if the original clock is still running.
    if (recoveryClockIs200MHz() && selectSystemClock(RCC_CFGR_SW_PLL1, RCC_CFGR_SWS_PLL1)) return RecoveryCoreHz;
    // Never stop PLL1 while it might still be the active clock. Restore
    // the original flash timing on HSI, before reselecting 200 MHz.
    const bool restored = selectSystemClock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI) && setFlashTiming(recoveryFlash) &&
                          retuneRecoveryPll1(RecoveryPllN) && recoveryClockIs200MHz();
    return restored ? RecoveryCoreHz : 0;
}
#endif

#if defined(CARLOSC_STANDALONE)
bool standaloneHsiInit() {
    // RM0455 Table 16: 64 MHz needs two flash wait states at VOS3.
    // Retain any higher timing until after leaving the inherited clock.
    const auto acr = FLASH->ACR;
    const uint32_t latency = std::max<uint32_t>(acr & FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_2WS);
    const uint32_t delay = std::max<uint32_t>(acr & FLASH_ACR_WRHIGHFREQ, FLASH_ACR_WRHIGHFREQ_0);
    if (!setFlashTiming(latency | delay) || !selectSystemClock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI)) return false;

    // Changing HSIDIV and the shared PLL source requires stopped PLLs.
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON);
    unsigned retries = 1000000;
    while ((RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY)) && --retries) {}
    if (!retries) return false;

    RCC->CDCFGR2 = (RCC->CDCFGR2 & ~(RCC_CDCFGR2_CDPPRE1 | RCC_CDCFGR2_CDPPRE2)) |
                   RCC_CDCFGR2_CDPPRE1_DIV2 | RCC_CDCFGR2_CDPPRE2_DIV2;
    RCC->SRDCFGR = (RCC->SRDCFGR & ~RCC_SRDCFGR_SRDPPRE) | RCC_SRDCFGR_SRDPPRE_DIV2;
    RCC->CDCFGR1 = (RCC->CDCFGR1 & ~(RCC_CDCFGR1_CDCPRE | RCC_CDCFGR1_HPRE | RCC_CDCFGR1_CDPPRE)) |
                   RCC_CDCFGR1_CDPPRE_DIV2;
    RCC->CR &= ~RCC_CR_HSIDIV;
    retries = 1000000;
    while ((RCC->CR & (RCC_CR_HSIDIV | RCC_CR_HSIDIVF)) != RCC_CR_HSIDIVF && --retries) {}
    return retries != 0;
}

// Called on undivided HSI with all PLLs stopped and the bus prescalers set.
bool standaloneFastClock(uint32_t divider) {
    const auto waitFor = [](volatile uint32_t &reg, uint32_t mask, uint32_t wanted) {
        for (unsigned retries = 1000000; retries; --retries)
            if ((reg & mask) == wanted) return true;
        return false;
    };
    if (RCC->CR & RCC_CR_HSEBYP) return false;
    RCC->CR |= RCC_CR_HSEON;
    if (!waitFor(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) return false;

    constexpr uint32_t supply = PWR_CR3_SCUEN | PWR_CR3_LDOEN | PWR_CR3_BYPASS;
    if (PWR->CR3 & PWR_CR3_SCUEN)
        PWR->CR3 = (PWR->CR3 & ~supply) | PWR_CR3_LDOEN;
    if ((PWR->CR3 & supply) != PWR_CR3_LDOEN ||
        !waitFor(PWR->CSR1, PWR_CSR1_ACTVOSRDY, PWR_CSR1_ACTVOSRDY)) return false;
    PWR->SRDCR |= PWR_SRDCR_VOS; // VOS0, matching the 200 MHz board profile.
    constexpr uint32_t ready = PWR_CSR1_ACTVOS | PWR_CSR1_ACTVOSRDY;
    if (!waitFor(PWR->CSR1, ready, ready) ||
        !setFlashTiming(FLASH_ACR_LATENCY_5WS | FLASH_ACR_WRHIGHFREQ_1)) return false;

    // 25 MHz crystal / 5 * 80 / 2 = 200 MHz. Only PLL1P drives SYSCLK.
    RCC->PLLCKSELR = (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM1)) |
                     RCC_PLLCKSELR_PLLSRC_HSE | (5u << RCC_PLLCKSELR_DIVM1_Pos);
    constexpr uint32_t config = RCC_PLLCFGR_PLL1FRACEN | RCC_PLLCFGR_PLL1VCOSEL | RCC_PLLCFGR_PLL1RGE |
                                RCC_PLLCFGR_DIVP1EN | RCC_PLLCFGR_DIVQ1EN | RCC_PLLCFGR_DIVR1EN;
    RCC->PLLCFGR = (RCC->PLLCFGR & ~config) | RCC_PLLCFGR_PLL1RGE_2 | RCC_PLLCFGR_DIVP1EN;
    RCC->PLL1DIVR = 79u | (1u << RCC_PLL1DIVR_P1_Pos) | (7u << RCC_PLL1DIVR_Q1_Pos) | (1u << RCC_PLL1DIVR_R1_Pos);
    RCC->CR |= RCC_CR_PLL1ON;
    RCC->CDCFGR1 = (RCC->CDCFGR1 & ~RCC_CDCFGR1_CDCPRE) | divider;
    return waitFor(RCC->CDCFGR1, RCC_CDCFGR1_CDCPRE, divider) &&
           waitFor(RCC->CR, RCC_CR_PLL1RDY, RCC_CR_PLL1RDY) &&
           selectSystemClock(RCC_CFGR_SW_PLL1, RCC_CFGR_SWS_PLL1);
}
#endif

bool clockInit() {
    using Clock = carl::ClockBoot;
    RCC->CR |= RCC_CR_HSION;
    unsigned retries = 1000000;
    while (!(RCC->CR & RCC_CR_HSIRDY) && --retries) {}
    if (!retries) return false;
#if defined(CARLOSC_STANDALONE)
    if (!standaloneHsiInit()) return false;
#endif
    hsiHz = 64000000U >> ((RCC->CR & RCC_CR_HSIDIV) >> RCC_CR_HSIDIV_Pos);
    uint32_t requested = hsiHz;
    auto boot = Clock::Hsi;
#if defined(CARLOSC_STANDALONE)
#if defined(CARLOSC_CLOCK_BENCH)
    const bool forceHsi = bootClockArrows == carl::ArrowPad::bit(Key::Left);
    const bool divided = bootClockArrows == carl::ArrowPad::bit(Key::Right);
#else
    constexpr bool forceHsi = false;
    constexpr bool divided = false;
#endif
    if (forceHsi) {
        coreHz = hsiHz;
    } else {
        requested = divided ? RecoveryCoreHz / 2 : RecoveryCoreHz;
        const uint32_t previousVos = PWR->SRDCR & PWR_SRDCR_VOS;
        if (standaloneFastClock(divided ? RCC_CDCFGR1_CDCPRE_DIV2 : RCC_CDCFGR1_CDCPRE_DIV1)) {
            coreHz = requested;
            boot = Clock::Standalone;
        } else {
            // Confirm HSI and stop PLL1 before changing the shared PLL source for the LCD.
            if (!standaloneHsiInit()) return false;
            PWR->SRDCR = (PWR->SRDCR & ~PWR_SRDCR_VOS) | previousVos;
            coreHz = hsiHz;
            boot = Clock::PllFallback;
        }
    }
#elif defined(CARLOSC_KEEP_RECOVERY_CLOCK)
    boot = Clock::HandoffRejected;
#if defined(CARLOSC_BENCH_CLOCK_280) || defined(CARLOSC_BENCH_CLOCK_360)
    requested = BenchCoreHz;
#else
    requested = RecoveryCoreHz;
#endif
    if (recoveryClockIs200MHz()) {
#if defined(CARLOSC_BENCH_CLOCK_280) || defined(CARLOSC_BENCH_CLOCK_360)
#if defined(CARLOSC_BENCH_CLOCK_360)
        const bool canRetune = armClockGuard();
#else
        constexpr bool canRetune = true;
#endif
        if (!canRetune) {
            coreHz = RecoveryCoreHz;
            boot = Clock::GuardedFallback;
        } else {
            coreHz = tryBenchClock();
            boot = coreHz == BenchCoreHz ? Clock::Bench : coreHz == RecoveryCoreHz ? Clock::PllRollback : Clock::PllFallback;
        }
#else
        coreHz = RecoveryCoreHz;
        boot = Clock::Recovery;
#endif
    }
#endif
    if (!coreHz) {
        if (!selectSystemClock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI)) return false;
        RCC->CDCFGR1 &= ~(RCC_CDCFGR1_CDCPRE | RCC_CDCFGR1_HPRE);
        coreHz = hsiHz;
    }
    carlosc_timing.clockRequestedHz = requested;
    carlosc_timing.clockBoot = boot;
    return SysTick_Config(coreHz / MillisecondTick) == 0;
}

uint32_t apb2TimerHz();
uint32_t apb1TimerHz();

void configureBoard() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIOEEN |
                    RCC_AHB4ENR_SRDSRAMEN;
    RCC->APB1LENR |= RCC_APB1LENR_TIM5EN;
    RCC->AHB4LPENR |= RCC_AHB4LPENR_SRDSRAMLPEN;
    RCC->APB1LLPENR |= RCC_APB1LLPENR_TIM5LPEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM15EN;
    RCC->APB3ENR |= RCC_APB3ENR_LTDCEN;
    RCC->AHB4ENR |= RCC_AHB4ENR_BDMA2EN;
    RCC->APB1LENR |= RCC_APB1LENR_TIM6EN | RCC_APB1LENR_TIM13EN;
    RCC->AHB4LPENR |= RCC_AHB4LPENR_BDMA2LPEN;
    RCC->APB1LLPENR |= RCC_APB1LLPENR_TIM6LPEN | RCC_APB1LLPENR_TIM13LPEN;
    RCC->APB4LPENR |= RCC_APB4LPENR_DAC2LPEN;
    RCC->APB4ENR |= RCC_APB4ENR_DAC2EN;
    __DSB();

    // Keep the 1 MHz reference for scope latency and frequency gates clocked during WFI.
    RCC->APB1LRSTR |= RCC_APB1LRSTR_TIM5RST;
    __DSB();
    RCC->APB1LRSTR &= ~RCC_APB1LRSTR_TIM5RST;
    TIM5->PSC = apb1TimerHz() / 1000000 - 1;
    TIM5->ARR = UINT32_MAX;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->SR = 0;
    TIM5->CR1 = TIM_CR1_CEN;

    for (unsigned key = 0; key < KeyCount; ++key) {
        const auto contact = keypad[key];
        gpio(keyPorts[contact.port], contact.pin, 0, key == unsigned(Key::Power) ? 0 : 1);
    }
    keyContactMask = readKeyContacts();
    keyContactsReady = true;

    GPIOE->BSRR = (Pin(1) | Pin(3) | Pin(7) | Pin(8)) << 16 | Pin(10);
    for (unsigned bit : {1U, 3U, 7U, 8U, 10U}) gpio(GPIOE, bit, 1);
    stopGeneratorOutput();
    latch(BootPowerControlWord);

    TIM15->CR1 = 0;
    TIM15->PSC = apb2TimerHz() / 1000000U - 1;
    TIM15->ARR = 999;
    TIM15->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
    TIM15->CCER = TIM_CCER_CC1NE;
    TIM15->BDTR = TIM_BDTR_MOE;
    TIM15->CCR1 = 0;
    TIM15->EGR = TIM_EGR_UG;
    TIM15->CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;
    gpio(GPIOA, 1, 2, 0, 4);
}

uint32_t timerKernelHz(unsigned divider) {
    if (divider < 4) return coreHz;
    const auto pclk = coreHz >> (divider - 3);
    if (!(RCC->CFGR & RCC_CFGR_TIMPRE)) return pclk * 2;
    return divider <= 5 ? coreHz : pclk * 4;
}

uint32_t apb2TimerHz() {
    return timerKernelHz((RCC->CDCFGR2 & RCC_CDCFGR2_CDPPRE2) >> RCC_CDCFGR2_CDPPRE2_Pos);
}

uint32_t apb1TimerHz() {
    return timerKernelHz((RCC->CDCFGR2 & RCC_CDCFGR2_CDPPRE1) >> RCC_CDCFGR2_CDPPRE1_Pos);
}

#if defined(CARLOSC_DYNAMIC_CLOCK)
bool switchInstrumentClock(uint32_t targetHz) {
    const auto irq = __get_PRIMASK();
    __disable_irq();
    // Keep the pending tick at the old rate. Its ISR will run as soon as we unmask it.
    constexpr uint32_t TickControl = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
    SysTick->CTRL = 0;
    if (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) {
        SysTick->CTRL = TickControl;
        __set_PRIMASK(irq);
        return false;
    }
    const uint32_t remaining = SysTick->VAL;
    const uint32_t ticks = remaining ? remaining : SysTick->LOAD + 1;
    const uint32_t oldMHz = coreHz / 1000000;
    // Stop both counters across the short clock mux transition and retain their phases.
    const auto pause = [](TIM_TypeDef *timer) {
        timer->CR1 &= ~TIM_CR1_CEN;
        return timer->CNT;
    };
    const auto micros = pause(TIM5);
    const auto backlightCount = pause(TIM15);
    const bool onCrystal = targetHz != hsiHz;
    if (!onCrystal && !selectSystemClock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI))
        carl::resetAfterIssue(carl::ResetIssue::CoreClock);
    const auto divider = targetHz == RecoveryCoreHz / 2 ? RCC_CDCFGR1_CDCPRE_DIV2 : RCC_CDCFGR1_CDCPRE_DIV1;
    RCC->CDCFGR1 = (RCC->CDCFGR1 & ~RCC_CDCFGR1_CDCPRE) | divider;
    unsigned retries = 1000000;
    while ((RCC->CDCFGR1 & RCC_CDCFGR1_CDCPRE) != divider && --retries) {}
    if (!retries || (onCrystal && !selectSystemClock(RCC_CFGR_SW_PLL1, RCC_CFGR_SWS_PLL1)))
        carl::resetAfterIssue(carl::ResetIssue::CoreClock);
    coreHz = targetHz;
    const auto resume = [](TIM_TypeDef *timer, uint32_t count, uint32_t clockHz) {
        timer->PSC = clockHz / 1000000 - 1;
        timer->EGR = TIM_EGR_UG;
        timer->SR = 0;
        timer->CNT = count;
        timer->CR1 |= TIM_CR1_CEN;
    };
    resume(TIM5, micros, apb1TimerHz());
    resume(TIM15, backlightCount, apb2TimerHz());
    const uint32_t newTicks = (ticks * (coreHz / 1000000) + oldMHz - 1) / oldMHz;
    SysTick->LOAD = std::max<uint32_t>(2, newTicks) - 1;
    SysTick->VAL = 0;
    restoreSysTickPeriod = true;
    SysTick->CTRL = TickControl;
    carlosc_timing.coreHz = coreHz;
    __set_PRIMASK(irq);
    return true;
}

bool scopeNeedsFastClock(const carl::Scope &scope) {
    using Scope = carl::Scope;
    if (!scope.active()) return false;
    if (scope.counterSource() || scope.autoSetup() == Scope::AutoSetup::Searching ||
        scope.generatorSweep() || scope.sweepRunning() || scope.transferPanel()) return true;
    if (!scope.acquiring()) return false;
    return scope.acquisitionTimebaseNs() < 50000 || scope.burstRequested() || scope.activeSampleDivider() ||
           scope.triggerMode() != Scope::TriggerMode::Auto || scope.qualification().type != carl::TriggerType::Edge ||
           scope.recordRate() || scope.recordDepth() > Scope::Capacity || scope.view() != Scope::View::Time ||
           scope.math() != Scope::Math::Off || scope.traceAverages() > 1 || scope.decoderView() || scope.decoderAnnotations() ||
           scope.peakHold() || scope.persistence() != carl::ScopePreferences::Persistence::Off ||
           scope.density(0) != carl::ScopePreferences::Density::Off ||
           scope.density(1) != carl::ScopePreferences::Density::Off;
}
#endif

alignas(32) uint32_t generatorTable[carl::Generator::MaxPoints / 2] __attribute__((section(".generator_dma")));

class GeneratorOutput {
public:
    void confirm(carl::Generator &generator) const {
        if (state_ != State::Settling && state_ != State::Fault && !dacRatePending_)
            generator.confirmOutput(state_ == State::Pwm || state_ == State::Dac);
    }

    bool dacStreaming() const { return state_ == State::Settling || state_ == State::Dac; }
    bool probeOutput() const { return state_ == State::Reference; }
#if defined(CARLOSC_DYNAMIC_CLOCK)
    bool clockPinned() const { return state_ != State::Off; }
#endif

    template <class DacStarting>
    void service(carl::Generator &generator, bool scopeActive, uint32_t now, DacStarting dacStarting) {
        if (state_ == State::Dac && ((BDMA2->ISR & BDMA_ISR_TEIF0) || (DAC2->SR & DAC_SR_DMAUDR1))) {
            dacRatePending_ = false;
            state_ = stopGeneratorOutput() ? State::Off : State::Fault;
            generator.fault();
            return;
        }
        if (dacRatePending_ && (TIM6->SR & TIM_SR_UIF)) {
            dacRatePending_ = false;
            ++carlosc_timing.dacLiveRetunes;
        }
        const bool reference = generator.referenceActive(scopeActive);
        if (reference != (state_ == State::Reference) || (!reference && revision_ != generator.outputRevision())) {
            revision_ = generator.outputRevision();
            if (!reference && !generator.enabled() && state_ == State::Off) return;
            const auto plan = reference ? generator.referencePlan() :
                              generator.enabled() ? generator.plan() : carl::GeneratorPlan{};
            if (state_ == State::Dac && plan.actualMilliHz && plan.points &&
                plan.prescaler == TIM6->PSC && dacTable_.matches(generator, plan.points)) {
                if (plan.reload != TIM6->ARR) {
                    // ARR is preloaded. The next natural update transfers it and advances playback once.
                    TIM6->ARR = plan.reload;
                    __DSB();
                    TIM6->SR = 0;
                    dacRatePending_ = true;
                }
                return;
            }
            dacRatePending_ = false;
            const bool stopped = stopGeneratorOutput();
            state_ = stopped ? State::Off : State::Fault;
            if (!stopped) {
                if (!generator.failed()) generator.fault();
                return;
            }
            if (!reference && !generator.enabled()) return;
            if (!plan.actualMilliHz) {
                generator.fault();
                return;
            }
            if (plan.pwm()) {
                TIM13->PSC = plan.prescaler;
                TIM13->ARR = plan.reload;
                TIM13->CCR1 = plan.compare;
                const unsigned duty = reference ? 500 : generator.duty();
                const unsigned mode = duty == 0 ? 4 : duty == 1000 ? 5 : 6;
                TIM13->CCMR1 = (mode << 4) | TIM_CCMR1_OC1PE;
                TIM13->EGR = TIM_EGR_UG;
                TIM13->SR = 0;
                TIM13->CCER = TIM_CCER_CC1E;
                gpio(GPIOA, 6, 2, 0, 9);
                TIM13->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
                state_ = reference ? State::Reference : State::Pwm;
                return;
            }

            // The table changes only when the sample content changes. Word writes initialize
            // SRAM4 before BDMA reads each pair as two halfwords.
            const auto lastSample = dacTable_.prepare(generator, plan.points);
            TIM6->PSC = plan.prescaler;
            TIM6->ARR = plan.reload;
            TIM6->CR2 = TIM_CR2_MMS_1;
            TIM6->EGR = TIM_EGR_UG;
            TIM6->SR = 0;
            DAC2->MCR = 0;
            DAC2->DHR12R1 = lastSample;
            DAC2->SR = DAC_SR_DMAUDR1;
            DMAMUX2_Channel0->CCR = Dac2Channel1Request;
            BDMA2_Channel0->CPAR = reinterpret_cast<uintptr_t>(&DAC2->DHR12R1);
            BDMA2_Channel0->CM0AR = reinterpret_cast<uintptr_t>(generatorTable);
            BDMA2_Channel0->CNDTR = plan.points;
            BDMA2_Channel0->CCR = BDMA_CCR_DIR | BDMA_CCR_CIRC | BDMA_CCR_MINC | BDMA_CCR_PSIZE_0 | BDMA_CCR_MSIZE_0;
            dacStarting();
            __DSB();
            BDMA2_Channel0->CCR |= BDMA_CCR_EN;
            DAC2->CR = DAC_CR_EN1 | DAC_CR_TEN1 | DAC_CR_TSEL1_0 | DAC_CR_TSEL1_2 | DAC_CR_DMAEN1;
            enabledAt_ = milliseconds;
            state_ = State::Settling;
        }
        if (state_ == State::Settling && int32_t(now - enabledAt_) >= 2) {
            TIM6->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
            state_ = State::Dac;
            ++carlosc_timing.dacStarts;
        }
    }
private:
    enum class State { Off, Pwm, Reference, Settling, Dac, Fault } state_ = State::Off;
    unsigned revision_ = 0;
    uint32_t enabledAt_ = 0;
    bool dacRatePending_ = false;
    carl::Generator::DacTable dacTable_{generatorTable};
};

void scopePowerOn(uint32_t timerHz) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN;
    __DSB();
    for (unsigned i = 0; i < 16; ++i) gpio(GPIOD, i, 0);
    GPIOC->BSRR = Pin(12); // DC coupling on both channels.
    GPIOB->BSRR = Pin(5);
    gpio(GPIOC, 12, 1);
    gpio(GPIOB, 5, 1);

    TIM8->CR1 = TIM8->DIER = TIM8->SMCR = 0;
    constexpr uint32_t OffsetPwmHz = 20000;
    const auto offsetPeriod = timerHz / OffsetPwmHz;
    TIM8->PSC = 0;
    TIM8->ARR = offsetPeriod - 1;
    TIM8->CCR1 = TIM8->CCR3 = offsetPeriod / 2;
    TIM8->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
    TIM8->CCMR2 = (6U << 4) | TIM_CCMR2_OC3PE;
    TIM8->CCER = TIM_CCER_CC1NE | TIM_CCER_CC3E;
    TIM8->BDTR = TIM_BDTR_MOE;
    TIM8->EGR = TIM_EGR_UG;
    gpio(GPIOA, 7, 2, 0, 3);
    gpio(GPIOC, 8, 2, 0, 3);
    TIM8->CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;

    // The ADC clock outputs need the fast slew setting on the bench timebases.
    GPIOE->OSPEEDR |= 3u << (2 * 9);
    GPIOA->OSPEEDR |= 3u << (2 * 10);
    gpio(GPIOE, 9, 2, 0, 1);
    gpio(GPIOA, 10, 2, 0, 1);
}

void scopeApplyPwm(uint16_t first, uint16_t second) {
    const auto period = TIM8->ARR + 1;
    TIM8->CCR1 = (period * first + 5000) / 10000;
    TIM8->CCR3 = (period * second + 5000) / 10000;
}

void scopeApplyFrontEnd(unsigned ch1, unsigned ch2, unsigned enabled, bool interleaved) {
    // Shared range codes and preamplifier relay from OpenOSC's hardware mapping.
    constexpr uint16_t Codes[2][11] = {{3, 0, 6, 5, 7, 1, 3, 0, 6, 5, 7},
                                      {1, 0, 5, 7, 6, 3, 1, 0, 5, 7, 6}};
    uint16_t control = 0x3600; // Power and DMM, with each scope input enabled separately.
    if (interleaved) control |= Pin(8) | Pin(11); // Route CH1 to both ADCs.
    if (enabled & 1) control |= Codes[0][ch1] | Pin(14) | (ch1 < 5 ? Pin(6) : 0);
    if (enabled & 2) control |= (Codes[1][ch2] << 3) | Pin(15) | (ch2 < 5 ? Pin(7) : 0);
    latch(control);
    GPIOE->BSRR = Pin(8);
}

void scopeClock(uint32_t ticks, unsigned prescaler, bool burst, bool interleaved) {
    TIM1->CR1 = TIM1->DIER = TIM1->SMCR = 0;
    TIM1->CR2 = burst ? TIM_CR2_MMS_1 : 0;
    TIM1->PSC = prescaler;
    TIM1->RCR = 0;
    TIM1->ARR = ticks - 1;
    TIM1->CCR1 = TIM1->CCR3 = ticks / 2;
    TIM1->CCR2 = interleaved ? ticks / 2 : ticks * 3 / 4;
    TIM1->CCMR1 = (6U << 4) | TIM_CCMR1_OC1PE;
    TIM1->CCMR2 = (6U << 4) | TIM_CCMR2_OC3PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC3E | TIM_CCER_CC3P | (interleaved ? 0 : TIM_CCER_CC1P);
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

constexpr uint32_t StreamStopTimeout = 1u << 27, BurstStopTimeout = 1u << 28;

void recordDmaFault(uint32_t flags) {
    ++carlosc_timing.dmaFaults;
    carlosc_timing.lastDmaFlags = flags;
}

void scopeStopTransfer() {
    NVIC_DisableIRQ(DMA1_Stream0_IRQn);
    TIM1->DIER = 0;
    DMA1_Stream0->CR &= ~DMA_SxCR_EN;
    unsigned retries = 512;
    while ((DMA1_Stream0->CR & DMA_SxCR_EN) && --retries) {}
    if (!retries) {
        recordDmaFault(StreamStopTimeout);
        // Scope is the sole DMA1 consumer. Reset the stream controller before reusing the buffer.
        RCC->AHB1RSTR |= RCC_AHB1RSTR_DMA1RST;
        __DSB();
        RCC->AHB1RSTR &= ~RCC_AHB1RSTR_DMA1RST;
    }
    DMA1->LIFCR = ScopeDmaFlags;
    NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
    scopeDmaSequence = scopeDmaError = 0;
    __DSB();
}

void scopeArm(unsigned blockSize, uint32_t blockCycles, bool fastClock) {
    DMA1->LIFCR = ScopeDmaFlags;
    TIM1->SR = 0;
    scopeDmaSlots = DmaQueue::slots(blockSize);
    scopeDmaStride = DmaQueue::stride(blockSize);
    DMAMUX1_Channel0->CCR = Tim1Compare2Request;
    DMA1_Stream0->NDTR = blockSize;
    DMA1_Stream0->PAR = reinterpret_cast<uintptr_t>(&GPIOD->IDR);
    DMA1_Stream0->M0AR = reinterpret_cast<uintptr_t>(scopeSamples);
    DMA1_Stream0->M1AR = reinterpret_cast<uintptr_t>(scopeSamples + scopeDmaStride);
    // Completed blocks alone are consumed. Buffer fast samples in the FIFO and
    // write aligned groups of four halfwords to AXI SRAM during LCD scanout.
    const bool buffered = fastClock && blockSize % 4 == 0;
    DMA1_Stream0->FCR = buffered ? DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_0 | DMA_SxFCR_FEIE : 0;
    DMA1_Stream0->CR = DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC |
                       DMA_SxCR_DBM | DMA_SxCR_CIRC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE |
                       (buffered ? DMA_SxCR_PL_1 | DMA_SxCR_MBURST_0 : 0);
    scopeDmaCycleLimit = 2 * blockCycles;
    scopeDmaLastCycle = DWT->CYCCNT;
    __DMB();
    NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
    NVIC_SetPriority(DMA1_Stream0_IRQn, 1);
    NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    DMA1_Stream0->CR |= DMA_SxCR_EN;
    TIM1->DIER = TIM_DIER_CC2DE;
}

#if defined(CARLOSC_SCOPE_BURST)
DMA_Stream_TypeDef *const BurstStreams[] = {DMA1_Stream1, DMA2_Stream1, DMA1_Stream0, DMA2_Stream0};
DMAMUX_Channel_TypeDef *const BurstMux[] = {DMAMUX1_Channel1, DMAMUX1_Channel9, DMAMUX1_Channel0, DMAMUX1_Channel8};
constexpr uint32_t LaneFlags = 0x3d, LaneErrors = 0x0d, LaneComplete = 0x20;
constexpr uint32_t BurstRequests = TIM_DIER_CC1DE | TIM_DIER_CC2DE | TIM_DIER_CC3DE | TIM_DIER_CC4DE;

bool stopScopeBurst() {
    NVIC_DisableIRQ(DMA2_Stream0_IRQn);
    // Stop new requests at the timer. Keep each request enabled until its DMA stream stops.
    TIM3->SMCR = 0;
    TIM3->CR1 = 0;
    (void)TIM3->CR1;
    __DSB();
    bool stopped = true;
    for (auto *stream : BurstStreams) {
        stream->CR &= ~DMA_SxCR_EN;
        unsigned retries = 1024;
        while ((stream->CR & DMA_SxCR_EN) && --retries) {}
        stopped = stopped && retries != 0;
    }
    if (!stopped) {
        recordDmaFault(BurstStopTimeout);
        // Both DMA controllers are dedicated to scope acquisition in this firmware.
        constexpr uint32_t Reset = RCC_AHB1RSTR_DMA1RST | RCC_AHB1RSTR_DMA2RST;
        RCC->AHB1RSTR |= Reset;
        __DSB();
        RCC->AHB1RSTR &= ~Reset;
    }
    TIM3->DIER = 0;
    DMA1->LIFCR = DMA2->LIFCR = LaneFlags | (LaneFlags << 6);
    NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    __DSB();
    return stopped;
}

void armScopeBurst(BurstPlan plan, const BurstLanes &lanes) {
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    RCC->AHB2ENR |= RCC_AHB2ENR_AHBSRAM1EN | RCC_AHB2ENR_AHBSRAM2EN;
    RCC->AHB2LPENR |= RCC_AHB2LPENR_AHBSRAM1LPEN | RCC_AHB2LPENR_AHBSRAM2LPEN;
    RCC->APB1LENR |= RCC_APB1LENR_TIM3EN;
    __DSB();
    NVIC_DisableIRQ(DMA1_Stream0_IRQn);
    NVIC_DisableIRQ(DMA2_Stream0_IRQn);
    burstWake = false;
    TIM3->CR1 = TIM3->CR2 = TIM3->SMCR = TIM3->DIER = 0;
    TIM3->PSC = 0;
    TIM3->ARR = plan.timerReload();
    TIM3->CCR1 = plan.compare(0);
    TIM3->CCR2 = plan.compare(1);
    TIM3->CCR3 = plan.compare(2);
    TIM3->CCR4 = plan.compare(3);
    TIM3->CCMR1 = TIM3->CCMR2 = TIM3->CCER = 0;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CNT = TIM3->SR = 0;
    DMA1->LIFCR = DMA2->LIFCR = LaneFlags | (LaneFlags << 6);
    for (unsigned lane = 0; lane < BurstPlan::Lanes; ++lane) {
        auto *const stream = BurstStreams[lane];
        BurstMux[lane]->CCR = 23 + lane; // TIM3 CH1 through CH4.
        stream->PAR = reinterpret_cast<uintptr_t>(&GPIOD->IDR);
        stream->M0AR = reinterpret_cast<uintptr_t>(lanes[lane]);
        stream->NDTR = plan.transfers;
        stream->FCR = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_0;
        stream->CR = DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC |
                     DMA_SxCR_PL_1 | DMA_SxCR_MBURST_0 |
                     (lane == BurstPlan::Lanes - 1 ? DMA_SxCR_TCIE | DMA_SxCR_TEIE : 0);
    }
    NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    NVIC_SetPriority(DMA2_Stream0_IRQn, 1);
    NVIC_EnableIRQ(DMA2_Stream0_IRQn);
    __DMB();
    for (auto *stream : BurstStreams) stream->CR |= DMA_SxCR_EN;
    TIM3->DIER = BurstRequests;
    TIM3->SMCR = TIM_SMCR_SMS_1 | TIM_SMCR_SMS_2; // Start on TIM1 update (ITR0).
}
#endif

class ScopeCapture {
    using Fault = carl::Scope::InputFault;
public:
    explicit ScopeCapture(carl::FactoryCalibration::Policy policy) : calibration_(policy) {
        constexpr uintptr_t FactoryRecord = 0x0801c000;
        calibration_.load(reinterpret_cast<const uint8_t *>(FactoryRecord), carl::FactoryCalibration::RecordBytes);
        carlosc_timing.factoryCalibrationFormat = unsigned(calibration_.format());
    }
    const carl::FactoryCalibration &calibration() const { return calibration_; }
    const carl::ScopePwmProfile &pwmProfile() const { return pwm_; }
    void loadPwmProfile(carl::AwgStorage &storage) { storage.loadPwmProfile(calibration_, pwm_); }
    void setRemoteSnapshot(carl::RawScopeRecord &record) { remoteSnapshot_ = &record; }
    void setDacStreaming(carl::Scope &scope, bool active) {
        if (scope.dacStreaming() == active) return;
        scope.setDacStreaming(active);
        // Yield before the DAC can issue DMA requests. The next service pass
        // replaces the acquisition plan while the completed record stays visible.
        if (active && powered_ &&
            ((periodTicks_ && periodTicks_ < scope.dacMinimumTicks()) || (interleaved_ && !scope.interleaveRequested())))
            stopActiveTransfer();
    }
#if defined(CARLOSC_SCOPE_BURST)
    void pauseBurst() { stopActiveBurst(); }
    void pauseSplitBurst() {
        if (burstUsesSplit_) stopActiveBurst();
    }
#endif

    void service(carl::Scope &scope, uint32_t now, bool plotFrameReady, bool displayFrameReady, const carl::ScreenSnapshot &screen) {
        using Input = carl::Scope::Input;
        // Retire the deadline even during HOLD so it cannot become stale
        // across a cycle-counter wrap while a capture remains frozen.
        if (clockSettling_ && int32_t(DWT->CYCCNT - clockReadyCycle_) >= 0) clockSettling_ = false;
        scope.serviceAutoSetup(now);
#if defined(CARLOSC_SCOPE_BURST)
        scope.serviceInterleaveCalibration(now);
        if (scope.interleaveMatchMenu()) scope.serviceInterleaveTone();
#endif
        if (!scope.active()) {
            if (powered_) powerOff();
            failed_ = syncRetried_ = reducedRate_ = false;
            return;
        }
        const auto timebase = scope.acquisitionTimebaseNs();
        if (timebase != selectedTimebase_) {
            selectedTimebase_ = timebase;
            failed_ = syncRetried_ = reducedRate_ = false;
        }
        if (!scope.acquiring() && !scope.counterSource()) {
            stopActiveTransfer();
            return;
        }
        if (failed_) return;
        if (triggerRevision_ != scope.triggerRevision()) {
            triggerRevision_ = scope.triggerRevision();
            stopStream(scope);
        }

        if (!powered_) {
            scope.setAdcGains(calibration_.acquisitionGain(0), calibration_.acquisitionGain(1), calibration_.usesNominalScale());
            timerHz_ = apb2TimerHz();
            scopePowerOn(timerHz_);
            powered_ = true;
            scope.setInput(Input::Starting);
        }
        const auto ch1 = scope.acquiring() || range1_ == carl::FactoryCalibration::Ranges ?
                         scope.acquisitionRange(0) : range1_;
        const auto ch2 = scope.acquiring() || range2_ == carl::FactoryCalibration::Ranges ?
                         scope.acquisitionRange(1) : range2_;
        const unsigned coupling = scope.acquiring() || range1_ == carl::FactoryCalibration::Ranges ?
            unsigned(scope.acCoupled(0)) | (unsigned(scope.acCoupled(1)) << 1) : coupling_;
        const unsigned enabled = scope.acquiring() ? scope.enabledChannels() :
                                 enabled_ ? enabled_ : scope.displayedChannels();
#if defined(CARLOSC_SCOPE_BURST)
        const bool interleaved = scope.acquiring() ? scope.interleaveRequested() : interleaved_;
#else
        constexpr bool interleaved = false;
#endif
        const bool interleaveChanged = interleaved != interleaved_;
        const bool rangeChanged = ch1 != range1_ || ch2 != range2_ || enabled != enabled_ || interleaveChanged;
        const unsigned pos1 = scope.acquiring() ? scope.acquisitionAnalogPosition(0) : position1_;
        const unsigned pos2 = scope.acquiring() ? scope.acquisitionAnalogPosition(1) : position2_;
        const bool pwmChanged = rangeChanged || pos1 != position1_ || pos2 != position2_;
        if (pwmChanged || coupling != coupling_) {
            stopStream(scope);
            if (pwmChanged) {
                uint16_t first, second;
                if (!pwm_.compareAt(0, ch1, pos1, calibration_, first) || !pwm_.compareAt(1, ch2, pos2, calibration_, second)) {
                    failAcquisition(scope, Fault::Offset);
                    return;
                }
                scopeApplyPwm(first, second);
                scope.setAppliedAnalogPositions(pos1, pos2);
                position1_ = pos1;
                position2_ = pos2;
            }
            if (rangeChanged) scopeApplyFrontEnd(ch1, ch2, enabled, interleaved);
            if (interleaveChanged) timebaseNs_ = 0; // Reprogram clock polarity even at the same word rate.
            interleaved_ = interleaved;
            if ((coupling ^ coupling_) & 1) GPIOC->BSRR = (coupling & 1) ? Pin(12) << 16 : Pin(12);
            if ((coupling ^ coupling_) & 2) GPIOB->BSRR = (coupling & 2) ? Pin(5) << 16 : Pin(5);
            coupling_ = coupling;
            range1_ = ch1;
            range2_ = ch2;
            enabled_ = enabled;
            powerReadyAt_ = milliseconds + AnalogSettleMs;
            scope.setInput(Input::Starting);
        }
        if (!scope.acquiring()) {
            stopActiveTransfer();
            if (int32_t(now - powerReadyAt_) >= 0) scope.setInput(Input::Live);
            return;
        }
        const auto divider = scope.activeSampleDivider();
#if defined(CARLOSC_SCOPE_BURST)
        const unsigned burstTicks = scope.burstRequested()
            ? scope.burstTicks() : 0;
#else
        constexpr unsigned burstTicks = 0;
#endif
        const bool burst = burstTicks != 0;
        const unsigned target = burst || divider || !scope.recordRate() ?
            carl::Scope::StreamingScreenSamples : scope.streamingSampleTarget();
        const bool replan = timebase != timebaseNs_ || divider != divider_ || target != sampleTarget_ ||
                            burst != burstPlan_ || (burst && burstTicks != periodTicks_);
        if (replan || scope.dacStreaming() != dacPlan_) {
            auto plan = burst ? carl::Scope::AdcPlan{burstTicks, 1} : scope.streamingAdcPlan(timerHz_);
            if (reducedRate_ && !burst && !divider)
                plan.ticks = std::max(plan.ticks, carl::Scope::adcPlanNs(timerHz_, 5000).ticks);
            if (interleaved) plan.ticks += plan.ticks & 1; // Equal halves on the actual ADC clock.
            const bool reprogram = !timebaseNs_ || clockTicks_ != plan.ticks || clockDivider_ != plan.decimation || burst != burstPlan_;
            if (replan || reprogram) stopStream(scope);
            if (reprogram) {
                clockTicks_ = plan.ticks;
                clockDivider_ = plan.decimation;
                periodTicks_ = uint32_t(plan.effectiveTicks());
                periodNs_ = carl::Scope::adcPeriodNs(timerHz_, periodTicks_);
                scopeClock(clockTicks_, clockDivider_ - 1, burst, interleaved);
                // Follow OpenOSC's bounded settle time when the ADC clock is prescaled.
                const uint32_t rawCycles = uint32_t((16ull * periodTicks_ * coreHz + timerHz_ - 1) / timerHz_);
                const uint32_t cycles = clockDivider_ > 1 ? std::min(rawCycles, coreHz / 1000) :
                                        burst && rawCycles < coreHz / 500000 ? coreHz / 500000 : rawCycles;
                const uint32_t started = DWT->CYCCNT;
                clockReadyCycle_ = started + cycles;
                clockSettling_ = cycles > coreHz / 40000; // More than 25 µs stays asynchronous.
                if (!clockSettling_ && int32_t(now - powerReadyAt_) >= 0)
                    while (DWT->CYCCNT - started < cycles) __NOP();
                else clockSettling_ = true;
            }
            timebaseNs_ = timebase;
            divider_ = divider;
            sampleTarget_ = target;
            burstPlan_ = burst;
            dacPlan_ = scope.dacStreaming();
            blockSize_ = carl::Scope::adcBlockSamples(carl::Scope::adcPeriodNs(timerHz_, clockTicks_), clockDivider_);
            if (interleaved && !burst) blockSize_ = std::min(blockSize_, carl::Scope::FastDmaBlock / 2);
            carlosc_timing.adcTimerHz = timerHz_;
            carlosc_timing.adcTimerTicks = interleaved ? periodTicks_ / 2 : periodTicks_;
            carlosc_timing.adcBlockSamples = interleaved ? 2 * blockSize_ : blockSize_;
            carlosc_timing.adcDecimation = 1;
            blockTimeout_ = (uint64_t(blockSize_) * periodNs_ + 999999) / 1000000 + 30;
        }
#if defined(CARLOSC_SCOPE_BURST)
        if (burst) {
            if (!screen.blocksBurst() &&
                (!screen.blocksBurst(true) || !BurstPlan::forDepth(scope.recordDepth(), periodTicks_, interleaved_).usesSplitBanks(SplitBurst)))
                serviceBurst(scope, now, displayFrameReady);
            return;
        }
#else
        (void)screen;
#endif
        if (armed_) {
            const auto error = scopeDmaError;
            const auto sequence = scopeDmaSequence;
            if (error || (sequence == processed_ && int32_t(now - deadline_) >= 0)) {
                recordDmaFault(error);
                if (timebase == 2000 && !divider && !reducedRate_ &&
                    periodTicks_ < carl::Scope::adcPlanNs(timerHz_, 5000).ticks) {
                    // Retain the selected horizontal scale. Start a new record
                    // at the 5 us/div sample clock and publish its actual period.
                    stopStream(scope);
                    reducedRate_ = true;
                    timebaseNs_ = 0;
                    scope.setInput(Input::Starting);
                    return;
                }
                if (error == ScopeDmaMissedTarget && !syncRetried_) {
                    // Discard the broken trigger history before rearming the double buffer.
                    stopStream(scope);
                    syncRetried_ = true;
                    syncRetryAt_ = now;
                    scope.setInput(Input::Starting);
                    return;
                }
                failAcquisition(scope, !error ? Fault::StreamTimeout :
                                       error == ScopeDmaMissedTarget ? Fault::StreamSync : Fault::StreamDma);
                return;
            }
            if (sequence == processed_) return;
            if (syncRetried_ && now - syncRetryAt_ >= 1000) syncRetried_ = false;
            deadline_ = now + blockTimeout_;
            const auto slots = scopeDmaSlots;
            if (const auto lost = DmaQueue::dropped(sequence, processed_, slots)) {
                carlosc_timing.dmaDroppedBlocks += lost;
                processed_ += lost;
                scope.restartAdcStream();
            }
            const auto queued = sequence - processed_;
            if (queued > carlosc_timing.dmaPeakQueuedBlocks) carlosc_timing.dmaPeakQueuedBlocks = queued;
            if (displayFrameReady && DmaQueue::yieldForDisplay(scopeDmaSequence, processed_, slots)) {
                ++carlosc_timing.dmaDrainYields;
                ++carlosc_timing.dmaDisplayYields;
                return;
            }
            const uint32_t started = DWT->CYCCNT;
            const uint32_t budget = coreHz / DmaDrainBudgetHz;
            uint32_t elapsed;
            bool displayYield = false;
            do {
                if (!takeBlock(++processed_)) {
                    ++carlosc_timing.dmaDroppedBlocks;
                    scope.restartAdcStream();
                    return;
                }
                const auto records = interleaved ? scope.ingestInterleavedAdc(block_, blockSize_, {periodTicks_, timerHz_}) :
                                                   scope.ingestAdc(block_, blockSize_, {periodTicks_, timerHz_});
                if (records) {
                    const unsigned points = interleaved ? 2 * blockSize_ : blockSize_;
                    const unsigned ticks = interleaved ? periodTicks_ / 2 : periodTicks_;
                    const auto completed = scope.captureStreamCompleted(blockDone_, points, {ticks, timerHz_},
                        captureEpoch(blockDone_.ms), records, remoteSnapshot_);
                    trackRecords(scope, completed, records);
                }
                // Give a key or a new waveform a chance to reach the next LCD reload.
                if (processed_ != sequence && (displayFrameReady || (plotFrameReady && records)))
                    displayYield = DmaQueue::yieldForDisplay(scopeDmaSequence, processed_, slots);
                elapsed = DWT->CYCCNT - started;
            } while (processed_ != sequence && scope.acquiring() && !displayYield && elapsed < budget);
            if (elapsed > carlosc_timing.dmaMaxDrainCycles) carlosc_timing.dmaMaxDrainCycles = elapsed;
            if (!scope.acquiring()) stopStream(scope);
            else if (processed_ != sequence) {
                ++carlosc_timing.dmaDrainYields;
                if (displayYield && elapsed < budget) ++carlosc_timing.dmaDisplayYields;
            }
            return;
        }
        if (int32_t(now - powerReadyAt_) < 0) return;
        if (clockSettling_ && int32_t(DWT->CYCCNT - clockReadyCycle_) < 0) return;
        clockSettling_ = false;
        deadline_ = now + blockTimeout_;
        carlosc_timing.adcRecordDepth = scope.recordDepth();
        processed_ = scopeDmaSequence;
        scope.setInput(Input::Live);
        scopeArm(blockSize_, uint32_t(uint64_t(blockSize_) * periodTicks_ * coreHz / timerHz_),
                 uint64_t(periodTicks_) * 10000000 <= timerHz_);
        armed_ = true;
    }

    bool pending() const {
#if defined(CARLOSC_SCOPE_BURST)
        if (burstQueue_.processing != BurstQueue::None || burstQueue_.ready != BurstQueue::None ||
            (burstQueue_.filling != BurstQueue::None && burstWake && burstWakeAt == milliseconds)) return true;
#endif
        return armed_ && (scopeDmaSequence != processed_ || scopeDmaError);
    }
    bool counterReady(uint32_t now) const { return powered_ && !failed_ && int32_t(now - powerReadyAt_) >= 0; }
    void stopForRecovery() { if (powered_) powerOff(); }
    void retryImpedance(carl::Scope &scope) {
        if (!scope.impedanceMode() || scope.sweepState() != carl::Scope::SweepState::Requested ||
            scope.input() != carl::Scope::Input::Fault) return;
        // failAcquisition already shut the front end down. Let the next
        // acquisition run its normal power-on and settling sequence.
        failed_ = syncRetried_ = reducedRate_ = false;
        scope.setInput(carl::Scope::Input::Starting);
    }
#if defined(CARLOSC_DYNAMIC_CLOCK)
    bool canSlowClock(const carl::Scope &scope) const {
        return !powered_ || !scope.active() || !scope.acquiring() || timebaseNs_ != scope.acquisitionTimebaseNs();
    }
    void stopForClockChange(carl::Scope &scope) {
        if (powered_) {
            stopStream(scope);
            powerOff();
        }
        failed_ = syncRetried_ = reducedRate_ = false;
    }
#endif
    unsigned appliedChannels() const { return enabled_; }
    unsigned appliedRange(unsigned channel) const { return channel ? range2_ : range1_; }
    bool framePending(uint32_t revision) const { return timing_.pending(revision); }
    void unchangedFrame(uint32_t revision) { timing_.unchanged(revision); }
    bool submitted(uint32_t revision, carl::ScopeTimeStamp &completed) { return timing_.submitted(revision, completed); }

private:
    static uint32_t captureEpoch(uint32_t capturedMs) {
        uint32_t epoch, now;
        do {
            epoch = millisecondEpoch;
            now = milliseconds;
        } while (epoch != millisecondEpoch);
        // A buffered DMA block can finish just before the millisecond clock wraps.
        return epoch - unsigned(epoch && capturedMs > now);
    }

    void trackRecords(const carl::Scope &scope, carl::ScopeTimeStamp completed, unsigned records) {
        timing_.captured(scope.recordRevision(), completed);
        carlosc_timing.scopeRecords += records;
    }

    carl::ScopePresentationTiming timing_;
    void failAcquisition(carl::Scope &scope, Fault reason) {
        powerOff();
        failed_ = true;
        scope.setInput(carl::Scope::Input::Fault, reason);
    }
#if defined(CARLOSC_SCOPE_BURST)
    using BurstQueue = carl::Scope::BurstQueue;

    void burstFault(carl::Scope &scope, uint32_t flags, Fault reason) {
        recordDmaFault(flags);
        failAcquisition(scope, reason);
    }

    void startBurst(const carl::Scope &scope) {
        constexpr uint32_t BurstTimeout = 10;
        const auto plan = BurstPlan::forDepth(scope.recordDepth(), periodTicks_, interleaved_);
        burstUsesSplit_ = plan.usesSplitBanks(SplitBurst);
        if (burstQueue_.processing == BurstQueue::None) {
            burstCount_ = plan.samples();
            burstSampleTicks_ = plan.sampleTicks();
            carlosc_timing.adcBlockSamples = burstCount_;
            carlosc_timing.adcRecordDepth = scope.recordDepth();
        }
        armScopeBurst(plan, burstDestinations(plan, burstQueue_.arm()));
        deadline_ = milliseconds + BurstTimeout;
    }

    void serviceBurst(carl::Scope &scope, uint32_t now, bool displayFrameReady) {
        if (burstQueue_.filling != BurstQueue::None) {
            const uint32_t flags[] = {DMA1->LISR >> 6, DMA2->LISR >> 6, DMA1->LISR, DMA2->LISR};
            bool complete = true;
            for (unsigned lane = 0; lane < BurstPlan::Lanes; ++lane) {
                if (flags[lane] & LaneErrors) {
                    burstFault(scope, (1u << 30) | (lane << 8) | (flags[lane] & LaneFlags), Fault::BurstDma);
                    return;
                }
                complete = complete && (flags[lane] & LaneComplete) && !BurstStreams[lane]->NDTR;
            }
            if (!complete) {
                if (int32_t(now - deadline_) >= 0) { burstFault(scope, 1u << 29, Fault::BurstTimeout); return; }
            } else {
                if (!stopScopeBurst()) {
                    // The timeout already reset both DMA controllers and was counted.
                    burstQueue_ = {};
                    failAcquisition(scope, Fault::BurstStop);
                    return;
                }
                burstQueue_.filled();
                burstReadyAt_ = burstWake ? carl::ScopeTimeStamp{burstWakeAt, burstWakeUs} :
                                            carl::ScopeTimeStamp{milliseconds, TIM5->CNT};
                ++carlosc_timing.scopeBursts;
                carlosc_timing.scopeBurstSamples += burstCount_;
            }
        }
        if (burstQueue_.processing == BurstQueue::None && burstQueue_.ready != BurstQueue::None) {
            burstQueue_.beginProcessing();
            burstDone_ = burstReadyAt_;
            burstCycles_ = 0;
#if defined(CARLOSC_FAST_ADC_280)
            burstRepairGroup_ = 0;
            burstRepairCycles_ = 0;
#endif
            const carl::SamplePeriod period{burstSampleTicks_, timerHz_};
            scope.beginAdcBurst(period, burstCount_ / (interleaved_ ? 2 : 1));
            // Match each newly processed buffer, including one filled while the previous buffer was scanned.
            burstHighAdcShift_ = 0;
            burstOffsetCalibrated_ = interleaved_ && scope.interleaveOffset(burstHighAdcShift_);
            burstGainPpm_ = burstOffsetCalibrated_ ? scope.interleaveGainPpm(period, burstHighAdcShift_) :
                                                   carl::Scope::InterleaveUnityPpm;
            burstSkew_ = burstOffsetCalibrated_ ? scope.interleaveSkew(period, burstHighAdcShift_, burstGainPpm_) :
                                                 carl::Scope::InterleaveSkew{};
            const auto *filter = burstOffsetCalibrated_ ? scope.interleaveFir(period, burstHighAdcShift_) : nullptr;
            burstFir_ = filter ? filter->kernel(burstHighAdcShift_) : carl::Scope::InterleaveFir::Kernel{};
        }
        if (burstQueue_.processing == BurstQueue::None) {
            if (burstQueue_.canArm(false) && int32_t(now - powerReadyAt_) >= 0 && !clockSettling_) startBurst(scope);
            return;
        }
        // Submit the waiting frame before scanning or rearming a second buffer.
        if (displayFrameReady) {
            ++carlosc_timing.burstProcessingYields;
            return;
        }
        const auto plan = BurstPlan::forDepth(scope.recordDepth(), periodTicks_, interleaved_);
        const bool overlap = scope.burstOverlapEnabled() && plan.fitsOverlap(SplitBurst) &&
                             scope.triggerMode() != carl::Scope::TriggerMode::Single &&
                             scope.interleaveCalibration() != carl::Scope::InterleaveCalibration::Running;
        if (overlap && burstQueue_.canArm(true)) {
            startBurst(scope);
            ++carlosc_timing.burstOverlappedFills;
        }
        const uint32_t started = DWT->CYCCNT;
        const uint32_t budget = coreHz / DmaDrainBudgetHz;
        using State = carl::Scope::BurstResult::State;
        const auto lanes = burstDestinations(plan, burstQueue_.processing);
        const carl::Scope::BurstSamples samples{{lanes[0], lanes[1], lanes[2], lanes[3]},
                                               burstCount_, interleaved_, burstHighAdcShift_, burstOffsetCalibrated_,
                                               burstGainPpm_ != carl::Scope::InterleaveUnityPpm ? scope.interleaveGainCodes() : nullptr,
                                               burstGainPpm_, burstSkew_, burstFir_};
#if defined(CARLOSC_FAST_ADC_280)
        const bool repair = timerHz_ == Bench280Hz && plan.ticks == BurstPlan::Rate100Ticks && scope.fastAdcRepairRequested();
#endif
        do {
#if defined(CARLOSC_FAST_ADC_280)
            if (repair && burstRepairGroup_ < plan.transfers) {
                const auto repairStarted = DWT->CYCCNT;
                const unsigned end = std::min(burstRepairGroup_ + carl::Scope::DmaBlock / BurstPlan::Lanes,
                                              plan.transfers);
                carlosc_timing.adcBusGlitchesRepaired += plan.repairBusGlitches(lanes, burstRepairGroup_, end, enabled_);
                burstRepairGroup_ = end;
                burstRepairCycles_ += DWT->CYCCNT - repairStarted;
                continue;
            }
#endif
            const auto result = scope.scanAdcBurst(samples, carl::Scope::DmaBlock);
            if (result.state == State::Pending) continue;
            if (result.state == State::Captured) {
                const auto completed = burstDone_.before((burstCount_ - 1 - result.lastSample) * burstSampleTicks_, timerHz_);
                scope.captureCompleted(completed, remoteSnapshot_, captureEpoch(completed.ms));
                trackRecords(scope, completed, 1);
            }
            burstCycles_ += DWT->CYCCNT - started;
            carlosc_timing.lastBurstProcessingCycles = burstCycles_;
            if (burstCycles_ > carlosc_timing.maxBurstProcessingCycles)
                carlosc_timing.maxBurstProcessingCycles = burstCycles_;
#if defined(CARLOSC_FAST_ADC_280)
            carlosc_timing.lastAdcBusRepairCycles = burstRepairCycles_;
            if (burstRepairCycles_ > carlosc_timing.maxAdcBusRepairCycles)
                carlosc_timing.maxAdcBusRepairCycles = burstRepairCycles_;
#endif
            burstQueue_.processed();
            if (scope.acquiring() && burstQueue_.canArm(false)) {
                startBurst(scope);
                ++carlosc_timing.burstImmediateRearms;
            }
            return;
        } while (DWT->CYCCNT - started < budget);
        burstCycles_ += DWT->CYCCNT - started;
        ++carlosc_timing.burstProcessingYields;
    }
#endif
    bool takeBlock(uint32_t sequence) {
        const auto slots = scopeDmaSlots;
        if (!DmaQueue::available(scopeDmaSequence, sequence, slots) || scopeDmaError) return false;
        __DMB();
        const auto slot = DmaQueue::slot(sequence, slots);
        const carl::ScopeTimeStamp done{scopeDmaDoneMs[slot], scopeDmaDoneUs[slot]};
        const auto *const source = scopeSamples + slot * scopeDmaStride;
        carl::copyAdcSamples<true>(block_, source, blockSize_);
        __DMB();
        if (!DmaQueue::available(scopeDmaSequence, sequence, slots) || scopeDmaError) return false;
        blockDone_ = done;
        return true;
    }

    void stopActiveTransfer() {
        if (armed_) scopeStopTransfer();
        armed_ = false;
#if defined(CARLOSC_SCOPE_BURST)
        stopActiveBurst();
#endif
    }

#if defined(CARLOSC_SCOPE_BURST)
    void stopActiveBurst() {
        if (burstQueue_.filling != BurstQueue::None) stopScopeBurst();
        burstQueue_ = {};
        burstUsesSplit_ = false;
    }
#endif

    void stopStream(carl::Scope &scope) {
        stopActiveTransfer();
        scope.restartAdcStream();
    }

    void powerOff() {
        stopActiveTransfer();
        TIM1->CR1 = TIM8->CR1 = 0;
        TIM1->CCER = TIM8->CCER = 0;
        GPIOE->BSRR = Pin(8) << 16;
        gpio(GPIOE, 9, 0);
        gpio(GPIOA, 7, 0);
        gpio(GPIOA, 10, 0);
        gpio(GPIOC, 8, 0);
        latch(0x3200);
        powered_ = armed_ = clockSettling_ = false;
        timebaseNs_ = 0;
        burstPlan_ = interleaved_ = false;
        range1_ = range2_ = carl::FactoryCalibration::Ranges;
        position1_ = position2_ = carl::FactoryCalibration::CenterPosition;
        coupling_ = 0;
        enabled_ = 0;
    }

    carl::FactoryCalibration calibration_;
    carl::ScopePwmProfile pwm_;
    bool burstPlan_ = false, interleaved_ = false, dacPlan_ = false;
#if defined(CARLOSC_SCOPE_BURST)
    BurstQueue burstQueue_;
    bool burstUsesSplit_ = false;
    unsigned burstCount_ = 0, burstSampleTicks_ = 0;
    int8_t burstHighAdcShift_ = 0;
    bool burstOffsetCalibrated_ = false;
    unsigned burstGainPpm_ = carl::Scope::InterleaveUnityPpm;
    carl::Scope::InterleaveSkew burstSkew_;
    carl::Scope::InterleaveFir::Kernel burstFir_;
    carl::ScopeTimeStamp burstReadyAt_, burstDone_;
    uint32_t burstCycles_ = 0;
#if defined(CARLOSC_FAST_ADC_280)
    unsigned burstRepairGroup_ = 0;
    uint32_t burstRepairCycles_ = 0;
#endif
#endif
    alignas(4) uint16_t block_[carl::Scope::FastDmaBlock];
    uint32_t timerHz_ = 0, periodTicks_ = 0, periodNs_ = 0, divider_ = 0;
    unsigned sampleTarget_ = 0;
    uint32_t clockTicks_ = 0, clockDivider_ = 1;
    uint32_t powerReadyAt_ = 0, clockReadyCycle_ = 0, deadline_ = 0;
    carl::ScopeTimeStamp blockDone_;
    uint32_t processed_ = 0, blockTimeout_ = 0, triggerRevision_ = 0;
    carl::RawScopeRecord *remoteSnapshot_ = nullptr;
    uint64_t timebaseNs_ = 0;
    unsigned range1_ = carl::FactoryCalibration::Ranges, range2_ = carl::FactoryCalibration::Ranges, blockSize_ = 0;
    unsigned position1_ = carl::FactoryCalibration::CenterPosition, position2_ = carl::FactoryCalibration::CenterPosition;
    unsigned coupling_ = 0, enabled_ = 0;
    bool powered_ = false, armed_ = false, failed_ = false, clockSettling_ = false;
    uint64_t selectedTimebase_ = 0;
    bool syncRetried_ = false, reducedRate_ = false;
    uint32_t syncRetryAt_ = 0;
};

class ScopeCounter {
public:
    void stopActive() { if (channels_) stop(); }
    void service(carl::Scope &scope, const ScopeCapture &capture, uint32_t now) {
        using Status = carl::CounterStatus;
        const bool surveying = scope.autoSetup() == carl::Scope::AutoSetup::Searching;
        const unsigned requested = surveying ? scope.autoCounterSource() : scope.counterSource();
        if (!scope.active() || !requested || !capture.counterReady(now)) {
            if (channels_) stop();
            publishStatus(scope, requested, scope.input() == carl::Scope::Input::Fault ? Status::Unavailable : Status::Waiting);
            return;
        }
        const unsigned channels = requested & capture.appliedChannels();
        publishStatus(scope, requested & ~channels, Status::Unavailable);
        if (!channels) {
            if (channels_) stop();
            return;
        }
        const bool wantsTimed = (channels & 1) && scope.counterTimed();
        if (channels_ != channels || surveying_ != surveying) {
            if (channels_) stop();
            clockHz_ = apb1TimerHz();
            if (clockHz_ < 1000000 || clockHz_ % 1000000) {
                publishStatus(scope, channels, Status::Unavailable);
                return;
            }
            wantsTimed_ = wantsTimed;
            surveying_ = surveying;
            start(channels);
            polledAt_ = now - 5;
        } else if (wantsTimed_ != wantsTimed) {
            wantsTimed_ = wantsTimed;
            configureTim2(wantsTimed);
            if (!settling_) {
                if (timing_) armEdges();
                else beginCh1Gate();
            }
        }
        if (now - polledAt_ < 5) return;
        polledAt_ = now;
        const unsigned reference = channels == 3 ? scope.counterReferenceChannel() : unsigned(channels == 2);
        const int adcCode = surveying ? scope.autoCounterAdcCode() : scope.counterAdcCode(reference, capture.appliedRange(reference));
        const auto dacCode = carl::comparatorDacCode(adcCode);
        const unsigned averages = surveying ? 1 : scope.counterAverages();
        if (dacCode != dacCode_ || averages_ != averages) {
            if (timing_) TIM2->DIER = 0;
            DAC1->DHR12R1 = dacCode;
            dacCode_ = dacCode;
            averages_ = averages;
            readyAt_ = now + 5;
            settling_ = true;
            publishStatus(scope, channels, Status::Waiting);
            return;
        }
        if (settling_ && int32_t(now - readyAt_) < 0) return;
        if (timing_ && !settling_) {
            if (edgeFallback) {
                configureTim2(false);
                beginCh1Gate();
                retryTimedAt_ = now + 250;
                scope.setCounterReading(0, {});
            } else updateTimed(scope);
        }
        const unsigned gated = timing_ ? channels & 2 : channels;
        if (gated) updateGates(scope, gated, now);
        if (settling_) {
            if (timing_) armEdges();
            settling_ = false;
        }
    }

private:
    static void publishStatus(carl::Scope &scope, unsigned channels, carl::CounterStatus status) {
        for (unsigned ch = 0; ch < 2; ++ch)
            if (channels & (1u << ch)) scope.setCounterReading(ch, {0, status});
    }

    void start(unsigned channels) {
        const uint32_t enabled = (channels & 1 ? RCC_APB1LENR_TIM2EN : 0u) | (channels & 2 ? RCC_APB1LENR_TIM4EN : 0u);
        const uint32_t reset = (channels & 1 ? RCC_APB1LRSTR_TIM2RST : 0u) | (channels & 2 ? RCC_APB1LRSTR_TIM4RST : 0u);
        RCC->APB1LENR |= enabled | RCC_APB1LENR_DAC12EN;
        RCC->APB1LRSTR |= reset;
        __DSB();
        RCC->APB1LRSTR &= ~reset;
        gpio(GPIOA, 4, 3);
        DAC1->CR &= 0xffff0000;
        DAC1->MCR &= ~DAC_MCR_MODE1;
        DAC1->DHR12R1 = carl::comparatorDacCode(0);
        DAC1->CR |= DAC_CR_EN1;
        // PA15 carries both TIM2_ETR and TIM2_CH1. PE0 only routes TIM4_ETR.
        timing_ = false;
        if (channels & 1) {
            gpio(GPIOA, 15, 2, 0, 1);
            configureTim2(wantsTimed_);
        }
        if (channels & 2) {
            gpio(GPIOE, 0, 2, 0, 2);
            TIM4->ARR = 65535;
            TIM4->SMCR = TIM_SMCR_ECE;
            TIM4->EGR = TIM_EGR_UG;
            TIM4->SR = 0;
            counterWraps = 0;
            NVIC_ClearPendingIRQ(TIM4_IRQn);
            NVIC_SetPriority(TIM4_IRQn, 5);
            NVIC_EnableIRQ(TIM4_IRQn);
            TIM4->DIER = TIM_DIER_UIE;
            TIM4->CR1 = TIM_CR1_CEN;
        }
        channels_ = channels;
        dacCode_ = UINT16_MAX;
    }

    void configureTim2(bool timed) {
        TIM2->DIER = 0;
        NVIC_DisableIRQ(TIM2_IRQn);
        TIM2->CR1 = 0;
        TIM2->CCER = 0;
        TIM2->ARR = UINT32_MAX;
        // Time filtered TI1 captures from the internal clock or count the external signal on ETR.
        TIM2->CCMR1 = timed ? TIM_CCMR1_CC1S_0 | (3u << TIM_CCMR1_IC1F_Pos) : 0;
        TIM2->SMCR = timed ? 0 : TIM_SMCR_ECE;
        TIM2->EGR = TIM_EGR_UG;
        TIM2->SR = 0;
        TIM2->CR1 = TIM_CR1_CEN;
        timing_ = timed;
    }

    void stop() {
        if (channels_ & 2) {
            TIM4->DIER = 0;
            TIM4->CR1 = 0;
            NVIC_DisableIRQ(TIM4_IRQn);
            NVIC_ClearPendingIRQ(TIM4_IRQn);
            gpio(GPIOE, 0, 0);
        }
        if (channels_ & 1) {
            TIM2->DIER = 0;
            TIM2->CR1 = 0;
            NVIC_DisableIRQ(TIM2_IRQn);
            NVIC_ClearPendingIRQ(TIM2_IRQn);
            gpio(GPIOA, 15, 0);
        }
        DAC1->CR &= ~DAC_CR_EN1;
        channels_ = 0;
    }

    void armEdges() {
        NVIC_DisableIRQ(TIM2_IRQn);
        TIM2->CCER = 0;
        TIM2->SR = 0;
        NVIC_ClearPendingIRQ(TIM2_IRQn);
        edgeHead = edgeTail = 0;
        edgeSeen = edgeFallback = false;
        edgeMinTicks = clockHz_ / FastEdgeHz;
        timed_.begin(clockHz_, TIM2->CNT, averages_);
        TIM2->CCER = TIM_CCER_CC1E;
        NVIC_SetPriority(TIM2_IRQn, 6);
        NVIC_EnableIRQ(TIM2_IRQn);
        TIM2->DIER = TIM_DIER_CC1IE;
    }

    void updateTimed(carl::Scope &scope) {
        const auto head = edgeHead;
        const bool captured = edgeTail != head;
        // Only consume entries that were published before sampling the timer.
        const uint32_t ticks = TIM2->CNT;
        const uint32_t sampledAt = milliseconds;
        __DMB();
        while (edgeTail != head) {
            const auto tail = edgeTail;
            timed_.edge(edgeStamps[tail]);
            edgeTail = (tail + 1) % EdgeQueueSize;
        }
        const auto reading = timed_.reading(ticks);
        if (reading.hasFrequency()) {
            if (!captured) return;
            const auto ticksPerMs = clockHz_ / 1000;
            const auto endMs = sampledAt - (ticks - timed_.lastEdge()) / ticksPerMs;
            const auto spanMs = uint32_t((timed_.windowTicks() + ticksPerMs - 1) / ticksPerMs);
            scope.setCounterReading(0, reading, {endMs, spanMs});
        } else if (captured || reading.status != carl::CounterStatus::Waiting) scope.setCounterReading(0, reading);
    }

    uint32_t snapshot(uint32_t (&edges)[2]) const {
        const auto masked = __get_PRIMASK();
        __disable_irq();
        const uint32_t start = TIM5->CNT;
        if ((channels_ & 1) && !timing_) edges[0] = TIM2->CNT;
        if (channels_ & 2) {
            auto high = counterWraps;
            uint16_t low = uint16_t(TIM4->CNT);
            if (TIM4->SR & TIM_SR_UIF) { ++high; low = uint16_t(TIM4->CNT); }
            edges[1] = (high << 16) | low;
        }
        const uint32_t elapsed = TIM5->CNT - start;
        __set_PRIMASK(masked);
        return start + elapsed / 2;
    }

    void beginCh1Gate() {
        uint32_t edges[2]{};
        const auto timestamp = snapshot(edges);
        probes_[0] = {};
        gates_[0].begin(edges[0], timestamp, averages_);
    }

    void counterFilter(unsigned channel, unsigned filter) {
        (channel ? TIM4 : TIM2)->SMCR = TIM_SMCR_ECE | (filter << TIM_SMCR_ETF_Pos);
    }

    void setProbeFilter(unsigned channel, unsigned filter) {
        auto &probe = probes_[channel];
        counterFilter(channel, filter);
        // Start the next interval after the register write, outside the filter transition.
        uint32_t edges[2]{};
        probe.timeBase = snapshot(edges);
        probe.edgeBase = edges[channel];
    }

    void updateProbe(carl::Scope &scope, unsigned channel, uint32_t edges, uint32_t timestamp, uint32_t now) {
        auto &probe = probes_[channel];
        const uint32_t elapsed = timestamp - probe.timeBase;
        if (elapsed < probe.duration) return;
        if (elapsed > probe.duration * 2 || now - probe.started > 2000) {
            probe = {};
            setProbeFilter(channel, 0);
            gates_[channel].begin(probe.edgeBase, probe.timeBase, averages_);
            scope.setCounterReading(channel, {});
            return;
        }
        if (!probe.validation.append({edges - probe.edgeBase, elapsed})) {
            setProbeFilter(channel, probe.validation.filter());
            return;
        }
        const auto reading = probe.validation.reading(clockHz_);
        probe.quality = reading.quality;
        probe.next = now + std::max<uint32_t>(250, (probe.duration * averages_ + 999) / 1000);
        probe.validation.cancel();
        scope.setCounterReading(channel, reading, {now, now - probe.started});
        gates_[channel].begin(edges, timestamp, averages_);
    }

    void updateGates(carl::Scope &scope, unsigned gated, uint32_t now) {
        uint32_t edges[2]{};
        const auto timestamp = snapshot(edges);
        const auto sampledAt = milliseconds;
        for (unsigned ch = 0; ch < 2; ++ch) {
            if (!(gated & (1u << ch))) continue;
            auto &gate = gates_[ch];
            auto &probe = probes_[ch];
            if (settling_) {
                probe = {};
                setProbeFilter(ch, 0);
                gate.begin(probe.edgeBase, probe.timeBase, averages_);
            } else if (probe.validation.active()) {
                updateProbe(scope, ch, edges[ch], timestamp, sampledAt);
            } else if (gate.observe(edges[ch], timestamp, surveying_ ? 4 : 8)) {
                auto reading = gate.reading();
                const auto window = gate.lastWindow();
                const auto high = std::max(reading.millihertz, probe.referenceRate);
                const auto low = std::min(reading.millihertz, probe.referenceRate);
                const bool sameSignal = window.us && low && high - low <= std::max<uint64_t>(high / 50, 3000000000u / window.us);
                if (sameSignal && (probe.quality == carl::CounterQuality::Clean || probe.quality == carl::CounterQuality::Unverified))
                    reading.quality = probe.quality;
                if (!sameSignal || probe.quality != carl::CounterQuality::Filtered) {
                    const auto spanUs = std::max(gate.windowUs(), window.us);
                    scope.setCounterReading(ch, reading, {sampledAt, (spanUs + 999) / 1000});
                }
                if (ch == 0 && wantsTimed_ && int32_t(now - retryTimedAt_) >= 0 &&
                    (reading.status == carl::CounterStatus::NoSignal ||
                     (reading.millihertz && reading.millihertz < ResumeTimedMilliHz))) {
                    probe = {};
                    configureTim2(true);
                    armEdges();
                } else if (!surveying_ && window.edges >= 64 && window.us <= 200000 &&
                           (!sameSignal || int32_t(sampledAt - probe.next) >= 0)) {
                    probe.validation.begin(window);
                    probe.duration = window.us;
                    probe.started = sampledAt - (window.us + 999) / 1000;
                    probe.referenceRate = reading.millihertz;
                    setProbeFilter(ch, probe.validation.filter());
                }
            }
        }
    }

    struct Probe {
        carl::CounterValidation validation;
        uint64_t referenceRate = 0;
        uint32_t edgeBase = 0, timeBase = 0, duration = 0, started = 0, next = 0;
        carl::CounterQuality quality = carl::CounterQuality::Uncertain;
    } probes_[2];
    carl::FrequencyGate gates_[2];
    carl::EdgeFrequency timed_;
    uint32_t polledAt_ = 0, readyAt_ = 0, clockHz_ = 0, retryTimedAt_ = 0;
    unsigned channels_ = 0, averages_ = 0;
    uint16_t dacCode_ = UINT16_MAX;
    bool settling_ = false, wantsTimed_ = false, timing_ = false, surveying_ = false;
};

class InternalAdc {
public:
    const carl::BatteryState &battery() const { return battery_.state(); }
    void invalidateBattery() { battery_.invalidate(); }
    const carl::BatteryGauge &gauge() const { return battery_; }
    bool externalKnown() const { return battery_.externalKnown(); }
    void setBatteryTrim(const carl::PowerSettings &settings) { battery_.trim(settings.batteryGainPermille, settings.batteryOffsetMv); }

    void service(carl::Meter &meter, uint32_t now, bool liveRequested) {
        if (liveRequested != live_) {
            live_ = liveRequested;
            if (live_) temperatureAt_ = now - 1000;
            else meter.setMcuJunction(false, carl::Meter::NoJunction);
        }
        if (now - digitalAt_ >= 100) {
            digitalAt_ = now;
            const auto pins = GPIOC->IDR;
            battery_.digital(pins & Pin(9), pins & Pin(ChargeStatusPin));
        }
        if (phase_ != Phase::Ready && phase_ != Phase::Idle && now - phaseAt_ >= 25) {
            resetAdcs();
            battery_.invalidate();
            if (live_) meter.setMcuJunction(false, carl::Meter::NoJunction);
            retryAt_ = now + 250;
            phase_ = Phase::Idle;
            return;
        }
        switch (phase_) {
        case Phase::Idle:
            if (int32_t(now - retryAt_) >= 0) start(now);
            break;
        case Phase::Warming:
            if (now - phaseAt_ >= 2) {
                ADC1->CR |= ADC_CR_ADCAL;
                enter(Phase::CalibratingBattery, now);
            }
            break;
        case Phase::CalibratingBattery:
            if (!(ADC1->CR & ADC_CR_ADCAL)) {
                ADC2->CR |= ADC_CR_ADCAL;
                enter(Phase::CalibratingTemperature, now);
            }
            break;
        case Phase::CalibratingTemperature:
            if (!(ADC2->CR & ADC_CR_ADCAL)) {
                ADC1->ISR = ADC_ISR_ADRDY;
                ADC2->ISR = ADC_ISR_ADRDY;
                ADC1->CR |= ADC_CR_ADEN;
                ADC2->CR |= ADC_CR_ADEN;
                enter(Phase::Enabling, now);
            }
            break;
        case Phase::Enabling:
            if ((ADC1->ISR & ADC_ISR_ADRDY) && (ADC2->ISR & ADC_ISR_ADRDY)) {
                batteryAt_ = now - 100;
                enter(Phase::Ready, now);
            }
            break;
        case Phase::Ready:
            if (now - batteryAt_ >= 100) {
                batteryAt_ = now;
                ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
                ADC1->CR |= ADC_CR_ADSTART;
                enter(Phase::Battery, now);
            } else if (startup_ || (live_ && now - temperatureAt_ >= 1000)) {
                temperatureAt_ = now;
                sampleJunctionChannel(ReferenceChannel);
                enter(Phase::JunctionReference, now);
            }
            break;
        case Phase::Battery:
            if (ADC1->ISR & ADC_ISR_EOC) {
                battery_.sample(ADC1->DR, meter.powerSettings().batteryLimits.lowMv());
                enter(Phase::Ready, now);
            }
            break;
        case Phase::JunctionReference:
            if (ADC2->ISR & ADC_ISR_EOS) {
                junctionReference_ = uint16_t(ADC2->DR);
                sampleJunctionChannel(TemperatureChannel);
                enter(Phase::JunctionSensor, now);
            }
            break;
        case Phase::JunctionSensor:
            if (ADC2->ISR & ADC_ISR_EOS) {
                const auto sensor = uint16_t(ADC2->DR);
                const auto factory = [](uintptr_t address) { return *reinterpret_cast<const volatile uint16_t *>(address); };
                int deciC;
                const bool valid = carl::dieTemperatureDeciC(sensor, junctionReference_,
                    factory(FactoryReference), factory(Factory30C), factory(Factory130C), deciC);
                const int value = valid ? deciC : carl::Meter::NoJunction;
                if (startup_) meter.setMcuJunction(true, value);
                if (live_) meter.setMcuJunction(false, value);
                startup_ = false;
                enter(Phase::Ready, now);
            }
            break;
        }
    }

private:
    enum class Phase : uint8_t {
        Idle, Warming, CalibratingBattery, CalibratingTemperature, Enabling, Ready, Battery,
        JunctionReference, JunctionSensor
    };
    // STM32H7B0xB datasheet, sections 3.19 and 6.3.24. Register layout per RM0455 chapter 27.
    static constexpr unsigned TemperatureChannel = 18, ReferenceChannel = 19;
    static constexpr uintptr_t FactoryReference = 0x08fff810, Factory30C = 0x08fff814, Factory130C = 0x08fff818;

    static void sampleJunctionChannel(unsigned channel) {
        // One regular conversion per start lets the foreground read DR before changing inputs.
        ADC2->SQR1 = channel << ADC_SQR1_SQ1_Pos;
        ADC2->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
        ADC2->CR |= ADC_CR_ADSTART;
    }

    void enter(Phase phase, uint32_t now) { phase_ = phase; phaseAt_ = now; }

    static void resetAdcs() {
        RCC->AHB1RSTR |= RCC_AHB1RSTR_ADC12RST;
        __DSB();
        RCC->AHB1RSTR &= ~RCC_AHB1RSTR_ADC12RST;
    }

    void start(uint32_t now) {
        // The internal ADCs share a clock and reset. Scope inputs use external ADCs.
        gpio(GPIOC, 4, 3);
        gpio(GPIOC, 9, 0);
        gpio(GPIOC, ChargeStatusPin, 0);
        RCC->CDCCIPR &= ~RCC_CDCCIPR_CKPERSEL; // HSI supplies CKPER.
        RCC->SRDCCIPR = (RCC->SRDCCIPR & ~RCC_SRDCCIPR_ADCSEL) | RCC_SRDCCIPR_ADCSEL_1;
        RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
        RCC->AHB1LPENR |= RCC_AHB1LPENR_ADC12LPEN;
        __DSB();
        resetAdcs();
        ADC12_COMMON->CCR = ADC_CCR_PRESC_1 | ADC_CCR_TSEN | ADC_CCR_VREFEN; // CKPER / 4.
        const uint32_t clock = hsiHz / 8;
        const uint32_t boost = clock > 12500000 ? ADC_CR_BOOST_1 : clock > 6250000 ? ADC_CR_BOOST_0 : 0;
        ADC1->CR &= ~ADC_CR_DEEPPWD;
        ADC2->CR &= ~ADC_CR_DEEPPWD;
        ADC1->CR = ADC_CR_ADVREGEN | boost;
        ADC1->CFGR = ADC_CFGR_RES_1; // 12-bit PC4 on channel 4.
        ADC1->SMPR1 = ADC_SMPR1_SMP4;
        ADC1->PCSEL = ADC_PCSEL_PCSEL_4;
        ADC1->SQR1 = 4U << ADC_SQR1_SQ1_Pos;
        ADC2->CR = ADC_CR_ADVREGEN | boost;
        ADC2->CFGR = 0; // 16-bit, single-shot, software trigger.
        ADC2->PCSEL = Pin(TemperatureChannel) | Pin(ReferenceChannel);
        // 387.5 cycles exceeds the datasheet minima for both internal channels.
        constexpr unsigned SampleTime = 6;
        ADC2->SMPR2 = (SampleTime << ADC_SMPR2_SMP18_Pos) | (SampleTime << ADC_SMPR2_SMP19_Pos);
        // Average 32 conversions in hardware while keeping the 16-bit factory calibration scale.
        constexpr unsigned AverageShift = 5;
        ADC2->CFGR2 = ADC_CFGR2_ROVSE | (((1u << AverageShift) - 1) << ADC_CFGR2_OVSR_Pos) |
                      (AverageShift << ADC_CFGR2_OVSS_Pos);
        enter(Phase::Warming, now);
    }

    carl::BatteryGauge battery_;
    Phase phase_ = Phase::Idle;
    uint32_t phaseAt_ = 0, retryAt_ = 0, digitalAt_ = 0, batteryAt_ = 0, temperatureAt_ = 0;
    uint16_t junctionReference_ = 0;
    bool startup_ = true, live_ = false;
};

void uartInit() {
    RCC->APB1LENR |= RCC_APB1LENR_UART5EN;
    RCC->APB1LRSTR |= RCC_APB1LRSTR_UART5RST;
    RCC->APB1LRSTR &= ~RCC_APB1LRSTR_UART5RST;
    RCC->CDCCIP2R = (RCC->CDCCIP2R & ~RCC_CDCCIP2R_USART234578SEL) |
                    RCC_CDCCIP2R_USART234578SEL_0 | RCC_CDCCIP2R_USART234578SEL_1;
    gpio(GPIOB, 12, 2, 1, 14);
    gpio(GPIOB, 13, 2, 1, 14);
    UART5->BRR = (hsiHz + 4800) / 9600;
    UART5->CR3 = USART_CR3_EIE;
    UART5->CR1 = USART_CR1_FIFOEN | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    NVIC_SetPriority(UART5_IRQn, 3);
    NVIC_ClearPendingIRQ(UART5_IRQn);
    NVIC_EnableIRQ(UART5_IRQn);
}

void stopMeterUart() {
    NVIC_DisableIRQ(UART5_IRQn);
    UART5->CR1 = UART5->CR3 = 0;
    NVIC_ClearPendingIRQ(UART5_IRQn);
    rxTail = rxHead;
    rxError = false;
}

class JackSerialOutput {
public:
    void observe(const carl::Reading &reading, uint32_t at) {
        if (owner_ == Owner::Meter && reading.function == function_) feed_.push(reading, at);
    }

    void discard() { feed_.discard(); }

    void stop() {
        if (owner_ == Owner::None) return;
        stopJackSerialHardware();
        owner_ = Owner::None;
        next_ = length_ = 0;
        feed_ = {};
    }

    void serviceMeter(carl::Function function, uint32_t now) {
        if (function != function_) {
            feed_.discard();
            function_ = function;
        }
        start(Owner::Meter);
        if (next_ == length_ && (USART6->ISR & USART_ISR_TC)) {
            next_ = 0;
            length_ = feed_.take(now, meterLine_);
        }
        fill(meterLine_);
    }

    void serviceScope(carl::Scope &scope) {
        using Status = carl::Scope::ExportStatus;
        if (scope.exportStatus() == Status::Requested) {
            if (!csv_.begin(scope, scope.exportKind())) {
                scope.setExportStatus(Status::Idle);
                return;
            }
            start(Owner::Scope);
            scope.setExportStatus(Status::Sending);
        }
        if (owner_ != Owner::Scope) return;
        if (!csv_.matches(scope)) {
            stop();
            scope.setExportStatus(Status::Idle);
            return;
        }
        // Refill across row boundaries, with at most one FIFO of work per pass.
        for (unsigned sent = 0; sent < 16 && (USART6->ISR & USART_ISR_TXE_TXFNF); ++sent) {
            if (next_ == length_) {
                next_ = 0;
                length_ = csv_.next(scope, scopeLine_);
                if (!length_) {
                    if (USART6->ISR & USART_ISR_TC) {
                        stop();
                        scope.setExportStatus(Status::Done);
                    }
                    return;
                }
            }
            USART6->TDR = uint8_t(scopeLine_[next_++]);
        }
    }

private:
    enum class Owner : uint8_t { None, Meter, Scope };
    void start(Owner owner) {
        if (owner == owner_) return;
        stop();
        // The ZT703S routes USART6 TX on PC6 AF7 to the shared output jack.
        // Use HSI so the baud setting is independent of the CPU profile.
        RCC->CDCCIP2R = (RCC->CDCCIP2R & ~RCC_CDCCIP2R_USART16910SEL) |
                        RCC_CDCCIP2R_USART16910SEL_0 | RCC_CDCCIP2R_USART16910SEL_1;
        RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
        RCC->APB2LPENR |= RCC_APB2LPENR_USART6LPEN;
        RCC->APB2RSTR |= RCC_APB2RSTR_USART6RST;
        RCC->APB2RSTR &= ~RCC_APB2RSTR_USART6RST;
        __DSB();
        constexpr uint32_t Baud = 115200;
        USART6->BRR = (hsiHz + Baud / 2) / Baud;
        USART6->CR1 = USART_CR1_FIFOEN | USART_CR1_UE | USART_CR1_TE;
        gpio(GPIOC, 6, 2, 0, 7);
        owner_ = owner;
    }

    void fill(const char *line) {
        while (next_ < length_ && (USART6->ISR & USART_ISR_TXE_TXFNF))
            USART6->TDR = uint8_t(line[next_++]);
    }

    carl::MeterSerialFeed feed_;
    carl::ScopeCsv csv_;
    carl::Function function_ = carl::Function::Other;
    char meterLine_[carl::MeterSerialFeed::Capacity], scopeLine_[carl::ScopeCsv::Capacity];
    unsigned next_ = 0, length_ = 0;
    Owner owner_ = Owner::None;
};

bool send(uint8_t code) {
    if (!(UART5->ISR & USART_ISR_TC)) return false;
    UART5->ICR = USART_ICR_TCCF;
    UART5->TDR = code;
    UART5->TDR = code;              // FIFO: the chip's key is two copies of the same byte.
    return true;
}

bool panelClockInit() {
#if defined(CARLOSC_STANDALONE)
    // PLL1 and PLL3 share an input. Both plans supply 20 MHz to LTDC.
    const bool crystal = (RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL1;
    const uint32_t inputDivider = crystal ? 5 : 24, Multiplier = crystal ? 40 : 75;
    const uint32_t Source = crystal ? RCC_PLLCKSELR_PLLSRC_HSE : RCC_PLLCKSELR_PLLSRC_HSI;
    const uint32_t Range = crystal ? RCC_PLLCFGR_PLL3RGE_2 : RCC_PLLCFGR_PLL3RGE_1;
#else
    if ((RCC->CR & RCC_CR_PLL3RDY) && (RCC->PLLCFGR & RCC_PLLCFGR_DIVR3EN)) return true;

    // RM0455 §8.4.3 and §8.5.1. The 25 MHz crystal gives a 5 MHz PLL input,
    // a 200 MHz wide-range VCO and a 20 MHz LTDC pixel clock.
    RCC->CR &= ~RCC_CR_PLL3ON;
    unsigned retries = 1000000;
    while ((RCC->CR & RCC_CR_PLL3RDY) && --retries) {}
    if (!retries) return false;

    const auto source = RCC->PLLCKSELR & RCC_PLLCKSELR_PLLSRC;
    constexpr uint32_t OtherPlls = RCC_CR_PLL1ON | RCC_CR_PLL1RDY | RCC_CR_PLL2ON | RCC_CR_PLL2RDY;
    if (source != RCC_PLLCKSELR_PLLSRC_HSE && (RCC->CR & OtherPlls)) return false;
    if (RCC->CR & RCC_CR_HSEBYP) return false;
    RCC->CR |= RCC_CR_HSEON;
    retries = 1000000;
    while (!(RCC->CR & RCC_CR_HSERDY) && --retries) {}
    if (!retries) return false;
    constexpr uint32_t inputDivider = 5, Source = RCC_PLLCKSELR_PLLSRC_HSE, Range = RCC_PLLCFGR_PLL3RGE_2, Multiplier = 40;
#endif
    RCC->PLLCKSELR = (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM3)) |
                    Source | (inputDivider << RCC_PLLCKSELR_DIVM3_Pos);
    constexpr uint32_t Pll3Config = RCC_PLLCFGR_PLL3FRACEN | RCC_PLLCFGR_PLL3VCOSEL | RCC_PLLCFGR_PLL3RGE |
                                    RCC_PLLCFGR_DIVP3EN | RCC_PLLCFGR_DIVQ3EN | RCC_PLLCFGR_DIVR3EN;
    RCC->PLLCFGR = (RCC->PLLCFGR & ~Pll3Config) | Range | RCC_PLLCFGR_DIVR3EN;
    constexpr uint32_t OutputDivider = 10;
    RCC->PLL3DIVR = ((Multiplier - 1) << RCC_PLL3DIVR_N3_Pos) | ((OutputDivider - 1) << RCC_PLL3DIVR_R3_Pos);
    RCC->CR |= RCC_CR_PLL3ON;
    unsigned lockRetries = 1000000;
    while (!(RCC->CR & RCC_CR_PLL3RDY) && --lockRetries) {}
    return lockRetries != 0;
}

uint32_t beginPanelReset() {
    GPIOC->BSRR = Pin(13) << 16;
    gpio(GPIOC, 13, 1);
    return milliseconds;
}

constexpr unsigned PanelResetMs = 50, PanelSettleMs = 10;

void preparePanel() {
    RCC->APB3RSTR |= RCC_APB3RSTR_LTDCRST;
    RCC->APB3RSTR &= ~RCC_APB3RSTR_LTDCRST;
    for (unsigned bit : {3U, 5U, 9U}) gpio(GPIOA, bit, 2, 0, 14);
    gpio(GPIOA, 8, 2, 0, 13);
    for (unsigned bit : {0U, 1U}) gpio(GPIOB, bit, 2, 0, 9);
    for (unsigned bit : {8U, 9U, 10U, 11U, 15U}) gpio(GPIOB, bit, 2, 0, 14);
    gpio(GPIOC, 0, 2, 0, 11);
    gpio(GPIOC, 7, 2, 0, 14);
    for (unsigned bit : {11U, 12U, 13U, 14U, 15U}) gpio(GPIOE, bit, 2, 0, 14);

    constexpr unsigned HBack = 118, VBack = 17;
    LTDC->SSCR = 4U << 16 | 2U;
    LTDC->BPCR = HBack << 16 | VBack;
    LTDC->AWCR = (HBack + carl::Width) << 16 | (VBack + carl::Height);
    LTDC->TWCR = 498U << 16 | 261U;
    LTDC_Layer1->WHPCR = (HBack + carl::Width) << 16 | (HBack + 1);
    LTDC_Layer1->WVPCR = (VBack + carl::Height) << 16 | (VBack + 1);
    LTDC_Layer1->PFCR = 2;           // RGB565.
    LTDC_Layer1->CACR = 255;
    LTDC_Layer1->BFCR = 0x405;
    LTDC_Layer1->CFBAR = reinterpret_cast<uintptr_t>(pixels[front]);
    constexpr unsigned Stride = 2 * carl::Width;
    LTDC_Layer1->CFBLR = Stride << 16 | (Stride + 3);
    LTDC_Layer1->CFBLNR = carl::Height;
    LTDC_Layer1->CR = LTDC_LxCR_LEN;
    LTDC->SRCR = LTDC_SRCR_IMR;
}

void startPanelScanout(unsigned brightness) {
    LTDC->GCR = LTDC_GCR_LTDCEN;
    LTDC->ICR = LTDC_ICR_CRRIF;
    NVIC_ClearPendingIRQ(LTDC_IRQn);
    LTDC->IER = LTDC_IER_RRIE;
    NVIC_SetPriority(LTDC_IRQn, 2);
    NVIC_EnableIRQ(LTDC_IRQn);
    TIM15->CCR1 = brightness * 10;
}

enum class PanelStartup : uint8_t { Inactive, Reset, Settling };
volatile PanelStartup panelStartup;
uint32_t panelStartupAt;
unsigned panelStartupBrightness;

[[maybe_unused]] void servicePanelStartup(uint32_t now) {
    const auto phase = panelStartup;
    if (phase == PanelStartup::Inactive) return;
    const auto elapsed = now - panelStartupAt;
    if (phase == PanelStartup::Reset && elapsed >= PanelResetMs) {
        GPIOC->BSRR = Pin(13);
        panelStartupAt = now;
        panelStartup = PanelStartup::Settling;
    } else if (phase == PanelStartup::Settling && elapsed >= PanelSettleMs) {
        startPanelScanout(panelStartupBrightness);
        panelStartup = PanelStartup::Inactive;
    }
}

void waitForPanelStartup() {
    while (panelStartup != PanelStartup::Inactive) feed(milliseconds);
}

void presentStartupFrame(unsigned next) {
    const unsigned sequence = reloadSequence;
    LTDC_Layer1->CFBAR = reinterpret_cast<uintptr_t>(pixels[next]);
    __DSB();
    LTDC->SRCR = LTDC_SRCR_VBR;
    const auto started = milliseconds;
    while (sequence == reloadSequence && milliseconds - started < PanelSettleMs) feed(milliseconds);
    if (sequence == reloadSequence) LTDC->SRCR = LTDC_SRCR_IMR;
    front = next;
}

bool finishFormatWrite(carl::NorWriteBatch &writer) {
    using State = carl::NorWriteBatch::State;
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        if (writer.state() == State::Failed && !writer.retry()) return false;
        while (writer.state() == State::Writing) {
            const auto now = milliseconds;
            feed(now);
            writer.service(now);
        }
        if (writer.state() == State::Complete) {
            writer.discard();
            return true;
        }
    }
    return false;
}

bool writeFormatFlash(void *context, uint32_t address, const uint8_t *data, unsigned bytes) {
    auto &writer = *static_cast<carl::NorWriteBatch *>(context);
    if (!writer.begin(awgNorBytes)) return false;
    if (writer.write(address, data, bytes) && writer.seal()) return finishFormatWrite(writer);
    writer.discard();
    return false;
}

void showRecovery(const char *title, std::initializer_list<const char *> lines,
                  const char *keys = nullptr, bool warning = false) {
    const unsigned next = front ^ 1u;
    carl::drawStorageRecovery(pixels[next], title, lines.begin(), lines.size(), keys, warning);
    const unsigned sequence = reloadSequence;
    LTDC_Layer1->CFBAR = reinterpret_cast<uintptr_t>(pixels[next]);
    LTDC->SRCR = LTDC_SRCR_VBR;
    const auto started = milliseconds;
    while (sequence == reloadSequence && milliseconds - started < 50) feed(milliseconds);
    front = next;
}

const char *formatDeviceStorage(carl::NorWriteBatch &writer, bool restoreFactoryCapacity) {
    norTransferError = nullptr;
    // Complete any failed batch which still holds the only complete image of a block.
    if (writer.state() == carl::NorWriteBatch::State::Failed && !finishFormatWrite(writer))
        return "PREVIOUS FLASH WRITE COULD NOT FINISH";
    const uint32_t factoryBytes = awgNorBytes == (16u << 20) ? (14u << 20) : awgNorBytes;
    return carl::formatFileStorage(awgNorRead, writeFormatFlash, &writer, awgNorBytes, factoryBytes, restoreFactoryCapacity);
}

#if defined(CARLOSC_RECOVERY_ONLY)
void waitSince(uint32_t start, uint32_t minimumMs) {
    const uint32_t elapsed = milliseconds - start;
    if (elapsed < minimumMs) waitMs(minimumMs - elapsed);
}

void showFlashInfo(const carl::StorageNorProbe &flash, const char *writeIssue) {
    const auto reportedKiB = *reinterpret_cast<const volatile uint16_t *>(FLASHSIZE_BASE);
    char internal[36] = "MCU SIZE REGISTER: ";
    if (reportedKiB && reportedKiB != 0xffff)
        std::strcpy(carl::meterSessionDecimal(internal + std::strlen(internal), reportedKiB), " KIB");
    else std::strcat(internal, "UNAVAILABLE");

    const uint32_t idcode = DBGMCU->IDCODE;
    char mcu[] = "MCU IDCODE: 0X00000000";
    constexpr char Hex[] = "0123456789ABCDEF";
    for (unsigned digit = 0; digit < 8; ++digit)
        mcu[sizeof mcu - 2 - digit] = Hex[(idcode >> (4 * digit)) & 15];

    char external[32] = "EXTERNAL NOR: ";
    if (flash.bytes)
        std::strcpy(carl::meterSessionDecimal(external + std::strlen(external), flash.bytes / 1024), " KIB");
    else std::strcat(external, "UNKNOWN");
    char jedec[] = "NOR JEDEC ID: XX XX XX";
    if (flash.status == carl::StorageNorProbe::Ready || flash.status == carl::StorageNorProbe::Unsupported)
        carl::formatStorageNorId(jedec + sizeof jedec - 9, flash.id);

    showRecovery("FLASH INFO", {mcu, internal, "PROGRAMMABLE EXTENT UNVERIFIED",
                 external, jedec, writeIssue ? writeIssue : "FILE STORAGE FORMATTING AVAILABLE"}, "F4 BACK");
}

[[noreturn]] void runStorageRecovery(uint32_t panelResetAt) {
    waitSince(panelResetAt, PanelResetMs);
    GPIOC->BSRR = Pin(13);
    const auto releasedAt = milliseconds;
    constexpr const char *Starting[]{"DETECTING EXTERNAL FLASH"};
    carl::drawStorageRecovery(pixels[front], "STORAGE RECOVERY", Starting, std::size(Starting));
    preparePanel();
    waitSince(releasedAt, PanelSettleMs);
    startPanelScanout(65);
    const auto flash = probeNor(3000);
    awgNorBytes = flash.bytes;
    char probeNote[32]{};
    const char *const writeIssue = flash.bytes ? carl::settingsNorWriteIssue(settingsNorSfdp, flash.bytes, flash.id)
                                              : flash.notice(probeNote);
    carl::NorWriteBatch::Sector staged[carl::NorWriteBatch::MaximumBlocks];
    carl::NorWriteBatch::Buffers buffers{};
    for (unsigned i = 0; i < buffers.size(); ++i) buffers[i] = &staged[i];
    carl::NorWriteBatch writer(awgNorRead, settingsNorErase, settingsNorProgram, logNorPoll, buffers);

    enum class Page { Home, Info, Confirm, Failed, Complete };
    Page page;
    const auto home = [&] {
        page = Page::Home;
        if (writeIssue) showRecovery("FORMAT UNAVAILABLE", {RecoveryModel, writeIssue}, "F2 FLASH INFO   F4 POWER OFF", true);
        else showRecovery("STORAGE RECOVERY", {RecoveryModel}, "F1 FORMAT   F2 FLASH INFO   F4 POWER OFF");
    };
    home();

    constexpr auto bit = [](Key key) { return 1u << unsigned(key); };
    unsigned observed = readKeyContacts(), stable = observed;
    uint32_t since = milliseconds, formatSince = 0;
    bool holdingFormat = false;
    for (;;) {
        const auto now = milliseconds;
        feed(now);
        const auto pressed = readKeyContacts();
        if (pressed != observed) { observed = pressed; since = now; }
        if (pressed != stable && now - since >= carl::KeyDebounceMs) {
            const unsigned rising = pressed & ~stable;
            stable = pressed;
            if (rising == bit(Key::F4)) {
                if (page == Page::Home || page == Page::Complete) finishShutdown(false);
                home();
            } else if (rising == bit(Key::F2) && page == Page::Home) {
                page = Page::Info;
                showFlashInfo(flash, writeIssue);
            } else if (rising == bit(Key::F1)) {
                if (page == Page::Home && !writeIssue) {
                    page = Page::Confirm;
                    showRecovery("FORMAT FILE STORAGE?", {"ERASES ALL SAVED FILES AND USER CALIBRATION.",
                                                          "KEEPS FACTORY CALIBRATION."},
                                 "HOLD F1 TO FORMAT   F4 CANCEL", true);
                } else if (page == Page::Confirm) {
                    holdingFormat = true;
                    formatSince = now;
                }
            }
        }
        if (pressed != bit(Key::F1)) holdingFormat = false;
        if (holdingFormat && now - formatSince >= 1500) {
            holdingFormat = false;
            showRecovery("FORMATTING STORAGE", {"CREATING A NEW FAT VOLUME", "KEEP THE METER POWERED ON."});
            const auto *error = formatDeviceStorage(writer, true);
            if (error) {
                page = Page::Failed;
                showRecovery("FORMAT FAILED", {error}, "F4 BACK", true);
            } else {
                page = Page::Complete;
                showRecovery("FORMAT COMPLETE", {"POWER OFF, THEN HOLD F1 AT STARTUP.",
                                                 ReinstallPackage, "INTO THE UPDATER'S FIRMWARE FOLDER."}, "F4 POWER OFF");
            }
        }
        __WFI();
    }
}
#endif

[[noreturn]] void formatFromFiles(carl::NorWriteBatch &writer) {
    showRecovery("FORMATTING STORAGE", {"CREATING A NEW FAT VOLUME.", "KEEP THE METER POWERED ON."});
    const auto *error = formatDeviceStorage(writer, false);
    if (error) showRecovery("FORMAT FAILED", {error, "RESTART TO CHECK FILE STORAGE."}, "F4 RESTART", true);
    else showRecovery("FORMAT COMPLETE", {"THE FILE VOLUME IS READY.", "RESTART TO USE FILE STORAGE."}, "F4 RESTART");

    // No filesystem client may keep using its old directory or allocation state.
    constexpr unsigned Restart = 1u << unsigned(Key::F4);
    bool down = readKeyContacts() & Restart, armed = false;
    auto changed = milliseconds;
    for (;;) {
        const auto now = milliseconds;
        feed(now);
        const bool pressed = readKeyContacts() & Restart;
        if (pressed != down) {
            down = pressed;
            changed = now;
        }
        if (now - changed >= carl::KeyDebounceMs) {
            if (!down) armed = true;
            else if (armed && readKeyContacts() == Restart) finishShutdown(true);
        }
        __WFI();
    }
}

}

extern "C" void SysTick_Handler() {
#if defined(CARLOSC_DYNAMIC_CLOCK)
    if (restoreSysTickPeriod) {
        SysTick->LOAD = coreHz / MillisecondTick - 1;
        SysTick->VAL = 0;
        restoreSysTickPeriod = false;
    }
#endif
    const auto now = ++milliseconds;
    if (!now) ++millisecondEpoch;
#if !defined(CARLOSC_RECOVERY_ONLY)
    servicePanelStartup(now);
#endif
    if (!keyContactsReady) return;
    const unsigned down = readKeyContacts();
    unsigned changed = down ^ keyContactMask;
    if (!changed) return;
    const uint32_t us = TIM5->CNT;
    do {
        const unsigned i = __builtin_ctz(changed);
        keyEdgeMs[i] = now;
        keyEdgeUs[i] = us;
        changed &= changed - 1;
    } while (changed);
    keyContactMask = down;
    ++keyContactRevision;
}
extern "C" void TIM2_IRQHandler() {
    const uint32_t status = TIM2->SR;
    if (status & TIM_SR_CC1IF) {
        const uint32_t stamp = TIM2->CCR1; // Reading the capture clears CC1IF.
        const auto head = edgeHead;
        const auto next = (head + 1) % EdgeQueueSize;
        if (((status | TIM2->SR) & TIM_SR_CC1OF) || next == edgeTail ||
            (edgeSeen && stamp - lastEdgeStamp < edgeMinTicks)) {
            TIM2->DIER = 0;
            TIM2->SR = ~TIM_SR_CC1OF;
            edgeFallback = true;
        } else {
            lastEdgeStamp = stamp;
            edgeSeen = true;
            edgeStamps[head] = stamp;
            __DMB();
            edgeHead = next;
        }
    }
    __DSB();
}
extern "C" void TIM4_IRQHandler() {
    if (TIM4->SR & TIM_SR_UIF) {
        ++counterWraps;
        TIM4->SR = ~TIM_SR_UIF;
    }
    __DSB();
}
extern "C" void LTDC_IRQHandler() {
    if (LTDC->ISR & LTDC_ISR_RRIF) {
        LTDC->ICR = LTDC_ICR_CRRIF;
        reloadAt = milliseconds;
        reloadUs = TIM5->CNT;
        ++reloadSequence;
    }
    __DSB();
}
extern "C" void DMA1_Stream0_IRQHandler() {
#if defined(CARLOSC_RECOVERY_ONLY)
    // Recovery never starts acquisition. Keep the vector without retaining the scope DMA buffer.
    NVIC_DisableIRQ(DMA1_Stream0_IRQn);
#else
    const auto flags = DMA1->LISR & ScopeDmaFlags;
    DMA1->LIFCR = flags;
    if (flags & ScopeDmaErrors) {
        TIM1->DIER = 0;
        scopeDmaError = flags;
    } else if (flags & DMA_LISR_TCIF0) {
        const uint32_t completed = scopeDmaSequence + 1;
        const uint32_t now = DWT->CYCCNT;
        const auto active = DMA1_Stream0->CR & DMA_SxCR_CT;
        // The hardware switches targets at completion. An unexpected target or a
        // missed interrupt deadline makes the sequence unusable for triggering.
        if (bool(active) != bool(completed & 1) || now - scopeDmaLastCycle >= scopeDmaCycleLimit) {
            TIM1->DIER = 0;
            scopeDmaError = ScopeDmaMissedTarget;
            __DSB();
            return;
        }
        scopeDmaLastCycle = now;
        const auto slots = scopeDmaSlots;
        const auto next = reinterpret_cast<uintptr_t>(scopeSamples + DmaQueue::slot(completed + 2, slots) * scopeDmaStride);
        if (active) DMA1_Stream0->M0AR = next;
        else DMA1_Stream0->M1AR = next;
        if ((DMA1_Stream0->CR & DMA_SxCR_CT) != active) {
            TIM1->DIER = 0;
            scopeDmaError = ScopeDmaMissedTarget;
            __DSB();
            return;
        }
        const auto slot = DmaQueue::slot(completed, slots);
        scopeDmaDoneMs[slot] = milliseconds;
        scopeDmaDoneUs[slot] = TIM5->CNT;
        __DMB();
        scopeDmaSequence = completed;
        ++carlosc_timing.dmaBlocks;
    }
#endif
    __DSB();
}
extern "C" void DMA2_Stream0_IRQHandler() {
    // The capture service checks every lane and clears the flags after it stops TIM3.
    NVIC_DisableIRQ(DMA2_Stream0_IRQn);
#if defined(CARLOSC_SCOPE_BURST)
    burstWakeAt = milliseconds;
    burstWakeUs = TIM5->CNT;
    burstWake = true;
#endif
    __DSB();
}
extern "C" void UART5_IRQHandler() {
    if (UART5->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        UART5->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        UART5->RQR = USART_RQR_RXFRQ;
        rxError = true;
        return;
    }
    const uint32_t arrivedAt = milliseconds;
    const uint32_t arrivedUs = TIM5->CNT;
    while (UART5->ISR & USART_ISR_RXNE_RXFNE) {
        const uint8_t byte = UART5->RDR;
        const uint8_t next = (rxHead + 1) & 127;
        if (next == rxTail) rxError = true;
        else { rx[rxHead] = {byte, arrivedAt, arrivedUs}; __DMB(); rxHead = next; }
    }
}

#if defined(CARLOSC_USB_BENCH)
extern "C" uint32_t HAL_GetTick() { return milliseconds; }
extern "C" void HAL_Delay(uint32_t delay) { waitMs(delay); }
extern "C" uint32_t HAL_RCC_GetHCLKFreq() { return coreHz; }
#endif

// Keep instrument render caches out of the early board setup frame.
[[noreturn]] static __attribute__((noinline, unused)) void runInstrument(bool showFps, uint32_t panelResetAt);

extern "C" [[noreturn]] void application() {
    using Boot = carl::BootTiming;
    auto &report = carl::carlosc_reset_report;
    using Stage = carl::BootStage;
    using Issue = carl::ResetIssue;
    report.stage = Stage::CoreClock;
    watchdog();
#if defined(CARLOSC_CLOCK_BENCH)
    bootClockArrows = readBootClockArrows();
#endif
    if (!clockInit()) carl::resetAfterIssue(Issue::CoreClock);
    carlosc_timing.coreHz = coreHz;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xc5acce55;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __enable_irq();
    carlosc_boot_timing.mark(Boot::Clocks, milliseconds);
    report.stage = Stage::Board;
    configureBoard();
#if defined(CARLOSC_CLOCK_BENCH)
    constexpr bool showFps = true;
#else
    [[maybe_unused]] const bool showFps = readKeyContacts() & (1u << unsigned(Key::Menu));
#endif
    const auto panelResetAt = beginPanelReset();
    report.stage = Stage::PanelClock;
    if (!panelClockInit()) carl::resetAfterIssue(Issue::PanelClock);
#if defined(CARLOSC_RECOVERY_ONLY)
    runStorageRecovery(panelResetAt);
#else
    runInstrument(showFps, panelResetAt);
#endif
}

[[noreturn]] static void runInstrument(bool showFps, uint32_t panelResetAt) {
    using Boot = carl::BootTiming;
    using Stage = carl::BootStage;
    using Issue = carl::ResetIssue;
    auto &report = carl::carlosc_reset_report;
    report.stage = Stage::Storage;
    carlosc_boot_timing.mark(Boot::Start, milliseconds);
    RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN;
    __DSB();
    carl::PreferenceJournal preferences(readPreference, writePreference);
    carl::Preferences saved;
    const bool restored = preferences.load(saved);
    carl::drawStartupSplash(pixels[front]); // Startup cleared the framebuffer to black.
    preparePanel();
    panelStartupAt = panelResetAt;
    panelStartupBrightness = saved.power.brightness;
    __DMB();
    panelStartup = PanelStartup::Reset; // SysTick advances the LCD while the boot reads run.

    // Receive meter packets while the independent flash bus loads settings and calibration.
    report.stage = Stage::Meter;
    uartInit();
    latch(0x3200);
    carlosc_boot_timing.mark(Boot::MeterPower, milliseconds);
    report.stage = Stage::Storage;
    auto &meter = *new (meterStorage) carl::Meter();
#if defined(CARLOSC_DYNAMIC_CLOCK)
    meter.setPowerSaverAvailable(carlosc_timing.clockBoot == carl::ClockBoot::Standalone);
#else
    meter.setPowerSaverAvailable(false);
#endif
    auto &firTrainer = *new (firTrainerStorage) carl::InterleaveTrainer;
    auto &scopeStorage = *new (scopeStorageBuffer) carl::Scope::Storage(scopeRecord, scopeReference, scopeHistory, firTrainer);
    const bool fastScopeClock = coreHz == RecoveryCoreHz || coreHz == Bench280Hz || coreHz == Bench360Hz;
#if defined(CARLOSC_SCOPE_BURST)
    const bool burstClock = fastScopeClock && apb1TimerHz() == coreHz && apb2TimerHz() == coreHz;
#if defined(CARLOSC_FAST_ADC_280)
    constexpr bool fastAdc280 = true;
#else
    constexpr bool fastAdc280 = false;
#endif
    auto &scope = *new (scopeState) carl::Scope(scopeStorage, fastScopeClock, true, burstClock, SplitBurst, coreHz, fastAdc280);
#else
    auto &scope = *new (scopeState) carl::Scope(scopeStorage, fastScopeClock, true, false);
#endif
    scope.allowSerialExport(true);
    auto &generator = *new (generatorStorage) carl::Generator(apb1TimerHz());
    scope.setSweepLimit(generator.sweepMaximumMilliHz());
    generator.trackHardwareOutput();
    auto &awg = *new (awgStorage) carl::AwgStorage(awgNorRead, awgNorCapacity);
    carl::NorPreferences durable(awgNorRead, settingsNorErase, settingsNorProgram, settingsNorPoll);
    uint32_t addresses[2];
    carl::Preferences diskSettings;
    auto bootNor = probeNor(0);
    if (!bootNor.bytes) {
        const unsigned next = front ^ 1u;
        carl::drawFlashDetection(pixels[next]);
        waitForPanelStartup();
        presentStartupFrame(next);
        bootNor = probeNor(3000);
    }
    const char *const bootSpiError = bootNor.status == carl::StorageNorProbe::StatusTimeout ||
                                     bootNor.status == carl::StorageNorProbe::IdTimeout ? norTransferError : nullptr;
    awgNorBytes = bootNor.bytes;
    useBootNorCapacity = true;
    awg.beginStartupReads();
    const bool haveSlots = awg.preferenceSlots(addresses);
    carlosc_boot_timing.mark(Boot::Mounted, milliseconds);
    auto *norWriteIssue = carl::settingsNorWriteIssue(settingsNorSfdp, awgNorBytes, bootNor.id);
    for (unsigned delay : {5u, 20u}) {
        if (!norWriteIssue || !awgNorBytes) break;
        waitMs(delay);
        norWriteIssue = carl::settingsNorWriteIssue(settingsNorSfdp, awgNorBytes, bootNor.id);
    }
    const bool writableNor = !norWriteIssue;
    char screenshotStorageIssue[48] = "SCREENSHOT: FLASH NOT DETECTED";
    if (norWriteIssue && awgNorBytes) {
        std::strcpy(screenshotStorageIssue, "FLASH ");
        std::strcpy(carl::formatStorageNorId(screenshotStorageIssue + 6, bootNor.id), ": ");
        std::strcat(screenshotStorageIssue, norWriteIssue);
    }
    const bool fromDisk = haveSlots && durable.load(addresses, diskSettings, writableNor);
    auto &diskCodecWorkspace = *new (diskCodecStorage) carl::ZlibWorkspace;
    const auto norBuffers = diskCodecWorkspace.norBuffers();
    auto &logWriter = *new (logWriterStorage) carl::NorWriteBatch(awgNorRead, settingsNorErase, settingsNorWrite, logNorPoll, norBuffers);
    diskCodecWorkspace.shareNorBuffers(logWriter);
    auto &meterLog = *new (meterLogStorage) carl::MeterLog(awg, logWriter, diskCsvBuffer);
    auto &logView = *new (meterLogViewStorage) carl::MeterLogView{};
    logView.allowDelete(writableNor);
    scope.allowCaptureDelete(writableNor);
    meter.attachLogView(logView);
    const bool fromProfile = !fromDisk && awg.loadPreferences(diskSettings);
    if (fromDisk || fromProfile) {
        if (restored) {
            // With a read-only RTC journal, only the automatic flash slots can record recent adjustments.
            if (fromDisk && !preferences.writable()) {
                saved.power.batteryGainPermille = diskSettings.power.batteryGainPermille;
                saved.power.batteryOffsetMv = diskSettings.power.batteryOffsetMv;
                saved.power.batteryPercent = diskSettings.power.batteryPercent;
                saved.power.batteryColorByPercent = diskSettings.power.batteryColorByPercent;
                saved.power.lowBatteryMode = diskSettings.power.lowBatteryMode;
                saved.power.powerSaver = diskSettings.power.powerSaver;
                saved.power.alternatingRows = diskSettings.power.alternatingRows;
                saved.power.scopeStatusTint = diskSettings.power.scopeStatusTint;
                saved.power.sleepDelay = diskSettings.power.sleepDelay;
                saved.meter.probeZero = diskSettings.meter.probeZero;
            }
            saved.power.compatibleUsbIdentity = diskSettings.power.compatibleUsbIdentity;
            if (!preferences.writable())
                saved.power.usbController = diskSettings.power.usbController;
            saved.power.fkeyHold = diskSettings.power.fkeyHold;
            auto &limits = saved.power.batteryLimits;
            if (limits.warning && diskSettings.power.batteryLimits.warning)
                limits.warning = diskSettings.power.batteryLimits.warning;
            limits.lowOff = diskSettings.power.batteryLimits.lowOff;
            // Explicit theme choices are retained by the disk profile.
            if (diskSettings.meter.uiColors.extended()) saved.meter.uiColors = diskSettings.meter.uiColors;
            saved.meter.hybrid = diskSettings.meter.hybrid;
            saved.meter.appearance = diskSettings.meter.appearance;
            saved.holdTiming = diskSettings.holdTiming;
            saved.meter.typeK = diskSettings.meter.typeK;
            saved.meter.manualJunctionDeciC = diskSettings.meter.manualJunctionDeciC;
            saved.meter.largeReadout = diskSettings.meter.largeReadout;
            saved.meter.favorites = diskSettings.meter.favorites;
            saved.meter.cycles = diskSettings.meter.cycles;
            saved.meterSelection = diskSettings.meterSelection;
            saved.scope = diskSettings.scope;
            saved.generator = diskSettings.generator;
            saved.rotations = diskSettings.rotations;
            saved.impedanceReferences = diskSettings.impedanceReferences;
        }
        else saved = diskSettings;
    }
    carl::Preferences lastSession;
    carl::SessionOptions lastSessionOptions;
    auto lastScreen = carl::InstrumentScreen::Meter;
    const bool haveLastSession = awg.loadLastSession(lastSession, lastSessionOptions, lastScreen);
    using Session = carl::SessionOptions;
    if (haveLastSession) {
        meter.restoreSessionOptions(lastSessionOptions);
        if (!fromDisk && !fromProfile) {
            saved.meter.typeK = lastSession.meter.typeK;
            saved.impedanceReferences = lastSession.impedanceReferences;
        }
        if (lastSessionOptions.saves(Session::Meter)) {
            const auto colors = saved.meter.uiColors;
            const auto probeZero = saved.meter.probeZero;
            const auto typeK = saved.meter.typeK;
            saved.meter = lastSession.meter;
            saved.meter.uiColors = colors;
            saved.meter.typeK = typeK;
            if (restored && preferences.writable()) saved.meter.probeZero = probeZero;
            saved.meterSelection = lastSession.meterSelection;
            saved.holdTiming = lastSession.holdTiming;
            saved.log = lastSession.log;
        }
        if (lastSessionOptions.saves(Session::Scope)) {
            saved.scope = lastSession.scope;
            saved.waveformAa = lastSession.waveformAa;
            saved.traceStyle = lastSession.traceStyle;
            saved.interpolation = lastSession.interpolation;
            saved.measureWindow = lastSession.measureWindow;
        }
        if (lastSessionOptions.saves(Session::Generator)) saved.generator = lastSession.generator;
    }
    if (restored || fromDisk || fromProfile || haveLastSession) {
        meter.restoreDisplayPreferences(saved.power);
        meter.restoreUiPreferences(saved.meter);
        meter.restoreHoldTiming(saved.holdTiming);
        meter.restoreLogSettings(saved.log);
        meter.restoreRotations(saved.rotations);
        meter.restoreSelection(saved.meterSelection, milliseconds);
        scope.restoreDisplayPreferences(saved.waveformAa, carl::Scope::TraceStyle(saved.traceStyle),
                                        saved.interpolation, saved.measureWindow);
        scope.restoreAcquisitionPreferences(saved.scope);
        scope.restoreImpedanceReferenceProfiles(saved.impedanceReferences);
        generator.restorePreferences(saved.generator);
        if (!restored) preferences.save(saved);
    }
    carlosc_boot_timing.mark(Boot::Settings, milliseconds);
    GeneratorOutput output;
    JackSerialOutput serialOutput;
    carl::ScopeDiskExport diskExport(diskCsvBuffer, captureGzipInput, diskCodecWorkspace);
    using Export = carl::Scope::ExportStatus;
    ScopeCapture capture(scope.factoryPolicy());
    capture.loadPwmProfile(awg);
    scope.bindAnalogCalibration(capture.calibration(), capture.pwmProfile());
    if (!capture.pwmProfile().enabled()) {
        carl::ScopeZeroProfile zero;
        if (awg.loadZeroProfile(capture.calibration(), zero)) scope.restoreZeroProfile(zero);
    }
    carl::ScopeGainProfile gainProfile;
    if (awg.loadGainProfile(capture.calibration(), gainProfile)) scope.restoreGainProfile(gainProfile);
    awg.endStartupReads();
    useBootNorCapacity = false;
    if (haveLastSession && lastSessionOptions.saves(Session::Mode)) carl::selectInstrument(lastScreen, scope, generator);
    meter.setActive(!scope.active() && !generator.active());
    ScopeCounter counter;
    InternalAdc internalAdc;
    carl::PacketStream stream;
    carl::MeterLinkWatchdog meterLink;
    carlosc_boot_timing.mark(Boot::Data, milliseconds);
#if defined(CARLOSC_USB_DEBUG)
    meter.allowUsbDebugSetup();
#elif defined(CARLOSC_USB_BENCH)
    meter.allowUsbControllerSetup();
#endif
    report.stage = Stage::Display;
    carl::StartupNotice startup;
    if (report.unconfirmed) {
        switch (report.issue) {
        case Issue::CoreClock: startup.reset = "CORE CLOCK FAILED TO START."; break;
        case Issue::PanelClock: startup.reset = "DISPLAY CLOCK FAILED TO START."; break;
        case Issue::Exception: startup.reset = "CARLOSC RESTARTED AFTER A CRASH."; break;
        case Issue::Watchdog: startup.reset = "THE WATCHDOG RESTARTED THE METER."; break;
        default: break;
        }
    }
    char storageMessage[32];
    startup.storage = bootSpiError ? bootSpiError : bootNor.notice(storageMessage);
    const unsigned firstFrame = front ^ 1u;
    carl::Display display;
    display.update(pixels[firstFrame], firstFrame, meter, scope, milliseconds, &generator, nullptr,
                   carl::PowerWarning::None, {}, nullptr, 0, startup);
    if (showFps) carl::drawLcdFps(pixels[firstFrame], -1, coreHz / 1000000);
    carlosc_boot_timing.mark(Boot::View, milliseconds);
    waitForPanelStartup();
    presentStartupFrame(firstFrame);
    TIM15->CCR1 = meter.powerSettings().brightness * 10;
    carlosc_boot_timing.mark(Boot::Display, milliseconds);
    carlosc_boot_timing.mark(Boot::Frame, milliseconds);
    RCC->AHB2ENR |= RCC_AHB2ENR_AHBSRAM1EN | RCC_AHB2ENR_AHBSRAM2EN;
    __DSB();
#if defined(CARLOSC_SCOPE_BURST)
    static_assert(sizeof burstSamples == carl::ScreenSnapshot::HeadBytes);
#if defined(CARLOSC_USB_BENCH)
    auto *const snapshotTail = screenTail;
#else
    auto *const snapshotTail = reinterpret_cast<uint8_t *>(burstSamplesAxi + SplitLaneWords);
#endif
    carl::ScreenSnapshot screen{reinterpret_cast<uint8_t *>(burstSamples), snapshotTail};
#if !defined(CARLOSC_USB_BENCH)
    screen.stopSplitBurst = [](void *context) { static_cast<ScopeCapture *>(context)->pauseSplitBurst(); };
#endif
    screen.stopBurst = [](void *context) { static_cast<ScopeCapture *>(context)->pauseBurst(); };
    screen.captureContext = &capture;
#else
    carl::ScreenSnapshot screen{screenHead, screenTail};
#endif
    carl::ScreenshotSave screenshotSave(screen, diskCsvBuffer);
    auto &screenshotViewer = *new (screenshotViewerStorage) carl::ScreenshotViewer(screen, diskCodecWorkspace);
#if defined(CARLOSC_USB_BENCH)
    const bool recoveryInstalled = recoveryLoaderPresent();
    auto &wave = *new (waveStorage) carl::RawScopeRecord;
    capture.setRemoteSnapshot(wave);
    auto &scpi = *new (scpiStorage) carl::ScpiInstrument(generator, &meter, &scope, &wave, &screen);
    scpi.setTiming(carlosc_timing, milliseconds, carlosc_key_frames);
    scpi.setStackWatermark({&_bssEnd, &_stack});
    scpi.setBootTiming(carlosc_boot_timing);
    carl::StallHistory stalls;
    scpi.setStallHistory(stalls);
    scpi.setCalibration(capture.calibration(), &capture.pwmProfile());
    scpi.setScopeDiskExport(diskExport);
#if !defined(CARLOSC_USB_DEBUG)
    scpi.setUartPages(usbUartPages);
#endif
    scpi.setRecoveryStorage(awg);
    using UsbMode = carl::PowerSettings::UsbController;
#if defined(CARLOSC_USB_DEBUG)
    auto usbSettings = meter.powerSettings();
    usbSettings.usbController = UsbMode::Disabled;
    meter.restoreDisplayPreferences(usbSettings);
    auto &usbTransport = *new (usbStorage) carl::usb::Transport(scpi, &debugSession);
#else
    auto &usbTransport = *new (usbStorage) carl::usb::Transport(scpi);
#endif
    auto usbMode = meter.powerSettings().usbController;
    carl::UsbAutoController usbAuto;
    carl::UsbFrameActivity usbFrames;
    bool usbAttempted = false, usbPreparing = false, usbWaiting = false, usbReady = false;
    bool usbRetry = false, busActive = false;
    uint32_t usbPreparedAt = 0, usbFailedAt = 0;
    const auto prepareUsb = [&] {
        usbAttempted = usbPreparing = true;
        carl::usb::beginPrepare();
    };
    const auto stopUsb = [&] {
        carl::usb::powerDown();
        usbTransport.reset();
        usbAttempted = usbPreparing = usbWaiting = usbReady = false;
    };
    if (usbMode == UsbMode::Disabled) carl::usb::powerDown();
    else prepareUsb();
    usbAuto.start(milliseconds, true);
    auto lastCycleCount = DWT->CYCCNT;
    carlosc_timing.elapsedCycles = lastCycleCount;
    uint32_t stallSampleAt = milliseconds - 1;
#endif
    uint32_t swapAt = 0, swapUs = 0, swapSequence = reloadSequence;
    uint32_t keySampleAt = milliseconds - 1;
    uint32_t diskServiceAt = keySampleAt, shutdownAt = 0;
    bool shutdown = false, shutdownStarted = false;
    enum class SessionSave { Idle, Pending, Writing, Done, Failed };
    auto sessionSave = SessionSave::Idle;
    carl::SessionOptions shutdownSessionOptions;
    auto shutdownScreen = carl::InstrumentScreen::Meter;
    carl::Preferences shutdownPreferences;
    TimingEvent meterPacket;
    uint32_t meterPacketUs = 0, meterPacketSequence = 0;
    carl::MeterRangeTiming meterRangeTiming;
    KeyTiming keyTiming;
    KeySnapshot contacts;
    carl::IdlePower power;
    power.activity(milliseconds);
    carl::MeterActivity meterActivity;
    bool meterWakePending = false;
    uint32_t nextPreferenceWrite = milliseconds;
    uint32_t settingsResetRevision = meter.settingsResetRevision();
    bool restartAfterReset = false;
    bool rtcSaved = false;
    const bool automaticSlotsWritable = durable.writable();
    carl::Preferences currentPreferences;
    uint32_t previousTriggerEvents = scope.triggerEvents();
    carl::BatteryShutdownPolicy batteryShutdown;
    carl::LowBatteryMode lowBatteryMode;
    carl::HighVoltageWarning highVoltage;
    auto powerWarning = carl::PowerWarning::None;
    // At this point startup has released the FAT volume and the first frame is visible to LTDC.
    bool crashWriting = writableNor && report.issue != Issue::None && report.logOffset != carl::CrashLogSaved &&
                        stageCrashReport(awg, logWriter);
    bool crashRetried = false;
    uint32_t crashRetryAt = 0;
    report.stage = Stage::Running;
    PresentedFrame submitted;
    bool pendingSwap = false;
    uint32_t lastRefreshAt = keySampleAt;
    uint32_t fpsSince = milliseconds, fpsBaseline = carlosc_timing.latchedFrames;
    int lcdFps = -1, visibleFps = -1;
    unsigned visibleClockMHz = coreHz / 1000000;
    for (;;) {
        uint32_t now = milliseconds;
        feed(now);
#if defined(CARLOSC_USB_BENCH)
        const uint32_t passStart = now;
#endif
        const auto meterVisible = [&] {
            return !startup && !scope.active() && !generator.active() && !meter.rotationMenu() && !meter.info() &&
                   !meter.held() && !power.dark() && !keyTiming.powerHoldStep && !keyTiming.holdPrompt;
        };
        if (!meterVisible()) meterPacket = {};
        const auto trackAutoRange = [&] {
            return meterVisible() && !meter.relative() && !meter.changing() && meter.live(now);
        };
        const auto meterCanWake = [&] {
            return meter.powerSettings().meterWake() && !scope.active() && !generator.active() && !meter.changing() &&
                   !meter.held() && !meter.relative() && meter.holdPhase() == carl::MeterHoldPhase::Idle;
        };
        const auto serviceMeterInput = [&] {
            if (rxError) {
                __disable_irq();
                rxTail = rxHead;
                rxError = false;
                __enable_irq();
                stream.reset();
                meter.interruptInput();
                meterActivity.reset();
                meterPacket = {};
                meterRangeTiming.reset();
                serialOutput.discard();
            }
            if (!trackAutoRange()) meterRangeTiming.reset();
            while (rxTail != rxHead) {
                __DMB();
                const auto byte = rx[rxTail];
                rxTail = (rxTail + 1) & 127;
                carl::Reading value;
                if (stream.push(byte.value, value)) {
                    now = milliseconds;
                    if (!carlosc_timing.meterPackets) carlosc_boot_timing.mark(Boot::MeterPacket, byte.arrivedAt);
                    meterLink.packet(byte.arrivedAt);
                    const bool visible = meterVisible();
                    const auto before = visible ? meter.display(now) : carl::Reading{};
                    meter.receive(value, byte.arrivedAt, byte.arrivedUs);
                    if (((!scope.active() && !generator.active()) || carl::sharedSetupVisible(meter, scope, &generator)) && meterLog.active())
                        meterLog.observe(meter.sessionReading(), byte.arrivedAt);
#if defined(CARLOSC_USB_BENCH)
                    scpi.observeMeterPacket(byte.arrivedAt, stream.frame());
#endif
                    if (meterCanWake() && value.function == meter.selected()) meterWakePending |= meterActivity.observe(value);
                    else meterActivity.reset();
                    if (!meter.changing() && value.function == meter.selected())
                        serialOutput.observe(value, byte.arrivedAt);
                    if (visible) {
                        const auto after = meter.display(now);
                        if (trackAutoRange() && meterRangeTiming.observe(after, byte.arrivedAt))
                            ++carlosc_timing.meterAutoRangeChanges;
                        if (!after.chipHold && after.state != carl::ReadingState::Waiting &&
                            (carl::meterDigitsChanged(before, after) || after.unit != before.unit ||
                             after.frequency != before.frequency)) {
                            meterPacket = {byte.arrivedAt, true};
                            meterPacketUs = byte.arrivedUs;
                            meterPacketSequence = meter.displayedSequence();
                        }
                    }
                    ++carlosc_timing.meterPackets;
                } else if (stream.rejected()) {
                    meter.interruptInput();
                    meterActivity.reset();
                    meterPacket = {};
                    meterRangeTiming.reset();
                }
            }
        };
        if (rxError || rxTail != rxHead) serviceMeterInput();
        else if (!trackAutoRange()) meterRangeTiming.reset();
        now = milliseconds;
        if (keySampleAt != now) {
            sampleKeyContacts(contacts);
            now = contacts.now;
            // A long pause in the main loop means there are no samples for that interval.
            if (now - keySampleAt > 1000) internalAdc.invalidateBattery();
            keySampleAt = now;
            internalAdc.setBatteryTrim(meter.powerSettings());
            const bool wasVisible = highVoltage.visible();
            const auto &limits = meter.powerSettings().batteryLimits;
            const auto &gauge = internalAdc.gauge();
            highVoltage.poll(limits.highMv(), gauge.trimmedMv(),
                             contacts.down & (1u << unsigned(Key::Hold)), now);
            const auto cutoff = batteryShutdown.poll(limits, gauge.shutdownMv(), gauge.state().external, now);
            const bool batteryNotice = cutoff.warning != carl::PowerWarning::None;
            const bool voltageModal = wasVisible || highVoltage.visible();
            if (cutoff.powerOff) shutdown = true;
            if (wasVisible != highVoltage.visible() || (batteryNotice && powerWarning != cutoff.warning)) {
                power.activity(now);
                keyTiming.prioritizeFrame = true;
            }
#if defined(CARLOSC_USB_BENCH)
            const auto cycleCount = DWT->CYCCNT;
            carlosc_timing.elapsedCycles += uint32_t(cycleCount - lastCycleCount);
            lastCycleCount = cycleCount;
            if (!restartAfterReset && keys(meter, scope, generator, screenshotViewer, contacts, keyTiming, power, shutdown, startup, voltageModal,
                     scpi.sampleKey(now), scpi.remote())) scpi.restoreLocalControl();
#else
            if (!restartAfterReset) keys(meter, scope, generator, screenshotViewer, contacts, keyTiming, power, shutdown, startup, voltageModal);
#endif

            const bool meterActive = (!scope.active() && !generator.active()) || carl::sharedSetupVisible(meter, scope, &generator);
            using LogEnd = carl::MeterSession::End;
            if (!shutdown && !meterActive) meterLog.stop(now, LogEnd::ModeChange);
            if (meter.takeLogAction() && meterActive && !shutdown) {
                if (meterLog.active()) meterLog.stop(now, LogEnd::Manual);
                else meterLog.start(meter, now, writableNor && powerWarning == carl::PowerWarning::None);
            }
            const bool canWake = meterCanWake() && meter.live(now);
            if (!canWake) meterActivity.reset();
            const auto triggerEvents = scope.triggerEvents();
            if ((canWake && meterWakePending) || (scope.active() && !generator.active() && meter.powerSettings().scopeWake() &&
                                                  triggerEvents != previousTriggerEvents)) power.activity(now);
            meterWakePending = false;
            previousTriggerEvents = triggerEvents;
            const auto exportStatus = scope.exportStatus();
            const bool diskMaintenance = awg.deleteState() == carl::AwgStorage::DeleteState::Busy ||
                                         awg.creatingAwgDirectory();
            bool inhibitPowerOff = bool(startup) || meterLog.active() || diskExport.active() || screenshotSave.active() || diskMaintenance ||
                                   awg.savingCalibration() ||
                generator.enabled() || scope.sweepRunning() ||
                scope.captureBrowser().state() == carl::CaptureBrowser::State::Clearing ||
                scope.autoSetup() == carl::Scope::AutoSetup::Searching || (meterActive && meter.serialOutput()) ||
                exportStatus == Export::Requested || exportStatus == Export::Sending;
            bool remoteDisplay = false;
#if defined(CARLOSC_USB_BENCH)
            remoteDisplay = scpi.remote();
            inhibitPowerOff |= usbReady && (carl::usb::connected() || scpi.meterSessionRunning() || remoteDisplay);
#endif
            const auto &powerSettings = meter.powerSettings();
            const bool wasSavingPower = lowBatteryMode.active();
            lowBatteryMode.poll(powerSettings.lowBatteryMode, gauge.state(), now);
            if (wasSavingPower != lowBatteryMode.active()) {
                keyTiming.prioritizeFrame = true;
            }
            if (meter.takeIdlePowerChange()) power.activity(now);
            currentPreferences = {powerSettings, scope.traceInterpolation(), uint8_t(scope.traceStyle()),
                                  scope.waveformAa(), scope.measurementViewport(), meter.logSettings(),
                                  meter.uiPreferences(), meter.holdTiming(), meter.selectionPreference(),
                                  scope.acquisitionPreferences(), generator.preferences(), meter.rotations(),
                                  scope.impedanceReferenceProfiles()};
            if (settingsResetRevision != meter.settingsResetRevision()) {
                settingsResetRevision = meter.settingsResetRevision();
                nextPreferenceWrite = now;
                restartAfterReset = true;
                shutdown = true;
            }
            if (restartAfterReset) {
                // A packet from the pre-reset function can arrive during the save.
                currentPreferences.meterSelection = {};
            }
            if (int32_t(now - nextPreferenceWrite) >= 0) {
                rtcSaved = preferences.save(currentPreferences);
                if (!rtcSaved) nextPreferenceWrite = now + 1000;
            }
            const auto idle = power.poll(meter.displayPowerSettings(), now, inhibitPowerOff || batteryNotice || highVoltage.visible(),
                                         batteryNotice || remoteDisplay || highVoltage.visible());
            const bool criticalNotice = batteryNotice || highVoltage.visible();
            const unsigned requestedBrightness = !criticalNotice && !idle.warning && meter.dimTest(now) ?
                meter.displayPowerSettings().dimmedBrightness() : idle.brightness;
            const unsigned brightness = (criticalNotice ? requestedBrightness : lowBatteryMode.brightness(requestedBrightness)) * 10;
            if (TIM15->CCR1 != brightness) TIM15->CCR1 = brightness;
            powerWarning = batteryNotice ? cutoff.warning : idle.warning ? carl::PowerWarning::Idle : carl::PowerWarning::None;
            const auto sessionOptions = meter.sessionOptions();
            const bool saveSession = writableNor && !batteryNotice &&
                (sessionOptions.any() || sessionOptions.enabled != lastSessionOptions.enabled);
            if (idle.powerOff) {
                if (!saveSession && !restartAfterReset) finishShutdown();
                shutdown = true;
            }
            if (shutdown && !shutdownStarted) {
                shutdownStarted = true;
                shutdownAt = now;
                meterLog.stop(now, LogEnd::Shutdown);
                if (saveSession) {
                    shutdownSessionOptions = sessionOptions;
                    shutdownScreen = restartAfterReset ? carl::InstrumentScreen::Meter : carl::currentInstrument(scope, generator);
                    shutdownPreferences = currentPreferences;
                    sessionSave = SessionSave::Pending;
                    screenshotViewer.close();
                    if (generator.awgBrowser()) generator.show(false);
                    if (scope.captureBrowser().active()) scope.key(Key::F4, 0, now);
                }
            }
            if (shutdown) {
                const bool drained = !meterLog.active() && !diskExport.active() && !screenshotSave.active() &&
                    !durable.busy() && !diskMaintenance && !crashWriting && !awg.savingCalibration() &&
                    !durable.generatorRestartCancellationPending(currentPreferences) && !durable.shutdownSavePending(currentPreferences) &&
                    sessionSave != SessionSave::Pending && sessionSave != SessionSave::Writing &&
                    !(restartAfterReset && durable.savePending(currentPreferences));
                const auto elapsed = now - shutdownAt;
                if (cutoff.powerOff || !restartAfterReset) {
                    if (drained || elapsed >= (saveSession ? 2500u : 1500u)) finishShutdown();
                } else {
                    const bool saveFailed = sessionSave == SessionSave::Failed ||
                        (haveLastSession && !saveSession) || (automaticSlotsWritable && !durable.writable());
                    if (drained && !saveFailed && (rtcSaved || !preferences.writable())) {
                        // F1 at boot enters the factory updater. Wait for a debounced release.
                        if (!(contacts.down & (1u << unsigned(Key::F1))) &&
                            now - contacts.edges[unsigned(Key::F1)].ms >= carl::KeyDebounceMs) finishShutdown(true);
                    } else if (saveFailed || elapsed >= 10000u) {
                        restartAfterReset = shutdown = shutdownStarted = false;
                        if (sessionSave == SessionSave::Pending) sessionSave = SessionSave::Idle;
                        meter.openSetup(carl::currentInstrument(scope, generator));
                        meter.blockSettingsReset("SAVE FAILED. RESTART CANCELLED.");
                    }
                }
            }
            meter.setActive(meterActive);
            using LinkAction = carl::MeterLinkWatchdog::Action;
            const auto linkAction = meterLink.poll(now, meterActive, !(UART5->ISR & USART_ISR_TC));
            if (linkAction == LinkAction::PowerOff) {
                stopMeterUart();
                allowMeterPower(false);
                meter.resetLink(now);
                stream.reset();
                serialOutput.discard();
                meterPacket = {};
                meterRangeTiming.reset();
                ++carlosc_timing.meterLinkPowerCycles;
            } else if (linkAction == LinkAction::PowerOn) {
                allowMeterPower(true);
                uartInit();
                meter.resetLink(now);
            }
        }
        internalAdc.service(meter, now, !scope.active() && !generator.active() &&
            meter.selected() == carl::Function::Temperature && meter.junctionSource() == carl::JunctionSource::McuLive);
        capture.retryImpedance(scope);
        scope.serviceSweep(generator, now);
        const auto frameWritable = [&] { return !pendingSwap || swapSequence != reloadSequence; };
        if (meter.storageFormatRequested() && frameWritable()) {
            using Write = carl::NorWriteBatch::State;
            const auto writer = logWriter.state();
            const auto exportStatus = scope.exportStatus();
            if (!writableNor) meter.blockStorageFormat(awgNorBytes ? norWriteIssue : "FLASH NOT DETECTED.");
            else if (shutdown || powerWarning != carl::PowerWarning::None || lowBatteryMode.active() || highVoltage.visible())
                meter.blockStorageFormat("BATTERY WARNING IS ACTIVE.");
            else if (writer == Write::Staging || writer == Write::Writing || durable.busy() || awg.diskInUse() ||
                     diskExport.active() || meterLog.active() || logView.active() || screenshotSave.active() ||
                     screenshotViewer.active() || keyTiming.screenshotRequested || crashWriting ||
                     awg.creatingAwgDirectory() || awg.savingCalibration() || generator.awgBrowser() ||
                     scope.captureBrowser().active() || awg.deleteState() == carl::AwgStorage::DeleteState::Busy ||
                     exportStatus == Export::Requested || exportStatus == Export::Sending || exportStatus == Export::Finalizing)
                meter.blockStorageFormat("CLOSE ACTIVE FILE OPERATIONS FIRST.");
            else if (generator.enabled() || output.dacStreaming() || output.probeOutput() || scope.sweepRunning() ||
                     scope.autoSetup() == carl::Scope::AutoSetup::Searching ||
                     scope.interleaveCalibration() == carl::Scope::InterleaveCalibration::Running)
                meter.blockStorageFormat("STOP OUTPUT AND ACTIVE TESTS FIRST.");
            else if (settingsNorPoll() != carl::NorPreferences::Status::Ready)
                meter.blockStorageFormat("FLASH IS BUSY OR UNAVAILABLE.");
            else {
#if defined(CARLOSC_USB_BENCH)
                stopUsb();
#endif
                capture.stopForRecovery();
                counter.stopActive();
                stopJackSerialHardware();
                stopGeneratorOutput();
                formatFromFiles(logWriter);
            }
            keyTiming.prioritizeFrame = true;
        }
        const auto refreshDue = [&] {
            const bool urgent = keyTiming.prioritizeFrame || keyTiming.powerHoldStep || startup || shutdown ||
                                highVoltage.visible() || powerWarning != carl::PowerWarning::None;
            return !power.dark() && lowBatteryMode.refreshDue(milliseconds, lastRefreshAt, urgent);
        };
        const auto liveMeterView = [&] {
            return meterVisible() && !screenshotViewer.active() && !logView.active() && !shutdown;
        };
        const auto meterFramePending = [&] {
            return refreshDue() && meterPacket.pending && liveMeterView() && !meter.changing() && meter.live(now);
        };
        const auto drainMeterForFrame = [&]() -> uint32_t {
            if (keyTiming.prioritizeFrame ||
                !(rxError || stream.mayComplete((unsigned(rxHead) - rxTail) & (std::size(rx) - 1))) ||
                !frameWritable() || !refreshDue() || !liveMeterView()) return 0;
            const auto packets = carlosc_timing.meterPackets;
            serviceMeterInput();
            return carlosc_timing.meterPackets - packets;
        };
        // A packet completed during key and power handling can take the next frame before background I/O.
        drainMeterForFrame();
        const auto scopePlotVisible = [&] {
            return !startup && scope.active() && scope.plotView() && !generator.active() && !screenshotViewer.active() &&
                   !meter.rotationMenu() && !keyTiming.powerHoldStep && !keyTiming.holdPrompt && !power.dark() &&
                   !carl::sharedSetupVisible(meter, scope, &generator) &&
                   scope.autoSetup() != carl::Scope::AutoSetup::Searching;
        };
        const auto scopeFramePending = [&] {
            return capture.framePending(scope.recordRevision()) && scope.waveformReady();
        };
        // A capture that completed while the LCD buffer was busy can outlive its DMA queue entry.
        const bool prioritizeScope = frameWritable() && refreshDue() && scopePlotVisible() && (scopeFramePending() || capture.pending());
        bool prioritizeDisplay = keyTiming.prioritizeFrame || meterFramePending() || prioritizeScope;
#if defined(CARLOSC_USB_BENCH)
        const auto recoveryIdle = [&] {
            using WriteState = carl::NorWriteBatch::State;
            const bool writerBusy = logWriter.state() == WriteState::Staging || logWriter.state() == WriteState::Writing;
            const auto exportStatus = scope.exportStatus();
            return !shutdown && powerWarning == carl::PowerWarning::None && !writerBusy && !durable.busy() &&
                !diskExport.active() && !meterLog.active() && !screenshotSave.active() && !screenshotViewer.active() &&
                !keyTiming.screenshotRequested && !scope.sweepRunning() &&
                scope.autoSetup() != carl::Scope::AutoSetup::Searching &&
                scope.interleaveCalibration() != carl::Scope::InterleaveCalibration::Running &&
                scope.captureBrowser().state() != carl::CaptureBrowser::State::Clearing &&
                exportStatus != Export::Requested && exportStatus != Export::Sending && exportStatus != Export::Finalizing &&
                !awg.diskInUse() && !durable.generatorRestartCancellationPending(currentPreferences) &&
                !durable.shutdownSavePending(currentPreferences) && awg.deleteState() != carl::AwgStorage::DeleteState::Busy;
        };
        const auto handoffToRecovery = [&] {
            if (usbReady) carl::usb::disconnect();
            else if (usbPreparing || usbWaiting) carl::usb::powerDown();
            stopJackSerialHardware();
            stopGeneratorOutput();
            capture.stopForRecovery();
            stopMeterUart();
            allowMeterPower(false);
            TIM15->CCR1 = 0;
            LTDC->IER = 0;
            LTDC->GCR = 0;
            if (usbReady) {
                const uint32_t disconnectedAt = milliseconds;
                for (uint32_t tick = disconnectedAt; tick - disconnectedAt < 20; tick = milliseconds) {
                    feed(tick);
                    __WFI();
                }
            }
#if defined(CARLOSC_BENCH_CLOCK_360)
            if (coreHz == Bench360Hz) {
                __disable_irq();
                if (!selectSystemClock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI)) NVIC_SystemReset();
            }
#endif
            enterRecovery();
        };
        const auto serviceUsb = [&] {
            const auto visible = pendingSwap && swapSequence == reloadSequence ? front ^ 1u : front;
            screen.presented = pixels[visible];
            scpi.allowRecoveryFiles(!shutdown && !durable.busy() && !meterLog.active() && !logView.active() &&
                !screenshotSave.active() && !screenshotViewer.active() &&
                !generator.awgBrowser() && !scope.captureBrowser().active() &&
                !(scope.exportToDisk() && scope.exportStatus() == Export::Requested),
                writableNor && powerWarning != carl::PowerWarning::LowBattery ? &logWriter : nullptr);
            scpi.allowRemote(!shutdown && !screenshotSave.active() && !screenshotViewer.active() &&
                !diskExport.active() && !meterLog.active() && !logView.active() &&
                !generator.awgBrowser() && !scope.captureBrowser().active() && !scope.sweepRunning() &&
                scope.interleaveCalibration() != carl::Scope::InterleaveCalibration::Running &&
                scope.autoSetup() != carl::Scope::AutoSetup::Searching);
            scpi.allowRecovery(recoveryInstalled, recoveryIdle());
            carl::usb::service(usbTransport);
            if (!scpi.recoveryRequested()) return;
            if (writableNor && settingsNorPoll() != carl::NorPreferences::Status::Ready) {
                scpi.rejectRecovery();
                return;
            }
            handoffToRecovery();
        };
        const bool usbBeforeFrame = usbReady && !prioritizeDisplay;
        if (usbBeforeFrame) serviceUsb();
#endif
        // A packet can finish during USB service or the checks leading up to disk service.
        if (!prioritizeDisplay && drainMeterForFrame() && meterFramePending()) prioritizeDisplay = true;
        const bool deferDisk = prioritizeDisplay && !keyTiming.screenshotRequested;
        if (!meterLink.off()) meter.service(now, send);
        const auto serviceDisk = [&] {
            const bool tick = diskServiceAt != now;
            if (tick && sessionSave == SessionSave::Writing) {
                awg.serviceLog(now);
                if (awg.logState() == carl::AwgStorage::LogState::Complete) sessionSave = SessionSave::Done;
                else if (awg.logState() == carl::AwgStorage::LogState::Failed) sessionSave = SessionSave::Failed;
            }
            if (tick && crashWriting) {
                awg.serviceLog(now);
                if (awg.logState() == carl::AwgStorage::LogState::Complete) {
                    report.logOffset = carl::CrashLogSaved;
                    crashWriting = false;
                } else if (awg.logState() == carl::AwgStorage::LogState::Failed) {
                    if (!crashRetryAt) crashRetryAt = now | 1u;
                    if (!crashRetried && awg.retryLog()) crashRetried = true;
                    else if (crashRetried || int32_t(now - crashRetryAt) >= 3000) crashWriting = false;
                }
            }
            if (tick && !awg.diskInUse() && !screenshotSave.active() && !screenshotViewer.active()) {
                durable.service(currentPreferences, now, !meterLog.active() && !logView.active() && !scope.captureBrowser().active() &&
                                (!shutdown || durable.generatorRestartCancellationPending(currentPreferences) ||
                                 durable.shutdownSavePending(currentPreferences) || restartAfterReset) && !generator.awgBrowser() &&
                                !(scope.exportToDisk() && scope.exportStatus() == Export::Requested) &&
                                powerWarning == carl::PowerWarning::None, shutdown, restartAfterReset);
            }
            auto *const writer = writableNor && powerWarning != carl::PowerWarning::LowBattery ? &logWriter : nullptr;
            if (!durable.busy() && !screenshotSave.active() && !screenshotViewer.active()) {
                const bool canCreate = writer && !shutdown && !meterLog.active() && !logView.active() &&
                                       !scope.captureBrowser().active() && !diskExport.active();
                awg.service(generator, canCreate ? writer : nullptr);
            }
            if (!tick) return;
            diskServiceAt = now;
            awg.serviceAwgDirectory(generator, now);
            const bool diskAvailable = !durable.busy() && !meterLog.active() && !awg.diskInUse() && !generator.awgBrowser();
            if (keyTiming.screenshotRequested) {
                keyTiming.screenshotRequested = false;
                const auto visible = pendingSwap && swapSequence == reloadSequence ? front ^ 1u : front;
                if (!screenshotViewer.active()) {
                    const char *blocked = powerWarning == carl::PowerWarning::LowBattery ? "SCREENSHOT BLOCKED: LOW BATTERY" :
                                          shutdown ? "SCREENSHOT BLOCKED: POWER OFF" :
                                          !writer ? screenshotStorageIssue : nullptr;
                    screenshotSave.request(pixels[visible], diskAvailable && !logView.active() && !scope.captureBrowser().active() &&
                                           !diskExport.active(), blocked, now);
                }
            }
            screenshotSave.service(awg, logWriter, now);
            screenshotViewer.service(awg, diskAvailable && !screenshotSave.active() && !logView.active() && !shutdown,
                                     shutdown ? nullptr : writer);
            meterLog.service(now, !durable.busy() && !generator.awgBrowser() && !awg.diskInUse() && !screenshotSave.active());
            meter.setLogState(meterLog.state());
            awg.serviceDelete(now);
#if defined(CARLOSC_USB_BENCH)
            awg.serviceCalibrationSave(now);
#endif
            if ((shutdown || ((scope.active() || generator.active()) && !carl::sharedSetupVisible(meter, scope, &generator))) &&
                logView.active()) logView.close();
            const bool available = diskAvailable && !awg.diskInUse() && !screenshotSave.active() && !screenshotViewer.active();
            logView.service(awg, available, writer);
            scope.serviceCaptureBrowser(awg, available && !shutdown && !generator.active(), writer);
            diskExport.service(scope, awg, logWriter, now,
                               available && !awg.logOwnsDisk() && !shutdown && !scope.captureBrowser().active(),
                               writer != nullptr);
            if (sessionSave == SessionSave::Pending && writer && !durable.busy() && !awg.diskInUse() &&
                !crashWriting && !meterLog.active() && !diskExport.active() && !screenshotSave.active()) {
                sessionSave = awg.stageLastSession(*writer, shutdownPreferences, shutdownSessionOptions, shutdownScreen) ?
                              SessionSave::Writing : SessionSave::Failed;
            }
        };
        if (!scope.active() || !scope.exportPanel() || !scope.exportReady() ||
            (scope.exportToDisk() && (shutdown || generator.active()))) scope.setExportStatus(Export::Idle);
        if (!deferDisk) serviceDisk();
        const bool exportRequested = !scope.exportToDisk() &&
            (scope.exportStatus() == Export::Requested || scope.exportStatus() == Export::Sending);
        const bool jackBusy = generator.enabled() || generator.failed();
        const bool scopeSerial = exportRequested && scope.active() && scope.exportPanel() &&
                                 scope.exportReady() && !generator.active() && !jackBusy;
        const bool meterSerial = meter.serialOutput() && !scope.active() && !generator.active() &&
                                 meter.selected() != carl::Function::Temperature && !jackBusy;
        if (exportRequested && !scopeSerial) scope.setExportStatus(jackBusy ? Export::JackBusy : Export::Idle);
        if (!meterSerial && !scopeSerial) serialOutput.stop();
#if defined(CARLOSC_DYNAMIC_CLOCK)
        // PLL1 and the independent LCD pixel clock stay locked. Scope and generator timers
        // are configured after the clock decision, so no active output changes frequency.
        if (meter.powerSaverAvailable()) {
            const bool fast = !meter.powerSettings().powerSaver || scopeNeedsFastClock(scope) ||
                              generator.enabled() || output.clockPinned() || generator.referenceActive(scope.active());
            // Live Scope keeps the crystal time reference at both acquisition speeds.
            const uint32_t targetHz = fast ? RecoveryCoreHz :
                                      scope.active() && scope.acquiring() ? RecoveryCoreHz / 2 : hsiHz;
            const bool boost = targetHz > coreHz;
            if (targetHz != coreHz && (boost || capture.canSlowClock(scope))) {
                if (!(SCB->ICSR & SCB_ICSR_PENDSTSET_Msk)) {
                    counter.stopActive();
                    capture.stopForClockChange(scope);
                    switchInstrumentClock(targetHz);
                }
                // Finish a pending millisecond tick before arming work that needs the fast clock.
                if (boost && coreHz != targetHz) continue;
            }
        }
#endif
        // Keep the wire quiet after the last CSV line until the export screen closes.
        const bool keepJackQuiet = scopeSerial || (!scope.exportToDisk() && scope.exportStatus() == Export::Done);
        output.service(generator, scope.active() && !scope.generatorSweep() && !keepJackQuiet, now, [&] { capture.setDacStreaming(scope, true); });
        capture.setDacStreaming(scope, output.dacStreaming());
        output.confirm(generator);
        meter.setSerialBlocked(generator.enabled() || generator.failed());
        if (!generator.failed()) {
            if (meterSerial) serialOutput.serviceMeter(meter.selected(), now);
            else if (scopeSerial) serialOutput.serviceScope(scope);
        } else if (scopeSerial) {
            serialOutput.stop();
            scope.setExportStatus(Export::JackBusy);
        }
        // A complete meter packet may have arrived while foreground services ran.
        // Read it before drawing a frame with the previous value.
        if (const auto received = drainMeterForFrame()) {
            carlosc_timing.meterLatePackets += received;
            if (!meterLink.off()) meter.service(now, send);
        }
        if (!trackAutoRange()) meterRangeTiming.reset();
        const bool meterFrameVisible = meterVisible() && meter.live(now) && !meter.changing();
        if (!meterFrameVisible) meterPacket = {};
        if (!meterVisible() || meter.failed()) keyTiming.function = {};
        const bool writableFrame = frameWritable();
        const bool keyFrameReady = writableFrame && keyTiming.prioritizeFrame;
        const bool scopeFrameReady = writableFrame && refreshDue() && scopePlotVisible();
        capture.service(scope, now, scopeFrameReady, keyFrameReady || (scopeFrameReady && scopeFramePending()),
                        screen);
        counter.service(scope, capture, now);
        if (!keyFrameReady) scope.serviceTransfer();
#if defined(CARLOSC_USB_BENCH)
        const auto observeStalls = [&] {
            const auto at = milliseconds;
            stalls.pass(passStart, at);
            if (stallSampleAt == at) return;
            stallSampleAt = at;
            const bool expecting = !shutdown && scope.active() && !generator.active() && scope.acquiring() &&
                                   scope.triggerMode() == carl::Scope::TriggerMode::Auto &&
                                   scope.input() == carl::Scope::Input::Live &&
                                   scope.autoSetup() != carl::Scope::AutoSetup::Searching && !scope.sweepRunning();
            stalls.scope(at, expecting, scope.triggerRevision(), carlosc_timing.scopeRecords,
                         scope.acquisitionPeriod(), scope.recordDepth());
        };
#endif
        // A contact can finish debouncing while this pass services DMA or storage.
        // Give it the open LCD slot before submitting a frame for the previous UI state.
        if (!keyTiming.prioritizeFrame && keyTiming.debounce.due(milliseconds) && frameWritable()) {
#if defined(CARLOSC_USB_BENCH)
            observeStalls();
#endif
            continue;
        }
        const unsigned back = front ^ 1;
        if (pendingSwap && swapSequence != reloadSequence) {
            const auto latchedAt = reloadAt;
            const auto elapsed = latchedAt - swapAt;
            carlosc_timing.lastLatchMs = latchedAt;
            carlosc_timing.lastSwapMs = elapsed;
            if (elapsed > carlosc_timing.maxSwapMs) carlosc_timing.maxSwapMs = elapsed;
            if (submitted.key.pending) carlosc_timing.lastKey = unsigned(submitted.lastKey);
            recordLatency(carlosc_timing.keyToLatch, submitted.key, latchedAt);
            recordLatency(carlosc_timing.scopeToLatch, submitted.scope, latchedAt);
            const auto recordFrame = [&](TimingEvent event, uint32_t sourceUs, uint32_t sequence, auto &stages, auto &history) {
                if (!event.pending || !stages.record({event.at, sourceUs}, swapUs, {latchedAt, reloadUs})) return;
                auto &frame = history[stages.count % carl::CarlOscTiming::FrameHistory];
                frame.sequence = sequence;
                frame.sourceUs = sourceUs;
                frame.submitUs = swapUs;
                frame.latchUs = reloadUs;
            };
            recordFrame(submitted.scope, submitted.scopeUs, submitted.scopeSequence,
                        carlosc_timing.scopeLatencyUs, carlosc_timing.scopeFrames);
            recordFrame(submitted.key, submitted.keyUs, unsigned(submitted.lastKey),
                        carlosc_timing.keyLatencyUs, carlosc_key_frames);
            recordLatency(carlosc_timing.meterToLatch, submitted.meter, latchedAt);
            recordFrame(submitted.meter, submitted.meterUs, submitted.meterSequence,
                        carlosc_timing.meterLatencyUs, carlosc_timing.meterFrames);
            recordLatency(carlosc_timing.meterFunctionToLatch, submitted.function, latchedAt);
            recordLatency(carlosc_timing.meterRangeEstimateToLatch, submitted.rangeEstimate, latchedAt);
            recordLatency(carlosc_timing.meterRangeRefinedToLatch, submitted.rangeRefined, latchedAt);
            ++carlosc_timing.latchedFrames;
            pendingSwap = false;
        }
        if (showFps) {
            const uint32_t elapsed = now - fpsSince;
            if (elapsed >= 1000) {
                const uint32_t frames = carlosc_timing.latchedFrames;
                lcdFps = int((uint64_t(frames - fpsBaseline) * 1000 + elapsed / 2) / elapsed);
                fpsSince = now;
                fpsBaseline = frames;
            }
            // On a static screen update just the counter after scanout has passed it.
            // This keeps FPS at zero when the UI has no new frames to present.
            const auto clockMHz = coreHz / 1000000;
            if (!pendingSwap && (visibleFps != lcdFps || visibleClockMHz != clockMHz) &&
                (LTDC->CPSR & LTDC_CPSR_CYPOS) > 64) {
                carl::drawLcdFps(pixels[front], lcdFps, clockMHz);
                visibleFps = lcdFps;
                visibleClockMHz = clockMHz;
            }
        }
        if (scope.topReadout() == carl::Scope::TopReadout::Frames)
            scope.sampleFrameRates(now, carlosc_timing.scopeRecords, carlosc_timing.scopeToLatch.count,
                                   scope.active() && !generator.active() && !meter.rotationMenu() &&
                                   !screenshotViewer.active() && !keyTiming.powerHoldStep && !keyTiming.holdPrompt);
        if (!pendingSwap && refreshDue()) {
            lastRefreshAt = milliseconds;
            keyTiming.prioritizeFrame = false;
            const auto started = DWT->CYCCNT;
            carl::Display::Presentation presentation;
            bool drawn;
#if defined(CARLOSC_USB_BENCH)
            const bool usbConnected = usbReady && busActive && carl::usb::connected();
#else
            constexpr bool usbConnected = false;
#endif
            const auto battery = internalAdc.battery();
            const bool scopePlot = scope.active() && !generator.active() && !meter.rotationMenu() &&
                                   !carl::sharedSetupVisible(meter, scope, &generator);
            const char *notice = keyTiming.feedback.scopeHint(scope, scopePlot, now);
            if (!notice && !meter.rotationMenu()) notice = keyTiming.feedback.instrumentTip(now);
            if (const auto *outdoor = meter.outdoorNotice(now)) notice = outdoor;
            if (const auto *file = screenshotSave.notice(now)) notice = file;
#if defined(CARLOSC_USB_BENCH)
            if (scpi.remote()) notice = "DEBUG REMOTE - HOLD MENU";
#endif
            drawn = display.update(pixels[back], back, meter, scope, now, &generator, &presentation, powerWarning,
                                   battery, notice, keyTiming.powerHoldStep, startup, output.probeOutput(),
                                   highVoltage.visible(), usbConnected, lowBatteryMode.active(), keyTiming.holdPrompt, &screenshotViewer);
            if (presentation.scopeUnchangedRecord) capture.unchangedFrame(presentation.scopeRecordRevision);
            if (drawn) {
                if (showFps) {
                    visibleClockMHz = coreHz / 1000000;
                    carl::drawLcdFps(pixels[back], lcdFps, visibleClockMHz);
                    visibleFps = lcdFps;
                }
                const auto cycles = DWT->CYCCNT - started;
#if defined(CARLOSC_USB_BENCH)
                carlosc_timing.drawCycles += cycles;
                if (presentation.scopeProjection) ++carlosc_timing.scopeProjections;
#endif
                carlosc_timing.lastDrawCycles = cycles;
                if (cycles > carlosc_timing.maxDrawCycles) carlosc_timing.maxDrawCycles = cycles;
                swapAt = milliseconds;
                submitted = {};
                submitted.key = keyTiming.key;
                submitted.keyUs = keyTiming.keyUs;
                submitted.lastKey = keyTiming.last;
                carl::ScopeTimeStamp completed;
                if (presentation.scopeRecord && capture.submitted(presentation.scopeRecordRevision, completed)) {
                    submitted.scope = {completed.ms, true};
                    submitted.scopeUs = completed.us;
                    submitted.scopeSequence = presentation.scopeRecordRevision;
                    carlosc_timing.lastScopeDrawMs = swapAt - submitted.scope.at;
                }
                if (presentation.meterSample && meterPacket.pending) {
                    submitted.meter = meterPacket;
                    submitted.meterUs = meterPacketUs;
                    submitted.meterSequence = meterPacketSequence;
                    carlosc_timing.lastMeterDrawMs = swapAt - submitted.meter.at;
                }
                if (presentation.meterEstimate) {
                    submitted.rangeEstimate.pending = meterRangeTiming.presented(true, submitted.rangeEstimate.at);
                }
                if (presentation.meterRefined) {
                    submitted.rangeRefined.pending = meterRangeTiming.presented(false, submitted.rangeRefined.at);
                    submitted.function = keyTiming.function;
                    keyTiming.function = {};
                }
                swapSequence = reloadSequence;
                __DSB();
                LTDC_Layer1->CFBAR = reinterpret_cast<uintptr_t>(pixels[back]);
                const bool timeSwap = submitted.scope.pending || submitted.meter.pending || submitted.key.pending;
                if (timeSwap) swapUs = TIM5->CNT;
                LTDC->SRCR = LTDC_SRCR_VBR;
                front = back;
                pendingSwap = true;
                ++carlosc_timing.submittedFrames;
            }
            // A key that leaves the frame identical must not be timed against an unrelated later update.
            keyTiming.key = {};
            // A packet superseded before this draw may never change the visible reading.
            meterPacket = {};
        }
#if defined(CARLOSC_USB_BENCH)
        if (!shutdown) {
            const auto tick = milliseconds;
#if defined(CARLOSC_USB_DEBUG)
            if ((debugSession.generatorOwned ||
                 (debugSession.impedanceRun && scope.impedanceRunId() == debugSession.impedanceRun && scope.sweepRunning())) &&
                tick - debugSession.lastRequestAt >= 2000)
                scpi.stopDebugOutput(debugSession);
#endif
            if (usbReady && carl::usb::faulted()) {
                stopUsb();
                usbRetry = true;
                usbFailedAt = tick;
            }
            const auto selected = meter.powerSettings().usbController;
            if (selected != usbMode) {
                if (selected == UsbMode::Auto) {
                    usbAuto.start(tick, usbReady || usbPreparing || usbWaiting);
                    if (usbReady) usbFrames.reset(tick, carl::usb::frameNumber());
                }
                if (!usbReady && !usbPreparing && !usbWaiting) usbAttempted = false;
                usbMode = selected;
            }
            busActive = usbReady && usbFrames.sample(tick, carl::usb::frameNumber());
            const bool requested = usbMode == UsbMode::Enabled || (usbMode == UsbMode::Auto && usbAuto.poll(tick,
                {internalAdc.externalKnown(), internalAdc.battery().external, usbReady,
                 busActive, scpi.remote()}));
            if (!requested) {
                if (usbAttempted) stopUsb();
                usbRetry = false;
            } else if (!usbAttempted && (!usbRetry || tick - usbFailedAt >= 1000) &&
                       !prioritizeDisplay && !capture.pending()) {
                // Runtime retries yield to input, capture and presentation work.
                usbRetry = false;
                prepareUsb();
            }
            if (usbPreparing) {
                const auto result = carl::usb::pollPrepare();
                if (result == carl::usb::Prepare::Ready) {
                    usbPreparing = false;
                    usbWaiting = true;
                    usbPreparedAt = milliseconds;
                    carlosc_boot_timing.mark(Boot::UsbPrepared, usbPreparedAt);
                } else if (result == carl::usb::Prepare::Failed) {
                    usbPreparing = false;
                    carl::usb::powerDown();
                }
            }
            // Keep the disconnect visible while keys, UART and acquisition continue to run.
            if (usbWaiting && milliseconds - usbPreparedAt >= 20) {
                usbWaiting = false;
                usbReady = carl::usb::attach();
                if (usbReady) {
                    usbFrames.reset(milliseconds, carl::usb::frameNumber());
                    carlosc_boot_timing.mark(Boot::UsbAttached, milliseconds);
                } else carl::usb::powerDown();
            }
        }
        if (usbReady && prioritizeDisplay && !usbBeforeFrame) serviceUsb();
#endif
        // After a submission, deferred work can overlap the wait for vblank.
        if (deferDisk) serviceDisk();
        if (keyFrameReady) scope.serviceTransfer();
#if defined(CARLOSC_USB_BENCH)
        observeStalls();
#endif
        // Recheck interrupt-driven work under PRIMASK so an event between service and sleep is not lost.
        __disable_irq();
        if (keySampleAt == now && now == milliseconds && rxTail == rxHead && !rxError && !capture.pending() &&
#if defined(CARLOSC_USB_BENCH)
            (!usbReady || !carl::usb::pending(usbTransport)) &&
#endif
            (!pendingSwap || swapSequence == reloadSequence)) __WFI();
        __enable_irq();
    }
}
