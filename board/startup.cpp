// SPDX-License-Identifier: MPL-2.0
#include "stm32h7b0xx.h"
#include "stack_watermark.hpp"
#include "reset_report.hpp"
#include <cstdint>

namespace carl {
extern "C" {
volatile ResetReport carlosc_reset_report __attribute__((section(".reset_report")));
}

static void recordIssue(ResetIssue issue, uint32_t pc, uint32_t lr) {
    auto &report = carlosc_reset_report;
    report.issue = ResetIssue::None;
    report.failedStage = report.stage;
    report.failureResetFlags = 0;
    report.pc = pc;
    report.lr = lr;
    report.exception = __get_IPSR();
    report.cfsr = SCB->CFSR;
    report.hfsr = SCB->HFSR;
    report.mmfar = SCB->MMFAR;
    report.bfar = SCB->BFAR;
    report.logOffset = CrashLogNew;
    report.unconfirmed = 1;
    report.awaitingReset = 1;
    __DMB();
    report.issue = issue;
}

[[noreturn]] void resetAfterIssue(ResetIssue issue) {
    __disable_irq();
    recordIssue(issue, 0, 0);
    NVIC_SystemReset();
}

static void startReport() {
    constexpr uint32_t Signature = 0x43525231; // "CRR1"
    auto &report = carlosc_reset_report;
    const uint32_t flags = RCC->RSR;
    if ((flags & (RCC_RSR_PORRSTF | RCC_RSR_BORRSTF)) || report.signature != Signature) {
        report.issue = ResetIssue::None;
        report.failedStage = BootStage::Startup;
        report.failureResetFlags = report.exception = report.cfsr = report.hfsr = report.mmfar = report.bfar = 0;
        report.unconfirmed = report.awaitingReset = 0;
        report.pc = report.lr = 0;
        report.logOffset = CrashLogSaved;
        report.signature = Signature;
    } else if (report.awaitingReset && report.issue != ResetIssue::None) {
        report.failureResetFlags = flags;
        report.awaitingReset = 0;
    } else if (flags & (RCC_RSR_IWDGRSTF | RCC_RSR_WWDGRSTF)) {
        // Exception registers have reset. Only the stage and RCC cause survived.
        report.failedStage = report.stage;
        report.exception = report.cfsr = report.hfsr = report.mmfar = report.bfar = 0;
        report.failureResetFlags = flags;
        report.unconfirmed = 1;
        report.pc = report.lr = 0;
        report.logOffset = CrashLogNew;
        report.issue = ResetIssue::Watchdog;
    }
    report.stage = BootStage::Startup;
    report.entryResetFlags = flags;
    RCC->RSR = RCC_RSR_RMVF;
    __DSB();
}

// This also fills the unused stack below MSP, so it must run without a call frame.
[[gnu::always_inline]] static inline void fillWords(volatile uint32_t *first, const volatile uint32_t *last,
                                                  uint32_t value) {
    const auto bytes = reinterpret_cast<uintptr_t>(last) - reinterpret_cast<uintptr_t>(first);
    auto groups = bytes / 16;
    if (groups) {
        asm volatile("mov r2, %[value]\n\t"
                     "mov r3, %[value]\n\t"
                     "mov r4, %[value]\n\t"
                     "mov r5, %[value]\n\t"
                     "1: stmia %[first]!, {r2-r5}\n\t"
                     "subs %[groups], %[groups], #1\n\t"
                     "bne 1b"
                     : [first] "+&r"(first), [groups] "+&r"(groups)
                     : [value] "r"(value)
                     : "r2", "r3", "r4", "r5", "cc", "memory");
    }
    while (first < last) *first++ = value;
}

static void zeroEccMemory(volatile uint64_t *first, const volatile uint64_t *last) {
    const auto bytes = reinterpret_cast<uintptr_t>(last) - reinterpret_cast<uintptr_t>(first);
    // Keep full-width ECC writes while clearing eight words per loop branch.
    for (auto groups = bytes / 64; groups; --groups, first += 8) {
        asm volatile(
            "strd %1, %1, [%0, #0]\n\t"
            "strd %1, %1, [%0, #8]\n\t"
            "strd %1, %1, [%0, #16]\n\t"
            "strd %1, %1, [%0, #24]\n\t"
            "strd %1, %1, [%0, #32]\n\t"
            "strd %1, %1, [%0, #40]\n\t"
            "strd %1, %1, [%0, #48]\n\t"
            "strd %1, %1, [%0, #56]"
            :: "r"(first), "r"(0) : "memory");
    }
    for (; first < last; ++first)
        asm volatile("strd %1, %1, [%0]" :: "r"(first), "r"(0) : "memory");
}
}

extern "C" {
extern uint32_t _data, _dataEnd, _dataLoad, _bss, _bssEnd;
extern uint64_t _frame, _frameEnd;
extern uint64_t _cpuItcm, _cpuItcmEnd;
extern uint32_t _cpuSram4, _cpuSram4End;
extern const uint32_t vectors[];
[[noreturn]] void application();

[[noreturn]] void carlosc_fault(uint32_t pc, uint32_t lr) {
    carl::recordIssue(carl::ResetIssue::Exception, pc, lr);
    NVIC_SystemReset();
}

[[noreturn]] void carlosc_startup() {
    SysTick->CTRL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    for (unsigned bank = 0; bank < 8; ++bank) {
        NVIC->ICER[bank] = 0xffffffff;
        NVIC->ICPR[bank] = 0xffffffff;
    }
    if (SCB->CCR & SCB_CCR_DC_Msk) SCB_DisableDCache();
    MPU->CTRL = 0;
    __DSB();
    __ISB();

    RCC->AHB4ENR |= RCC_AHB4ENR_SRDSRAMEN;
    __DSB();
    carl::startReport();
    SCB->VTOR = reinterpret_cast<uintptr_t>(vectors);
    __DSB();
    __ISB();

    // Quiesce any acquisition/display DMA inherited from the loader before touching AXI SRAM.
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_DMA1RST | RCC_AHB1RSTR_DMA2RST;
    __DSB();
    RCC->AHB1RSTR &= ~(RCC_AHB1RSTR_DMA1RST | RCC_AHB1RSTR_DMA2RST);
    if (RCC->APB3ENR & RCC_APB3ENR_LTDCEN) {
        RCC->APB3RSTR |= RCC_APB3RSTR_LTDCRST;
        __DSB();
        RCC->APB3RSTR &= ~RCC_APB3RSTR_LTDCRST;
    }
    if (RCC->AHB1ENR & RCC_AHB1ENR_USB1OTGHSEN) {
        auto *usb = reinterpret_cast<USB_OTG_DeviceTypeDef *>(USB1_OTG_HS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
        usb->DCTL |= USB_OTG_DCTL_SDIS;
        RCC->AHB1RSTR |= RCC_AHB1RSTR_USB1OTGHSRST;
        __DSB();
        RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB1OTGHSRST;
        RCC->AHB1ENR &= ~RCC_AHB1ENR_USB1OTGHSEN;
    }
    auto *source = &_dataLoad;
    for (auto *p = &_data; p < &_dataEnd; ++p) *p = *source++;
    carl::fillWords(&_bss, &_bssEnd, 0);
    SCB->ITCMCR |= SCB_ITCMCR_EN_Msk | SCB_ITCMCR_RMW_Msk;
    RCC->AHB4ENR |= RCC_AHB4ENR_SRDSRAMEN;
    __DSB();
    __ISB();
    carl::zeroEccMemory(&_cpuItcm, &_cpuItcmEnd);
    carl::fillWords(&_cpuSram4, &_cpuSram4End, 0);
    carl::zeroEccMemory(&_frame, &_frameEnd);

    SCB->SCR &= ~(SCB_SCR_SLEEPONEXIT_Msk | SCB_SCR_SLEEPDEEP_Msk);
    __DSB();
    __ISB();
    __set_BASEPRI(0);
    __set_FAULTMASK(0);
    if (SCB->CCR & SCB_CCR_IC_Msk) SCB_InvalidateICache();
    else SCB_EnableICache();
    // Fill only below the live reset frame. Interrupts are still masked.
    auto *const sp = reinterpret_cast<volatile uint32_t *>(__get_MSP());
    carl::fillWords(&_bssEnd, sp, carl::StackWatermark::Fill);
    application();
}
}
