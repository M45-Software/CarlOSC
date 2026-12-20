/* SPDX-License-Identifier: MPL-2.0 */
.syntax unified
.thumb
.section .vectors,"a",%progbits
.global vectors
vectors:
.word _stack, Reset_Handler
.rept 13
.word fault
.endr
.word SysTick_Handler
.rept 11
.word fault
.endr
.word DMA1_Stream0_IRQHandler
.rept 16
.word fault
.endr
.word TIM2_IRQHandler
.word fault
.word TIM4_IRQHandler
.rept 22
.word fault
.endr
.word UART5_IRQHandler
.rept 2
.word fault
.endr
.word DMA2_Stream0_IRQHandler
.rept 20
.word fault
.endr
#ifdef CARLOSC_USB_BENCH
.word OTG_HS_IRQHandler
#else
.word fault
#endif
.rept 10
.word fault
.endr
.word LTDC_IRQHandler
.rept 66
.word fault
.endr

/* Both the factory loader and a debugger can branch here without a core reset. */
.section .text.Reset_Handler,"ax",%progbits
.global Reset_Handler
.type Reset_Handler,%function
.thumb_func
Reset_Handler:
    cpsid i
    ldr r0, =_stack
    msr msp, r0
    movs r0, #0
    msr control, r0
    isb
    b carlosc_startup
.size Reset_Handler, .-Reset_Handler

/* A damaged application stack must not be needed to save fault status. */
.section .text.fault,"ax",%progbits
.global fault
.type fault,%function
.thumb_func
fault:
    cpsid i
    /* Read the hardware frame before reusing the stack. On a stacking fault
       or an out-of-range SP only the architectural fault registers are safe. */
    movs r0, #0
    movs r1, #0
    ldr r2, =0xe000ed28       /* SCB CFSR */
    ldr r2, [r2]
    ldr r3, =0x3838           /* (un)stacking or lazy FP stacking errors */
    tst r2, r3
    bne 1f
    tst lr, #4
    ite eq
    mrseq r2, msp
    mrsne r2, psp
    tst r2, #3
    bne 1f
    ldr r3, =_bssEnd
    cmp r2, r3
    blo 1f
    ldr r3, =_stack - 32
    cmp r2, r3
    bhi 1f
    ldr r3, [r2, #28]         /* stacked xPSR must describe Thumb code */
    tst r3, #0x01000000
    beq 1f
    ldr r0, [r2, #24]         /* stacked PC */
    ldr r1, [r2, #20]         /* stacked LR */
1:
    ldr r2, =_stack
    msr msp, r2
    b carlosc_fault
.size fault, .-fault
