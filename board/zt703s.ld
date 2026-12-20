/* SPDX-License-Identifier: MPL-2.0 */
ENTRY(Reset_Handler)
PROVIDE(application_start = 0x08040400);
MEMORY {
    FLASH (rx) : ORIGIN = application_start, LENGTH = 0x08200000 - application_start
    ITCM (rw) : ORIGIN = 0x00000400, LENGTH = 63K
    DTCM (rw) : ORIGIN = 0x20000000, LENGTH = 0x1ff00
    AXI (rw) : ORIGIN = 0x24000000, LENGTH = 1M
    AHB (rw) : ORIGIN = 0x30000000, LENGTH = 128K
    SRAM4 (rw) : ORIGIN = 0x38000000, LENGTH = 32K
}
_stack = ORIGIN(DTCM) + LENGTH(DTCM);
SECTIONS {
    .vectors : { KEEP(*(.vectors)) } > FLASH
    .text : { *(.text*) *(.rodata*) } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    .init_array : { KEEP(*(.init_array*)) } > FLASH
    .data : {
        . = ALIGN(4);
        _data = .;
        *(.data*)
        . = ALIGN(4);
        _dataEnd = .;
    } > DTCM AT> FLASH
    _dataLoad = LOADADDR(.data);
    .bss (NOLOAD) : { . = ALIGN(4); _bss = .; *(.bss*) *(COMMON) . = ALIGN(4); _bssEnd = .; } > DTCM
    .cpu_itcm (NOLOAD) : {
        . = ALIGN(8); _cpuItcm = .;
        *(.cpu_itcm .cpu_itcm.*)
        . = ALIGN(8); _cpuItcmEnd = .;
    } > ITCM
    .framebuffer (NOLOAD) : {
        . = ALIGN(64);
        _frame = .;
        KEEP(*(.framebuffer))
        /* Instrument code references its buffers directly. Recovery can drop acquisition buffers. */
        *(.scope_dma)
        *(.scope_records)
        *(.usb_state)
        *(.scope_burst_axi)
        . = ALIGN(64);
        _frameEnd = .;
    } > AXI
    .scope_burst (NOLOAD) : { *(.scope_burst) } > AHB
    .usb_screen (NOLOAD) : { *(.usb_screen) } > AHB
    .generator_dma (NOLOAD) : { *(.generator_dma) } > SRAM4
    .cpu_sram4 (NOLOAD) : {
        . = ALIGN(4); _cpuSram4 = .;
        *(.cpu_sram4)
        . = ALIGN(4); _cpuSram4End = .;
    } > SRAM4
    .reset_report 0x38007fc0 (NOLOAD) : { KEEP(*(.reset_report)) } > SRAM4
    ASSERT(_cpuSram4End <= ADDR(.reset_report) && SIZEOF(.reset_report) <= 64, "Reset report overlaps SRAM4 data")
    /DISCARD/ : { *(.comment) *(.note*) }
    ASSERT(SIZEOF(.scope_burst) == 0 || SIZEOF(.scope_burst) == LENGTH(AHB), "Burst lanes must fill both AHB SRAM banks")
    /* The main frame owns the shared scope workspace. Leave room for nested renderer and acquisition calls. */
    ASSERT(_stack - _bssEnd >= 112K, "Insufficient space for the application frame and rendering stack")
    ASSERT(SIZEOF(.init_array) == 0, "Reset handler does not run dynamic constructors")
}
