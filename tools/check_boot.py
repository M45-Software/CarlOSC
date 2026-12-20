# SPDX-License-Identifier: MPL-2.0
"""Run the linked standalone reset path with a small Cortex-M7 peripheral model."""

import argparse
from collections import deque
from pathlib import Path
import struct
import subprocess

import unicorn as uc
from unicorn import arm_const as arm

FLASH = 0x08020000
RCC = 0x58024400
PWR = 0x58024800
UART5 = 0x40005000
LTDC = 0x50001000
BACKLIGHT_PWM = 0x40014034  # TIM15 CCR1.
SYSTICK = 0xE000E010
VTOR = 0xE000ED08
SCR = 0xE000ED10
UART5_IRQ = 53
DMA1 = 0x40020000
DMA1_STREAM0_IRQ = 11
DMA_TARGET1 = 1 << 19
# Stable CarlOscTiming fields from src/timing.hpp.
# Key values from src/meter.hpp.
KEY_F4, KEY_RANGE, KEY_UP, KEY_DOWN, KEY_LEFT, KEY_RIGHT = 3, 5, 8, 9, 10, 11
# src/timing.hpp BootTiming stores at[Count] followed by the reached bitmask.
BOOT_STAGES, FRAME, METER_PACKET = 17, 8, 14
OVERLOAD = bytes.fromhex("ff001061eb00000000000000feffff0e50ba")
RAM_AND_FLASH = (
    (0, 0x10000), (0x08000000, 0x200000), (0x08FFF000, 0x1000),
    (0x20000000, 0x20000), (0x24000000, 0x100000),
    (0x30000000, 0x20000), (0x38000000, 0x8000), (0xE0000000, 0x100000),
)


REPORT = 0x38007fc0
AIRCR = 0xe000ed0c
RSR = RCC + 0x130  # offsetof(RCC_TypeDef, RSR) in the STM32H7B0 device header.
SOFTWARE_RESET = 1 << 24
WATCHDOG_RESET = 1 << 26


def check_boot(image, timing, divider, failure=None, retained=None, reset_flags=0, flash_delay_ms=0,
               menu_held=False, clock_fault=None, scope_symbols=None, recovery=None,
               f3_held=False, junction_symbol=None, clock_bench=None, check_power_saver=False, generator_clock=0,
               check_recovery_format=False, xy_smoothing=None):
    cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_MCLASS | uc.UC_MODE_THUMB)
    cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M7)
    for address, length in RAM_AND_FLASH:
        cpu.mem_map(address, length)
    cpu.mem_map(RCC & ~0xfff, 4096)

    def store(address, value):
        cpu.mem_write(address, struct.pack("<I", value))

    def read(address):
        return struct.unpack("<I", cpu.mem_read(address, 4))[0]

    if recovery:
        cpu.mem_map(0x5c001000, 4096)
        store(0x5c001000, 0x10016480)  # MCU revision and device ID.
        store(0x08fff80c, 128)        # Reported capacity can be smaller than the usable flash.

    junction = []
    if junction_symbol:
        adc1, adc2 = 0x40022000, 0x40022100
        cpu.mem_map(adc1, 4096)
        for address, value in ((0x08fff810, 24000), (0x08fff814, 12000), (0x08fff818, 16000)):
            store(address, value)
        status = {adc1: 0, adc2: 0}
        sequence = []

        def internal_adc(_, access, address, size, value, data):
            base, offset = address & ~0xff, address & 0xff
            if access == uc.UC_MEM_READ:
                if offset == 0:
                    store(base, status[base])
                elif offset == 8:
                    store(address, read(address) & ~((1 << 31) | (1 << 2)))  # Complete calibration and conversion.
            elif offset == 0:
                status[base] &= ~value  # Status flags clear on write of a one.
            elif offset == 8 and value & 1:
                status[base] |= 1  # ADRDY
                if value & (1 << 2):
                    rank = read(base + 0x30)
                    assert not rank & 15, "internal ADC must select a single regular channel"
                    channel = (rank >> 6) & 31
                    if base == adc1:
                        assert channel == 4
                        sample = 2048
                    else:
                        assert read(base + 0x10) & 3 == 1, "junction must use regular oversampling"
                        sequence.append(channel)
                        sample = {19: 12000, 18: 7000}[channel]
                    store(base + 0x40, sample)
                    status[base] |= (1 << 3) | (1 << 2)  # EOS and EOC

        def junction_update(machine, *_):
            assert sequence == [19, 18], "junction inputs ran out of order"
            junction.append((machine.reg_read(arm.UC_ARM_REG_R1), machine.reg_read(arm.UC_ARM_REG_R2)))

        cpu.hook_add(uc.UC_HOOK_MEM_READ | uc.UC_HOOK_MEM_WRITE, internal_adc, begin=adc1, end=adc2 + 0xff)
        cpu.hook_add(uc.UC_HOOK_CODE, junction_update, begin=junction_symbol, end=junction_symbol)

    # Other keys are active low. Power is active high, on PA6 or PC10.
    gpio_a, gpio_b, gpio_c = (0x58020000, 0x58020400, 0x58020800)
    idle_a = 0xffff
    idle_c = 0xfbff
    cpu.mem_map(gpio_a, 4096)
    for port, idle in ((gpio_a, idle_a), (gpio_b, 0xffff), (gpio_c, idle_c)):
        store(port + 0x10, idle)
    if menu_held or clock_bench in ("right", "both"):
        store(gpio_b + 0x10, 0xffff & ~(int(menu_held) << 7) &
              ~(int(clock_bench in ("right", "both")) << 14))
    if f3_held or clock_bench in ("left", "both"):
        store(gpio_c + 0x10, idle_c & ~(int(f3_held) << 5) &
              ~(int(clock_bench in ("left", "both")) << 1))
    store(RSR, reset_flags)
    if retained:
        cpu.mem_write(REPORT, retained)

    # Model blank 16 MiB NOR. The format case also checks real SPI commands
    # and the FAT volume that the linked Recovery writes through them.
    assert not check_recovery_format or recovery
    flash_bytes = 16 << 20
    factory_volume_bytes = 14 << 20
    flash_media = bytearray(b"\xff") * flash_bytes if check_recovery_format else None
    if flash_media is not None:
        flash_media[0] = 0  # Force a physical-model erase of the first block.
        flash_media[factory_volume_bytes] = 0x5a
    flash_command = bytearray()
    flash_write_enabled = False
    format_hold_at = last_flash_write = None
    spi = 0x40013400
    command = byte = spi_address = 0
    sfdp = bytearray(b"\xff" * (0x20 + 44))
    sfdp[:16] = b"SFDP\x06\x01\x00\xff\x00\x06\x01\x0b\x20\x00\x00\xff"
    sfdp[0x20:0x20 + 44] = bytes(44)
    struct.pack_into("<I", sfdp, 0x24, flash_bytes * 8 - 1)
    sfdp[0x20 + 28:0x20 + 30] = bytes((12, 0x20))
    sfdp[0x20 + 40] = 0x80
    tick = 0
    first_probe = detection_tick = None
    identified = False

    def spi_transfer(_, access, address, size, value, data):
        nonlocal command, byte, spi_address, first_probe, detection_tick, identified
        if access == uc.UC_MEM_WRITE:
            if address == spi + 0x0c and value & (1 << 22):  # CFG2.MASTER
                assert value & (1 << 26) and read(spi) & (1 << 12), "software SS must be idle before master mode"
            if address == spi + 4:
                command = byte = spi_address = 0
                flash_command.clear()
            elif address == spi + 0x20:
                if check_recovery_format:
                    flash_command.append(value & 0xff)
                if not byte:
                    command = value
                    if recovery and command in (0x06, 0x02, 0x20):
                        assert check_recovery_format and format_hold_at is not None and tick - format_hold_at >= 1500, (
                            "recovery wrote flash before the confirmed hold")
                if command in (0x5a, 0x03) and 1 <= byte <= 3:
                    spi_address = (spi_address << 8) | value
                byte += 1
        elif address == spi + 0x14:
            store(address, 11)
        elif address == spi + 0x30:
            response = 0xff
            if command == 5 and byte == 2:
                if first_probe is None:
                    first_probe = tick
                elif flash_delay_ms and detection_tick is None:
                    assert read(LTDC + 0x18) & 1, "LCD disabled during flash detection"
                    address_fb = read(LTDC + 0xac)
                    row = bytes(cpu.mem_read(address_fb + 320 * 12 * 2, 320 * 16 * 2))
                    assert any(row), "flash retry started without visible detection text"
                    detection_tick = tick
                response = 0xff if tick - first_probe < flash_delay_ms else (2 if flash_write_enabled else 0)
            elif command == 0x03 and byte >= 5 and flash_media is not None:
                response = flash_media[spi_address + byte - 5]
            elif command == 0x9f and 2 <= byte <= 4:
                response = (0xef, 0x40, 0x18)[byte - 2]
                identified = True
            elif recovery and command == 0x5a and byte >= 6:
                offset = spi_address + byte - 6
                if offset < len(sfdp):
                    response = sfdp[offset]
            store(address, response)
    cpu.hook_add(uc.UC_HOOK_MEM_READ | uc.UC_HOOK_MEM_WRITE, spi_transfer, begin=spi, end=spi + 0x30)

    def finish_flash_transfer(_, access, address, size, value, data):
        nonlocal flash_write_enabled, last_flash_write
        if not value & (1 << 4) or not flash_command:  # Active-low SPI chip select.
            return
        opcode = flash_command[0]
        if opcode == 0x06:
            flash_write_enabled = True
        elif opcode in (0x02, 0x20):
            assert flash_write_enabled, "missing NOR write enable"
            flash_write_enabled = False
            at = int.from_bytes(flash_command[1:4], "big")
            if opcode == 0x20:
                assert at % 4096 == 0 and at + 4096 <= factory_volume_bytes
                flash_media[at:at + 4096] = b"\xff" * 4096
            else:
                data = flash_command[4:]
                assert at % 256 == 0 and 1 <= len(data) <= 256 and at + len(data) <= factory_volume_bytes
                for offset, value in enumerate(data):
                    assert flash_media[at + offset] & value == value, "NOR page programmed without erasing"
                    flash_media[at + offset] &= value
            last_flash_write = tick

    def formatted_volume_ready():
        if flash_media[510:512] != b"\x55\xaa":
            return False
        if flash_media[43:54] != b"FLASH      ":
            return False
        sector_bytes = struct.unpack_from("<H", flash_media, 11)[0]
        reserved = struct.unpack_from("<H", flash_media, 14)[0]
        fats = flash_media[16]
        sectors, fat_sectors = struct.unpack_from("<HxH", flash_media, 19)
        sectors = sectors or struct.unpack_from("<I", flash_media, 32)[0]
        assert sector_bytes == 4096 and sector_bytes * sectors == factory_volume_bytes
        root = (reserved + fats * fat_sectors) * sector_bytes
        assert flash_media[factory_volume_bytes] == 0x5a, "data outside the volume changed"
        return any(flash_media[entry:entry + 11] == b"FIRMWARE   " and flash_media[entry + 11] & 0x10
                   for entry in range(root, root + sector_bytes, 32))

    def request_reset(_, access, address, size, value, data):
        if value & 4:
            cpu.emu_stop()
    cpu.hook_add(uc.UC_HOOK_MEM_WRITE, request_reset, begin=AIRCR, end=AIRCR)
    if failure == "core":
        cpu.hook_add(uc.UC_HOOK_MEM_READ, lambda *_: store(0x52002000, 0), begin=0x52002000, end=0x52002000)

    def map_peripheral(_, access, address, size, value, data):
        if 0x40000000 <= address < 0x60000000 and access in (uc.UC_MEM_READ_UNMAPPED, uc.UC_MEM_WRITE_UNMAPPED):
            cpu.mem_map(address & ~0xfff, 4096)
            return True
        return False

    def clock_status(_, access, address, size, value, data):
        value = read(address)
        if address == RCC:
            # Clock readiness follows enable. The HSI divider completes immediately.
            for enable, ready in ((0, 2), (16, 17), (24, 25), (26, 27), (28, 29)):
                value = (value & ~(1 << ready)) | (((value >> enable) & 1) << ready)
            if clock_fault == "crystal":
                value &= ~(1 << 17)
            if clock_fault == "pll":
                value &= ~(1 << 25)
            if failure == "panel":
                value &= ~(1 << 29)
            store(address, value | (1 << 5))
        elif address == RCC + 0x10:
            source = value & 7
            if clock_fault == "switch" and source == 3:
                source = 0
            store(address, (value & ~0x38) | (source << 3))

    def voltage_status(_, access, address, size, value, data):
        scale = 0 if clock_fault == "voltage" else read(PWR + 0x18) & 0xc000
        store(address, scale | (1 << 13))

    def clock_switch(_, access, address, size, value, data):
        if value & 7 == 3 and read(address) & 7 != 3:
            assert read(PWR + 0x04) & 0xe000 == 0xe000, "PLL selected before VOS0"
            assert read(0x52002000) & 0x3f == 0x25, "unsafe flash timing"
            assert read(RCC) & (1 << 25), "PLL1 not locked"
            bus = read(RCC + 0x18) & 0xf7f
            if check_power_saver:
                assert bus in (0x40, 0x840)
            else:
                assert bus == (0x840 if clock_bench == "right" else 0x40)
            assert read(RCC + 0x1c) & 0x770 == 0x440
            assert read(RCC + 0x20) & 0x70 == 0x40

    fifo = deque()

    def uart_read(_, access, address, size, value, data):
        if address == UART5 + 0x1c:
            store(address, 0xc0 | (0x20 if fifo else 0))
        elif address == UART5 + 0x24 and fifo:
            store(address, fifo.popleft())

    uart_irq_enabled = False

    def irq_enable(_, access, address, size, value, data):
        nonlocal uart_irq_enabled
        if value & (1 << (UART5_IRQ % 32)) and address in (0xe000e104, 0xe000e184):
            uart_irq_enabled = address == 0xe000e104

    latch_words = []
    latch_data = 0
    latch_shift = 0
    latch_bits = 0

    def latch_write(_, access, address, size, value, user_data):
        nonlocal latch_data, latch_shift, latch_bits
        if value & (1 << 1):
            latch_data = 1
        if value & (1 << (16 + 1)):
            latch_data = 0
        if value & (1 << 7):
            latch_shift = (latch_shift << 1) | latch_data
            latch_bits += 1
        if value & (1 << 3):
            assert latch_bits == 16
            latch_words.append(latch_shift)
            latch_bits = latch_shift = 0

    if recovery:
        gpio_e_bsrr = 0x58021018
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, latch_write, begin=gpio_e_bsrr, end=gpio_e_bsrr)
        if check_recovery_format:
            cpu.hook_add(uc.UC_HOOK_MEM_WRITE, finish_flash_transfer, begin=gpio_e_bsrr, end=gpio_e_bsrr)
    cpu.hook_add(uc.UC_HOOK_MEM_UNMAPPED, map_peripheral)
    cpu.hook_add(uc.UC_HOOK_MEM_READ, clock_status, begin=RCC, end=RCC + 0x10)
    cpu.hook_add(uc.UC_HOOK_MEM_WRITE, clock_switch, begin=RCC + 0x10, end=RCC + 0x10)
    cpu.hook_add(uc.UC_HOOK_MEM_READ, voltage_status, begin=PWR + 4, end=PWR + 4)
    cpu.hook_add(uc.UC_HOOK_MEM_READ, uart_read, begin=UART5 + 0x1c, end=UART5 + 0x24)
    cpu.hook_add(uc.UC_HOOK_MEM_WRITE, irq_enable, begin=0xe000e104, end=0xe000e184)
    splash_address = reset_at = released_at = None

    def panel_reset(_, access, address, size, value, data):
        nonlocal reset_at, released_at
        if value & (1 << (13 + 16)):
            reset_at = tick
        if value & (1 << 13):
            assert reset_at is not None and tick - reset_at >= 49, "LCD reset pulse was shortened"
            released_at = tick

    def backlight(_, access, address, size, value, data):
        nonlocal splash_address
        if not value or splash_address is not None:
            return
        assert read(LTDC + 0x18) & 1, "backlight enabled before scanout"
        assert released_at is not None and tick - released_at >= 9, "LCD settle time was shortened"
        assert uart_irq_enabled, "meter UART must be receiving while the splash is shown"
        assert not read(timing + BOOT_STAGES * 4) & (1 << FRAME), "boot skipped the splash"
        splash_address = read(LTDC + 0xac)
        assert any(cpu.mem_read(splash_address + 100 * 640, 19 * 640)), "splash title was not drawn"
        assert any(cpu.mem_read(splash_address + 131 * 640, 8 * 640)), "splash status was not drawn"
        assert any(cpu.mem_read(splash_address + 2 * (320 + 291), 2)), "battery placeholder missing"
        assert not any(cpu.mem_read(splash_address + 11 * 640, 85 * 640)), "unexpected pixels above the splash"

    if not recovery:
        reset_pin = gpio_c + 0x18
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, panel_reset, begin=reset_pin, end=reset_pin)
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, backlight, begin=BACKLIGHT_PWM, end=BACKLIGHT_PWM)
    cpu.mem_write(FLASH, image)
    warm = divider != 0
    store(RCC, 1 | (divider << 3) | (0x15000000 if warm else 0))
    store(RCC + 0x10, 3 if warm else 0)  # inherited PLL1 system clock
    store(RCC + 0x28, 1 if warm else 0)  # CSI shared PLL source
    store(PWR + 0x0c, 2 if warm else 6)  # LDO, unlocked on cold boot
    store(SCR, 6 if warm else 0)
    cpu.reg_write(arm.UC_ARM_REG_MSP, 0x20001000 if warm else read(FLASH))
    cpu.reg_write(arm.UC_ARM_REG_PSP, 0x20001800)
    cpu.reg_write(arm.UC_ARM_REG_CONTROL, 2 if warm else 0)
    cpu.reg_write(arm.UC_ARM_REG_BASEPRI, 0x10 if warm else 0)
    cpu.reg_write(arm.UC_ARM_REG_FAULTMASK, int(warm))
    cpu.reg_write(arm.UC_ARM_REG_XPSR, 0x01000000)

    def interrupt(slot):
        # Execute the linked ISR in the foreground context. Restore registers on
        # return, preserving its writes to RAM. Exception stacking is unmodeled.
        saved = cpu.context_save()
        sentinel = 0x081f0000
        cpu.reg_write(arm.UC_ARM_REG_LR, sentinel | 1)
        cpu.emu_start(read(read(VTOR) + 4 * slot), sentinel, count=10000)
        if cpu.reg_read(arm.UC_ARM_REG_PC) != sentinel:
            raise ValueError(f"vector {slot} failed to return")
        cpu.context_restore(saved)

    if generator_clock:
        tim6, tim13, dac2, bdma2 = 0x40001000, 0x40001c00, 0x58003400, 0x58025408
        # The model does not advance the DMA ring or generate an underrun. DAC2's
        # underrun bit clears on a write of one, so keep it clear on firmware reads.
        cpu.hook_add(uc.UC_HOOK_MEM_READ, lambda *_: store(dac2 + 0x34, 0),
                     begin=dac2 + 0x34, end=dac2 + 0x34)
        generator_cases = iter(((100, KEY_LEFT, 9), (1000, KEY_RIGHT, 9), (10000, KEY_RIGHT, 9), (1000, KEY_RANGE, 1)))
        generator_results = []
        generator_stage = "configure"

    if scope_symbols:
        dma_stage = "select"
        streamed_samples = 0
        cpu.mem_map(0x40010000, 4096)  # TIM1 and TIM8
        def call_linked(symbol, *args, instance="scope"):
            saved = cpu.context_save()
            cpu.reg_write(arm.UC_ARM_REG_R0, scope_symbols[instance])
            for register, arg in zip((arm.UC_ARM_REG_R1, arm.UC_ARM_REG_R2, arm.UC_ARM_REG_R3), args):
                cpu.reg_write(register, arg)
            sentinel = 0x081f0000
            cpu.reg_write(arm.UC_ARM_REG_LR, sentinel | 1)
            cpu.emu_start(scope_symbols[symbol] | 1, sentinel, count=50000)
            assert cpu.reg_read(arm.UC_ARM_REG_PC) == sentinel
            result = cpu.reg_read(arm.UC_ARM_REG_R0)
            cpu.context_restore(saved)
            return result

        def select_fastest_streaming_timebase():
            # Allow enough Left presses to reach 2 us/div from the boot default.
            for _ in range(12):
                call_linked("key", KEY_LEFT, 1, tick)

        def select_10_us_timebase():
            call_linked("key", KEY_RIGHT, 1, tick)  # 2 to 5 us/div.
            call_linked("key", KEY_RIGHT, 1, tick)  # 5 to 10 us/div.

        def stream_scope_block(period):
            nonlocal streamed_samples
            control = read(DMA1 + 0x10)
            assert control & 1 and control & (1 << 18), "streaming DMA needs a double buffer"
            count = read(DMA1 + 0x14)
            target = read(DMA1 + (0x20 if control & DMA_TARGET1 else 0x1c))
            assert 0 < count <= 65535 and target & 63 == 0
            # Packed, signed 8-bit lanes. Send different input shapes on both channels.
            data = bytearray()
            for sample in range(streamed_samples, streamed_samples + count):
                data.extend(((56 if sample % 128 < 64 else -56) & 255, (sample % 67 - 33) & 255))
            cpu.mem_write(target, bytes(data))
            streamed_samples += count
            store(0x40000c24, read(0x40000c24) + (count * period + 199) // 200)
            store(DMA1 + 0x10, control ^ DMA_TARGET1)
            store(DMA1, 1 << 5)
            interrupt(16 + DMA1_STREAM0_IRQ)
            store(DMA1, 0)

        def cycle_read(_, access, address, size, value, data):
            store(address, (read(address) + 100) & 0xffffffff)

        cpu.hook_add(uc.UC_HOOK_MEM_READ, cycle_read, begin=0xe0001004, end=0xe0001004)

    def service_lcd_reload():
        if read(LTDC + 0x24) & 2:
            store(LTDC + 0x24, 0)
            store(LTDC + 0x38, 8)
            interrupt(16 + 88)

    xy_draws = 0
    if xy_smoothing is not None:
        stack_floor = scope_symbols["bss_end"]
        stack_top = scope_symbols["stack"]
        draw_xy = scope_symbols["draw_xy"]

        def entered_xy(*_):
            nonlocal xy_draws
            xy_draws += 1

        def check_xy_stack(_, access, address, size, value, data):
            if xy_draws:
                assert cpu.reg_read(arm.UC_ARM_REG_SP) >= stack_floor, "X–Y rendering crossed the stack boundary"

        cpu.hook_add(uc.UC_HOOK_CODE, entered_xy, begin=draw_xy, end=draw_xy)
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, check_xy_stack, begin=0x20000000, end=stack_floor - 1)

    pc = read(FLASH + 4)
    injected = False
    fps_start = None
    key_step = 0
    recovery_step = 0
    recovery_tick = 0
    recovery_home = confirmation = None
    flash_info_step = 0
    flash_info_home = None
    limit = 16000 if check_recovery_format else 6000
    for _ in range(limit):
        cpu.emu_start(pc | 1, 0, count=4000)
        pc = cpu.reg_read(arm.UC_ARM_REG_PC)
        if read(AIRCR) & 4:
            assert failure in ("core", "panel")
            assert read(REPORT + 12) == (2 if failure == "core" else 3)
            assert read(REPORT + 16) == (1 if failure == "core" else 3)
            return bytes(cpu.mem_read(REPORT, 64))
        masks = (arm.UC_ARM_REG_PRIMASK, arm.UC_ARM_REG_BASEPRI, arm.UC_ARM_REG_FAULTMASK)
        enabled = not any(cpu.reg_read(mask) for mask in masks)
        if enabled and read(SYSTICK) & 3 == 3:
            interrupt(15)
            tick += 1
        if enabled and splash_address is not None and (not injected or
                (scope_symbols and dma_stage == "xy stream")):
            service_lcd_reload()
        if check_recovery_format and recovery_step == 4 and latch_words[-1] == 0:
            return
        if recovery and tick > 350 and read(LTDC + 0x18) & 1:
            address = read(LTDC + 0xac)
            header = bytes(cpu.mem_read(address + 16 * 640, 32 * 640))
            assert any(header), "recovery menu was not drawn"
            assert not uart_irq_enabled, "meter UART interrupt armed during recovery"
            if (recovery_step or flash_info_step) and tick - recovery_tick < 150:
                continue
            recovery_tick = tick
            if not check_recovery_format and flash_info_step < 3:
                if flash_info_step == 0:
                    flash_info_home = header
                    store(gpio_c + 0x10, idle_c & ~(1 << 3))  # F2 opens Flash Info.
                elif flash_info_step == 1:
                    assert header != flash_info_home, "F2 did not open Flash Info"
                    store(gpio_c + 0x10, idle_c)
                    store(gpio_b + 0x10, 0xffef)  # F4 returns home.
                else:
                    assert header == flash_info_home, "F4 did not leave Flash Info"
                    store(gpio_b + 0x10, 0xffff)
                flash_info_step += 1
                continue
            if check_recovery_format and recovery_step >= 2:
                if recovery_step == 2:
                    assert header == confirmation and not flash_write_enabled and last_flash_write is None
                    store(gpio_c + 0x10, idle_c & ~(1 << 2))
                    format_hold_at = tick
                    recovery_step = 3
                elif (recovery_step == 3 and last_flash_write is not None and
                      tick - last_flash_write >= 150 and formatted_volume_ready()):
                    store(gpio_c + 0x10, idle_c)
                    store(gpio_b + 0x10, 0xffef)  # F4 powers off from Format Complete.
                    recovery_step = 4
                continue
            if recovery_step == 0:
                assert latch_words == [0x1600]
                recovery_home = header
                store(gpio_c + 0x10, idle_c & ~(1 << 2))  # F1 opens the format confirmation.
            elif recovery_step == 1:
                assert header != recovery_home, "F1 did not open the format confirmation"
                confirmation = header
                store(gpio_c + 0x10, idle_c)
            elif recovery_step == 2:
                assert header == confirmation, "Releasing F1 changed the confirmation"
                store(gpio_c + 0x10, idle_c & ~(1 << 2))  # A short second press must not format.
            elif recovery_step == 3:
                assert header == confirmation, "Tapping F1 changed the confirmation"
                store(gpio_c + 0x10, idle_c)
                store(gpio_b + 0x10, 0xffef)  # F4 cancels.
            elif recovery_step == 4:
                assert header == recovery_home, "F4 did not cancel the format"
                return
            recovery_step += 1
            continue
        reached = read(timing + 4 * BOOT_STAGES)
        if reached & (1 << METER_PACKET):
            if not injected or fifo:
                raise ValueError("meter packet milestone without a consumed UART packet")
            if junction_symbol:
                if not junction:
                    continue
                assert junction == [(1, 800)], "unexpected factory-compensated startup temperature"
                return
            if generator_clock:
                if generator_stage == "configure":
                    if not generator_results:
                        store(gpio_b + 0x10, 0xffff)
                        store(gpio_c + 0x10, idle_c)
                        call_linked("gen_show", 1, instance="generator")
                    case = next(generator_cases, None)
                    if case is None:
                        return generator_results
                    frequency, key, presses = case
                    pwm = key == KEY_RANGE
                    for _ in range(presses):
                        call_linked("gen_key", key, instance="generator")
                    assert call_linked("output", 1, instance="generator")
                    generator_stage = "running"
                elif generator_stage == "running":
                    timer = tim13 if pwm else tim6
                    if not read(timer) & 1:
                        continue
                    divisor = (read(timer + 0x28) + 1) * (read(timer + 0x2c) + 1)
                    assert read(SYSTICK + 4) == generator_clock // 1000 - 1, "generator changed the fixed boot clock"
                    if pwm:
                        assert not read(tim6) & 1 and not read(bdma2) & 1
                        assert read(tim13 + 0x20) & 1, "PWM output was not enabled"
                        assert read(tim13 + 0x34) * 2 == read(tim13 + 0x2c) + 1, "incorrect PWM duty"
                        points = 1
                    else:
                        assert read(tim6 + 4) & 0x70 == 0x20, "DAC playback needs the TIM6 update trigger"
                        assert read(dac2) & 0x1017 == 0x1017, "DAC, trigger, or DMA requests were disabled"
                        assert read(bdma2) & 0xb1 == 0xb1 and read(bdma2 + 8) == dac2 + 8
                        points = read(bdma2 + 4)
                        assert 28 <= points <= 1024
                        table = struct.unpack(f"<{points}H", cpu.mem_read(read(bdma2 + 12), points * 2))
                        assert min(table) < 1000 and 3000 < max(table) <= 4095, "DAC waveform table was not populated"
                    assert divisor * points * frequency == generator_clock, "programmed output has the wrong frequency"
                    generator_results.append((frequency, points, generator_clock // divisor, pwm))
                    assert call_linked("output", 0, instance="generator")
                    generator_stage = "stop"
                elif not (read(tim6) & 1 or read(tim13) & 1 or read(bdma2) & 1 or read(dac2) & 1):
                    generator_stage = "configure"
                continue
            if scope_symbols:
                if xy_smoothing is not None:
                    if dma_stage == "select":
                        assert call_linked("burst", 0)
                        assert call_linked("select", 1)
                        select_fastest_streaming_timebase()
                        select_10_us_timebase()
                        # Supply both ADC lanes before opening the view picker.
                        call_linked("adc_gains", 120, 150, 0)
                        call_linked("enable_channel", 0, 1)
                        call_linked("enable_channel", 1, 1)
                        call_linked("key", KEY_F4, 1, tick)
                        for _ in range(16):
                            call_linked("key", KEY_UP, 1, tick)
                        for _ in range(8):  # Scope::ViewRow, starting at the first Analyze row.
                            call_linked("key", KEY_DOWN, 1, tick)
                        call_linked("key", KEY_RIGHT, 1, tick)
                        call_linked("key", KEY_F4, 1, tick)
                        call_linked("waveform_aa", int(xy_smoothing))
                        dma_stage = "xy stream"
                    elif read(0x4001000c) & (1 << 10):
                        if xy_draws >= 4:
                            watermark = bytes(cpu.mem_read(stack_floor, stack_top - stack_floor))
                            # StackWatermark::Fill in src/stack_watermark.hpp.
                            untouched = struct.pack("<I", 0x7ac391e5)
                            margin = next(i for i in range(0, len(watermark), 4) if watermark[i:i + 4] != untouched)
                            assert margin, "X–Y rendering exhausted the stack watermark"
                            return margin
                        stream_scope_block(read(0x4001002c) + 1)
                    continue
                if check_power_saver:
                    source = read(RCC + 0x10) & 0x3f
                    if dma_stage == "select" and source == 0:
                        assert read(RCC) & (1 << 25), "Power Saver stopped the boost PLL"
                        assert read(0x40000c28) == 63 and read(0x40014028) == 63
                        assert call_linked("burst", 0)
                        assert call_linked("select", 1)
                        select_fastest_streaming_timebase()
                        for _ in range(4):
                            call_linked("key", KEY_RIGHT, 1, tick)
                        dma_stage = "slow stream"
                    if read(0x4001000c) & (1 << 10):
                        ticks = read(0x4001002c) + 1
                        if dma_stage == "slow stream":
                            assert source == 0x1b and read(RCC + 0x18) & 0xf00 == 0x800
                            assert ticks == 131, "50 us/div must arm at 100 MHz"
                            assert read(0x40000c28) == 99 and read(0x40014028) == 99
                            store(0x40000c24, 0x12345678)
                            select_fastest_streaming_timebase()
                            dma_stage = "boosted stream"
                        # The 50 us/div DMA may still be armed until the main loop handles the change.
                        elif dma_stage == "boosted stream" and ticks != 131:
                            assert source == 0x1b and ticks == 11, "2 us/div must arm at 200 MHz"
                            assert read(0x40000c28) == 199 and read(0x40014028) == 199
                            assert read(0x40000c24) == 0x12345678, "clock switch lost the TIM5 timestamp"
                            assert call_linked("select", 0)
                            dma_stage = "return to meter"
                    if dma_stage == "return to meter" and source == 0:
                        assert not read(0x4001000c) & (1 << 10), "capture must stop before returning to 64 MHz"
                        assert call_linked("output", 1, instance="generator")
                        dma_stage = "boost for generator"
                    elif dma_stage == "boost for generator" and read(0x40001000) & 1:
                        assert source == 0x1b and read(RCC + 0x18) & 0xf00 == 0, "DAC must start at 200 MHz"
                        assert call_linked("output", 0, instance="generator")
                        dma_stage = "stop generator"
                    elif dma_stage == "stop generator" and source == 0:
                        assert not read(0x40001000) & 1, "DAC must stop before returning to 64 MHz"
                        return
                    continue
                if dma_stage == "select":
                    assert call_linked("burst", 0)  # Exercise continuous streaming recovery.
                    assert call_linked("select", 1)
                    select_fastest_streaming_timebase()
                    dma_stage = "fast"
                elif dma_stage == "fault":
                    reason = call_linked("fault")
                    if bytes(cpu.mem_read(reason, 12)).startswith(b"DMA TIMEOUT"):
                        select_10_us_timebase()
                        dma_stage = "rearm"
                elif read(0x4001000c) & (1 << 10):
                    # TIM1 CC2 DMA request is armed. Check the programmed sample period.
                    ticks = read(0x4001002c) + 1
                    if dma_stage == "fast" and ticks == 11:
                        assert read(0x40020024) & 4  # FIFO enabled for the fast plan.
                        dma_stage = "reduced"
                    elif dma_stage == "reduced" and ticks == 27:
                        dma_stage = "fault"
                    elif dma_stage == "rearm" and ticks == 53:
                        return
                # Withhold DMA completions to exercise recovery in the linked driver.
                continue
            if menu_held:
                # Model vertical blank reloads and a scanline below the overlay.
                store(LTDC + 0x44, 100)
                if enabled:
                    service_lcd_reload()
                if tick - fps_start < 1500:
                    continue
                address = read(LTDC + 0xac)
                # Numeral ink above the midline distinguishes a sampled rate from "-- FPS".
                assert any(any(cpu.mem_read(address + (320 * y + 274) * 2, 17 * 2)) for y in range(23, 25))
            if failure in ("fault", "stacking-fault"):
                # Enter the linked fault vector with synthetic peripheral fault status.
                cfsr = 0x9200 if failure == "stacking-fault" else 0x8200
                store(0xe000ed28, cfsr)
                store(0xe000ed2c, 0x40000000)
                store(0xe000ed38, 0x12345678)
                sp = 0x20018000
                store(sp + 20, 0x08022055)
                store(sp + 24, 0x08022400)
                store(sp + 28, 0x01000000)
                cpu.reg_write(arm.UC_ARM_REG_MSP, sp)
                cpu.reg_write(arm.UC_ARM_REG_LR, 0xfffffff9)
                cpu.reg_write(arm.UC_ARM_REG_IPSR, 3)
                cpu.emu_start(read(read(VTOR) + 12), 0, count=1000)
                assert read(AIRCR) & 4
                expected_frame = (0, 0) if failure == "stacking-fault" else (0x08022400, 0x08022055)
                assert (read(REPORT + 56), read(REPORT + 60)) == expected_frame
                assert [read(REPORT + n) for n in (12, 16, 24, 28, 32, 40)] == [1, 7, 3, cfsr, 0x40000000, 0x12345678]
            elif retained and reset_flags & (1 << 23):
                assert read(REPORT + 12) == 0 and read(REPORT + 44) == 0
            elif retained:
                if key_step == 0:
                    assert read(REPORT + 44) == 1 and read(REPORT + 20) == reset_flags, struct.unpack("<16I", cpu.mem_read(REPORT, 64))
                    assert read(REPORT + 12) == (4 if reset_flags == WATCHDOG_RESET else struct.unpack_from("<I", retained, 12)[0])
                # An unrelated key (F2) must leave the modal open. A fresh F1 confirms.
                if key_step == 1:
                    store(gpio_c + 0x10, idle_c & ~(1 << 3))
                if key_step == 30:
                    assert read(REPORT + 44) == 1
                    store(gpio_c + 0x10, idle_c)
                if key_step == 60:
                    store(gpio_c + 0x10, idle_c & ~(1 << 2))
                if key_step < 100:
                    key_step += 1
                    continue
                assert read(REPORT + 44) == 0
            return bytes(cpu.mem_read(REPORT, 64))
        if not injected and reached & (1 << FRAME):
            if read(VTOR) != FLASH or read(SCR) & 6 or not enabled:
                raise ValueError("inherited exception or sleep state at first frame")
            pll_source = read(RCC + 0x28)
            pll_config = read(RCC + 0x2c)
            pll_dividers = read(RCC + 0x40)
            crystal = clock_fault is None and clock_bench != "left"
            source = read(RCC + 0x10) & 0x3f
            if crystal and clock_bench is None:
                assert source in (0, 0x1b)
            else:
                assert source == (0x1b if crystal else 0)
            core_hz = (100000000 if read(RCC + 0x18) & 0x800 else 200000000) if source else 64000000
            if clock_bench is not None:
                assert core_hz == (100000000 if clock_bench == "right" and crystal else 200000000 if crystal else 64000000)
            assert read(SYSTICK + 4) == core_hz // 1000 - 1
            assert read(0x40000c28) == core_hz // 1000000 - 1  # TIM5 reference tick
            assert read(0x40014028) == core_hz // 1000000 - 1  # Backlight PWM
            assert read(RCC) & 0x18 == 0  # UART and internal ADC retain 64 MHz HSI.
            if crystal:
                assert (pll_source >> 4) & 63 == 5
                assert read(RCC + 0x30) & 0xffff == 79 | (1 << 9)
                assert pll_config & ((3 << 2) | 3 | (1 << 16)) == (2 << 2) | (1 << 16)
            else:
                assert not read(RCC) & (3 << 24), "PLL1 running after fallback"
            if (pll_source & 3 != (2 if crystal else 0) or (pll_source >> 20) & 63 != (5 if crystal else 24) or
                    pll_dividers & 511 != (39 if crystal else 74) or (pll_dividers >> 24) & 127 != 9 or
                    not pll_config & (1 << 24) or not read(RCC) & (1 << 29)):
                raise ValueError("expected a locked 20 MHz PLL3R clock for the LCD")
            if not read(LTDC + 0x18) & 1:
                raise ValueError("LCD controller disabled at first frame")
            address = read(LTDC + 0xac)
            assert splash_address is not None
            assert (address == splash_address) == bool(flash_delay_ms), "unexpected startup frame buffer sequence"
            framebuffer = cpu.mem_read(address, 320 * 240 * 2)
            # Graphite is the factory default. FPS uses its important/status red.
            red = (255 >> 3) << 11 | (137 >> 2) << 5 | (137 >> 3)
            fps_visible = any(struct.pack("<H", red) in framebuffer[(y * 320 + 274) * 2:(y * 320 + 315) * 2]
                              for y in range(23, 30))
            assert fps_visible == (menu_held or clock_bench is not None), "unexpected FPS overlay state on first frame"
            if menu_held:
                fps_start = tick
                store(0x58020410, 0xffff)
            if flash_delay_ms:
                assert detection_tick is not None
                border = framebuffer[(320 * 46 + 12) * 2:(320 * 46 + 308) * 2]
                notice_visible = len(set(struct.unpack("<296H", border))) == 1 and border[:2] != framebuffer[:2]
                assert notice_visible != identified
                if flash_delay_ms > 3000:
                    assert not identified and tick - detection_tick >= 3000
                else:
                    assert identified and tick - detection_tick < 3000
            if len(set(struct.unpack("<76800H", framebuffer))) < 4:
                raise ValueError("scanout buffer has no recognizable UI color variation")
            if not uart_irq_enabled or read(UART5) & 0x25 != 0x25:
                raise ValueError("meter UART receive interrupt is disabled")
            fifo.extend(OVERLOAD)
            interrupt(16 + UART5_IRQ)
            injected = True
    if check_recovery_format:
        raise ValueError(f"ZT703S Recovery format test timed out in step {recovery_step}")
    if generator_clock:
        raise ValueError(f"generator test timed out in {generator_stage} at {generator_clock} Hz")
    if scope_symbols:
        raise ValueError(f"scope recovery timed out while waiting for {dma_stage}")
    raise ValueError(f"boot timed out at PC {pc:#010x}, reached {reached:#x}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--recovery", choices=("standalone",))
    parser.add_argument("--clock-bench", action="store_true")
    args = parser.parse_args()
    symbols = subprocess.check_output([args.nm, str(args.image.with_suffix(".elf"))], text=True)
    timing = next(int(line.split()[0], 16) for line in symbols.splitlines() if line.endswith(" carlosc_boot_timing"))
    image = args.image.read_bytes()
    if args.clock_bench:
        names = {line.split()[-1]: int(line.split()[0], 16) for line in symbols.splitlines() if len(line.split()) == 3}
        generator_symbols = {key: names[symbol] for key, symbol in (
            ("generator", "_ZN12_GLOBAL__N_116generatorStorageE"),
            ("gen_show", "_ZN4carl9Generator4showEb"),
            ("gen_key", "_ZN4carl9Generator3keyENS_3KeyE"),
            ("output", "_ZN4carl9Generator15configureOutputEb"))}
        for keys, frequency in (("none", 200), ("left", 64), ("right", 100), ("both", 200)):
            if keys == "both":
                check_boot(image, timing, 0, clock_bench=keys)
            else:
                outputs = check_boot(image, timing, 0, clock_bench=keys, scope_symbols=generator_symbols,
                                     generator_clock=frequency * 1000000)
                for hz, points, sample_rate, pwm in outputs:
                    description = "50% PWM" if pwm else f"DAC sine, {points} points at {sample_rate:,} S/s"
                    print(f"Clock bench at {frequency} MHz: {hz:,} Hz {description} armed and stopped")
            print(f"Clock bench boot with {keys}: {frequency} MHz, LCD and meter UART verified")
        check_boot(image, timing, 0, clock_bench="right", clock_fault="pll")
        print("Clock bench with failed PLL: 64 MHz fallback, LCD and meter UART verified")
        return
    if args.recovery:
        check_boot(image, timing, 0, recovery=args.recovery)
        print("ZT703S Recovery opened Flash Info and cancelled format without writing to flash")
        if args.recovery == "standalone":
            check_boot(image, timing, 0, recovery=args.recovery, check_recovery_format=True)
            print("ZT703S Recovery formatted simulated flash and verified the FLASH volume and firmware directory")
        return
    names = {line.split()[-1]: int(line.split()[0], 16) for line in symbols.splitlines() if len(line.split()) == 3}
    check_boot(image, timing, 0, junction_symbol=names["_ZN4carl5Meter14setMcuJunctionEbi"])
    print("ZT703S startup junction measured VREFINT and the temperature sensor in order")
    scope_symbols = {key: names[symbol] for key, symbol in (
        ("scope", "_ZN12_GLOBAL__N_110scopeStateE"), ("select", "_ZN4carl5Scope12selectScreenEb"),
        ("burst", "_ZN4carl5Scope18configureBurstRateENS0_9BurstRateE"),
        ("key", "_ZN4carl5Scope3keyENS_3KeyEjm"), ("fault", "_ZNK4carl5Scope14inputFaultTextEv"),
        ("generator", "_ZN12_GLOBAL__N_116generatorStorageE"), ("output", "_ZN4carl9Generator15configureOutputEb"),
        ("timing", "carlosc_timing"))}
    check_boot(image, timing, 0, scope_symbols=scope_symbols)
    xy_symbols = dict(scope_symbols, **{key: names[symbol] for key, symbol in (
        ("bss_end", "_bssEnd"), ("stack", "_stack"), ("adc_gains", "_ZN4carl5Scope11setAdcGainsEttb"),
        ("enable_channel", "_ZN4carl5Scope20changeChannelEnabledEjb"),
        ("waveform_aa", "_ZN4carl5Scope19configureWaveformAaEb"))})
    xy_symbols["draw_xy"] = next(address & ~1 for symbol, address in names.items() if "6drawXYE" in symbol)
    for smoothing in (False, True):
        margin = check_boot(image, timing, 0, scope_symbols=xy_symbols, xy_smoothing=smoothing)
        print(f"ZT703S X–Y with smoothing {'on' if smoothing else 'off'} left {margin:,} stack bytes")
    check_boot(image, timing, 0, f3_held=True)
    print("ZT703S main firmware reaches the meter when F3 is held at boot")
    check_boot(image, timing, 0, scope_symbols=scope_symbols, check_power_saver=True)
    print("ZT703S CPU Power Saver: 64 MHz Meter, 100 MHz at 50 us/div, 200 MHz at 2 us/div, then back to Meter")
    print("ZT703S generator enabled at 200 MHz and stopped before returning to 64 MHz")
    print("2 us/div DMA timeout retried at 7.41 MS/s; changing to 10 us/div rearmed after a persistent fault")
    check_boot(image, timing, 0, menu_held=True)
    print("Holding MENU at power-on displayed the red FPS overlay")
    for divider in range(4):
        check_boot(image, timing, divider)
        print(f"{'Warm handoff' if divider else 'Cold reset'}, HSI /{1 << divider}: first frame and meter packet passed")

    for fault in ("crystal", "voltage", "pll", "switch"):
        check_boot(image, timing, 0, clock_fault=fault)
        print(f"{fault}: booted at 64 MHz with LCD and meter UART")
    for delay in (1500, 10000):
        check_boot(image, timing, 0, flash_delay_ms=delay)
    print("Flash detection screen, delayed response and three-second timeout passed")

    for failure in ("fault", "stacking-fault", "core", "panel"):
        retained = check_boot(image, timing, 0, failure=failure)
        clean = check_boot(image, timing, 0, retained=retained, reset_flags=SOFTWARE_RESET)
        print(f"{failure}: reset cause retained and F1 confirmed the notice")
    check_boot(image, timing, 0, retained=clean, reset_flags=WATCHDOG_RESET)
    print("Watchdog reset retained the last stage and required confirmation")
    check_boot(image, timing, 0, retained=retained, reset_flags=1 << 23)
    print("Power-on reset discarded stale retained data")


if __name__ == "__main__":
    main()
