# SPDX-License-Identifier: MPL-2.0
"""Check the actual ZT703S reset/interrupt vectors, RAM layout and installation payloads."""

import argparse
from pathlib import Path
import re
import struct
import subprocess

from package import HEADER, VECTOR, check_image

DEVICE_HEADER = Path(__file__).resolve().parents[1] / "vendor/cmsis/stm32h7b0xx.h"
HANDLERS = ("SysTick", "DMA1_Stream0", "TIM2", "TIM4", "UART5", "DMA2_Stream0", "LTDC")


def verify(image, nm, irqs, flash_kib, usb_cdc=False, debug_usb=False):
    standalone = image.suffix == ".bin"
    base = 0x08020000 if standalone else VECTOR
    binary = image.with_suffix(".bin").read_bytes()
    if not standalone:
        container = image.read_bytes()
        check_image(container)
        if container[HEADER:] != binary:
            raise ValueError("package differs from linked binary")

    output = subprocess.check_output([nm, "-n", str(image.with_suffix(".elf"))], text=True)
    symbols = {name: int(addr, 16) for addr, _, name in re.findall(
        r"^([a-fA-F0-9]+) (\w|\?) (\S+)$", output, re.MULTILINE)}
    if symbols["vectors"] != base or base % 1024:
        raise ValueError("unexpected vector table address or alignment")
    flash_end = symbols["_dataLoad"] + symbols["_dataEnd"] - symbols["_data"]
    if base + len(binary) != flash_end or not base < flash_end <= 0x08200000:
        raise ValueError("image extent differs from the linked flash layout")

    required_kib = (flash_end - 0x08000000 + 1023) // 1024
    if flash_kib is not None and required_kib > flash_kib:
        raise ValueError(f"image needs {required_kib} KiB from the flash base, configured unit has {flash_kib} KiB")

    words = struct.unpack_from(f"<{17 + max(irqs.values())}I", binary)
    expected = [symbols["fault"] | 1] * len(words)
    expected[0] = symbols["_stack"]
    expected[1] = symbols["Reset_Handler"] | 1
    for name in HANDLERS:
        symbol = name + ("_Handler" if name == "SysTick" else "_IRQHandler")
        expected[16 + irqs[name]] = symbols[symbol] | 1
    if usb_cdc or debug_usb:
        expected[16 + irqs["OTG_HS"]] = symbols["OTG_HS_IRQHandler"] | 1
        if not any("UsbCdc" in name for name in symbols) or any("UsbTmc" in name for name in symbols):
            raise ValueError("bench image must contain CDC transport only")
        if debug_usb and not any("debugRequest" in name for name in symbols):
            raise ValueError("image is missing the binary Debug protocol")
        if debug_usb and any("ScpiInstrument11programUnit" in name or "ScpiInstrument4poll" in name
                             for name in symbols):
            raise ValueError("Debug image contains unused SCPI command processing")
    elif "OTG_HS_IRQHandler" in symbols or any(
        name.startswith(("USBD_", "HAL_PCD_", "HAL_PCDEx_")) or
        any(part in name for part in ("ScpiInstrument", "UsbCdc", "UsbTmc"))
        for name in symbols
    ):
        raise ValueError("image contains runtime USB code")
    if any("RecoveryBackup" in name or "3fat7Checker" in name for name in symbols):
        raise ValueError("image still contains recovery backup or FAT repair code")
    if not any("formatFileStorage" in name for name in symbols):
        raise ValueError("storage formatter missing from linked image")
    for slot, (actual, want) in enumerate(zip(words, expected)):
        if actual != want or (slot and not base + 4 * len(words) <= (actual & ~1) < flash_end):
            raise ValueError(f"unexpected vector {slot} ({actual:#010x}, expected {want:#010x})")

    if symbols["carlosc_reset_report"] != 0x38007fc0 or symbols["_cpuSram4End"] > symbols["carlosc_reset_report"]:
        raise ValueError("retained reset report overlaps the SRAM4 startup clear or moved from its SWD address")

    sp = words[0]
    headroom = sp - symbols["_bssEnd"]
    data_layout_ok = (0x20000000 <= symbols["_data"] <= symbols["_dataEnd"] <=
                      symbols["_bss"] <= symbols["_bssEnd"])
    if sp != 0x2001ff00 or not data_layout_ok or headroom < 112 * 1024:
        raise ValueError("invalid DTCM initialization or stack extent")
    for start, end, low, high, width in (
        ("_cpuItcm", "_cpuItcmEnd", 0x400, 0x10000, 8),
        ("_frame", "_frameEnd", 0x24000000, 0x24100000, 8),
        ("_cpuSram4", "_cpuSram4End", 0x38000000, 0x38008000, 4),
    ):
        if not low <= symbols[start] <= symbols[end] <= high or symbols[start] % width or symbols[end] % width:
            raise ValueError(f"invalid startup clear interval {start}..{end}")
    print(f"{image.name}: {len(binary)} bytes at {base:#010x}, {len(words)} vectors, {headroom} stack bytes reserved, requires {required_kib} KiB internal flash")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--flash-kib", type=int, help="independently confirmed contiguous internal flash size on the target")
    parser.add_argument("--usb-cdc", action="store_true", help="verify a CDC bench image with an active USB vector")
    parser.add_argument("--debug-usb", action="store_true", help="require the CDC binary Debug protocol")
    parser.add_argument("images", type=Path, nargs="+")
    args = parser.parse_args()
    if args.flash_kib is not None and args.flash_kib <= 0:
        parser.error("--flash-kib must be positive")
    irqs = {name: int(value) for name, value in re.findall(
        r"\b(\w+)_IRQn\s*=\s*(-?\d+)", DEVICE_HEADER.read_text())}
    for image in args.images:
        try:
            verify(image, args.nm, irqs, args.flash_kib, args.usb_cdc, args.debug_usb)
        except (ValueError, KeyError, OSError, subprocess.CalledProcessError, struct.error) as exc:
            parser.exit(1, f"{image}: {exc}\n")


if __name__ == "__main__":
    main()
