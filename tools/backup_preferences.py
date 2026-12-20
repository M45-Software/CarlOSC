#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Export CarlOSC preferences for restoration from an OpenOSC Recovery disk."""

import argparse
import json
import struct
import zlib
from pathlib import Path

if __package__:
    from .scpi_device import DEVICE_HELP, open_device
else:
    from scpi_device import DEVICE_HELP, open_device


RECORD_SIZES = {0x43525051: 20, 0x43525052: 32, 0x43525053: 36, 0x43525054: 40,
                0x43525055: 64, 0x43525056: 80, 0x43525057: 92, 0x43525058: 96,
                0x43525059: 148, 0x4352505a: 148, 0x4352505b: 20, 0x4352505c: 20, 0x4352505d: 156, 0x4352505e: 156,
                0x4352505f: 192, 0x43525060: 300}
# Compact records use owner bit 5 to disable the scope status tint.
RECORD_SIZES.update({owner | 0x20: size for owner, size in RECORD_SIZES.items() if size == 20})
CURSOR_OWNER_FLAG = 0x80000000
READOUT_OWNER_FLAG = 0x20000000
TRIGGER_LEVEL_OWNER_FLAG = 0x10000000
MATH_OWNER_FLAG = 0x08000000
MARKER_OWNER_FLAG = 0x04000000
VIEWPORT_OWNER_FLAG = 0x00800000
REDUCTION_OWNER_FLAG = 0x00200000
INTERLEAVE_360_OWNER_FLAG = 0x00080000
PLOT_COLOR_OWNER_FLAG = 0x00040000
SCOPE_UI_COLOR_OWNER_FLAG = 0x00010000
METER_APPEARANCE_OWNER_FLAG = 0x00008000
FAVORITE_CYCLE_OWNER_FLAG = 0x00000800
PROFILE_EXTENSIONS = {CURSOR_OWNER_FLAG: 8, READOUT_OWNER_FLAG: 8, TRIGGER_LEVEL_OWNER_FLAG: 28,
                      MATH_OWNER_FLAG: 4, MARKER_OWNER_FLAG: 4, VIEWPORT_OWNER_FLAG: 8, REDUCTION_OWNER_FLAG: 4,
                      INTERLEAVE_360_OWNER_FLAG: 4, PLOT_COLOR_OWNER_FLAG: 20, SCOPE_UI_COLOR_OWNER_FLAG: 16,
                      METER_APPEARANCE_OWNER_FLAG: 52, FAVORITE_CYCLE_OWNER_FLAG: 8, 0x00000100: 4}
PERCENT_FLAG = 0x40000000  # Battery percentage display.
USB_MODE_MASK = 0x02400000  # Both bits set in profiles predating compact USB storage.
DEFAULT_BATTERY_COLOR_FLAG = 0x00004000  # Clear when battery color follows charge level.
AUTO_LOW_BATTERY_FLAG = 0x00100000  # Automatic low battery mode.
POWER_SAVER_FLAG = 0x00001000
NON_KELVIN_FLAG = 0x00000040  # Clear for Kelvin.
CANONICAL_SETTINGS = NON_KELVIN_FLAG | PERCENT_FLAG | USB_MODE_MASK | DEFAULT_BATTERY_COLOR_FLAG | AUTO_LOW_BATTERY_FLAG | POWER_SAVER_FLAG
SETTINGS_MASK = CANONICAL_SETTINGS | 0x00002000 | 0x00000400 | 0x00000200 | 0x00000080
EXTENSION_MASK = sum(PROFILE_EXTENSIONS)  # Each extension has its own owner bit.
for flag, extra_bytes in PROFILE_EXTENSIONS.items():
    RECORD_SIZES.update({owner | flag: size + extra_bytes
                         for owner, size in RECORD_SIZES.items() if size >= 64})

# Clear when the custom RGB565 alternate row color is present.
NO_ALTERNATE_COLOR = 0x01000000
RECORD_SIZES.update({owner & ~NO_ALTERNATE_COLOR: size + 4
                     for owner, size in RECORD_SIZES.items() if owner & METER_APPEARANCE_OWNER_FLAG})

# Clear when the Type K reference point block is present.
NO_TYPE_K_PROFILES = 0x00020000
RECORD_SIZES.update({owner & ~NO_TYPE_K_PROFILES: size + 8
                     for owner, size in RECORD_SIZES.items() if size >= 64})


TYPE_K_POINT_BYTES = 24
RGB_DETAIL_BYTES = 20
RGB_DETAIL_FLAG = 1 << 3  # Bit 27 of word 6.
IMPEDANCE_REFERENCE_BYTES = 20
IMPEDANCE_REFERENCE_FLAG = 1 << 2
MAX_RECORD_SIZE = max(RECORD_SIZES.values()) + TYPE_K_POINT_BYTES + RGB_DETAIL_BYTES + IMPEDANCE_REFERENCE_BYTES


def record_size(owner, data):
    size = RECORD_SIZES.get((owner & ~SETTINGS_MASK) | CANONICAL_SETTINGS, 0)
    if size and not owner & NO_TYPE_K_PROFILES:
        if len(data) < size or data[size - 5] != 1:
            return 0
        size += data[size - 5] * TYPE_K_POINT_BYTES
    if size >= 32:
        if len(data) < 32:
            return 0
        if data[27] & RGB_DETAIL_FLAG:
            if not owner & METER_APPEARANCE_OWNER_FLAG:
                return 0
            size += RGB_DETAIL_BYTES
        if data[27] & IMPEDANCE_REFERENCE_FLAG:
            size += IMPEDANCE_REFERENCE_BYTES
    return size


def download(device):
    request = b"SYST:PREF?\n"
    if device.write(request) != len(request):
        raise OSError("short SCPI write")
    response = device.read(MAX_RECORD_SIZE * 2 + 1)
    if len(response) % 2 != 1 or len(response) // 2 > MAX_RECORD_SIZE or not response.endswith(b"\n"):
        raise ValueError("expected a CarlOSC preference record")
    data = bytes.fromhex(response[:-1].decode("ascii"))
    if len(data) * 2 + 1 != len(response):
        raise ValueError("invalid CarlOSC preference record")
    validate_record(data)
    return data


def validate_record(data, *, slot=False):
    if not 20 <= len(data) <= MAX_RECORD_SIZE:
        raise ValueError("expected a CarlOSC preference record")
    owner, sequence = struct.unpack_from("<II", data)
    checksum, = struct.unpack_from("<I", data, len(data) - 4)
    compact = len(data) == 20
    expected_checksum = zlib.crc32(data[:-4]) | int(compact)
    if len(data) != record_size(owner, data) or (sequence and not slot) or checksum != expected_checksum:
        raise ValueError("invalid CarlOSC preference record")
    return owner


def read_source(path):
    if not path.is_dir():
        return path.read_bytes()
    newest = None
    for name in ("CARLP0.BIN", "CARLP1.BIN"):
        try:
            slot = (path / name).read_bytes()
            if len(slot) != 4096:
                continue
            owner, sequence = struct.unpack_from("<II", slot)
            size = record_size(owner, slot)
            record = slot[:size]
            validate_record(record, slot=True)
            if any(byte != 255 for byte in slot[size:]):
                continue
        except (OSError, ValueError):
            continue
        if newest is None or 0 < (sequence - newest[0]) & 0xffffffff < 0x80000000:
            newest = (sequence, record)
    if newest is None:
        raise ValueError("no valid preference slots in the source directory")
    record = bytearray(newest[1])
    struct.pack_into("<I", record, 4, 0)
    struct.pack_into("<I", record, len(record) - 4, zlib.crc32(record[:-4]) | int(len(record) == 20))
    return record


def add_interleave_fir(data, report, path):
    tagged = validate_record(data)
    extensions = tagged & EXTENSION_MASK
    owner = (tagged & ~(EXTENSION_MASK | SETTINGS_MASK)) | CANONICAL_SETTINGS | NO_TYPE_K_PROFILES
    base_payload_end = RECORD_SIZES[owner] - 4
    if base_payload_end < 144:
        raise ValueError("use a backup containing the interleave calibration for this setup")
    if report.get("pass") is not True:
        raise ValueError("the trained filter must pass independent validation")
    setup = report["setup"]
    channel = setup["channels"]["CHAN1"]
    ranges = (20, 40, 50, 100, 200, 500, 1000, 2000, 2500, 5000, 10000)
    source_range = ranges.index(channel["millivolts_per_division"])
    position = channel["analog_position"]
    identity = channel["calibration_crc16"]
    shift = setup["interleave_offset_codes"]
    ticks, rate = setup["sample_ticks"], setup["sample_timer_hz"]
    taps, zero = report["fir_taps_q15"], report["zero_q8"]
    if (not channel["calibrated"] or channel["coupling"] != "DC" or not 0 < identity <= 0xffff or
            not 0 <= position <= 160 or type(shift) not in (float, int) or not -16 <= shift <= 16 or int(shift) != shift or
            not 0 < ticks <= 0xffffffff or not 0 < rate <= 0xffffffff or
            len(taps) != 9 or any(type(tap) is not int for tap in taps) or not 0 < sum(map(abs, taps)) <= 8192 or
            type(zero) is not int or not -32768 <= zero <= 32512 or zero != round(channel["zero_code"] * 256)):
        raise ValueError("invalid filter coefficients or capture setup")
    if path == "burst":
        if rate == 280_000_000 and ticks in (1, 2) and owner in (0x4352505e, 0x4352505f, 0x43525060):
            if ticks == 1:
                encoded = (struct.unpack_from("<I", data, 144)[0] >> 22) & 63
                stored_shift = encoded - 17 if encoded else 127
            else:
                stored_shift = struct.unpack_from("<b", data, 151)[0]
        elif rate == 200_000_000 and ticks in (1, 2):
            stored_shift = struct.unpack_from("<b", data, 90 - ticks)[0]
        else:
            raise ValueError("backup has no calibrated offset for this burst rate")
        stored_identity = struct.unpack_from("<H", data, 90)[0]
    else:
        stored_ticks, stored_rate = struct.unpack_from("<II", data, 92)
        if (ticks, rate) != (stored_ticks, stored_rate):
            raise ValueError("backup has no calibrated offset for this streaming period")
        stored_shift = struct.unpack_from("<b", data, 100)[0]
        stored_identity = struct.unpack_from("<H", data, 102)[0]
    if (int(shift), identity) != (stored_shift, stored_identity):
        raise ValueError("capture ADC offset or factory calibration differs from the backup")

    payload = bytearray(data[:min(base_payload_end, 152)])
    if len(payload) == 144:
        # Default Bode settings from ScopePreferences::Sweep.
        payload.extend(struct.pack("<II", 0x10c93, 1600 | 2400 << 12))
    if owner not in (0x4352505e, 0x4352505f, 0x43525060):
        payload[151] = 127  # Missing 280 MHz interleave offset.
    frontend = source_range | position << 8 | (int(shift) & 255) << 16 | int(path == "burst") << 24
    entry = struct.pack("<IIIHh9hH", ticks, rate, frontend, identity, zero, *taps, 0)
    slots = [data[index:index + len(entry)] for index in range(152, base_payload_end, len(entry))
             if any(data[index:index + len(entry)])]
    for index, existing in enumerate(slots):
        if existing[:12] == entry[:12]:
            slots[index] = entry
            break
    else:
        if len(slots) == 4:
            raise ValueError("all four FIR profile slots are in use")
        slots.append(entry)
    struct.pack_into("<I", payload, 0, ((0x4352505f if len(slots) == 1 else 0x43525060) & ~(SETTINGS_MASK | NO_TYPE_K_PROFILES)) | extensions | (tagged & (SETTINGS_MASK | NO_TYPE_K_PROFILES)))
    payload.extend(b"".join(slots))
    if len(slots) > 1:
        payload.extend(bytes((4 - len(slots)) * len(entry)))
    payload.extend(data[base_payload_end:-4])
    payload.extend(struct.pack("<I", zlib.crc32(payload)))
    return payload


def provision(directory, data):
    image = data.ljust(4096, b"\xff")
    created = []
    try:
        for name in ("CARLP0.BIN", "CARLP1.BIN"):
            path = directory / name
            with path.open("xb") as destination:
                created.append(path)
                destination.write(image)
    except OSError:
        for path in created:
            path.unlink(missing_ok=True)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", type=Path, help=f"{DEVICE_HELP}, or existing CARLOSC.BIN or slot directory with --fir-report")
    parser.add_argument("output", type=Path, help="new CARLOSC.BIN file or existing directory with --slots")
    parser.add_argument("--slots", action="store_true", help="create the two files for automatic saves")
    parser.add_argument("--fir-report", type=Path, help="add a validated train-interleave-raw JSON report to the backup")
    parser.add_argument("--fir-path", choices=("burst", "stream"), default="burst",
                        help="acquisition path used for the training captures")
    args = parser.parse_args()
    try:
        if args.fir_report is None:
            with open_device(args.device) as device:
                data = download(device)
        else:
            data = add_interleave_fir(read_source(args.device), json.loads(args.fir_report.read_text()), args.fir_path)
        if args.slots:
            provision(args.output, data)
        else:
            with args.output.open("xb") as destination:
                destination.write(data)
    except (OSError, ValueError, TypeError, KeyError, struct.error) as error:
        parser.exit(1, f"backup_preferences: {error}\n")


if __name__ == "__main__":
    main()
