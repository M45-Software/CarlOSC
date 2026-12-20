#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Record scope performance over USB and verify bench captures over USB or from RAW files."""

import argparse
import cmath
import gzip
import hashlib
import json
import math
import struct
import time
import zlib
from contextlib import contextmanager
from decimal import Decimal, InvalidOperation
from pathlib import Path
from statistics import median
from typing import NamedTuple

if __package__:
    from .compare_timing import p95
    from .scpi_device import DEVICE_HELP, open_device, recording_device, verify_same_usb_unit
else:
    from compare_timing import p95
    from scpi_device import DEVICE_HELP, open_device, recording_device, verify_same_usb_unit


PERFORMANCE_FIELDS = (
    "uptime_ms", "core_hz", "captures", "projections", "display_frames",
    "elapsed_cycles", "draw_cycles",
)
STAGES = ("capture_to_submit", "submit_to_latch", "capture_to_latch")
STAGE_FIELDS = ("timed_latches",) + tuple(f"{kind}_{stage}_us" for stage in STAGES for kind in ("last", "max"))
LATCH_HISTORY = 64
LATCH_POLL_SECONDS = 0.25
USB_PREVIEW_BUCKETS = 320
ADC_FIELDS = ("timer_hz", "timer_ticks", "decimation", "block_samples", "record_depth",
              "dma_blocks", "dropped_blocks", "dma_faults", "peak_queued_blocks")
YIELD_FIELDS = ("drain_yields", "display_yields")
BURST_FIELDS = ("completed", "sample_pairs", "last_processing_cycles", "max_processing_cycles",
                "processing_yields", "immediate_rearms")
FACTORY_FIELDS = ("valid", "crc16", "ch1_gain", "ch2_gain", "ch1_scale", "ch2_scale")
VOLTAGE_RANGES_MV = (20, 40, 50, 100, 200, 500, 1000, 2000, 2500, 5000, 10000)
ZERO_POSITIONS = (20, 40, 60, 80, 100, 120, 140)
SCOPE_SETTINGS = {
    "timebase_s": ("TIM:SCAL?", True),
    "samples_per_channel": ("ACQ:MDEP?", True),
    "sample_rate_hz": ("ACQ:SRAT?", True),
    "roll_auto": ("ACQ:ROLL?", True),
    "pretrigger_pct": ("TRIG:POS?", True),
    "trigger_mode": ("TRIG:MODE?", False),
    "trigger_sweep": ("TRIG:SWE?", False),
    "trigger_source": ("TRIG:EDGE:SOUR?", False),
    "trigger_slope": ("TRIG:EDGE:SLOP?", False),
    "trigger_noise_reject": ("TRIG:EDGE:NREJ?", True),
    "trigger_level_v": ("TRIG:EDGE:LEV?", True),
    "generator_output": ("OUTP?", True),
}
for channel in (1, 2):
    prefix = f"CHAN{channel}"
    SCOPE_SETTINGS.update({
        f"ch{channel}_enabled": (f"{prefix}:DISP?", True),
        f"ch{channel}_coupling": (f"{prefix}:COUP?", False),
        f"ch{channel}_volts_per_div": (f"{prefix}:SCAL?", True),
        f"ch{channel}_probe": (f"{prefix}:PROB?", True),
        f"ch{channel}_offset_v": (f"{prefix}:OFFS?", True),
    })
QUALIFIED_SETTINGS = {
    "trigger_condition": ("TRIG:WHEN?", False),
    "trigger_min_s": ("TRIG:TIME:LOW?", True),
    "trigger_max_s": ("TRIG:TIME:UPP?", True),
}
BAND_SETTINGS = {
    "trigger_low_v": ("TRIG:LEV:LOW?", True),
    "trigger_high_v": ("TRIG:LEV:HIGH?", True),
}


def workload_fields(mode):
    if mode == "EDGE":
        return SCOPE_SETTINGS
    if mode == "PULS":
        return SCOPE_SETTINGS | QUALIFIED_SETTINGS
    if mode in ("RUNT", "SLOP"):
        fields = SCOPE_SETTINGS | QUALIFIED_SETTINGS | BAND_SETTINGS
        del fields["trigger_level_v"]
        return fields
    raise ValueError(f"unsupported trigger mode: {mode}")


def send(device, command):
    request = f"{command}\n".encode("ascii")
    if device.write(request) != len(request):
        raise OSError(f"{command}: short SCPI write")


def query(device, command, *, limit=1024, allow_nan=False):
    send(device, command)
    raw = device.read(limit)
    if not raw or len(raw) >= limit:
        raise ValueError(f"{command}: missing or oversized reply")
    value = raw.decode("ascii").strip()
    if not value or "\n" in value or "\r" in value or (not allow_nan and value.upper() == "NAN"):
        raise ValueError(f"{command}: invalid reply {value!r}")
    return value


def settings(device):
    result = {}
    mode = query(device, SCOPE_SETTINGS["trigger_mode"][0]).upper()
    for name, (command, numeric) in workload_fields(mode).items():
        value = mode if name == "trigger_mode" else query(device, command)
        if numeric:
            try:
                number = Decimal(value)
            except InvalidOperation as exc:
                raise ValueError(f"{command}: invalid numeric reply {value!r}") from exc
            if not number.is_finite():
                raise ValueError(f"{command}: nonfinite reply")
            result[name] = str(number.normalize())
        else:
            result[name] = value.upper()
    return result


def validate_workload(settings, with_awg=False):
    if with_awg and settings["generator_output"] != "1":
        raise ValueError("start arbitrary waveform output before an AWG load recording")
    if not with_awg and settings["generator_output"] != "0":
        raise ValueError("turn off the instrument generator and use the same external stimulus")


def audit_settings(device, duration, interval, expected, fir_signature=None, awg=None, *, scalar=None):
    start = time.monotonic()
    deadline = start + duration
    if start + interval == start:
        raise ValueError("settings interval is below the host clock resolution")
    checks = []
    slot = 1
    while (scheduled := start + slot * interval) < deadline:
        time.sleep(max(0, scheduled - time.monotonic()))
        sampled_at = time.monotonic()
        if sampled_at >= deadline:
            break
        if query(device, "SYST:MODE?").upper() != "SCOP" or query(device, "TRIG:STAT?").upper() == "STOP":
            raise ValueError("Scope was closed or acquisition stopped during a settings audit")
        observed = settings(device)
        changed = sorted(key for key in expected.keys() | observed.keys() if expected.get(key) != observed.get(key))
        if changed:
            raise ValueError(f"scope settings changed at {sampled_at - start:.3f} s: {', '.join(changed)}")
        if fir_signature is not None and active_fir_signature(device) != fir_signature:
            raise ValueError(f"interleave FIR signature changed at {sampled_at - start:.3f} s")
        if scalar is not None and interleave_scalar(device) != scalar:
            raise ValueError(f"interleave gain or skew changed at {sampled_at - start:.3f} s")
        if awg is not None and awg_settings(device) != awg:
            raise ValueError(f"AWG settings changed at {sampled_at - start:.3f} s")
        checks.append(sampled_at - start)
        # If polling occupied multiple slots, resume on the next future slot.
        slot = max(slot + 1, math.floor((time.monotonic() - start) / interval) + 1)
    time.sleep(max(0, deadline - time.monotonic()))
    if not checks:
        raise ValueError("no in-run settings checks completed")
    return {"interval_s": interval, "checks_s": checks}


def definite_block(device, command, maximum):
    send(device, command)
    raw = bytearray(device.read(maximum + 12))

    def fill(size):
        while len(raw) < size:
            part = device.read(size - len(raw))
            if not part:
                raise ValueError(f"{command}: incomplete binary reply")
            raw.extend(part)

    fill(2)
    if raw[0] != ord("#") or not ord("1") <= raw[1] <= ord("9"):
        raise ValueError(f"{command}: no binary frame available")
    header = 2 + raw[1] - ord("0")
    fill(header)
    if not raw[2:header].isdigit():
        raise ValueError(f"{command}: invalid block length")
    length = int(raw[2:header])
    if not 0 < length <= maximum:
        raise ValueError(f"{command}: unexpected frame length")
    end = header + length
    fill(end + 1)
    if raw[end:] != b"\n":
        raise ValueError(f"{command}: missing block terminator")
    return bytes(raw[header:end])


def edge_frequency(samples, minimum, maximum, interval):
    """Estimate a steady tone from qualified rising crossings in the raw frame."""
    if maximum - minimum < 8:
        return None, 0
    middle = (minimum + maximum) / 2
    margin = (maximum - minimum) / 8
    low, high = middle - margin, middle + margin
    previous = samples[0]
    armed = previous <= low
    crossing = first = last = None
    periods, shortest, longest = 0, math.inf, 0
    for index in range(1, len(samples)):
        code = samples[index]
        if code <= low:
            armed, crossing = True, None
        elif armed:
            if previous < middle <= code:
                crossing = index - 1 + (middle - previous) / (code - previous)
            if code >= high and crossing is not None:
                if last is None:
                    first = crossing
                else:
                    span = crossing - last
                    periods += 1
                    shortest = min(shortest, span)
                    longest = max(longest, span)
                last = crossing
                armed, crossing = False, None
        previous = code
    if periods < 4 or shortest < 8:
        return None, periods
    average = (last - first) / periods
    if longest - shortest > max(1, 0.05 * average):
        return None, periods
    return 1 / (average * interval), periods


def edge_setup(workload):
    if (workload["trigger_mode"] != "EDGE" or workload["trigger_sweep"] != "NORM" or
            workload["roll_auto"] != "0"):
        raise ValueError("trigger verification requires Edge/Normal with Auto Roll off")
    channel, slope = workload["trigger_source"], workload["trigger_slope"]
    if channel not in ("CHAN1", "CHAN2") or workload[f"ch{channel[-1]}_enabled"] != "1":
        raise ValueError("trigger verification requires an enabled trigger channel")
    if slope not in ("POS", "NEG"):
        raise ValueError("trigger verification requires a rising or falling slope")
    position = Decimal(workload["pretrigger_pct"])
    depth = int(Decimal(workload["samples_per_channel"]))
    expected = int(position * (depth - 1) / 100)
    if not 0 <= position <= 100 or not 1 <= expected < depth:
        raise ValueError("choose a pretrigger position with at least one sample before the trigger")
    return channel, slope, expected


def verify_edge(samples, origin, interval, gain, zero, workload):
    channel, slope, expected = edge_setup(workload)
    index = -origin / interval
    reported = round(index)
    threshold = zero + float(workload["trigger_level_v"]) / gain
    valid = (math.isclose(index, reported, rel_tol=0, abs_tol=0.01) and 1 <= reported < len(samples) and
             0 < threshold < 255)
    observed = None
    if valid:
        # Allow one sample of placement and one ADC code of level quantization.
        for at in (reported, reported - 1, reported + 1):
            if not 1 <= at < len(samples):
                continue
            before, after = samples[at - 1], samples[at]
            low, high = (before, after) if slope == "POS" else (after, before)
            if low < high and low - 1 <= threshold <= high + 1:
                observed = at
                break
    return {"channel": channel, "slope": slope, "expected_sample": expected, "reported_sample": index,
            "crossing_sample": observed, "threshold_code": threshold,
            "pass": observed is not None and abs(reported - expected) <= 1}


def frame_layout(payload, workload, buckets=0):
    depth = int(Decimal(workload["samples_per_channel"]))
    stride = (depth + buckets - 1) // buckets if buckets else 1
    points = (depth + stride - 1) // stride
    kind = int(bool(buckets))
    channels = [f"CHAN{ch}" for ch in (1, 2) if workload[f"ch{ch}_enabled"] == "1"]
    expected_rate = float(workload["sample_rate_hz"])
    headers = []
    try:
        line, payload = payload.split(b"\n", 1)
        sequence, count = map(int, line.decode("ascii").split(","))
        if not 0 <= sequence <= 0xffffffff or count != len(channels) or not count:
            raise ValueError
        for name in channels:
            line, payload = payload.split(b"\n", 1)
            channel, *values = line.decode("ascii").split(",")
            if channel != name or len(values) != 10:
                raise ValueError
            preamble = tuple(map(int, values[:4]))
            interval, origin, xref, gain, zero, yref = map(float, values[4:])
            if preamble != (0, kind, points, 1) or xref != 0 or yref != 128:
                raise ValueError
            if (not all(map(math.isfinite, (interval, origin, gain, zero))) or interval <= 0 or gain <= 0 or
                    not math.isclose(stride / interval, expected_rate, rel_tol=1e-6)):
                raise ValueError
            headers.append((interval, origin, gain, yref + zero))
        if len(payload) != count * points * (kind + 1) or any(header[:2] != headers[0][:2] for header in headers):
            raise ValueError
    except (UnicodeError, ValueError, OverflowError) as exc:
        if buckets:
            raise ValueError("WAV:VIEW?: expected a full min/max preview at the recorded rate and depth") from exc
        raise ValueError("WAV:FRAM?: expected a full raw frame at the recorded rate and depth for every enabled channel") from exc
    return sequence, channels, headers, payload


def frame_summary(payload, workload, *, with_trigger=False):
    return summarize_frame(frame_layout(payload, workload), workload, with_trigger=with_trigger)


def summarize_frame(layout, workload, *, with_trigger=False):
    depth = int(Decimal(workload["samples_per_channel"]))
    sequence, channels, headers, payload = layout
    interval, origin = headers[0][:2]
    result = {"sequence": sequence, "samples_per_channel": depth, "sample_interval_s": interval,
              "time_origin_s": origin, "channels": {}}
    trigger_channel = edge_setup(workload)[0] if with_trigger else None
    for index, (name, (_, _, gain, zero)) in enumerate(zip(channels, headers)):
        samples = payload[index * depth:(index + 1) * depth]
        if name == trigger_channel:
            result["trigger"] = verify_edge(samples, origin, interval, gain, zero, workload)
        result["channels"][name] = summarize_channel(samples, interval, gain, zero)
    return result


def summarize_channel(samples, interval, gain, zero):
    depth = len(samples)
    minimum, maximum = min(samples), max(samples)
    total = sum(samples)
    mean = total / depth
    half = depth // 2
    first_total = sum(samples[:half])
    drift = abs(first_total / half - (total - first_total) / (depth - half)) if half else 0.0
    squares = sum(sample * sample for sample in samples)
    frequency, periods = edge_frequency(samples, minimum, maximum, interval)
    result = {"rail_samples": samples.count(0) + samples.count(255),
              "mean_code": mean - 128, "minimum_code": minimum - 128, "maximum_code": maximum - 128,
              "variance_codes2": (squares * depth - total * total) / (depth * depth), "drift_codes": drift,
              "edge_frequency_hz": frequency, "edge_periods": periods}
    if gain is not None:
        levels = {"minimum_v": (minimum - zero) * gain, "maximum_v": (maximum - zero) * gain,
                  "mean_v": (mean - zero) * gain, "peak_to_peak_v": (maximum - minimum) * gain}
        if not all(math.isfinite(value) for value in levels.values()):
            raise ValueError("invalid calibrated voltage in waveform")
        result.update(levels, volts_per_code=gain, zero_byte=zero)
    return result


def read_raw_capture(stream):
    header = stream.read(160)
    if len(header) != 160 or header[:8] != b"OSCRAW1\0":
        raise ValueError("expected a 160-byte OSCRAW1 header")
    size, version, payload_size, samples, ring, origin, sequence, timestamp, rate, ticks = struct.unpack_from(
        "<HHIIIIIQII", header, 8)
    if size != 160 or not 1 <= version <= 4:
        raise ValueError("unsupported OSCRAW1 header size or version")
    payload_crc, header_crc = struct.unpack_from("<II", header, 152)
    if zlib.crc32(header[:156]) != header_crc:
        raise ValueError("OSCRAW1 header CRC mismatch")
    layout, flags, mask, reserved = header[48:52]
    channels = [ch for ch in range(2) if mask & (1 << ch)]
    trigger, timebase = struct.unpack_from("<IQ", header, 132)
    if version == 1:
        timebase = 0
    if (not 0 < samples <= ring <= 524288 or not rate or not ticks or layout > 3 or flags & ~7 or
            mask not in (1, 2, 3) or reserved or payload_size != samples * len(channels) or
            (timebase and not 10 <= timebase <= 20000000000) or (version == 2 and not timebase) or
            (flags & 2 and trigger >= samples) or (flags & 4 and (flags & 2 or not timebase)) or
            (layout == 2 and (mask != 1 or ring % 2)) or (layout == 3 and len(channels) != 1)):
        raise ValueError("invalid OSCRAW1 geometry or timing metadata")

    result = {"version": version, "samples_per_channel": samples, "source_layout": layout, "source_ring": ring,
              "source_origin": origin, "sequence": sequence, "timestamp_us": timestamp,
              "sample_interval_s": ticks / rate, "sample_rate_hz": rate / ticks,
              "sample_timer_hz": rate, "sample_ticks": ticks,
              "timebase_ns": timebase, "trigger_index": trigger if flags & 2 else None,
              "timing_verified": bool(flags & 1), "rolling": bool(flags & 4), "channels": {}}
    reserved_start = 136 if version == 1 else 144
    if version == 4:
        offset, = struct.unpack_from("<f", header, 144)
        if layout != 2 or header[148] != 1 or not -16 <= offset <= 16:
            raise ValueError("invalid OSCRAW1 interleave metadata")
        result["interleave_offset_codes"] = offset
        reserved_start = 149
    if any(header[reserved_start:152]):
        raise ValueError("invalid OSCRAW1 reserved bytes")

    for ch in range(2):
        at = 52 + 40 * ch
        scale, numerator, denominator, gain, zero, factory, coupling, calibrated, position = struct.unpack_from(
            "<IIIddHBBH", header, at)
        if (not scale or not numerator or not denominator or not math.isfinite(gain) or not math.isfinite(zero) or
                coupling > 1 or calibrated > 1 or (calibrated and not 0 < gain < math.inf) or
                position > 160 or any(header[at + (34 if version >= 3 else 32):at + 40])):
            raise ValueError(f"invalid OSCRAW1 CHAN{ch + 1} calibration metadata")
        if ch in channels:
            volts_per_code = gain * (numerator / denominator) if calibrated else None
            if calibrated and not math.isfinite(volts_per_code):
                raise ValueError(f"OSCRAW1 CHAN{ch + 1} voltage scale is too large")
            result["channels"][f"CHAN{ch + 1}"] = {
                "coupling": ("DC", "AC")[coupling], "calibrated": bool(calibrated), "millivolts_per_division": scale,
                "probe_ratio": numerator / denominator, "calibration_crc16": factory, "volts_per_code": volts_per_code,
                "analog_position": position if version >= 3 else 80, "zero_code": zero,
            }
    data = stream.read(payload_size + 1)
    if len(data) != payload_size:
        raise ValueError("OSCRAW1 payload length mismatch")
    if zlib.crc32(data) != payload_crc:
        raise ValueError("OSCRAW1 payload CRC mismatch")
    # The file payload is chronological even when its source was a ring. V4 already includes the ADC correction.
    offset_binary = bytes(code ^ 128 for code in range(256))
    codes = {name: data[index::len(channels)].translate(offset_binary)
             for index, name in enumerate(result["channels"])}
    return result, codes


def read_raw_path(path):
    with path.open("rb") as stream:
        compressed = stream.read(2) == b"\x1f\x8b"
        stream.seek(0)
        if not compressed:
            return read_raw_capture(stream)
        try:
            with gzip.GzipFile(fileobj=stream) as unpacked:
                return read_raw_capture(unpacked)
        except (EOFError, zlib.error) as exc:
            raise ValueError("invalid or incomplete gzip capture") from exc


def verify_raw_capture(path, depth=None, references=(), tolerance=None, clock_reference=None, clock_tolerance=None,
                       *, sample_rate_hz=None, trigger_index=None, balance_tolerance_codes=None, interleave_offset_codes=None,
                       interleave_frequency_hz=None, skew_tolerance_ns=None, gain_tolerance_pct=None,
                       uncorrected_first_adc=None, adc_bus_glitch_limit=None, sine_reference=None,
                       sine_residual_limit_codes=None, sine_outlier_limit=None):
    if depth is not None and not 1 <= depth <= 524288:
        raise ValueError("expected sample depth must be in the OSCRAW1 range")
    if sample_rate_hz is not None and (type(sample_rate_hz) is not int or not 1 <= sample_rate_hz <= 0xffffffff):
        raise ValueError("expected sample rate must be a positive whole number of hertz in the OSCRAW1 range")
    if trigger_index is not None and (type(trigger_index) is not int or not 0 <= trigger_index < (depth or 524288)):
        raise ValueError("expected trigger index must be a zero-based sample index within the expected record depth")
    if bool(references) != (tolerance is not None) or (
            tolerance is not None and (not math.isfinite(tolerance) or tolerance <= 0)):
        raise ValueError("provide --dc-reference and a positive, finite --dc-tolerance-v together")
    references_by_channel = dict(references)
    if len(references_by_channel) != len(references):
        raise ValueError("provide at most one DC reference per channel")
    if balance_tolerance_codes is not None and ("CHAN1" not in references_by_channel or
            not math.isfinite(balance_tolerance_codes) or balance_tolerance_codes <= 0):
        raise ValueError("interleave balance needs a positive, finite code tolerance and a CHAN1 DC reference")
    if interleave_offset_codes is not None and (type(interleave_offset_codes) is not int or
                                               not -16 <= interleave_offset_codes <= 16):
        raise ValueError("expected interleave offset must be a whole number of codes from -16 to 16")
    if (clock_reference is None) != (clock_tolerance is None) or (
            clock_tolerance is not None and (not math.isfinite(clock_tolerance) or clock_tolerance <= 0)):
        raise ValueError("provide --clock-reference and a positive, finite --clock-tolerance-ppm together")
    timing_check = (interleave_frequency_hz, skew_tolerance_ns, gain_tolerance_pct)
    if any(value is not None for value in timing_check) and any(
            value is None or not math.isfinite(value) or value <= 0 for value in timing_check):
        raise ValueError("provide --interleave-frequency-hz, --skew-tolerance-ns and --gain-tolerance-pct together")
    if uncorrected_first_adc is not None and (
            uncorrected_first_adc not in ("high", "low") or interleave_frequency_hz is None):
        raise ValueError("--uncorrected-first-adc requires high or low and an interleave sine check")
    if adc_bus_glitch_limit is not None and (type(adc_bus_glitch_limit) is not int or adc_bus_glitch_limit < 0):
        raise ValueError("ADC bus glitch candidate limit must be a nonnegative whole number")
    if (sine_reference is None) != (sine_residual_limit_codes is None) or (
            sine_residual_limit_codes is not None and (
                not math.isfinite(sine_residual_limit_codes) or sine_residual_limit_codes <= 0)):
        raise ValueError("provide --sine-reference and a positive, finite --sine-residual-limit-codes together")
    if sine_outlier_limit is not None and (sine_reference is None or type(sine_outlier_limit) is not int or
                                           sine_outlier_limit < 0):
        raise ValueError("--sine-outlier-limit requires a sine reference and a nonnegative whole number")
    result, codes = read_raw_path(path)

    result["pass"] = depth is None or result["samples_per_channel"] == depth
    if depth is not None:
        result["expected_samples_per_channel"] = depth
    if sample_rate_hz is not None:
        result["expected_sample_rate_hz"] = sample_rate_hz
        result["sample_rate_pass"] = result["sample_timer_hz"] == sample_rate_hz * result["sample_ticks"]
        result["pass"] &= result["sample_rate_pass"]
    if trigger_index is not None:
        result["expected_trigger_index"] = trigger_index
        result["trigger_index_pass"] = result["trigger_index"] == trigger_index
        result["pass"] &= result["trigger_index_pass"]
    interval = result["sample_interval_s"]
    for name, channel in result["channels"].items():
        channel.update(summarize_channel(codes[name], interval, channel["volts_per_code"], channel["zero_code"] + 128))
        if adc_bus_glitch_limit is not None:
            scan = adc_bus_glitch_candidates(codes[name])
            scan["limit"] = adc_bus_glitch_limit
            scan["pass"] = scan["candidate_count"] <= adc_bus_glitch_limit
            channel["adc_bus_glitches"] = scan
            result["pass"] &= scan["pass"]
    for name, reference in references_by_channel.items():
        channel = result["channels"].get(name, {})
        if channel.get("coupling") != "DC" or not channel.get("calibrated"):
            raise ValueError(f"{name}: DC verification requires an enabled, calibrated DC input")
        error, clipped, passed = dc_error(name, channel, reference, tolerance)
        channel["dc_reference"] = {"volts": reference, "tolerance_v": tolerance, "error_v": error,
                                   "clipped": clipped, "pass": passed}
        result["pass"] &= passed
    if interleave_offset_codes is not None:
        result["expected_interleave_offset_codes"] = interleave_offset_codes
        result["interleave_offset_pass"] = result.get("interleave_offset_codes") == interleave_offset_codes
        result["pass"] &= result["interleave_offset_pass"]
    if balance_tolerance_codes is not None:
        if result["source_layout"] != 2 or len(codes["CHAN1"]) < 2:
            raise ValueError("interleave balance needs a CH1 capture with samples from both ADC phases")
        channel = result["channels"]["CHAN1"]
        phases = {}
        for index, name in enumerate(("first_phase", "second_phase")):
            reading = adc_phase_statistics(codes["CHAN1"][index::2], channel["volts_per_code"],
                                           channel["zero_code"] + 128)
            check_adc_phase_dc(reading, references_by_channel["CHAN1"], tolerance)
            phases[name] = reading
        difference = phases["second_phase"]["mean_code"] - phases["first_phase"]["mean_code"]
        passed = abs(difference) <= balance_tolerance_codes and all(reading["pass"] for reading in phases.values())
        result["interleave_balance"] = {**phases, "second_minus_first_codes": difference,
                                       "tolerance_codes": balance_tolerance_codes, "pass": passed}
        result["pass"] &= passed
    if clock_reference:
        name, reference = clock_reference
        if name not in codes:
            raise ValueError(f"{name}: clock reference channel is absent from the capture")
        clock = sample_clock_statistics(codes[name], interval, reference)
        clock_ok = abs(clock["rate_error_ppm"]) <= clock_tolerance
        clock.update(channel=name, reference_hz=reference, tolerance_ppm=clock_tolerance)
        clock["pass"] = clock_ok
        result["clock_reference"] = clock
        result["pass"] &= clock_ok
    if sine_reference is not None:
        name, reference = sine_reference
        if name not in codes:
            raise ValueError(f"{name}: sine reference channel is absent from the capture")
        sine = sine_residual_statistics(codes[name], interval, reference, result["source_layout"] == 2,
                                        sine_residual_limit_codes, sine_outlier_limit or 0)
        result["sine_reference"] = {"channel": name, "reference_hz": reference, **sine}
        result["pass"] &= sine["pass"]
    if interleave_frequency_hz is not None:
        if result["source_layout"] != 2:
            raise ValueError("interleave timing needs an interleaved CH1 capture")
        sine = raw_interleave_sine_statistics(codes["CHAN1"], interval, interleave_frequency_hz)
        passed = (sine["fit_valid"] and abs(sine["second_minus_first_skew_ns"]) <= skew_tolerance_ns and
                  sine["gain_mismatch_pct"] <= gain_tolerance_pct)
        result["interleave_timing"] = {**sine, "frequency_hz": interleave_frequency_hz,
                                      "skew_tolerance_ns": skew_tolerance_ns, "gain_tolerance_pct": gain_tolerance_pct,
                                      "pass": passed}
        if uncorrected_first_adc and sine["fit_valid"]:
            result["interleave_timing"].update(panel_interleave_corrections(
                sine, uncorrected_first_adc, result["sample_ticks"], result["sample_timer_hz"]))
        result["pass"] &= passed
    return result


def adc_bus_glitch_candidates(codes):
    count = 0
    first = []
    # RAW decoding yields offset binary. Apply the OpenOSC signature in signed ADC codes.
    # At a record boundary, use the one available neighbor for both sides.
    if len(codes) >= 2:
        last = len(codes) - 1
        for index, code in enumerate(codes):
            if code not in (128 + 63, 128 + 127):
                continue
            before = codes[index - 1 if index else 1] - 128
            after = codes[index + 1 if index < last else last - 1] - 128
            if abs(before) <= 8 and abs(after) <= 8:
                count += 1
                if len(first) < 16:
                    first.append({"sample_index": index, "code": code - 128})
    return {"candidate_count": count, "first_candidates": first}


def adc_phase_statistics(codes, gain, zero):
    count = len(codes)
    total = sum(codes)
    squares = sum(code * code for code in codes)
    return {"count": count, "mean_code": total / count - 128, "mean_v": (total / count - zero) * gain,
            "rms_noise_codes": math.sqrt(squares * count - total * total) / count,
            "rail_samples": codes.count(0) + codes.count(255)}


def check_adc_phase_dc(reading, reference, voltage_tolerance):
    reading["voltage_error_v"] = reading["mean_v"] - reference
    reading["pass"] = (not reading["rail_samples"] and reading["rms_noise_codes"] <= 10 and
                       abs(reading["voltage_error_v"]) <= voltage_tolerance)


def interleave_adc_statistics(samples, high_first, gain, zero):
    if len(samples) < 2:
        raise ValueError("interleaved waveform needs data from both ADCs")
    result = {}
    first_high = 0 if high_first else 1
    for name, start in (("high_adc", first_high), ("low_adc", 1 - first_high)):
        result[name] = adc_phase_statistics(samples[start::2], gain, zero)
    result["low_minus_high_codes"] = result["low_adc"]["mean_code"] - result["high_adc"]["mean_code"]
    return result


class AdcSineFit(NamedTuple):
    amplitude: float
    phase: float
    residual: float
    center: float


def fit_adc_sine(codes, start, radians_per_sample, stride=2):
    # Fit the two quadratures and a separate DC intercept. Centering the sums keeps
    # a fractional-cycle window or differing ADC DC offsets out of the phase result.
    count = len(codes)
    total = sum(codes)
    square = sum(code * code for code in codes)
    c = s = cc = ss = cs = yc = ys = 0.0
    for index, code in enumerate(codes):
        angle = (stride * index + start) * radians_per_sample
        cosine, sine = math.cos(angle), math.sin(angle)
        c += cosine
        s += sine
        cc += cosine * cosine
        ss += sine * sine
        cs += cosine * sine
        yc += code * cosine
        ys += code * sine
    cc -= c * c / count
    ss -= s * s / count
    cs -= c * s / count
    yc -= total * c / count
    ys -= total * s / count
    determinant = cc * ss - cs * cs
    if determinant < 0.01 * count * count:
        raise ValueError("sine fit is underdetermined at the selected sample rate")
    cosine = (yc * ss - ys * cs) / determinant
    sine = (ys * cc - yc * cs) / determinant
    residual = max(0, (square - total * total / count - cosine * yc - sine * ys) / count)
    return AdcSineFit(math.hypot(cosine, sine), math.atan2(-sine, cosine), math.sqrt(residual),
                      (total - cosine * c - sine * s) / count)


def fit_interleave_phases(samples, interval, frequency, max_frequency=0.2):
    if not len(samples) or not 8 / len(samples) <= frequency * interval <= max_frequency:
        raise ValueError(f"sine check needs at least eight cycles per record and a frequency at most "
                         f"{max_frequency:.0%} of the sample rate")
    radians_per_sample = math.tau * frequency * interval
    return tuple(fit_adc_sine(samples[start::2], start, radians_per_sample) for start in (0, 1))


def adc_sine_fit_valid(amplitude, residual, rail_samples):
    return amplitude >= 12 and residual <= 0.08 * amplitude and not rail_samples


def sine_residual_statistics(samples, interval, frequency, interleaved, residual_limit, outlier_limit):
    if not samples or not 8 / len(samples) <= frequency * interval <= 0.2:
        raise ValueError("sine residual check needs at least eight cycles per record and a frequency at most 20% of the sample rate")
    step = math.tau * frequency * interval
    names = ("first_phase", "second_phase") if interleaved else ("single_adc",)
    stride = len(names)
    results = {}
    for start, name in enumerate(names):
        codes = samples[start::stride]
        fit = fit_adc_sine(codes, start, step, stride)
        rails = codes.count(0) + codes.count(255)
        maximum, count = 0.0, 0
        outliers = []
        for index, code in enumerate(codes):
            sample_index = start + stride * index
            expected = fit.center + fit.amplitude * math.cos(step * sample_index + fit.phase)
            error = code - expected
            magnitude = abs(error)
            maximum = max(maximum, magnitude)
            if magnitude <= residual_limit:
                continue
            count += 1
            if len(outliers) < 16:
                outliers.append({"sample_index": sample_index, "code": code - 128, "residual_codes": error})
        results[name] = {"amplitude_codes": fit.amplitude, "residual_rms_codes": fit.residual,
                         "max_abs_residual_codes": maximum, "rail_samples": rails, "outlier_count": count,
                         "first_outliers": outliers, "fit_valid": adc_sine_fit_valid(fit.amplitude, fit.residual, rails)}
    count = sum(phase["outlier_count"] for phase in results.values())
    return {"phases": results, "outlier_count": count, "residual_limit_codes": residual_limit,
            "outlier_limit": outlier_limit,
            "pass": count <= outlier_limit and all(phase["fit_valid"] for phase in results.values())}


def interleave_sine_statistics(samples, high_first, interval, frequency):
    fits = fit_interleave_phases(samples, interval, frequency)
    high = 0 if high_first else 1
    high_fit, low_fit = fits[high], fits[1 - high]
    # Both fits use the published timestamps. The phase difference measures the
    # error relative to the nominal one-sample spacing, with positive meaning late LOW.
    skew = math.remainder(low_fit.phase - high_fit.phase, math.tau) / (math.tau * frequency)
    gain_error = 100 * (low_fit.amplitude / high_fit.amplitude - 1) if high_fit.amplitude >= 12 else None
    return {"high_amplitude_codes": high_fit.amplitude, "low_amplitude_codes": low_fit.amplitude,
            "high_residual_codes": high_fit.residual, "low_residual_codes": low_fit.residual,
            "low_minus_high_gain_pct": gain_error, "skew_ns": skew * 1e9,
            "high_to_low_ns": (interval + skew) * 1e9, "low_to_high_ns": (interval - skew) * 1e9}


def raw_interleave_sine_statistics(samples, interval, frequency, max_frequency=0.2, *, fits=None):
    if fits is None:
        fits = fit_interleave_phases(samples, interval, frequency, max_frequency)
    phases = {}
    for index, name in enumerate(("first_phase", "second_phase")):
        fit = fits[index]
        codes = samples[index::2]
        rails = codes.count(0) + codes.count(255)
        phases[name] = {"amplitude_codes": fit.amplitude, "residual_codes": fit.residual, "rail_samples": rails,
                        "fit_valid": adc_sine_fit_valid(fit.amplitude, fit.residual, rails)}
    phase = math.remainder(fits[1].phase - fits[0].phase, math.tau)
    skew = phase / (math.tau * frequency)
    smaller, larger = sorted(fit.amplitude for fit in fits)
    # The fundamental is proportional to the sum of the ADC phasors. The interleave image uses their difference.
    difference = math.hypot(larger - smaller, 2 * math.sqrt(larger * smaller) * math.sin(phase / 2))
    fundamental = math.hypot(larger - smaller, 2 * math.sqrt(larger * smaller) * math.cos(phase / 2))
    return {**phases, "fit_valid": all(phase["fit_valid"] for phase in phases.values()),
            "image_dbc": 20 * math.log10(max(1e-9, difference / max(1e-9, fundamental))),
            "gain_mismatch_pct": 100 * (larger / smaller - 1) if smaller >= 12 else None,
            "second_minus_first_skew_ns": skew * 1e9,
            "first_to_second_ns": (interval + skew) * 1e9, "second_to_first_ns": (interval - skew) * 1e9}


def interleave_raw_tone(path, frequency, captures, setup):
    try:
        frame, codes = read_raw_path(path)
        if frame["source_layout"] != 2 or frame["rolling"] or frame["samples_per_channel"] < 4096:
            raise ValueError("expected a non-Roll CH1 interleaved capture with at least 4096 samples")
        channel = frame["channels"]["CHAN1"]
        if not channel["calibrated"] or channel["coupling"] != "DC" or "interleave_offset_codes" not in frame:
            raise ValueError("expected calibrated DC input and recorded ADC offset")
        record = (frame["sequence"], frame["timestamp_us"])
        if record in captures:
            raise ValueError("each tone and correction state needs a fresh capture")
        captures.add(record)
        current = {key: frame[key] for key in ("sample_timer_hz", "sample_ticks", "timebase_ns",
                                               "samples_per_channel", "interleave_offset_codes", "channels")}
        if setup is not None and setup != current:
            raise ValueError("scope setup or ADC offset changed between captures")
        interval = frame["sample_interval_s"]
        samples = codes["CHAN1"][:4096]
        fits = fit_interleave_phases(samples, interval, frequency, max_frequency=0.5)
        stats = raw_interleave_sine_statistics(samples, interval, frequency, fits=fits)
        if not stats["fit_valid"]:
            raise ValueError("sine fit failed amplitude, clipping, or residual limits")
        return current, interval, samples, fits, stats["image_dbc"]
    except (OSError, ValueError) as exc:
        raise ValueError(f"{path} at {frequency:g} Hz: {exc}") from exc


def interleave_image_comparison(frequency, before, after, fit_valid=True):
    return {"frequency_hz": frequency, "before_image_dbc": before, "after_image_dbc": after,
            "improvement_db": before - after, "pass": fit_valid and after <= max(before + 1, -52)}


def interleave_image_report(setup, results):
    improvement = median(row["improvement_db"] for row in results)
    return {"setup": setup, "tones": results, "median_improvement_db": improvement,
            "pass": improvement >= 3 and all(row["pass"] for row in results)}


def compare_interleave_raw(tones):
    if len(tones) < 5 or len({frequency for frequency, _, _ in tones}) != len(tones):
        raise ValueError("provide at least five distinct verification tones")
    if any(not math.isfinite(frequency) or frequency <= 0 for frequency, _, _ in tones):
        raise ValueError("verification tone frequencies must be positive and finite")
    captures = set()
    setup = None
    results = []
    for frequency, before_path, after_path in sorted(tones, key=lambda tone: tone[0]):
        images = []
        for path in (before_path, after_path):
            setup, _, _, _, image = interleave_raw_tone(path, frequency, captures, setup)
            images.append(image)
        before, after = images
        results.append(interleave_image_comparison(frequency, before, after))
    return interleave_image_report(setup, results)


INTERLEAVE_FIR_RADIUS = 4
INTERLEAVE_FIR_TAPS = 2 * INTERLEAVE_FIR_RADIUS + 1
Q15_UNITY = 32768


def fit_interleave_filter(tones):
    # A real, centered stencil estimates HIGH minus LOW. Fit both quadratures
    # of that error and regularize the tap energy and alternating tap sum.
    offsets = range(-INTERLEAVE_FIR_RADIUS, INTERLEAVE_FIR_RADIUS + 1)
    size = INTERLEAVE_FIR_TAPS
    equation = [[0.35**2 * (-1 if (i + j) & 1 else 1) + (0.25 if i == j else 0)
                 for j in range(size)] + [0.0] for i in range(size)]
    for radians_per_sample, high_over_low in tones:
        basis = [cmath.rect(1.0, radians_per_sample * offset) * (1 if offset & 1 else high_over_low)
                 for offset in offsets]
        for i, left in enumerate(basis):
            for j, right in enumerate(basis):
                equation[i][j] += (left.conjugate() * right).real
            equation[i][-1] += (left.conjugate() * (high_over_low - 1)).real
    # The positive energy penalty makes the normal matrix positive definite.
    for index, row in enumerate(equation):
        pivot = row[index]
        if not math.isfinite(pivot) or pivot <= 0:
            raise ValueError("could not solve the interleave filter")
        row[index:] = [value / pivot for value in row[index:]]
        for other_index, other in enumerate(equation):
            if other_index != index:
                factor = other[index]
                other[index:] = [value - factor * coefficient for value, coefficient in zip(other[index:], row[index:])]
    taps = [round(row[-1] * Q15_UNITY) for row in equation]
    if not 0 < sum(abs(tap) for tap in taps) <= Q15_UNITY // 4:
        raise ValueError("fitted interleave filter is outside the Q15 tap norm limit")
    return taps


def round_signed_quotient(value, divisor):
    magnitude = (abs(value) + divisor // 2) // divisor
    return -magnitude if value < 0 else magnitude


def preview_interleave_filter(samples, first_adc, taps, zero_q8):
    corrected = bytearray(samples)
    radius = INTERLEAVE_FIR_RADIUS
    high = int(first_adc == "low")
    baseline = -sum(taps) * zero_q8
    for index in range(radius + high, len(samples) - radius, 2):
        window = samples[index - radius:index + radius + 1]
        if 0 in window or 255 in window:
            continue
        total = sum(tap * (code - 128) for tap, code in zip(taps, window))
        delta_q8 = round_signed_quotient(total * 256 + baseline, Q15_UNITY)
        # Quantize to the signed eight-bit samples exported by the instrument.
        corrected_q8 = (samples[index] - 128) * 256 - delta_q8
        corrected[index] = max(0, min(255, round_signed_quotient(corrected_q8, 256) + 128))
    return corrected


def train_interleave_raw(training, validation):
    if len(training) < 6 or len(validation) < 5:
        raise ValueError("provide at least six training tones and five independent validation tones")
    inputs = [*training, *validation]
    frequencies = [frequency for frequency, _, _ in inputs]
    if len(set(frequencies)) != len(frequencies) or any(not math.isfinite(hz) or hz <= 0 for hz in frequencies):
        raise ValueError("training and validation frequencies must be distinct, positive and finite")
    if any(first_adc not in ("high", "low") for _, first_adc, _ in inputs):
        raise ValueError("identify the first ADC of every capture as high or low")
    captures = set()
    setup = None
    ratios = []
    for frequency, first_adc, path in training:
        setup, interval, _, fits, _ = interleave_raw_tone(path, frequency, captures, setup)
        high = int(first_adc == "low")
        high_phasor, low_phasor = (cmath.rect(*fits[index][:2]) for index in (high, 1 - high))
        ratios.append((math.tau * frequency * interval, high_phasor / low_phasor))
    taps = fit_interleave_filter(ratios)
    zero = setup["channels"]["CHAN1"]["zero_code"]
    if not -128 <= zero <= 127:
        raise ValueError("invalid ADC zero for interleave filter")
    zero_q8 = round(zero * 256)
    results = []
    for frequency, first_adc, path in sorted(validation, key=lambda tone: tone[0]):
        _, interval, samples, _, _ = interleave_raw_tone(path, frequency, captures, setup)
        corrected = preview_interleave_filter(samples, first_adc, taps, zero_q8)
        radius = INTERLEAVE_FIR_RADIUS
        before = raw_interleave_sine_statistics(samples[radius:-radius], interval, frequency, max_frequency=0.5)
        after = raw_interleave_sine_statistics(corrected[radius:-radius], interval, frequency, max_frequency=0.5)
        results.append(interleave_image_comparison(frequency, before["image_dbc"], after["image_dbc"], after["fit_valid"]))
    return {**interleave_image_report(setup, results), "fir_taps_q15": taps, "zero_q8": zero_q8,
            "training_frequencies_hz": sorted(frequency for frequency, _, _ in training)}


def panel_interleave_corrections(sine, first_adc, sample_ticks, timer_hz):
    first = sine["first_phase"]["amplitude_codes"]
    second = sine["second_phase"]["amplitude_codes"]
    skew_ps = sine["second_minus_first_skew_ns"] * 1000
    gain_ppm = (second / first if first_adc == "high" else first / second) * 1000000
    if first_adc == "low":
        skew_ps = -skew_ps
    suggestions = {"uncorrected_first_adc": first_adc}
    if 800000 <= gain_ppm <= 1200000:
        suggestions["suggested_panel_gain_ppm"] = round(gain_ppm / 1000) * 1000
    limit = min(5000, sample_ticks * 250000000000 // timer_hz)
    if abs(skew_ps) <= limit:
        suggestions["suggested_panel_skew_ps"] = max(-limit, min(limit, round(skew_ps / 25) * 25))
    return suggestions


def sample_clock_statistics(samples, interval, frequency):
    expected_period = 1 / (interval * frequency)
    if not 8 <= expected_period <= len(samples) / 32:
        raise ValueError("sample clock check needs at least 32 reference cycles and eight samples per cycle")
    low, high = min(samples), max(samples)
    if low == 0 or high == 255 or high - low < 24:
        raise ValueError("reference sine is clipped or spans fewer than 24 ADC codes")

    center = (low + high) / 2
    crossings = []
    before = samples[0]
    for index, after in enumerate(samples[1:], 1):
        if before <= center < after:
            crossing = (index - 1) + (center - before) / (after - before)
            if crossings and abs(crossing - crossings[-1] - expected_period) > expected_period / 4:
                raise ValueError("reference sine crossings are irregular or too far from the declared rate")
            crossings.append(crossing)
        before = after
    if len(crossings) < 32:
        raise ValueError("sample clock check found fewer than 32 rising crossings")

    # Regress crossing positions against whole cycle numbers. All crossings
    # contribute, so noise and ADC quantization at either end have little weight.
    middle = (len(crossings) - 1) / 2
    period = (sum((index - middle) * crossing for index, crossing in enumerate(crossings)) /
              sum((index - middle) ** 2 for index in range(len(crossings))))
    fit = fit_adc_sine(samples, 0, math.tau / period, stride=1)
    if not adc_sine_fit_valid(fit.amplitude, fit.residual, 0):
        raise ValueError("input does not fit a clean reference sine")
    reported_rate = 1 / interval
    estimated_rate = period * frequency
    return {"reported_rate_hz": reported_rate, "estimated_rate_hz": estimated_rate,
            "rate_error_ppm": (estimated_rate / reported_rate - 1) * 1e6,
            "rising_crossings": len(crossings), "sine_amplitude_codes": fit.amplitude, "sine_residual_codes": fit.residual}


def verify_sample_rate(device, channel, frequency, tolerance):
    if any(not math.isfinite(value) or value <= 0 for value in (frequency, tolerance)):
        raise ValueError("reference frequency and ppm tolerance must be finite and positive")
    identity = query(device, "*IDN?")
    if query(device, "TRIG:STAT?").upper() == "STOP":
        raise ValueError("start acquisition before checking the sample clock")
    workload = settings(device)
    validate_workload(workload)
    name = f"CHAN{channel}"
    if workload[f"ch{channel}_enabled"] != "1":
        raise ValueError(f"enable {name} and connect the reference sine")
    depth = int(Decimal(workload["samples_per_channel"]))
    if not 0 < depth <= 524288:
        raise ValueError("invalid configured record depth")
    send(device, "WAV:SNAP")
    try:
        payload = definite_block(device, "WAV:FRAM?", 2 * depth + 512)
        sequence, channels, headers, samples = frame_layout(payload, workload)
        index = channels.index(name)
        result = sample_clock_statistics(samples[index * depth:(index + 1) * depth], headers[index][0], frequency)
        verified = query(device, "WAV:TIM?")
        if verified not in ("0", "1") or int(query(device, "WAV:SEQ?")) != sequence:
            raise ValueError("waveform timing metadata is invalid or belongs to a different capture")
        if settings(device) != workload or query(device, "TRIG:STAT?").upper() == "STOP":
            raise ValueError("scope settings changed during sample clock verification")
        return {**recording_device(device, identity), "channel": name, "sequence": sequence, "settings": workload,
                "device_timing_verified": verified == "1", "reference_hz": frequency, "tolerance_ppm": tolerance,
                **result, "pass": abs(result["rate_error_ppm"]) <= tolerance}
    finally:
        send(device, "WAV:SNAP")


def verify_counter(device, channel, frequency, tolerance, observations):
    if any(not math.isfinite(value) or value <= 0 for value in (frequency, tolerance)) or observations < 1:
        raise ValueError("use a positive reference frequency, ppm tolerance and observation count")
    identity = query(device, "*IDN?")
    name = f"CHAN{channel}"

    def controls():
        return tuple(query(device, command).upper() for command in
                     ("SYST:MODE?", "TRIG:EDGE:SOUR?", f"{name}:DISP?", "OUTP?"))

    if controls() != ("SCOP", name, "1", "0"):
        raise ValueError(f"select Scope and {name} as the enabled trigger source, with generator output off")
    core_hz = snapshot(device)["core_hz"]
    quality_command = "MEAS:FCNT:QUAL?"
    qualities = ("CLEAN", "FILTERED", "UNVERIFIED", "UNCERTAIN", "CHANGING")

    def quality():
        reply = query(device, quality_command, allow_nan=True).upper()
        if reply == "NAN":
            return None
        state, separator, level = reply.partition(",")
        if not separator or state not in qualities or not level.isascii() or not level.isdigit():
            raise ValueError(f"{quality_command}: invalid counter quality {reply!r}")
        return [state, int(level)]

    samples, errors = [], []
    for index in range(observations):
        if index:
            time.sleep(1.1)
        before = quality()
        answer = query(device, f"{name}:FCNT?", allow_nan=True)
        reading = None if answer.upper() == "NAN" else float(answer)
        if reading is not None and (not math.isfinite(reading) or reading < 0):
            raise ValueError(f"{name}:FCNT?: invalid frequency {answer!r}")
        after = quality()
        ppm = (reading / frequency - 1) * 1e6 if reading else None
        if reading and before == after and before and before[0] in ("CLEAN", "FILTERED"):
            errors.append(ppm)
        samples.append({"frequency_hz": reading, "error_ppm": ppm, "quality_before": before, "quality_after": after})

    if controls() != ("SCOP", name, "1", "0") or snapshot(device)["core_hz"] != core_hz:
        raise ValueError("scope controls or core clock changed during counter verification")
    return {**recording_device(device, identity), "core_hz": core_hz,
            "channel": name, "reference_hz": frequency, "tolerance_ppm": tolerance, "observations": samples,
            "qualified_observations": len(errors), "median_error_ppm": median(errors) if errors else None,
            "max_abs_error_ppm": max(map(abs, errors)) if errors else None,
            "pass": len(errors) == observations and all(abs(error) <= tolerance for error in errors)}


def frame_frequencies(device, frame):
    source = query(device, "WAV:SOUR?").upper()
    if source not in ("CHAN1", "CHAN2"):
        raise ValueError("WAV:SOUR?: expected CHAN1 or CHAN2")
    selected = source
    frequencies = {}
    try:
        for channel in frame["channels"]:
            if selected != channel:
                send(device, f"WAV:SOUR {channel}")
                selected = channel
            fields = query(device, "WAV:MEAS? REC").split(",")
            if len(fields) != 17 or fields[-2] not in ("0", "1") or fields[-1] not in ("EDGE", "SPEC", "CNT", "CNT?", "NONE"):
                raise ValueError("WAV:MEAS? REC: unexpected waveform measurements")
            frequency = None if fields[0].upper() == "NAN" else float(fields[0])
            if frequency is not None and (not math.isfinite(frequency) or frequency <= 0 or fields[-1] == "NONE"):
                raise ValueError("WAV:MEAS? REC: invalid frequency")
            if counters(device, "WAV:SEQ?", ("sequence",))["sequence"] != frame["sequence"]:
                raise ValueError("WAV:MEAS? REC: response belongs to a different waveform")
            frequencies[channel] = {"frequency_hz": frequency, "source": fields[-1], "clipped": fields[-2] == "1"}
        return frequencies
    finally:
        if selected != source:
            send(device, f"WAV:SOUR {source}")


def verify_frame(device, workload, with_positions=False, with_ranges=False, with_timing=False, with_frequency=False,
                 with_probes=False, with_trigger=False, interleave=None, interleave_frequency=None, with_coupling=False,
                 fir_signature=None):
    depth = Decimal(workload["samples_per_channel"])
    if not 0 < depth <= 524288 or depth != depth.to_integral_value():
        raise ValueError("invalid configured record depth")
    send(device, "WAV:SNAP")  # Release any older frame retained by a waveform query.
    try:
        payload = definite_block(device, "WAV:FRAM?", 2 * int(depth) + 512)
        layout = frame_layout(payload, workload)
        frame = summarize_frame(layout, workload, with_trigger=with_trigger)
        if interleave is not None:
            state = frame_interleave(device, frame["sequence"], interleave, fir_signature)
            if state["active"]:
                _, channels, headers, samples = layout
                if channels != ["CHAN1"]:
                    raise ValueError("an interleaved waveform must contain only CHAN1")
                interval, _, gain, zero = headers[0]
                state.update(interleave_adc_statistics(samples, state["high_adc_first"], gain, zero))
                if interleave_frequency is not None:
                    state["sine"] = interleave_sine_statistics(samples, state["high_adc_first"], interval, interleave_frequency)
            frame["interleave"] = state
        if with_timing:
            frame["timing"] = frame_timing(device, frame)
        if with_positions:
            positions = counters(device, "WAV:POS?", ("sequence", "CHAN1", "CHAN2"))
            if positions.pop("sequence") != frame["sequence"]:
                raise ValueError("WAV:POS?: response belongs to a different waveform")
            if any(position > 160 for position in positions.values()):
                raise ValueError("WAV:POS?: position outside 0–160")
            frame["analog_positions"] = positions
        if with_ranges:
            ranges = counters(device, "WAV:SCAL?", ("sequence", "CHAN1", "CHAN2"))
            if ranges.pop("sequence") != frame["sequence"]:
                raise ValueError("WAV:SCAL?: response belongs to a different waveform")
            frame["analog_ranges_mv"] = ranges
        if with_probes:
            probes = counters(device, "WAV:PROB?", ("sequence", "CHAN1", "CHAN2"))
            if probes.pop("sequence") != frame["sequence"]:
                raise ValueError("WAV:PROB?: response belongs to a different waveform")
            for channel in frame["channels"]:
                if probes[channel] != Decimal(workload[f"ch{channel[-1]}_probe"]):
                    raise ValueError(f"WAV:PROB?: {channel} captured ratio differs from the requested ratio")
            frame["probe_ratios"] = probes
        if with_coupling:
            coupling = counters(device, "WAV:COUP?", ("sequence", "CHAN1", "CHAN2"))
            if coupling.pop("sequence") != frame["sequence"]:
                raise ValueError("WAV:COUP?: response belongs to a different waveform")
            if any(value not in (0, 1) for value in coupling.values()):
                raise ValueError("WAV:COUP?: expected 0 for DC or 1 for AC")
            frame["coupling"] = {channel: "AC" if coupling[channel] else "DC" for channel in frame["channels"]}
        if with_frequency:
            frame["firmware_frequencies"] = frame_frequencies(device, frame)
        return frame
    finally:
        send(device, "WAV:SNAP")


def verify_analog_controls(frame, workload):
    captured_probes = frame.get("probe_ratios")
    coupling = frame.get("coupling")
    for channel in frame["channels"]:
        prefix = f"ch{channel[-1]}"
        tip_scale = Decimal(workload[f"{prefix}_volts_per_div"])
        probe = Decimal(workload[f"{prefix}_probe"])
        offset = Decimal(workload[f"{prefix}_offset_v"])
        if captured_probes is not None and captured_probes[channel] != probe:
            raise ValueError(f"{channel} captured probe ratio differs from the requested ratio")
        if coupling is not None and coupling[channel] != workload[f"{prefix}_coupling"]:
            raise ValueError(f"{channel} captured coupling differs from the requested coupling")
        if Decimal(frame["analog_ranges_mv"][channel]) * probe != tip_scale * 1000:
            raise ValueError(f"{channel} captured analog range differs from the requested range")
        steps = 80 - frame["analog_positions"][channel]
        if steps * tip_scale != 20 * offset:
            raise ValueError(f"{channel} captured analog position differs from the requested offset")


def counters(device, command, names):
    fields = query(device, command).split(",")
    if len(fields) != len(names) or not all(field.isascii() and field.isdecimal() for field in fields):
        raise ValueError(f"{command}: expected {len(names)} unsigned counters")
    return dict(zip(names, map(int, fields)))


def awg_settings(device):
    if query(device, "SOUR:FUNC?").upper() != "ARB":
        raise ValueError("select an arbitrary waveform for the AWG load recording")
    settings = counters(device, "SOUR:ARB:SRAT?", ("sample_rate",))
    settings.update(counters(device, "SOUR:ARB:POIN?", ("points",)))
    if not 1 <= settings["sample_rate"] <= 10_000_000 or not 2 <= settings["points"] <= 1024:
        raise ValueError("AWG load needs a valid sample rate and a table of 2 to 1024 points")
    return settings


def awg_table_hash(device, points):
    payload = definite_block(device, "SOUR:ARB:DATA?", 2048)
    if len(payload) != 2 * points or any(code > 4095 for (code,) in struct.iter_unpack("<H", payload)):
        raise ValueError("AWG table readback does not match the reported point count or DAC code range")
    return hashlib.sha256(payload).hexdigest()


def generator_counters(device):
    stats = counters(device, "SYST:PERF:GEN?", ("starts", "retunes"))
    stats.update(counters(device, "SYST:PERF:GEN:FAULT?", ("faults",)))
    return stats


def valid_fir_signature(value):
    return type(value) is int and 0 <= value <= 0xffffffff


def active_fir_signature(device):
    signature = counters(device, "ACQ:INT:FIR?", ("signature",))["signature"]
    if not valid_fir_signature(signature):
        raise ValueError("ACQ:INT:FIR?: invalid filter signature")
    return signature


def frame_interleave(device, sequence, expected, fir_signature=None):
    capture = counters(device, "WAV:INT?", ("sequence", "active"))
    if capture["sequence"] != sequence or capture["active"] != expected:
        raise ValueError("WAV:INT?: waveform does not match the recorded interleave state")
    if not expected:
        return {"active": 0}
    fields = query(device, "WAV:INT:OFFS?").split(",")
    if len(fields) != 4 or fields[0] != str(sequence) or any(value not in ("0", "1") for value in fields[1:3]):
        raise ValueError("WAV:INT:OFFS?: invalid metadata for the pinned waveform")
    try:
        shift = int(fields[3])
    except ValueError as exc:
        raise ValueError("WAV:INT:OFFS?: invalid offset") from exc
    if not -16 <= shift <= 16 or (fields[2] == "0" and shift != 0):
        raise ValueError("WAV:INT:OFFS?: invalid offset")
    gain = counters(device, "WAV:INT:GAIN?", ("sequence", "gain_ppm"))
    if gain["sequence"] != sequence or not 800000 <= gain["gain_ppm"] <= 1200000:
        raise ValueError("WAV:INT:GAIN?: invalid gain for the pinned waveform")
    skew = query(device, "WAV:INT:SKEW?").split(",")
    if len(skew) != 2 or skew[0] != str(sequence) or not -5000 <= int(skew[1]) <= 5000:
        raise ValueError("WAV:INT:SKEW?: invalid skew for the pinned waveform")
    result = {"active": 1, "high_adc_first": int(fields[1]), "offset_calibrated": int(fields[2]),
              "offset_codes": shift, "gain_ppm": gain["gain_ppm"], "skew_ps": int(skew[1])}
    if fir_signature is not None:
        used = counters(device, "WAV:INT:FIR?", ("sequence", "signature"))
        if used["sequence"] != sequence or used["signature"] != fir_signature:
            raise ValueError("WAV:INT:FIR?: pinned waveform does not match the recorded FIR signature")
        if fir_signature and (not result["offset_calibrated"] or result["gain_ppm"] != 1000000 or result["skew_ps"]):
            raise ValueError("WAV:INT:FIR?: inconsistent FIR and scalar corrections for the pinned waveform")
        result["fir_signature"] = used["signature"]
    return result


def interleave_scalar(device):
    gain = counters(device, "ACQ:INT:GAIN?", ("gain_ppm",))["gain_ppm"]
    skew = query(device, "ACQ:INT:SKEW?")
    digits = skew.removeprefix("-")
    if (not 800000 <= gain <= 1200000 or not digits.isascii() or not digits.isdecimal() or
            not -5000 <= int(skew) <= 5000):
        raise ValueError("invalid acquisition interleave gain or skew")
    return {"gain_ppm": gain, "skew_ps": int(skew)}


def interleave_state(device, with_fir=False):
    mode = query(device, "ACQ:INT?").upper()
    if mode not in ("0", "1", "AUTO"):
        raise ValueError("ACQ:INT?: expected 0, 1 or AUTO")
    state = counters(device, "ACQ:INT:STAT?", ("active", "blockers"))
    if state["active"] > 1 or state["blockers"] > 0xffffffff or state["active"] != (state["blockers"] == 0):
        raise ValueError("ACQ:INT:STAT?: inconsistent interleave status")
    if state["active"]:
        matching = query(device, "ACQ:INT:MATC?")
        if matching not in ("0", "1"):
            raise ValueError("ACQ:INT:MATC?: expected 0 or 1")
        state["gain_timing_match"] = int(matching)
        if with_fir:
            state["fir_signature"] = active_fir_signature(device)
            if state["fir_signature"] and matching != "1":
                raise ValueError("ACQ:INT:FIR?: filter active while gain/timing matching is off")
    return {"mode": mode, **state}


def frame_timing(device, frame):
    stamp = counters(device, "WAV:STAMP?", ("sequence", "capture_ms", "capture_us", "lcd", "submit_us", "latch_us"))
    mask = (1 << 32) - 1
    if any(value > mask for value in stamp.values()) or stamp["lcd"] > 1:
        raise ValueError("WAV:STAMP?: invalid timing fields")
    if stamp["sequence"] != frame["sequence"]:
        raise ValueError("WAV:STAMP?: response belongs to a different waveform")
    fields = query(device, "WAV:KEY?").split(",")
    names = ("generation", "sequence", "timestamp_us", "origin", "samples")
    if len(fields) != len(names) + 1 or not all(field.isascii() and field.isdecimal() for field in fields[:-1]):
        raise ValueError("WAV:KEY?: invalid record key")
    key = dict(zip(names, map(int, fields[:-1])))
    count = frame["samples_per_channel"]
    if key["sequence"] != frame["sequence"] or key["samples"] != count or key["origin"]:
        raise ValueError("WAV:KEY?: response belongs to a different waveform")
    first = key["timestamp_us"]
    duration = int((count - 1) * frame["sample_interval_s"] * 1e6)
    # The preamble can round the sample interval. Accept a one-microsecond difference.
    timer_difference = (first + duration - stamp["capture_us"]) & mask
    if timer_difference not in (0, 1, mask):
        raise ValueError("WAV:KEY? and WAV:STAMP? disagree on the captured interval")
    result = {"capture_start_us": first, "capture_ms": stamp["capture_ms"], "capture_us": stamp["capture_us"]}
    if stamp["lcd"]:
        stages = latch_delays(stamp["capture_us"], stamp["submit_us"], stamp["latch_us"])
        result.update((f"{name}_us", value) for name, value in zip(STAGES, stages))
    else:
        latest = counters(device, "SYST:PERF:SCOP:FRAM?", ("count", "sequence", "capture_us", "submit_us", "latch_us"))
        if latest["count"]:
            result["latest_latched_sequence"] = latest["sequence"]
    return result


def snapshot(device):
    return counters(device, "SYST:PERF?", PERFORMANCE_FIELDS)


def stall_snapshot(device):
    fields = query(device, "SYST:STAL?").split(",")
    if len(fields) < 2 or not all(field.isdecimal() for field in fields[:2]):
        raise ValueError("SYST:STAL?: invalid counters")
    count, longest = map(int, fields[:2])
    if len(fields) - 2 > min(8, count) or bool(longest) != bool(count):
        raise ValueError("SYST:STAL?: stall history disagrees with its counters")
    entries = []
    for field in fields[2:]:
        timing = field.split(":")
        if (len(timing) != 3 or not all(value.isdecimal() for value in timing[:2]) or
                any(cause not in "STGQPF" for cause in timing[2])):
            raise ValueError("SYST:STAL?: invalid stall entry")
        at, duration = map(int, timing[:2])
        if at >= 1 << 32 or not 0 < duration <= longest:
            raise ValueError("SYST:STAL?: invalid stall timing")
        entries.append({"started_at_ms": at, "duration_ms": duration, "causes": timing[2]})
    return count, longest, entries


def diagnostics(device, adc, with_burst=False):
    started = time.monotonic_ns()
    stages = counters(device, "SYST:PERF:SCOP?", STAGE_FIELDS)
    sampled_at = (started + time.monotonic_ns()) // 2
    yields = counters(device, "SYST:PERF:ADC:YIEL?", YIELD_FIELDS)
    result = {"sampled_at_ns": sampled_at, "scope": stages, "adc": adc, "yields": yields}
    if with_burst:
        started = time.monotonic_ns()
        result["burst"] = counters(device, "SYST:PERF:BURS?", BURST_FIELDS)
        result["burst_sampled_at_ns"] = (started + time.monotonic_ns()) // 2
    return result


def adc_deltas(start_adc, end_adc):
    if any(start_adc[key] != end_adc[key] for key in ADC_FIELDS[:5]):
        raise ValueError("ADC plan changed during recording")
    counts = {key: end_adc[key] - start_adc[key] for key in ADC_FIELDS[5:8]}
    if any(value < 0 for value in counts.values()):
        raise ValueError("ADC counters reset or wrapped during recording")
    return counts


def diagnostic_rates(before, after):
    seconds = (after["sampled_at_ns"] - before["sampled_at_ns"]) / 1e9
    if seconds <= 0:
        raise ValueError("invalid diagnostic observation window")
    latches = after["scope"]["timed_latches"] - before["scope"]["timed_latches"]
    counts = {key: after["yields"][key] - before["yields"][key] for key in YIELD_FIELDS}
    if latches < 0 or any(value < 0 for value in counts.values()):
        raise ValueError("diagnostic counters reset or wrapped during capture")
    return latches, latches / seconds, counts


def latch_delays(capture, submit, latch):
    mask = (1 << 32) - 1
    stages = ((submit - capture) & mask, (latch - submit) & mask, (latch - capture) & mask)
    if stages[0] + stages[1] != stages[2]:
        raise ValueError("invalid latch timestamp order")
    return stages


def read_latches(device, samples, previous, limit=None, *, command="SYST:PERF:SCOP:HIST?"):
    payload = definite_block(device, command, 4 + 16 * LATCH_HISTORY)
    if len(payload) < 4:
        raise ValueError(f"{command}: latch history is missing its counter")
    count, = struct.unpack_from("<I", payload)
    kept = min(count, LATCH_HISTORY)
    if len(payload) != 4 + 16 * kept:
        raise ValueError(f"{command}: latch history length disagrees with its counter")
    if count < previous or (limit is not None and count < limit):
        raise ValueError(f"{command}: latch counter reset or wrapped during recording")
    last = count if limit is None else min(count, limit)
    first = max(previous + 1, count - kept + 1)
    for ordinal in range(first, last + 1):
        sequence, capture, submit, latch = struct.unpack_from("<4I", payload, 4 + 16 * (ordinal - count + kept - 1))
        samples.append([ordinal, sequence, *latch_delays(capture, submit, latch)])
    return last


def sample_latches(device, duration, start, *, command="SYST:PERF:SCOP:HIST?"):
    samples = []
    deadline = time.monotonic() + duration
    while (remaining := deadline - time.monotonic()) > LATCH_POLL_SECONDS:
        time.sleep(LATCH_POLL_SECONDS)
        start = read_latches(device, samples, start, command=command)
    time.sleep(max(0, remaining))
    return samples, start


def report_latency_samples(samples, start, end, stages=STAGES):
    previous = start
    for ordinal, sequence, prep, lcd, total in samples:
        if not previous < ordinal <= end or not 0 <= sequence < 1 << 32 or min(prep, lcd) < 0 or prep + lcd != total:
            raise ValueError("invalid recorded latch sample")
        previous = ordinal
    latches = end - start
    print(f"  Latency samples in run: {len(samples)}/{latches} timed latches")
    if not samples:
        return
    print("  Sampled latency in µs (p50 / p95 / p99)")
    for index, stage in enumerate(stages, 2):
        values = sorted(row[index] for row in samples)
        percentiles = " / ".join(str(values[(len(values) * q + 99) // 100 - 1]) for q in (50, 95, 99))
        print(f"    {stage.replace('_', ' ')}: {percentiles}")


def scope_sequence_coverage(samples):
    # Count only the span bracketed by two observed latches. Acquisitions
    # before or after those latches cannot be attributed to this span.
    sequences = [row[1] for row in samples]
    span = 1
    for previous, current in zip(sequences, sequences[1:]):
        advance = (current - previous) & 0xffffffff
        if not 0 < advance < 0x80000000:
            raise ValueError("latched scope record sequences did not advance")
        span += advance
    return len(sequences), span


def burst_rates(before, after, workload, interleaved=False):
    adc = before["adc"]
    dma = adc_deltas(adc, after["adc"])
    depth = Decimal(workload["samples_per_channel"])
    rate = Decimal(workload["sample_rate_hz"])
    ticks = adc["timer_ticks"]
    word_ticks = ticks * (2 if interleaved else 1)
    if (word_ticks not in (2, 4) or adc["timer_hz"] not in (200_000_000, 280_000_000) or
            adc["decimation"] != 1 or adc["record_depth"] != depth or adc["block_samples"] != 2 * depth or
            Decimal(adc["timer_hz"]) != rate * ticks):
        raise ValueError("expected an active CarlOSC burst plan at the recorded depth, sample rate, and clock")
    start, end = before["burst"], after["burst"]
    elapsed = (after["burst_sampled_at_ns"] - before["burst_sampled_at_ns"]) / 1e9
    counts = {key: end[key] - start[key] for key in ("completed", "sample_pairs", "processing_yields", "immediate_rearms")}
    if elapsed <= 0 or any(value < 0 for value in counts.values()) or end["max_processing_cycles"] < start["max_processing_cycles"]:
        raise ValueError("invalid burst observation window or reset burst counters")
    if (not counts["completed"] or counts["sample_pairs"] != counts["completed"] * adc["block_samples"] or
            dma["dma_blocks"]):
        raise ValueError("burst counters do not match continuous burst acquisition")
    return counts, counts["completed"] / elapsed


def verify_stream(dma, burst_before, burst_after):
    if not dma or not dma["dma_blocks"] or burst_before.keys() != set(BURST_FIELDS) or burst_after != burst_before:
        raise ValueError("expected completed CarlOSC streaming DMA blocks and no new bursts")
    return dma["dma_blocks"]


def burst_switch(device, command):
    value = query(device, command + "?")
    if value not in ("0", "1"):
        raise ValueError(f"{command}?: expected 0 or 1")
    return int(value)


def burst_overlap_count(device):
    return counters(device, "SYST:PERF:BURS:OVER?", ("fills",))["fills"]


def validate_burst_overlap(overlap):
    enabled = overlap["enabled"]
    fills = overlap["after"] - overlap["before"]
    if enabled not in (0, 1) or fills < 0 or bool(fills) != bool(enabled):
        raise ValueError("burst overlap counters do not match the requested mode")
    return fills


def repair_counters(device):
    return counters(device, "SYST:PERF:BURS:REP?", ("repaired", "last_cycles", "max_cycles"))


def validate_adc_repair(repair):
    enabled, before, after = (repair[key] for key in ("enabled", "before", "after"))
    repaired = after["repaired"] - before["repaired"]
    if (enabled not in (0, 1) or repaired < 0 or after["max_cycles"] < before["max_cycles"] or
            after["last_cycles"] > after["max_cycles"] or bool(after["last_cycles"]) != bool(enabled) or
            (not enabled and repaired)):
        raise ValueError("ADC repair counters do not match the recorded setting")
    return repaired


def verify_fast_adc_plan(adc, interleaved):
    if adc["timer_hz"] != 280_000_000 or adc["timer_ticks"] != (1 if interleaved else 2):
        raise ValueError("ADC repair comparison requires the two-tick 280 MHz ADC burst")


@contextmanager
def temporary_burst_switch(device, command, requested):
    if requested is None:
        yield
        return
    previous = burst_switch(device, command)
    if requested == previous:
        yield
        return
    try:
        send(device, f"{command} {requested}")
        if burst_switch(device, command) != requested:
            raise ValueError(f"the instrument did not apply {command} {requested}")
        yield
    finally:
        send(device, f"{command} {previous}")
        if burst_switch(device, command) != previous:
            raise ValueError(f"the instrument did not restore {command} {previous}")


def rates(before, after):
    if not before["core_hz"] or before["core_hz"] != after["core_hz"]:
        raise ValueError("core clock changed during capture")
    delta = {key: after[key] - before[key] for key in PERFORMANCE_FIELDS if key != "core_hz"}
    if delta["uptime_ms"] <= 0 or any(value < 0 for value in delta.values()):
        raise ValueError("performance counters reset or wrapped during capture")
    seconds = delta["uptime_ms"] / 1000
    frames = delta["display_frames"]
    return {
        "seconds": seconds,
        "captures_per_s": delta["captures"] / seconds,
        "projections_per_s": delta["projections"] / seconds,
        "frames_per_s": frames / seconds,
        "draw_cycles_per_frame": delta["draw_cycles"] / frames if frames else None,
    }


def is_carlosc(identity):
    fields = identity.upper().split(",")
    return len(fields) == 4 and fields[0] == "CARLOSC" and fields[1] in ("ZT703S", "DS1052", "XDM1041")


def is_openosc(identity):
    return identity.upper().startswith("OPENOSC,")


def waveform_aa(device):
    value = query(device, "DISP:WAV:AA?")
    if value not in ("0", "1"):
        raise ValueError("DISP:WAV:AA?: expected 0 or 1")
    return int(value)


def digital_offsets(device):
    return [str(Decimal(query(device, f"CHAN{channel}:OFFS:DIG?")).normalize()) for channel in (1, 2)]


def stream_waveforms(device, workload, duration, mode, sample_history=None):
    depth = Decimal(workload["samples_per_channel"])
    if not 0 < depth <= 524288 or depth != depth.to_integral_value():
        raise ValueError("invalid configured record depth")
    buckets = USB_PREVIEW_BUCKETS if mode == "preview" else 0
    command = f"WAV:VIEW? {buckets}" if buckets else "WAV:FRAM?"
    capacity = 4 * min(int(depth), buckets) if buckets else 2 * int(depth)
    requested_ns = round(duration * 1e9)
    responses = []
    sequence = None
    sample_bytes = 0
    start = sent = time.monotonic_ns()
    while not responses or sent - start < requested_ns:
        reply = definite_block(device, command, capacity + 512)
        received = time.monotonic_ns()
        current, _, _, samples = frame_layout(reply, workload, buckets)
        if sequence is not None and not 0 < ((current - sequence) & 0xffffffff) < 0x80000000:
            raise ValueError(f"{command}: duplicate frame or capture sequence moved backwards")
        sequence = current
        if buckets and any(low > high for low, high in zip(samples[::2], samples[1::2])):
            raise ValueError(f"{command}: inverted min/max bucket")
        sample_bytes += len(samples)
        responses.append(received - sent)
        if sample_history:
            sample_history()
        sent = time.monotonic_ns()
    responses.sort()
    return {"mode": mode, "requested_ns": requested_ns, "elapsed_ns": sent - start,
            "replies": len(responses), "sample_bytes": sample_bytes,
            "p50_reply_ns": responses[(len(responses) * 50 + 99) // 100 - 1],
            "p95_reply_ns": responses[(len(responses) * 95 + 99) // 100 - 1]}


def record(device, duration, with_diagnostics=False, with_frame=False, with_burst=False, with_timing=False,
           with_latency_samples=False, with_frequency=False, with_trigger=False, usb_waveforms=None, *,
           with_burst_overlap=False, with_stall_history=False, core_mhz=None, settings_interval=None, fir_signature=None,
           adc_repair=None, with_awg=False, with_stream=False):
    identity = query(device, "*IDN?")
    carlosc = is_carlosc(identity)
    with_repair = adc_repair is not None
    if with_repair and with_burst_overlap:
        raise ValueError("record ADC repair and burst overlap comparisons separately")
    with_burst |= with_burst_overlap or with_repair
    if with_stream and (not carlosc or with_burst):
        raise ValueError("--carlosc-stream requires CarlOSC and cannot be combined with burst checks")
    with_latency_samples |= with_burst_overlap or with_repair
    with_diagnostics |= with_burst or with_latency_samples
    with_fir = fir_signature is not None
    if with_fir and (not carlosc or not valid_fir_signature(fir_signature)):
        raise ValueError("--fir-signature needs CarlOSC and a decimal signature from 0 to 4294967295")
    with_frame |= with_timing or with_frequency or with_trigger or with_fir
    if with_awg and settings_interval is None:
        raise ValueError("--awg-load requires --settings-interval to check output during the run")
    if settings_interval is not None:
        if not math.isfinite(settings_interval) or not 0 < settings_interval < duration:
            raise ValueError("--settings-interval must be positive and shorter than --seconds")
        if usb_waveforms or with_latency_samples:
            raise ValueError("--settings-interval needs a run without waveform streaming or latency polling")
    if (with_diagnostics or with_timing) and not carlosc:
        raise ValueError("CarlOSC diagnostics require the CarlOSC ZT703S USB bench build")
    if core_mhz is not None:
        if not 1 <= core_mhz <= 1000:
            raise ValueError("--core-mhz must be between 1 and 1000")
        active_mhz = query(device, "SYST:CLOC:MODE?")
        if active_mhz != str(core_mhz):
            raise ValueError(f"expected the {core_mhz} MHz core profile, instrument reports {active_mhz} MHz")
    if query(device, "SYST:MODE?").upper() != "SCOP" or query(device, "TRIG:STAT?").upper() == "STOP":
        raise ValueError("open Scope and start acquisition before recording")
    start_settings = settings(device)
    validate_workload(start_settings, with_awg)
    awg = awg_settings(device) if with_awg else None
    table_hash = awg_table_hash(device, awg["points"]) if with_awg else None
    generator_before = generator_counters(device) if with_awg and carlosc else None
    if with_trigger:
        edge_setup(start_settings)
    aa = waveform_aa(device) if carlosc else None
    offsets = digital_offsets(device) if carlosc else None
    interleave = interleave_state(device, with_fir) if carlosc or is_openosc(identity) else None
    scalar = interleave_scalar(device) if carlosc and interleave["active"] else None
    if with_fir and (not interleave["active"] or interleave["fir_signature"] != fir_signature):
        raise ValueError("enable interleaved CH1 with the requested FIR signature before recording")
    overlap = None
    if with_burst_overlap:
        maximum_depth = 32768 if interleave["active"] else 16384
        if (Decimal(start_settings["samples_per_channel"]) > maximum_depth or
                start_settings["trigger_sweep"] not in ("AUTO", "NORM")):
            raise ValueError(f"burst overlap needs Auto or Normal and at most {maximum_depth:,} samples per channel")
        with_frame |= bool(interleave["active"])
        overlap = {"enabled": burst_switch(device, "ACQ:BURS:OVER"), "requested_s": duration}
    repair = None
    if with_repair:
        if start_settings["trigger_sweep"] not in ("AUTO", "NORM"):
            raise ValueError("ADC repair comparison needs Auto or Normal sweep")
        if burst_switch(device, "ACQ:BURS:REP") != adc_repair:
            raise ValueError("ADC repair setting does not match the requested run")
        with_frame |= bool(interleave["active"])
        repair = {"enabled": adc_repair, "overlap_enabled": burst_switch(device, "ACQ:BURS:OVER")}
    if usb_waveforms and int(query(device, "*STB?")) & 4:
        raise ValueError("SCPI errors are pending before the USB waveform workload")
    if usb_waveforms:
        send(device, "WAV:SNAP")
    stall_before = stall_snapshot(device) if with_stall_history else None
    adc_before = counters(device, "SYST:PERF:ADC?", ADC_FIELDS) if carlosc else None
    stream_burst_before = counters(device, "SYST:PERF:BURS?", BURST_FIELDS) if with_stream else None
    before = snapshot(device)
    if core_mhz is not None and before["core_hz"] != core_mhz * 1_000_000:
        raise ValueError("SYST:PERF? core clock disagrees with SYST:CLOC:MODE?")
    detail_before = diagnostics(device, adc_before, with_burst) if with_diagnostics else None
    if overlap is not None:
        overlap["before"] = burst_overlap_count(device)
    if repair is not None:
        verify_fast_adc_plan(adc_before, interleave["active"])
        repair["before"] = repair_counters(device)
    transfers = settings_audit = None
    if usb_waveforms:
        samples = []
        last_sample = detail_before["scope"]["timed_latches"] if with_latency_samples else 0
        next_history = time.monotonic() + LATCH_POLL_SECONDS

        def sample_history():
            nonlocal next_history, last_sample
            if time.monotonic() >= next_history:
                last_sample = read_latches(device, samples, last_sample)
                next_history = time.monotonic() + LATCH_POLL_SECONDS

        transfers = stream_waveforms(device, start_settings, duration, usb_waveforms,
                                     sample_history if with_latency_samples else None)
    elif with_latency_samples:
        samples, last_sample = sample_latches(device, duration, detail_before["scope"]["timed_latches"])
    elif settings_interval is not None:
        settings_audit = audit_settings(device, duration, settings_interval, start_settings, fir_signature, awg, scalar=scalar)
    else:
        time.sleep(duration)
    after = snapshot(device)
    adc_after = counters(device, "SYST:PERF:ADC?", ADC_FIELDS) if carlosc else None
    stream_burst_after = counters(device, "SYST:PERF:BURS?", BURST_FIELDS) if with_stream else None
    detail_after = diagnostics(device, adc_after, with_burst) if with_diagnostics else None
    stalls = None
    if stall_before is not None:
        count, longest, entries = stall_snapshot(device)
        added = count - stall_before[0]
        if added < 0 or longest < stall_before[1]:
            raise ValueError("SYST:STAL?: stall counters reset during recording")
        stalls = {"count": added, "longest_since_boot_ms": longest, "entries": entries[-added:] if added else []}
    if overlap is not None:
        overlap["after"] = burst_overlap_count(device)
        if burst_switch(device, "ACQ:BURS:OVER") != overlap["enabled"]:
            raise ValueError("burst overlap setting changed during recording")
        validate_burst_overlap(overlap)
    if repair is not None:
        verify_fast_adc_plan(adc_after, interleave["active"])
        repair["after"] = repair_counters(device)
        if (burst_switch(device, "ACQ:BURS:REP") != repair["enabled"] or
                burst_switch(device, "ACQ:BURS:OVER") != repair["overlap_enabled"]):
            raise ValueError("ADC repair or burst overlap changed during recording")
        validate_adc_repair(repair)
    if transfers is not None:
        send(device, "WAV:SNAP")
        if int(query(device, "*STB?")) & 4:
            raise ValueError("the instrument reported a SCPI error during the USB waveform workload")
    if with_latency_samples:
        read_latches(device, samples, last_sample, detail_after["scope"]["timed_latches"])
    if query(device, "SYST:MODE?").upper() != "SCOP" or query(device, "TRIG:STAT?").upper() == "STOP":
        raise ValueError("Scope was closed or acquisition stopped during recording")
    frame = verify_frame(device, start_settings, with_positions=carlosc, with_ranges=carlosc, with_timing=with_timing,
                         with_frequency=with_frequency, with_probes=carlosc, with_trigger=with_trigger,
                         interleave=interleave["active"] if carlosc else None, with_coupling=carlosc,
                         fir_signature=fir_signature) if with_frame else None
    if frame is not None and carlosc:
        verify_analog_controls(frame, start_settings)
        if scalar is not None and any(frame["interleave"][key] != value for key, value in scalar.items()):
            raise ValueError("verified waveform does not match the recorded interleave gain or skew")
        frame["scale_source"] = query(device, "SYST:CAL:SCOP?")
        if frame["scale_source"] not in ("FACTORY", "NOMINAL", "PARTIAL", "COUNTS"):
            raise ValueError("SYST:CAL:SCOP?: unknown voltage scale source")
        frame["factory_calibration"] = counters(device, "SYST:CAL:FACT?", FACTORY_FIELDS)
        pwm = query(device, "SYST:CAL:PWM?")
        if pwm not in ("0", "1"):
            raise ValueError("SYST:CAL:PWM?: expected 0 or 1")
        frame["hardware_zero"] = int(pwm)
        gain = query(device, "SYST:CAL:GAIN?")
        if gain not in ("0", "1"):
            raise ValueError("SYST:CAL:GAIN?: expected 0 or 1")
        frame["user_gain"] = int(gain)
    if settings(device) != start_settings:
        raise ValueError("scope settings changed during recording")
    generator_after = generator_counters(device) if generator_before is not None else None
    if generator_before != generator_after:
        raise ValueError("CarlOSC DAC started, retuned, or faulted during the recording")
    if with_awg and (awg_settings(device) != awg or awg_table_hash(device, awg["points"]) != table_hash):
        raise ValueError("AWG rate, point count, or table changed during recording")
    if carlosc and waveform_aa(device) != aa:
        raise ValueError("waveform anti-aliasing changed during recording")
    if carlosc and digital_offsets(device) != offsets:
        raise ValueError("digital channel offsets changed during recording")
    if interleave is not None and interleave_state(device, with_fir) != interleave:
        raise ValueError("ADC interleave state changed during recording")
    if scalar is not None:
        if interleave_scalar(device) != scalar:
            raise ValueError("interleave gain or skew changed during recording")
        interleave.update(scalar)
    rates(before, after)
    result = {**recording_device(device, identity),
              "requested_seconds": duration, "settings": start_settings, "before": before, "after": after}
    if transfers is not None:
        result["usb_waveforms"] = transfers
    if settings_audit is not None:
        result["settings_audit"] = settings_audit
    if with_awg:
        result["awg_load"] = {"settings": awg, "table_sha256": table_hash, "before": generator_before,
                              "after": generator_after}
    if overlap is not None:
        result["burst_overlap"] = overlap
    if repair is not None:
        result["adc_repair"] = repair
    if stalls is not None:
        result["stalls"] = stalls
    if carlosc:
        result["waveform_aa"] = aa
        result["digital_offsets_v"] = offsets
        dma = adc_deltas(adc_before, adc_after)
        if with_stream:
            verify_stream(dma, stream_burst_before, stream_burst_after)
            result["stream_bursts"] = {"before": stream_burst_before, "after": stream_burst_after}
        if not with_diagnostics:
            result["adc"] = {"before": adc_before, "after": adc_after}
    if interleave is not None:
        result["interleave"] = interleave
    if with_diagnostics:
        diagnostic_rates(detail_before, detail_after)
        if with_burst:
            burst_rates(detail_before, detail_after, start_settings, bool(interleave["active"]))
        result["diagnostics"] = {"before": detail_before, "after": detail_after}
        if with_latency_samples:
            result["diagnostics"]["latency_samples"] = samples
    if frame is not None:
        result["frame"] = frame
    return result


def report_diagnostics(detail, workload, interleaved=False):
    before, after = detail["before"], detail["after"]
    latches, per_second, counts = diagnostic_rates(before, after)
    print(f"  Timed waveform latches: {latches} ({per_second:.3f}/s)")
    print(f"  DMA yields for display: {counts['display_yields']}/{counts['drain_yields']}")
    if latches:
        print("  Latency in µs (last in run / maximum since boot)")
        for stage in STAGES:
            last = after["scope"][f"last_{stage}_us"]
            maximum = after["scope"][f"max_{stage}_us"]
            print(f"    {stage.replace('_', ' ')}: {last} / {maximum}")
    if "latency_samples" in detail:
        report_latency_samples(detail["latency_samples"], before["scope"]["timed_latches"], after["scope"]["timed_latches"])
    if "burst" in before:
        counts, per_second = burst_rates(before, after, workload, interleaved)
        units = "CH1 samples" if interleaved else "sample pairs"
        print(f"  Burst completions: {counts['completed']} ({per_second:.3f}/s), "
              f"{counts['sample_pairs']} {units}")
        print(f"  Burst processing cycles (last in run / maximum since boot): "
              f"{after['burst']['last_processing_cycles']} / {after['burst']['max_processing_cycles']}")
        print(f"  Burst processing yields: {counts['processing_yields']}, immediate rearms: {counts['immediate_rearms']}")


def channel_reference(text, unit, positive=False):
    channel, separator, number = text.upper().partition("=")
    try:
        value = float(number)
        if (not separator or channel not in ("CHAN1", "CHAN2") or
                not math.isfinite(value) or (positive and value <= 0)):
            raise ValueError
        return channel, value
    except ValueError as exc:
        requirement = "positive, finite" if positive else "finite"
        raise argparse.ArgumentTypeError(f"use CHAN1={unit} or CHAN2={unit} with a {requirement} value") from exc


def dc_reference(text):
    return channel_reference(text, "VOLTS")


def dc_error(channel, reading, reference, tolerance):
    mean = reading["mean_v"]
    if not math.isfinite(mean) or not reading["minimum_v"] <= mean <= reading["maximum_v"]:
        raise ValueError(f"{channel}: invalid calibrated frame mean")
    error = mean - reference
    clipped = reading["rail_samples"] != 0
    return error, clipped, abs(error) <= tolerance and not clipped


def dc_accuracy(run, references, tolerance):
    results = {}
    for channel, reference in references.items():
        prefix = f"ch{channel[-1]}"
        if run["settings"][f"{prefix}_enabled"] != "1" or run["settings"][f"{prefix}_coupling"] != "DC":
            raise ValueError(f"{channel}: enable the channel and select DC coupling")
        reading = run.get("frame", {}).get("channels", {}).get(channel, {})
        if "mean_v" not in reading:
            raise ValueError(f"{channel}: record both runs again with --verify-frame to measure DC accuracy")
        results[channel] = dc_error(channel, reading, reference, tolerance)
    return results


def frequency_reference(text):
    return channel_reference(text, "HERTZ", positive=True)


def frequency_accuracy(run, references, tolerance):
    results = {}
    frame = run.get("frame", {})
    firmware = frame.get("firmware_frequencies")
    for channel, reference in references.items():
        if run["settings"][f"ch{channel[-1]}_enabled"] != "1":
            raise ValueError(f"{channel}: enable the channel to check frequency")
        reading = frame.get("channels", {}).get(channel, {})
        if "edge_frequency_hz" not in reading:
            raise ValueError(f"{channel}: record both runs again with --verify-frame to measure frequency accuracy")
        clipped = reading["rail_samples"] != 0
        def check(label, frequency, clipped, waveform=True):
            error = None if frequency is None else frequency - reference
            passed = error is not None and math.isfinite(error) and abs(error) <= tolerance and not clipped and waveform
            return label, frequency, error, clipped, passed

        checks = [check(f"raw edge frequency ({reading['edge_periods']} periods)", reading["edge_frequency_hz"], clipped)]
        if firmware is not None:
            reading = firmware[channel]
            source = reading["source"]
            checks.append(check(f"firmware frequency ({source})", reading["frequency_hz"],
                                clipped or reading["clipped"], source in ("EDGE", "SPEC")))
        results[channel] = checks
    return results


def validate_zero_setup(workload, name):
    validate_workload(workload)
    if workload["trigger_mode"] != "EDGE" or workload["trigger_sweep"] != "AUTO":
        raise ValueError(f"{name}: select Edge trigger and Auto sweep for zero calibration")
    for ch in (1, 2):
        if any(workload[f"ch{ch}_{key}"] != expected for key, expected in
               (("enabled", "1"), ("coupling", "DC"), ("probe", "1"))):
            raise ValueError(f"{name}: CHAN{ch} must be enabled, DC coupled, and 1x")


def calibration_profile(kind, profile, crc):
    if (type(profile) is not dict or type(profile.get("schema")) is not int or profile["schema"] != 1 or
            type(profile.get("enabled")) is not bool or type(profile.get("factory_crc16")) is not int or
            profile["factory_crc16"] != crc or profile.get("millivolts_per_division") != list(VOLTAGE_RANGES_MV)):
        raise ValueError(f"{kind}: invalid calibration profile header")
    zero = kind == "zero"
    if zero and profile.get("positions") != list(ZERO_POSITIONS):
        raise ValueError("zero: invalid positions")
    table = profile.get("zero_codes" if zero else "gain")
    if (type(table) is not list or len(table) != 2 or
            any(type(row) is not list or len(row) != len(VOLTAGE_RANGES_MV) for row in table)):
        raise ValueError(f"{kind}: invalid channel or range table")
    if zero:
        for row in table:
            for nodes in row:
                if (type(nodes) is not list or len(nodes) != len(ZERO_POSITIONS) or
                        any(type(code) not in (int, float) or not -16 <= code <= 16 for code in nodes)):
                    raise ValueError("zero: invalid correction")
    elif any(type(factor) not in (int, float) or not 0.8 <= factor <= 1.25 for row in table for factor in row):
        raise ValueError("gain: invalid correction")
    return profile["enabled"], table


def scope_boot_stamp(device):
    start = time.monotonic_ns()
    reading = snapshot(device)
    return {"host_start_ns": start, "host_end_ns": time.monotonic_ns(), "uptime_ms": reading["uptime_ms"]}


def boot_window(stamp):
    start, end, uptime = (stamp[key] for key in ("host_start_ns", "host_end_ns", "uptime_ms"))
    if (any(type(value) is not int for value in (start, end, uptime)) or not 0 <= start <= end or
            not 0 <= uptime <= 0xffffffff):
        raise ValueError("invalid scope uptime observation")
    # Uptime was sampled somewhere in the host query interval. Allow 10 ms for clock and tick uncertainty.
    duration = uptime * 1000000
    return start - duration - 10000000, end - duration + 10000000


def calibration_snapshot(device, kind):
    first = scope_boot_stamp(device)
    identity = query(device, "*IDN?")
    if not is_carlosc(identity):
        raise ValueError("connect a CarlOSC USB bench build")
    factory = counters(device, "SYST:CAL:FACT?", FACTORY_FIELDS)
    crc = factory["crc16"]
    if factory["valid"] != 1 or not 0 <= crc <= 0xffff or not any(factory[f"ch{ch}_scale"] == 1 for ch in (1, 2)):
        raise ValueError("usable factory calibration is required")
    profiles = {}
    for name in ("gain", "zero") if kind == "both" else (kind,):
        active = query(device, f"SYST:CAL:{name.upper()}?")
        if active not in ("0", "1"):
            raise ValueError(f"{name}: invalid active status")
        raw = json.loads(query(device, f"SYST:CAL:{name.upper()}:PROF?", limit=4097))
        calibration_profile(name, raw, crc)
        profiles[name] = {"active": active == "1", "profile": raw}
    last = scope_boot_stamp(device)
    first_window, last_window = boot_window(first), boot_window(last)
    if (last["uptime_ms"] < first["uptime_ms"] or
            max(first_window[0], last_window[0]) > min(first_window[1], last_window[1])):
        raise ValueError("the scope restarted or its clock changed during the snapshot")
    return {"schema": 1, **recording_device(device, identity), "factory": factory, "profiles": profiles,
            "host_boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(), "uptime": last}


def compare_calibration_reload(before, after):
    same_unit = verify_same_usb_unit(before, after)
    if before["schema"] != 1 or after["schema"] != 1:
        raise ValueError("unsupported calibration snapshot schema")
    if (not before["host_boot_id"] or before["host_boot_id"] != after["host_boot_id"] or
            before["instrument"] != after["instrument"] or not is_carlosc(before["instrument"]) or
            before["factory"] != after["factory"] or before["factory"]["valid"] != 1):
        raise ValueError("record both snapshots on the same instrument and Linux boot")
    old_stamp, new_stamp = before["uptime"], after["uptime"]
    old_boot, new_boot = boot_window(old_stamp), boot_window(new_stamp)
    if new_boot[0] <= old_stamp["host_end_ns"] or new_boot[0] <= old_boot[1]:
        raise ValueError("uptime does not show a scope restart after the first snapshot")
    wrap = (1 << 32) * 1000000
    if new_boot[0] <= old_boot[1] + wrap and new_boot[1] >= old_boot[0] + wrap:
        raise ValueError("uptime observations are consistent with a counter wrap")
    old_profiles, new_profiles = before["profiles"], after["profiles"]
    if not old_profiles or old_profiles.keys() != new_profiles.keys() or old_profiles.keys() - {"gain", "zero"}:
        raise ValueError("select the same calibration profiles in both snapshots")
    crc = before["factory"]["crc16"]
    profiles = {}
    for kind, old in old_profiles.items():
        new = new_profiles[kind]
        initial_enabled, initial = calibration_profile(kind, old["profile"], crc)
        new_enabled, reloaded = calibration_profile(kind, new["profile"], crc)
        active = old["active"] is True and new["active"] is True and initial_enabled and new_enabled
        same = initial == reloaded
        profiles[kind] = {"active_before_and_after": active, "cells_match": same, "pass": active and same}
    return {"instrument": before["instrument"], "factory_crc16": crc, "restart_observed": True,
            "usb_identity_verified": same_unit,
            "profiles": profiles, "pass": all(result["pass"] for result in profiles.values())}


def factory_zero_codes(factory, channel, position):
    if position == 80:
        return 0.0
    gain = factory[f"ch{channel}_gain"] or 120
    if type(gain) is not int or not 100 <= gain <= 199:
        raise ValueError(f"CHAN{channel} has an invalid factory gain")
    numerator = (80 - int(position)) * 160 * 256
    magnitude = (abs(numerator) + gain // 2) // gain
    return (-magnitude if numerator < 0 else magnitude) / 256


def zero_measurements(runs, all_positions=False, corrected=False):
    unit = {}
    factory_crc = None
    cells = {}
    positions = ZERO_POSITIONS if all_positions else (80,)
    for name, run in runs:
        verify_same_usb_unit(unit, run)
        if run.get("usb_fingerprint"):
            unit = run
        frame = run.get("frame", {})
        factory = frame.get("factory_calibration", {})
        if (not is_carlosc(run["instrument"]) or frame.get("scale_source") != "FACTORY" or
                any(factory.get(field) != 1 for field in ("valid", "ch1_scale", "ch2_scale"))):
            raise ValueError(f"{name}: record with --verify-frame on CarlOSC with factory scales for both inputs")
        crc = factory["crc16"]
        if type(crc) is not int or not 0 <= crc <= 0xffff or (factory_crc is not None and crc != factory_crc):
            raise ValueError(f"{name}: factory CRC differs from the other recordings")
        factory_crc = crc
        if frame.get("hardware_zero") != 0:
            raise ValueError(f"{name}: hardware zero must be inactive")
        settings = run["settings"]
        validate_zero_setup(settings, name)
        depth = frame["samples_per_channel"]
        if type(depth) is not int or depth < 128 or Decimal(settings["samples_per_channel"]) != depth:
            raise ValueError(f"{name}: at least 128 raw samples per channel are required")
        for ch in (1, 2):
            prefix = f"ch{ch}"
            channel = f"CHAN{ch}"
            range_mv = Decimal(settings[f"{prefix}_volts_per_div"]) * 1000
            if range_mv not in VOLTAGE_RANGES_MV:
                raise ValueError(f"{name}: unsupported {channel} voltage range")
            if "analog_ranges_mv" in frame and frame["analog_ranges_mv"].get(channel) != range_mv:
                raise ValueError(f"{name}: {channel} captured range does not match the requested range")
            position = 80 - Decimal(settings[f"{prefix}_offset_v"]) * 20000 / range_mv
            if position not in positions:
                raise ValueError(f"{name}: {channel} must be at one of the selected analog positions {positions}")
            applied = frame.get("analog_positions", {}).get(channel, None if all_positions else 80)
            if applied != position:
                raise ValueError(f"{name}: {channel} captured analog position does not match the requested position")
            nominal_zero = factory_zero_codes(factory, ch, position)
            reading = frame["channels"][channel]
            mean, minimum, maximum, variance = (reading[key] for key in
                                                ("mean_code", "minimum_code", "maximum_code", "variance_codes2"))
            zero = reading["zero_byte"] - 128 if corrected else nominal_zero
            if not math.isfinite(zero) or abs(zero - nominal_zero) > 16:
                raise ValueError(f"{name}: {channel} captured zero is outside the software correction range")
            residual = mean - zero
            if (not -125 < minimum <= mean <= maximum < 125 or (not corrected and abs(residual) > 16) or
                    not 0 <= variance <= 9 or reading["rail_samples"]):
                reason = "noisy or clipped" if corrected else "noisy, clipped, or more than 16 codes from zero"
                raise ValueError(f"{name}: {channel} ground reading is {reason}")
            cells.setdefault((ch, int(range_mv), int(position)), []).append((depth, residual))
    missing = [f"CHAN{ch} {mv} mV/div at {position}" for ch in (1, 2) for mv in VOLTAGE_RANGES_MV
               for position in positions if (ch, mv, position) not in cells]
    if missing:
        raise ValueError("missing grounded ranges: " + ", ".join(missing))
    return factory_crc, cells


def zero_profile(runs, all_positions=False):
    factory_crc, cells = zero_measurements(runs, all_positions)
    codes = []
    for ch in (1, 2):
        channel_codes = []
        for mv in VOLTAGE_RANGES_MV:
            row = [0] * len(ZERO_POSITIONS)
            for position in ZERO_POSITIONS:
                samples = cells.get((ch, mv, position))
                if samples is None:
                    continue
                means = [mean for _, mean in samples]
                if max(means) - min(means) > 1:
                    raise ValueError(f"CHAN{ch} {mv} mV/div at {position}: grounded captures drift by more than one code")
                mean = sum(depth * mean for depth, mean in samples) / sum(depth for depth, _ in samples)
                row[ZERO_POSITIONS.index(position)] = round(mean * 256) / 256
            if max(abs(2 * row[0] - row[1]), abs(2 * row[-1] - row[-2])) > 16:
                raise ValueError(f"CHAN{ch} {mv} mV/div: extrapolated endpoint correction exceeds 16 codes")
            channel_codes.append(row)
        codes.append(channel_codes)
    return {"schema": 1, "enabled": True, "factory_crc16": factory_crc, "positions": ZERO_POSITIONS,
            "millivolts_per_division": VOLTAGE_RANGES_MV, "zero_codes": codes}


class GainCaptureMeans(NamedTuple):
    mean: float
    minimum: float
    maximum: float
    samples: int
    captures: int


def gain_capture_means(ground, reference, channel, installed):
    prefix, name = f"ch{channel}", f"CHAN{channel}"
    setup = None
    sequences = set()
    unit = {}

    def measure(runs, grounded):
        nonlocal setup, unit
        means = []
        for path, run in runs:
            verify_same_usb_unit(unit, run)
            if run.get("usb_fingerprint"):
                unit = run
            settings, frame = run["settings"], run["frame"]
            validate_workload(settings)
            if (settings["trigger_mode"] != "EDGE" or settings["trigger_sweep"] != "AUTO" or
                    settings[f"{prefix}_enabled"] != "1" or settings[f"{prefix}_coupling"] != "DC"):
                raise ValueError(f"{path}: use Edge/Auto with {name} enabled and DC coupled")
            factory, reading = frame["factory_calibration"], frame["channels"][name]
            crc = factory["crc16"]
            if (not is_carlosc(run["instrument"]) or frame["scale_source"] not in ("FACTORY", "PARTIAL") or
                    factory["valid"] != 1 or factory[f"{prefix}_scale"] != 1 or type(crc) is not int or
                    not 0 <= crc <= 0xffff or frame["user_gain"] != int(installed)):
                source = "an active user gain profile" if installed else "its unmodified factory gain"
                raise ValueError(f"{path}: {name} requires {source}")
            probe = Decimal(settings[f"{prefix}_probe"])
            mv = Decimal(settings[f"{prefix}_volts_per_div"]) * 1000 / probe if probe > 0 else 0
            if (mv not in VOLTAGE_RANGES_MV or Decimal(settings[f"{prefix}_offset_v"]) != 0 or
                    frame["analog_positions"][name] != 80 or frame["analog_ranges_mv"][name] != mv or
                    ("probe_ratios" in frame and frame["probe_ratios"][name] != probe)):
                raise ValueError(f"{path}: {name} requires a matching range and centered analog input")
            gain = reading["volts_per_code"]
            zero = reading["zero_byte"] - 128
            if not math.isfinite(gain) or gain <= 0 or not math.isfinite(zero):
                raise ValueError(f"{path}: invalid waveform voltage scale")
            capture_setup = (run["instrument"], factory, settings, frame["hardware_zero"], int(mv), gain, zero)
            if setup is None:
                setup = capture_setup
            elif setup != capture_setup:
                raise ValueError(f"{path}: gain calibration settings differ between captures")
            sequence, depth = frame["sequence"], frame["samples_per_channel"]
            if type(sequence) is not int or not 0 <= sequence <= 0xffffffff or sequence in sequences:
                raise ValueError(f"{path}: gain calibration requires fresh captures")
            sequences.add(sequence)
            if type(depth) is not int or depth < 128 or Decimal(settings["samples_per_channel"]) != depth:
                raise ValueError(f"{path}: invalid calibration sample count")
            mean = reading["mean_code"]
            if (not -125 < reading["minimum_code"] <= mean <= reading["maximum_code"] < 125 or
                    reading["rail_samples"] or not 0 <= reading["variance_codes2"] <= 9 or
                    not 0 <= reading["drift_codes"] <= 1):
                raise ValueError(f"{path}: {name} is clipped, noisy, or drifting")
            if grounded and abs(mean - zero) > 40:
                raise ValueError(f"{path}: {name} ground is more than 40 codes from zero")
            means.append((depth, mean))
        count = sum(depth for depth, _ in means)
        if count < 65536:
            raise ValueError("gain calibration needs at least 65,536 samples for ground and for reference")
        low, high = min(mean for _, mean in means), max(mean for _, mean in means)
        if high - low > 1:
            raise ValueError(f"{name}: captures drift by more than one code")
        mean = sum(depth * mean for depth, mean in means) / count
        return GainCaptureMeans(mean, low, high, count, len(means))

    ground_codes = measure(ground, True)
    reference_codes = measure(reference, False)
    _, factory, _, _, mv, gain, zero = setup
    return factory["crc16"], mv, gain, zero, ground_codes, reference_codes


def gain_profile(ground, reference, channel, tip_volts, previous=None):
    """Build one absolute factory-relative gain cell from two groups of DC captures."""
    if not math.isfinite(tip_volts) or not tip_volts:
        raise ValueError("reference voltage must be finite and nonzero")
    crc, mv, gain, _, ground_codes, reference_codes = gain_capture_means(ground, reference, channel, installed=False)
    expected_codes = tip_volts / gain
    measured_codes = reference_codes.mean - ground_codes.mean
    if not 40 <= abs(expected_codes) <= 110:
        raise ValueError("reference voltage must span 40 to 110 codes at the factory gain")
    if abs(measured_codes) < 40 or (measured_codes > 0) != (expected_codes > 0):
        raise ValueError("measured span is too small or has the wrong polarity")
    factor = expected_codes / measured_codes
    if not 0.8 <= factor <= 1.25:
        raise ValueError("correction is outside the supported gain range of 0.8 to 1.25")

    cell = VOLTAGE_RANGES_MV.index(mv)
    factors = [[1] * len(VOLTAGE_RANGES_MV) for _ in (1, 2)]
    if previous is not None:
        rows = previous["gain"]
        if (previous["schema"] != 1 or previous["factory_crc16"] != crc or
                tuple(previous["millivolts_per_division"]) != VOLTAGE_RANGES_MV or type(previous["enabled"]) is not bool or
                len(rows) != 2 or any(len(row) != len(VOLTAGE_RANGES_MV) for row in rows) or
                any(type(value) not in (float, int) or not 0.8 <= value <= 1.25 for row in rows for value in row)):
            raise ValueError("existing gain profile must match the factory CRC, schema, and range table")
        if not previous["enabled"] and any(value != 1 for ch, row in enumerate(rows) for index, value in enumerate(row)
                                         if (ch, index) != (channel - 1, cell)):
            raise ValueError("a disabled gain profile would re-enable corrections in other cells")
        factors = [list(row) for row in rows]
    factors[channel - 1][cell] = round(factor, 6)
    return {"schema": 1, "enabled": True, "factory_crc16": crc,
            "millivolts_per_division": VOLTAGE_RANGES_MV, "gain": factors}


def verify_gain(ground, reference, channel, tip_volts, tolerance):
    """Check a fresh pair of capture groups with the installed correction active."""
    if not math.isfinite(tip_volts) or not tip_volts:
        raise ValueError("reference voltage must be finite and nonzero")
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("voltage tolerance must be positive and finite")
    crc, mv, gain, zero, ground_codes, reference_codes = gain_capture_means(ground, reference, channel, installed=True)

    def result(codes, expected):
        measured = (codes.mean - zero) * gain
        worst = max(abs((reading - zero) * gain - expected) for reading in (codes.minimum, codes.maximum))
        return {"captures": codes.captures, "samples": codes.samples, "mean_v": measured, "error_v": measured - expected,
                "max_absolute_error_v": worst, "pass": worst <= tolerance}

    at_ground = result(ground_codes, 0)
    at_reference = result(reference_codes, tip_volts)
    span = (reference_codes.mean - ground_codes.mean) * gain
    span_limits = (reference_codes.minimum - ground_codes.maximum, reference_codes.maximum - ground_codes.minimum)
    span_worst = max(abs(codes * gain - tip_volts) for codes in span_limits)
    span_ok = span_worst <= tolerance and (span > 0) == (tip_volts > 0) and span != 0
    return {"factory_crc16": crc, "channel": channel, "millivolts_per_division": mv, "volts_per_code": gain,
            "reference_v": tip_volts, "tolerance_v": tolerance, "ground": at_ground, "reference": at_reference,
            "span": {"mean_v": span, "error_v": span - tip_volts, "max_absolute_error_v": span_worst, "pass": span_ok},
            "pass": at_ground["pass"] and at_reference["pass"] and span_ok}


def summarize_zero_verification(runs, tolerance):
    factory_crc, cells = zero_measurements(runs, all_positions=True, corrected=True)
    results = []
    for (channel, mv, position), samples in sorted(cells.items()):
        values = [residual for _, residual in samples]
        worst = max(map(abs, values))
        drift = max(values) - min(values)
        mean = sum(depth * residual for depth, residual in samples) / sum(depth for depth, _ in samples)
        results.append({"channel": channel, "millivolts_per_division": mv, "position": position,
                        "captures": len(values), "mean_error_codes": mean, "max_absolute_error_codes": worst,
                        "drift_codes": drift, "pass": worst <= tolerance and drift <= 1})
    return {"factory_crc16": factory_crc, "tolerance_codes": tolerance,
            "max_absolute_error_codes": max(result["max_absolute_error_codes"] for result in results),
            "pass": all(result["pass"] for result in results), "results": results}


def collect_zero(device, repeats):
    return sweep_zero(device, repeats, lambda runs: zero_profile(runs, all_positions=True))


def calibrate_zero_point(device, channel, repeats, tolerance, *, save=False):
    """Measure, apply and independently verify one grounded software-zero point."""
    if channel not in (1, 2) or not 2 <= repeats <= 64:
        raise ValueError("select CHAN1 or CHAN2 and 2 to 64 verification captures")
    if not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError("zero tolerance must be finite and nonnegative")
    if not is_carlosc(query(device, "*IDN?")) or query(device, "SYST:MODE?").upper() != "SCOP":
        raise ValueError("select Scope on the CarlOSC USB bench build")
    if query(device, "TRIG:STAT?").upper() == "STOP":
        raise ValueError("start Scope acquisition before calibration")

    name, prefix = f"CHAN{channel}", f"ch{channel}"
    workload = settings(device)
    validate_workload(workload)
    if (workload["trigger_mode"], workload["trigger_sweep"]) != ("EDGE", "AUTO"):
        raise ValueError("use Edge trigger and Auto sweep for a grounded input")
    if workload[f"{prefix}_enabled"] != "1" or workload[f"{prefix}_coupling"] != "DC":
        raise ValueError(f"{name}: enable the channel and select DC coupling")
    depth, rate = Decimal(workload["samples_per_channel"]), Decimal(workload["sample_rate_hz"])
    if not 128 <= depth <= 65536 or depth != depth.to_integral_value() or 65536 % int(depth) or rate <= 0:
        raise ValueError("select a supported calibration record depth and sample rate")
    probe, scale = Decimal(workload[f"{prefix}_probe"]), Decimal(workload[f"{prefix}_volts_per_div"])
    if probe <= 0 or scale <= 0 or scale * 1000 / probe not in VOLTAGE_RANGES_MV:
        raise ValueError(f"{name}: invalid input range or probe ratio")
    position = 80 - Decimal(workload[f"{prefix}_offset_v"]) * 20 / scale
    if position not in ZERO_POSITIONS:
        raise ValueError(f"{name}: use an analog position in {ZERO_POSITIONS}")
    if query(device, "SYST:CAL:PWM?") != "0":
        raise ValueError("hardware zero must be inactive")
    interleave = interleave_state(device)
    if interleave["mode"] != "0" or interleave["active"]:
        raise ValueError("turn ADC interleave off")
    factory = counters(device, "SYST:CAL:FACT?", FACTORY_FIELDS)
    if factory["valid"] != 1 or factory[f"{prefix}_scale"] != 1:
        raise ValueError(f"{name}: usable factory calibration is required")

    def check_error(operation):
        status = query(device, "SYST:ERR?")
        if status.split(",", 1)[0] != "0":
            raise ValueError(f"{operation}: {status}")

    original = query(device, "WAV:SOUR?").upper()
    if original not in ("CHAN1", "CHAN2"):
        raise ValueError("WAV:SOUR?: invalid channel")
    try:
        if original != name:
            send(device, f"WAV:SOUR {name}")
            check_error("select calibration channel")
        send(device, "WAV:SNAP")
        fields = query(device, "SYST:CAL:ZERO:MEAS?").split(",")
        if len(fields) != 2 or not fields[0].isascii() or not fields[0].isdecimal():
            raise ValueError("SYST:CAL:ZERO:MEAS?: invalid sequence or correction")
        sequence, correction = int(fields[0]), Decimal(fields[1])
        if not 0 <= sequence <= 0xffffffff or not correction.is_finite() or abs(correction) > 16 or correction * 256 % 1:
            raise ValueError("SYST:CAL:ZERO:MEAS?: invalid sequence or correction")
        send(device, f"SYST:CAL:ZERO:APPL {sequence}")
        check_error("apply software zero")

        expected_zero = factory_zero_codes(factory, channel, position) + float(correction)
        seen = {sequence}
        captures = []
        deadline = time.monotonic() + 2 + repeats * max(0.1, float(depth / rate) * 2)
        while len(captures) < repeats:
            if time.monotonic() >= deadline:
                raise ValueError("timed out waiting for fresh corrected captures")
            frame = verify_frame(device, workload, with_positions=True, with_ranges=True,
                                 with_probes=True, with_coupling=True, interleave=interleave["active"])
            verify_analog_controls(frame, workload)
            capture = frame["sequence"]
            if capture in seen:
                time.sleep(0.025)
                continue
            seen.add(capture)
            reading = frame["channels"][name]
            applied_zero = reading["zero_byte"] - 128
            if applied_zero != expected_zero:
                raise ValueError(f"{name}: capture does not contain the measured zero correction")
            error = reading["mean_code"] - applied_zero
            stable = (not reading["rail_samples"] and -125 < reading["minimum_code"] <= reading["maximum_code"] < 125 and
                      0 <= reading["variance_codes2"] <= 9 and 0 <= reading["drift_codes"] <= 1)
            captures.append({"sequence": capture, "error_codes": error, "stable": stable})
        errors = [capture["error_codes"] for capture in captures]
        worst = max(map(abs, errors))
        drift = max(errors) - min(errors)
        passed = worst <= tolerance and drift <= 1 and all(capture["stable"] for capture in captures)
        if save and passed:
            send(device, "SYST:CAL:ZERO:SAVE")
            if query(device, "*OPC?") != "1":
                raise ValueError("software zero save did not complete")
            check_error("save software zero")
        return {"factory_crc16": factory["crc16"], "channel": name, "position": int(position),
                "millivolts_per_division": int(scale * 1000 / probe), "measurement_sequence": sequence,
                "correction_codes": float(correction), "max_absolute_error_codes": worst, "drift_codes": drift,
                "tolerance_codes": tolerance, "captures": captures, "saved": save and passed, "pass": passed}
    finally:
        if original != name:
            send(device, f"WAV:SOUR {original}")


def verify_zero(device, repeats, tolerance):
    if not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError("zero tolerance must be finite and nonnegative")
    return sweep_zero(device, repeats, lambda runs: summarize_zero_verification(runs, tolerance), verify=True)


def collect_interleave_frames(device, repeats, frequency=None, *, fir_signature=None):
    if not 2 <= repeats <= 64:
        raise ValueError("collect between 2 and 64 fresh captures")
    identity = query(device, "*IDN?")
    if not is_carlosc(identity) or query(device, "SYST:MODE?").upper() != "SCOP":
        raise ValueError("select Scope on the CarlOSC USB bench build")
    if query(device, "TRIG:STAT?").upper() == "STOP":
        raise ValueError("start scope acquisition for the interleave check")
    workload = settings(device)
    validate_workload(workload)
    if fir_signature is not None and not valid_fir_signature(fir_signature):
        raise ValueError("--fir-signature must be a decimal signature from 0 to 4294967295")
    with_fir = fir_signature is not None
    state = interleave_state(device, with_fir)
    if not state["active"] or workload["ch1_enabled"] != "1" or workload["ch2_enabled"] != "0" or workload["ch1_coupling"] != "DC":
        raise ValueError("enable interleaved CH1 alone with DC coupling")
    if with_fir and state["fir_signature"] != fir_signature:
        raise ValueError("enable the requested FIR signature before verifying")
    offset = int(query(device, "ACQ:INT:OFFS?"))
    scalar = interleave_scalar(device)
    if not -16 <= offset <= 16:
        raise ValueError("ACQ:INT:OFFS?: invalid offset")
    expected_range = Decimal(workload["ch1_volts_per_div"]) * 1000 / Decimal(workload["ch1_probe"])
    observations = []
    deadline = time.monotonic() + 2 + repeats * 0.1
    while len(observations) < repeats:
        if time.monotonic() >= deadline:
            raise ValueError("timed out waiting for fresh interleaved waveforms")
        frame = verify_frame(device, workload, with_ranges=True, with_probes=True, interleave=1,
                             interleave_frequency=frequency, fir_signature=fir_signature)
        sequence = frame["sequence"]
        if observations:
            advance = (sequence - observations[-1]["sequence"]) & 0xffffffff
            if not advance:
                time.sleep(0.025)
                continue
            if advance >= 0x80000000:
                raise ValueError("interleaved waveform sequence moved backwards")
        measurement = frame["interleave"]
        if frame["analog_ranges_mv"]["CHAN1"] != expected_range:
            raise ValueError("waveform range differs from the requested CHAN1 range")
        if (not measurement["offset_calibrated"] or measurement["offset_codes"] != offset or
                any(measurement[key] != value for key, value in scalar.items())):
            raise ValueError("wait for fresh captures with the selected interleave correction applied")
        observations.append({"sequence": sequence, **measurement})
    if (settings(device) != workload or interleave_state(device, with_fir) != state or
            int(query(device, "ACQ:INT:OFFS?")) != offset or interleave_scalar(device) != scalar or
            query(device, "TRIG:STAT?").upper() == "STOP"):
        raise ValueError("scope changed during the interleave verification")
    return {**recording_device(device, identity), "settings": workload, "interleave": state, "captures": observations}


def verify_interleave_dc(device, repeats, reference, voltage_tolerance, balance_tolerance, *, fir_signature=None):
    if not math.isfinite(reference) or any(not math.isfinite(value) or value <= 0
                                           for value in (voltage_tolerance, balance_tolerance)):
        raise ValueError("supply a finite DC reference and positive, finite tolerances")
    result = collect_interleave_frames(device, repeats, fir_signature=fir_signature)
    for measurement in result["captures"]:
        for adc in ("high_adc", "low_adc"):
            check_adc_phase_dc(measurement[adc], reference, voltage_tolerance)
        measurement["pass"] = (abs(measurement["low_minus_high_codes"]) <= balance_tolerance and
                               measurement["high_adc"]["pass"] and measurement["low_adc"]["pass"])
    captures = result["captures"]
    passed = all(row["pass"] for row in captures)
    if reference == 0 and passed:
        result["low_adc_zero_q8"] = round(256 * median(row["low_adc"]["mean_code"] for row in captures))
    return {**result, "reference_v": reference, "voltage_tolerance_v": voltage_tolerance,
            "balance_tolerance_codes": balance_tolerance, "pass": passed}


def verify_interleave_timing(device, repeats, frequency, skew_tolerance, gain_tolerance, *, fir_signature=None):
    if any(not math.isfinite(value) or value <= 0 for value in (frequency, skew_tolerance, gain_tolerance)):
        raise ValueError("supply a positive, finite sine frequency and tolerances")
    result = collect_interleave_frames(device, repeats, frequency, fir_signature=fir_signature)
    for measurement in result["captures"]:
        sine = measurement["sine"]
        sine["fit_valid"] = all(adc_sine_fit_valid(sine[f"{adc}_amplitude_codes"], sine[f"{adc}_residual_codes"],
                                                   measurement[f"{adc}_adc"]["rail_samples"]) for adc in ("high", "low"))
        measurement["pass"] = (sine["fit_valid"] and abs(sine["skew_ns"]) <= skew_tolerance and
                               abs(sine["low_minus_high_gain_pct"]) <= gain_tolerance)
    captures = result["captures"]
    # MATC also reports the FIR on current firmware. Validating a corrected
    # waveform should never propose a new scalar correction from its residual.
    broadband = result["interleave"]["gain_timing_match"] and all(
        row["gain_ppm"] == 1000000 and not row["skew_ps"] for row in captures)
    if not broadband and all(row["sine"]["fit_valid"] and row["gain_ppm"] == 1000000 for row in captures):
        gain = round(1000000 + 10000 * median(row["sine"]["low_minus_high_gain_pct"] for row in captures))
        if 800000 <= gain <= 1200000:
            result["suggested_high_adc_gain_ppm"] = gain
    if not broadband and all(row["sine"]["fit_valid"] and row["skew_ps"] == 0 for row in captures):
        skew = round(1000 * median(row["sine"]["skew_ns"] for row in captures))
        if abs(skew) <= min(5000, 250000000000 / float(result["settings"]["sample_rate_hz"])):
            result["suggested_high_adc_skew_ps"] = skew
    return {**result, "frequency_hz": frequency, "skew_tolerance_ns": skew_tolerance,
            "gain_tolerance_pct": gain_tolerance, "pass": all(row["pass"] for row in captures)}


def sweep_zero(device, repeats, summarize, verify=False):
    if repeats < 2:
        raise ValueError("collect at least two fresh captures per position to check drift")
    identity = query(device, "*IDN?")
    if not is_carlosc(identity) or query(device, "SYST:MODE?").upper() != "SCOP":
        raise ValueError("select Scope on the CarlOSC USB bench build")
    if query(device, "TRIG:STAT?").upper() == "STOP":
        raise ValueError("start Scope acquisition before collecting zero")
    initial = settings(device)
    validate_zero_setup(initial, "scope")
    depth = Decimal(initial["samples_per_channel"])
    sample_rate = Decimal(initial["sample_rate_hz"])
    if not 128 <= depth <= 65536 or depth != depth.to_integral_value() or sample_rate <= 0:
        raise ValueError("select a valid sample rate and at least 128 samples per channel")
    source = query(device, "SYST:CAL:SCOP?")
    factory = counters(device, "SYST:CAL:FACT?", FACTORY_FIELDS)
    if source != "FACTORY" or any(factory[field] != 1 for field in ("valid", "ch1_scale", "ch2_scale")):
        raise ValueError("usable factory calibration is required on both channels")
    if query(device, "SYST:CAL:PWM?") != "0":
        raise ValueError("hardware zero must be inactive")
    if verify and query(device, "SYST:CAL:ZERO?") != "1":
        raise ValueError("load the software zero profile before verifying it")

    def apply_controls(workload):
        # Each channel's offset is expressed using the scale just set above it.
        commands = []
        for ch in (1, 2):
            commands.append(f":CHAN{ch}:SCAL {workload[f'ch{ch}_volts_per_div']}")
            commands.append(f":CHAN{ch}:OFFS {workload[f'ch{ch}_offset_v']}")
        send(device, ";".join(commands))

    def captures():
        for mv in VOLTAGE_RANGES_MV:
            volts = Decimal(mv) / 1000
            for position in ZERO_POSITIONS:
                offset = volts * (80 - position) / 20
                workload = dict(initial, ch1_volts_per_div=str(volts), ch2_volts_per_div=str(volts),
                                ch1_offset_v=str(offset), ch2_offset_v=str(offset))
                apply_controls(workload)
                time.sleep(0.075)  # The board waits 50 ms after changing the analog front end.
                seen = set()
                deadline = time.monotonic() + 2 + repeats * max(0.1, float(depth / sample_rate) * 2)
                expected_positions = {"CHAN1": position, "CHAN2": position}
                expected_ranges = {"CHAN1": mv, "CHAN2": mv}
                name = f"{mv} mV/div at analog position {position}"
                while len(seen) < repeats:
                    if time.monotonic() >= deadline:
                        raise ValueError(f"{name}: timed out waiting for fresh captures at the requested setting")
                    frame = verify_frame(device, workload, with_positions=True, with_ranges=True)
                    if (frame["analog_positions"] != expected_positions or frame["analog_ranges_mv"] != expected_ranges or
                            frame["sequence"] in seen):
                        time.sleep(0.025)
                        continue
                    seen.add(frame["sequence"])
                    frame.update(scale_source=source, factory_calibration=factory, hardware_zero=0)
                    yield name, {**recording_device(device, identity), "settings": workload, "frame": frame}

    try:
        return summarize(captures())
    finally:
        try:
            apply_controls(initial)
            for ch in (1, 2):
                for command, field in (("SCAL", "volts_per_div"), ("OFFS", "offset_v")):
                    if Decimal(query(device, f"CHAN{ch}:{command}?")) != Decimal(initial[f"ch{ch}_{field}"]):
                        raise ValueError(f"CHAN{ch}:{command}? disagrees with the initial setting")
        except (OSError, ValueError, InvalidOperation) as exc:
            raise ValueError(f"could not restore channel scales and offsets: {exc}") from exc


def validate_interleaved_comparison(runs, with_fir=False):
    states = [run["interleave"] for run in runs]
    if states[0]["active"] != states[1]["active"]:
        raise ValueError("match active ADC interleave on both instruments")
    if not states[0]["active"]:
        if with_fir:
            raise ValueError("--interleave-fir requires two active CH1 interleaved runs")
        return
    if runs[0]["before"]["core_hz"] != runs[1]["before"]["core_hz"]:
        raise ValueError("match the core clock for both interleaved runs")
    matching = [state.get("gain_timing_match") for state in states]
    if any(value not in (0, 1) for value in matching):
        raise ValueError("record both runs again to capture interleave gain and timing matching")
    if matching[0] != matching[1] and not with_fir:
        raise ValueError("match interleave gain and timing correction on both instruments")
    gains = []
    signatures = [state.get("fir_signature") for state in states]
    if any(signature is not None for signature in signatures) and not all(map(valid_fir_signature, signatures)):
        raise ValueError("record both runs with --fir-signature to compare verified filters")
    if with_fir:
        if signatures[0] != 0 or not signatures[1] or matching != [0, 1]:
            raise ValueError("--interleave-fir requires FIR off in the baseline and a verified filter in the candidate")
    elif signatures[0] != signatures[1]:
        raise ValueError("match the recorded FIR signatures or use --interleave-fir for an off/on comparison")
    corrections = []
    for run in runs:
        frame = run.get("frame")
        if frame is None:
            raise ValueError("record both interleaved runs with --verify-frame")
        settings = run["settings"]
        if (settings["ch1_enabled"] != "1" or settings["ch2_enabled"] != "0" or
                set(frame["channels"]) != {"CHAN1"} or frame["samples_per_channel"] != int(Decimal(settings["samples_per_channel"])) or
                not math.isclose(frame["sample_interval_s"] * float(settings["sample_rate_hz"]), 1, rel_tol=1e-6)):
            raise ValueError("verified interleaved frames must contain only CHAN1 at the recorded rate and depth")
        correction = frame.get("interleave", {})
        if is_carlosc(run["instrument"]) and correction.get("active") != 1:
            raise ValueError("record a verified CarlOSC waveform with active interleave")
        state = run["interleave"]
        signature = state.get("fir_signature")
        if signature is not None and (correction.get("fir_signature") != signature or
                                      (signature and not state["gain_timing_match"])):
            raise ValueError("verified waveform does not match the recorded FIR signature")
        gain = correction.get("gain_ppm", 1000000)
        if (is_carlosc(run["instrument"]) and state["gain_timing_match"] and
                gain == 1000000 and not correction.get("skew_ps") and not signature):
            raise ValueError("record the matching FIR with --fir-signature")
        gains.append(gain)
        corrections.append(correction)
    if gains[0] != gains[1]:
        raise ValueError("match the gain correction for both interleaved runs")
    if all(is_carlosc(run["instrument"]) for run in runs) and corrections[0].get("skew_ps", 0) != corrections[1].get("skew_ps", 0):
        raise ValueError("match the timing correction for both interleaved runs")
    if any(signatures):
        if gains != [1000000, 1000000] or any(row.get("skew_ps") or row.get("offset_calibrated") != 1 for row in corrections):
            raise ValueError("FIR comparisons require calibrated offsets and default scalar gain and timing")
        if corrections[0].get("offset_codes") != corrections[1].get("offset_codes"):
            raise ValueError("match the ADC offset for both FIR runs")


def compare(baseline, candidate, with_aa=False, references=(), tolerance=None, *,
            frequency_references=(), frequency_tolerance=None, with_burst_overlap=False, with_fir=False,
            with_adc_repair=False, core_mhz=None, with_stream=False):
    if with_adc_repair and (with_aa or with_burst_overlap or with_fir):
        raise ValueError("compare ADC repair with only one setting changed")
    same_unit = verify_same_usb_unit(baseline, candidate)
    first, second = baseline["settings"], candidate["settings"]
    if any(workload.keys() != workload_fields(workload["trigger_mode"]).keys() for workload in (first, second)):
        raise ValueError("record both runs with the current tool to capture the full scope settings")
    instruments = (baseline["instrument"], candidate["instrument"])
    runs = (baseline, candidate)
    if with_stream:
        carlosc_runs = [run for run in runs if is_carlosc(run["instrument"])]
        if not carlosc_runs or any("stream_bursts" not in run for run in carlosc_runs):
            raise ValueError("record each CarlOSC run with --carlosc-stream before requiring verified streaming")
    if core_mhz is not None:
        if not 1 <= core_mhz <= 1000:
            raise ValueError("--core-mhz must be between 1 and 1000")
        for label, run in zip(("baseline", "candidate"), runs):
            if any(run[point]["core_hz"] != core_mhz * 1_000_000 for point in ("before", "after")):
                raise ValueError(f"the {label} recording did not stay at the required {core_mhz} MHz")
    awg_loads = [run.get("awg_load") for run in runs]
    with_awg = any(load is not None for load in awg_loads)
    validate_workload(first, with_awg)
    validate_workload(second, with_awg)
    if with_awg:
        if (not all(awg_loads) or not all(run.get("settings_audit", {}).get("checks_s") for run in runs) or
                baseline["before"]["core_hz"] != candidate["before"]["core_hz"]):
            raise ValueError("record both AWG workloads with settings polling and the same core clock")
        if any(awg_loads[0][key] != awg_loads[1][key] for key in ("settings", "table_sha256")):
            raise ValueError("match the AWG sample rate and table for both runs")
        for load, instrument in zip(awg_loads, instruments):
            if is_carlosc(instrument) and (load.get("before") is None or load["before"] != load.get("after")):
                raise ValueError("CarlOSC AWG recording needs stable DAC start, retune, and fault counters")
    if with_fir and (with_aa or with_burst_overlap or not all(map(is_carlosc, instruments)) or instruments[0] != instruments[1] or
                     baseline.get("transport", "usbtmc") != candidate.get("transport", "usbtmc")):
        raise ValueError("--interleave-fir requires matching CarlOSC firmware and USB transport and changes only the filter")
    durations = [run.get("requested_seconds") for run in runs]
    if None not in durations and durations[0] != durations[1]:
        raise ValueError("use the same --seconds for both scope recordings")
    audits = [run.get("settings_audit", {}) for run in runs]
    if audits[0].get("interval_s") != audits[1].get("interval_s"):
        raise ValueError("use the same --settings-interval for both scope recordings")
    if audits[0]:
        if baseline.get("transport", "usbtmc") != candidate.get("transport", "usbtmc"):
            raise ValueError("use the same USB transport for settings-audited recordings")
        check_counts = [len(audit["checks_s"]) for audit in audits]
        if not check_counts[0] or check_counts[0] != check_counts[1]:
            raise ValueError("settings-audited recordings need the same nonzero number of completed checks")
    interleave = [run.get("interleave") for run in runs
                  if is_openosc(run["instrument"]) or is_carlosc(run["instrument"])]
    if any(state is None for state in interleave):
        raise ValueError("record both runs again to capture their interleave state")
    if len(interleave) == 2:
        validate_interleaved_comparison(runs, with_fir)
    if any(is_carlosc(name) for name in instruments) and any(is_openosc(name) for name in instruments):
        for run, workload in ((baseline, first), (candidate, second)):
            offsets = run.get("digital_offsets_v", ["0", "0"])
            for ch in (1, 2):
                if workload[f"ch{ch}_enabled"] == "1" and (Decimal(workload[f"ch{ch}_offset_v"]) != 0 or
                                                          Decimal(offsets[ch - 1]) != 0):
                    raise ValueError(f"center CHAN{ch} analog and display offsets for cross-firmware comparison")
    elif baseline.get("digital_offsets_v") != candidate.get("digital_offsets_v"):
        raise ValueError("match digital channel offsets for both recordings")
    if instruments[0].split(",", 1)[0].upper() == instruments[1].split(",", 1)[0].upper() and len(interleave) == 2:
        paired = [{key: value for key, value in state.items() if
                   not with_fir or key not in ("gain_timing_match", "fir_signature")} for state in interleave]
        if paired[0] != paired[1]:
            raise ValueError("match ADC interleave settings for both recordings")
    mismatched = [name for name in first.keys() | second.keys() if first.get(name) != second.get(name)]
    if "sample_rate_hz" in mismatched and math.isclose(
        float(first["sample_rate_hz"]), float(second["sample_rate_hz"]), rel_tol=1e-6
    ):
        mismatched.remove("sample_rate_hz")
    if mismatched:
        details = ", ".join(f"{name} ({first.get(name, '—')} vs {second.get(name, '—')})" for name in sorted(mismatched))
        raise ValueError(f"scope settings differ: {details}")
    if ("frame" in baseline) != ("frame" in candidate):
        raise ValueError("use --verify-frame for both recordings when validating captures")
    for run in runs:
        frame = run.get("frame", {})
        if is_carlosc(run["instrument"]) and {"analog_ranges_mv", "analog_positions"} <= frame.keys():
            verify_analog_controls(frame, run["settings"])
    modes = []
    for run in (baseline, candidate):
        if is_carlosc(run["instrument"]):
            aa = run.get("waveform_aa")
            if type(aa) is not int or aa not in (0, 1):
                raise ValueError("record the CarlOSC run again to capture the waveform anti-aliasing setting")
            modes.append(aa)
        else:
            modes.append(None)
    if with_aa:
        if modes != [0, 1]:
            raise ValueError("--waveform-aa requires a CarlOSC run with smoothing off followed by one with it on")
        if (baseline["instrument"] != candidate["instrument"] or
                baseline["before"]["core_hz"] != candidate["before"]["core_hz"]):
            raise ValueError("use the same CarlOSC firmware and core clock for both waveform anti-aliasing runs")
        if ("diagnostics" in baseline) != ("diagnostics" in candidate):
            raise ValueError("use --carlosc-stages consistently for both waveform anti-aliasing recordings")
    elif modes[0] != modes[1] and 1 in modes:
        raise ValueError("match waveform anti-aliasing settings or use --waveform-aa for a CarlOSC off/on comparison")
    repairs = [run.get("adc_repair", {}) for run in runs]
    if not with_adc_repair and all(repairs) and repairs[0]["enabled"] != repairs[1]["enabled"]:
        raise ValueError("match ADC repair or compare with --adc-repair")
    if with_burst_overlap or with_adc_repair:
        comparison = "ADC repair" if with_adc_repair else "burst overlap"
        switches = repairs if with_adc_repair else [run.get("burst_overlap", {}) for run in runs]
        if [mode.get("enabled") for mode in switches] != [0, 1]:
            raise ValueError(f"record {comparison} off for the baseline and on for the candidate")
        if (not all(is_carlosc(name) for name in instruments) or instruments[0] != instruments[1] or
                modes[0] != modes[1] or baseline["before"]["core_hz"] != candidate["before"]["core_hz"] or
                baseline.get("transport", "usbtmc") != candidate.get("transport", "usbtmc") or
                (with_burst_overlap and switches[0]["requested_s"] != switches[1]["requested_s"]) or
                (with_adc_repair and None in durations)):
            raise ValueError(f"match firmware, clock, smoothing, transport and duration for the {comparison} comparison")
        if with_adc_repair and switches[0]["overlap_enabled"] != switches[1]["overlap_enabled"]:
            raise ValueError("match burst overlap settings for both ADC repair recordings")
        if not all(run.get("diagnostics", {}).get("latency_samples") for run in runs):
            raise ValueError(f"{comparison} comparison requires timed display samples in both runs")
        if interleave[0]["active"]:
            corrections = [run["frame"]["interleave"] for run in runs]
            if any(corrections[0].get(key) != corrections[1].get(key)
                   for key in ("offset_calibrated", "offset_codes", "skew_ps", "fir_signature")):
                raise ValueError(f"match interleave offset and skew corrections and FIR for the {comparison} comparison")
    if bool(references) != (tolerance is not None) or (
        tolerance is not None and (not math.isfinite(tolerance) or tolerance <= 0)
    ):
        raise ValueError("supply at least one --dc-reference and a positive, finite --dc-tolerance-v")
    by_channel = dict(references)
    if len(by_channel) != len(references):
        raise ValueError("supply at most one DC reference per channel")
    if bool(frequency_references) != (frequency_tolerance is not None) or (
        frequency_tolerance is not None and (not math.isfinite(frequency_tolerance) or frequency_tolerance <= 0)
    ):
        raise ValueError("supply at least one --frequency-reference and a positive, finite --frequency-tolerance-hz")
    frequency_by_channel = dict(frequency_references)
    if len(frequency_by_channel) != len(frequency_references):
        raise ValueError("supply at most one frequency reference per channel")
    loads = [run.get("usb_waveforms", {}) for run in runs]
    if any(loads[0].get(key) != loads[1].get(key) for key in ("mode", "requested_ns")):
        raise ValueError("use the same --usb-waveforms mode and duration for both scope recordings")
    if loads[0] and baseline.get("transport", "usbtmc") != candidate.get("transport", "usbtmc"):
        raise ValueError("use the same USB transport for both waveform throughput recordings")
    triggers = [run.get("frame", {}).get("trigger") for run in runs]
    if (triggers[0] is None) != (triggers[1] is None):
        raise ValueError("use --verify-trigger for both scope recordings")
    if frequency_by_channel and ("firmware_frequencies" in baseline.get("frame", {})) != (
            "firmware_frequencies" in candidate.get("frame", {})):
        raise ValueError("use --verify-frequency for both recordings when checking firmware frequency readouts")
    accuracy = [dc_accuracy(run, by_channel, tolerance) for run in runs]
    frequency = [frequency_accuracy(run, frequency_by_channel, frequency_tolerance) for run in runs]
    print("USB fingerprints match." if same_unit else "USB fingerprint unavailable for at least one recording.")
    keys = ("seconds", "captures_per_s", "projections_per_s", "frames_per_s", "draw_cycles_per_frame")
    print(f"{'Run':<12}{'Seconds':>10}{'Captures/s':>14}{'Plots/s':>12}{'Latches/s':>12}{'UI cycles/latch':>17}")
    compared_rates = [rates(run["before"], run["after"]) for run in runs]
    rate_checks = (("captures_per_s", "captures"), ("projections_per_s", "waveform plots"),
                   ("frames_per_s", "LCD updates"))
    active = True
    for label, run, result, aa, dc, hz in zip(("Baseline", "Candidate"), runs, compared_rates, modes, accuracy, frequency):
        columns = [f"{result[key]:.3f}" if result[key] is not None else "—" for key in keys]
        print(f"{label:<12}{columns[0]:>10}{columns[1]:>14}{columns[2]:>12}{columns[3]:>12}{columns[4]:>17}")
        detail = "" if aa is None else f", waveform AA {'4-bit' if aa else 'off'}"
        print(f"  {run['instrument']} at {run['before']['core_hz']} Hz over {run.get('transport', 'usbtmc').upper()}{detail}")
        if "settings_audit" in run:
            audit = run["settings_audit"]
            print(f"  Scope settings checked {len(audit['checks_s'])} times at {audit['interval_s']:g} s intervals")
        missing = [description for field, description in rate_checks if not result[field]]
        if missing:
            print(f"  FAIL: no {', '.join(missing)} during the measurement window")
            active = False
        state = run.get("interleave", {})
        if state.get("active"):
            print(f"  CH1 interleaved, gain/timing match {'on' if state['gain_timing_match'] else 'off'}")
            correction = run.get("frame", {}).get("interleave")
            if correction:
                if "fir_signature" in correction:
                    signature = correction["fir_signature"]
                    print(f"    Broadband FIR signature {signature}" if signature else "    Broadband FIR off")
                print(f"    ADC offset correction {correction['offset_codes']:+d} codes" if correction["offset_calibrated"]
                      else "    ADC offset correction unavailable")
                if correction.get("gain_ppm", 1000000) != 1000000:
                    print(f"    High ADC gain correction {correction['gain_ppm']} ppm")
                if correction.get("skew_ps"):
                    print(f"    High ADC timing correction {correction['skew_ps']:+d} ps")
        if "usb_waveforms" in run:
            transfer = run["usb_waveforms"]
            seconds = transfer["elapsed_ns"] / 1e9
            if seconds <= 0 or transfer["replies"] < 1:
                raise ValueError("invalid USB waveform transfer window")
            print(f"  USB {transfer['mode']}, {transfer['replies']} replies in {seconds:.3f} s, "
                  f"{transfer['replies'] / seconds:.3f} replies/s, "
                  f"{transfer['sample_bytes'] / (seconds * 1048576):.3f} MiB/s of samples")
            print(f"    USB request to completed reply p50 {transfer['p50_reply_ns'] / 1e6:.3f} ms, "
                  f"p95 {transfer['p95_reply_ns'] / 1e6:.3f} ms")
        if "diagnostics" in run:
            report_diagnostics(run["diagnostics"], run["settings"], bool(state.get("active")))
            detail = run["diagnostics"]
            adc = adc_deltas(detail["before"]["adc"], detail["after"]["adc"])
        elif "adc" in run:
            adc = adc_deltas(run["adc"]["before"], run["adc"]["after"])
        else:
            adc = None
        if adc is None:
            print("  ADC DMA loss counters unavailable for this recording.")
            if is_carlosc(run["instrument"]):
                print("  FAIL: record the CarlOSC run again to include ADC DMA loss counters.")
                active = False
        else:
            print(f"  DMA drops: {adc['dropped_blocks']}, faults: {adc['dma_faults']}")
            if adc["dropped_blocks"] or adc["dma_faults"]:
                print("  FAIL: ADC DMA loss invalidates the scope comparison.")
                active = False
        if "stream_bursts" in run:
            stream = run["stream_bursts"]
            blocks = verify_stream(adc, stream["before"], stream["after"])
            print(f"  Verified streaming acquisition: {blocks} completed DMA blocks, no new bursts")
        if "stalls" in run:
            stalls = run["stalls"]
            print(f"  Stalls in run: {stalls['count']} ({len(stalls['entries'])} retained), "
                  f"longest since boot {stalls['longest_since_boot_ms']} ms")
            for entry in stalls["entries"]:
                kind = "Auto capture gap" if "F" in entry["causes"] else "foreground pass"
                causes = f" [{entry['causes']}]" if entry["causes"] else ""
                print(f"    {entry['started_at_ms']} ms: {kind}, {entry['duration_ms']} ms{causes}")
        if "frame" in run:
            frame = run["frame"]
            source = f", voltage scale {frame['scale_source'].lower()}" if "scale_source" in frame else ""
            print(f"  Frame {frame['sequence']}, {frame['samples_per_channel']} samples/channel, "
                  f"{frame['sample_interval_s']:.9g} s/sample, time origin {frame['time_origin_s']:.9g} s{source}")
            if "trigger" in frame:
                trigger = frame["trigger"]
                outcome = "PASS" if trigger["pass"] else "FAIL"
                crossing = trigger["crossing_sample"] if trigger["crossing_sample"] is not None else "none"
                print(f"    {outcome}: {trigger['channel']} {trigger['slope']} trigger, expected sample "
                      f"{trigger['expected_sample']}, reported {trigger['reported_sample']:.6g}, raw crossing {crossing}")
            if "timing" in frame:
                timing = frame["timing"]
                if "capture_to_latch_us" in timing:
                    print(f"    Capture to LCD latch {timing['capture_to_latch_us']} µs")
                elif "latest_latched_sequence" in timing:
                    print(f"    Latest timed LCD latch was frame {timing['latest_latched_sequence']}")
            for channel, reading in frame["channels"].items():
                print(f"    {channel} {reading['minimum_v']:.6g} to {reading['maximum_v']:.6g} V, "
                      f"{reading['peak_to_peak_v']:.6g} Vpp, {reading['rail_samples']} rail samples")
                if channel in dc:
                    error, clipped, passed = dc[channel]
                    status = "PASS" if passed else "FAIL"
                    print(f"      {status}: mean {reading['mean_v']:.6g} V, reference {by_channel[channel]:.6g} V, "
                          f"error {error:+.6g} V, tolerance ±{tolerance:.6g} V"
                          f"{' (clipped)' if clipped else ''}")
                if channel in hz:
                    reference = frequency_by_channel[channel]
                    for name, observed, error, clipped, passed in hz[channel]:
                        status = "PASS" if passed else "FAIL"
                        value = "unavailable" if observed is None else f"{observed:.6g} Hz, error {error:+.6g} Hz"
                        print(f"      {status}: {name} {value}, reference {reference:.6g} Hz, "
                              f"tolerance ±{frequency_tolerance:.6g} Hz{' (clipped)' if clipped else ''}")
    if active:
        prior, current = compared_rates
        print("Candidate minus baseline: " + ", ".join(
            f"{current[field] - prior[field]:+.3f} {description}/s" for field, description in rate_checks))
    print("Cycle counters cover each firmware's own UI work. Use external timing for visible waveform updates.")
    if with_awg:
        awg = awg_loads[0]["settings"]
        print(f"Matched AWG workload: {awg['points']:,} points at {awg['sample_rate']:,} requested S/s")
    if with_burst_overlap or with_adc_repair:
        counts = [validate_adc_repair(mode) if with_adc_repair else validate_burst_overlap(mode) for mode in switches]
        burst_hz, latch_hz, p95_us, scope_coverage = [], [], [], []
        for run in runs:
            diagnostics = run["diagnostics"]
            before, after = diagnostics["before"], diagnostics["after"]
            if with_adc_repair:
                for endpoint in (before, after):
                    verify_fast_adc_plan(endpoint["adc"], run["interleave"]["active"])
            _, burst_rate = burst_rates(before, after, run["settings"], bool(run["interleave"]["active"]))
            latch_count, latch_rate, _ = diagnostic_rates(before, after)
            burst_hz.append(burst_rate)
            latch_hz.append(latch_rate)
            samples = diagnostics["latency_samples"]
            if len(samples) != latch_count:
                raise ValueError(f"{comparison} comparison requires every timed display sample in both runs")
            if latch_count < 2:
                raise ValueError(f"{comparison} comparison requires at least two timed display samples in both runs")
            scope_coverage.append(scope_sequence_coverage(samples))
            p95_us.append(p95(sorted(row[4] for row in samples)))
        if with_adc_repair:
            print(f"ADC repair off/on corrected codes {counts[0]}/{counts[1]}")
            print(f"  Last burst repair cycles off/on {repairs[0]['after']['last_cycles']}/{repairs[1]['after']['last_cycles']}")
        else:
            print(f"Overlap off/on armed fills {counts[0]}/{counts[1]}")
        if active:
            print(f"  On minus off: {burst_hz[1] - burst_hz[0]:+.3f} bursts/s, {latch_hz[1] - latch_hz[0]:+.3f} timed latches/s, "
                  f"{p95_us[1] - p95_us[0]:+g} µs capture-to-latch p95")
        print("  Latched record sequences (first through last timed latch)")
        for label, (visible, span) in zip(("Off", "On"), scope_coverage):
            print(f"    {label}: {visible}/{span} ({visible / span:.1%}), {span - visible} skipped")
    return (active and all(passed for results in accuracy for _, _, passed in results.values()) and
            all(passed for results in frequency for checks in results.values() for _, _, _, _, passed in checks) and
            all(trigger is None or trigger["pass"] for trigger in triggers))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    collect = actions.add_parser("record")
    collect.add_argument("device", type=Path, help=DEVICE_HELP)
    collect.add_argument("--seconds", type=float, default=30)
    collect.add_argument("--core-mhz", type=int,
                         help="require the active core clock in MHz before recording")
    collect.add_argument("--settings-interval", type=float, metavar="SECONDS",
                         help="poll live mode and scope settings during a recording without waveform or latency polling")
    collect.add_argument("--awg-load", action="store_true",
                         help="require and audit a running arbitrary waveform while measuring Scope")
    collect.add_argument("--carlosc-stages", action="store_true",
                         help="also collect timed waveform latches, latency stages and DMA diagnostics from CarlOSC")
    collect.add_argument("--carlosc-burst", action="store_true",
                         help="require CarlOSC burst acquisition and record burst and latency diagnostics")
    collect.add_argument("--carlosc-stream", action="store_true",
                         help="verify CarlOSC ran streaming DMA with no burst completions")
    collect.add_argument("--burst-overlap", choices=("off", "on"),
                         help="temporarily set CarlOSC burst overlap and record the fills and display timings")
    collect.add_argument("--adc-repair", choices=("off", "on"),
                         help="temporarily set 280 MHz fast ADC repair and record repair and display timings")
    collect.add_argument("--stall-history", action="store_true",
                         help="also capture new SYST:STAL? entries during the observation window")
    collect.add_argument("--verify-frame", action="store_true",
                         help="verify the depth and rate of an exported raw frame after the timed run")
    collect.add_argument("--fir-signature", type=int,
                         help="require this active FIR signature and check the pinned frame; zero means FIR off")
    collect.add_argument("--capture-timing", action="store_true",
                         help="verify a CarlOSC raw frame and match it to an LCD latch when available")
    collect.add_argument("--latency-samples", action="store_true",
                         help="sample CarlOSC capture-to-LCD latency for in-run percentiles")
    collect.add_argument("--verify-frequency", action="store_true",
                         help="also query each enabled channel's frequency from the same pinned raw frame")
    collect.add_argument("--verify-trigger", action="store_true",
                         help="check Edge/Normal trigger position and polarity against the exported raw samples")
    collect.add_argument("--usb-waveforms", choices=("raw", "preview"),
                         help="repeatedly download fresh frames or 320-bucket previews during the timed run")
    report = actions.add_parser("compare")
    report.add_argument("baseline", type=Path)
    report.add_argument("candidate", type=Path)
    report.add_argument("--core-mhz", type=int, help="require both recordings to use this core clock")
    report.add_argument("--carlosc-stream", action="store_true",
                        help="require verified streaming DMA for each CarlOSC recording")
    report.add_argument("--waveform-aa", action="store_true",
                        help="compare CarlOSC with waveform smoothing off in the baseline and on in the candidate")
    report.add_argument("--burst-overlap", action="store_true",
                        help="compare CarlOSC burst overlap off in the baseline and on in the candidate")
    report.add_argument("--adc-repair", action="store_true",
                        help="compare fast ADC repair off in the baseline and on in the candidate")
    report.add_argument("--interleave-fir", action="store_true",
                        help="compare verified CarlOSC FIR off in the baseline and on in the candidate")
    report.add_argument("--dc-reference", type=dc_reference, action="append", default=[], metavar="CHANNEL=VOLTS",
                        help="check a channel against a measured DC reference; repeat for the second channel")
    report.add_argument("--dc-tolerance-v", type=float, help="maximum absolute DC error in volts")
    report.add_argument("--frequency-reference", type=frequency_reference, action="append", default=[], metavar="CHANNEL=HERTZ",
                        help="check a channel's raw frame against a steady frequency reference")
    report.add_argument("--frequency-tolerance-hz", type=float, help="maximum absolute frequency error in hertz")
    zero = actions.add_parser("zero-profile", help="build a CarlOSC software zero profile from grounded captures")
    zero.add_argument("output", type=Path, help="new scope_zero.json file")
    zero.add_argument("recordings", type=Path, nargs="+", help="CarlOSC --verify-frame recordings covering every range")
    zero.add_argument("--all-positions", action="store_true", help="require all seven analog positions at every range")
    gain = actions.add_parser("gain-profile", help="calibrate one channel and range from grounded and DC reference captures")
    gain.add_argument("output", type=Path, help="new scope_gain.json file")
    gain.add_argument("--base", type=Path, help="existing profile whose other calibration cells should be retained")
    gain_check = actions.add_parser("verify-gain", help="check absolute DC accuracy with the installed gain profile")
    gain_check.add_argument("--tolerance-v", type=float, required=True, help="maximum absolute error for ground, reference and span")
    for action in (gain, gain_check):
        action.add_argument("--channel", type=int, choices=(1, 2), required=True)
        action.add_argument("--reference-v", type=float, required=True, help="independently measured voltage at the probe tip")
        action.add_argument("--ground", type=Path, nargs="+", required=True, help="grounded --verify-frame recordings")
        action.add_argument("--reference", type=Path, nargs="+", required=True, help="reference --verify-frame recordings")
    raw = actions.add_parser("verify-raw", help="validate a Recovery-disk RAW or RAW.GZ capture and check its measurements")
    raw.add_argument("file", type=Path)
    raw.add_argument("--samples-per-channel", type=int, help="expected number of captured samples per enabled channel")
    raw.add_argument("--sample-rate-hz", type=int, help="expected nominal whole sample rate from the RAW timer fields")
    raw.add_argument("--trigger-index", type=int, help="expected zero-based trigger index in the saved record")
    raw.add_argument("--adc-bus-glitch-limit", type=int,
                     help="maximum number of ADC bus glitch candidates in each enabled channel")
    raw.add_argument("--sine-reference", type=frequency_reference, metavar="CHANNEL=HERTZ",
                     help="measured test tone for per-sample ADC residual verification")
    raw.add_argument("--sine-residual-limit-codes", type=float, help="absolute sample error above which to count an outlier")
    raw.add_argument("--sine-outlier-limit", type=int, help="allowed outliers across the selected channel (default: zero)")
    raw.add_argument("--dc-reference", type=dc_reference, action="append", default=[], metavar="CHANNEL=VOLTS")
    raw.add_argument("--dc-tolerance-v", type=float, help="maximum absolute voltage error for a DC reference")
    raw.add_argument("--balance-tolerance-codes", type=float,
                     help="maximum difference in interleaved ADC means, with a CHAN1 DC reference")
    raw.add_argument("--interleave-offset-codes", type=int, help="expected applied offset in the interleaved RAW header")
    raw.add_argument("--clock-reference", type=frequency_reference, metavar="CHANNEL=HERTZ",
                     help="frequency of a clean reference sine recorded on the channel")
    raw.add_argument("--clock-tolerance-ppm", type=float, help="maximum absolute sample clock error")
    raw.add_argument("--interleave-frequency-hz", type=float, help="measured reference sine frequency for the two ADC phase fits")
    raw.add_argument("--skew-tolerance-ns", type=float, help="maximum absolute interleave timing error")
    raw.add_argument("--gain-tolerance-pct", type=float, help="maximum gain mismatch relative to the smaller ADC amplitude")
    raw.add_argument("--uncorrected-first-adc", choices=("high", "low"),
                     help="use the recorded first ADC to suggest panel settings from a unity-gain, zero-skew capture")
    interleave_raw = actions.add_parser("compare-interleave-raw", help="verify interleave image suppression across saved tones")
    interleave_raw.add_argument("--tone", action="append", nargs=3, required=True, metavar=("HERTZ", "BEFORE", "AFTER"),
                                help="measured sine frequency and RAW captures before and after correction")
    train_raw = actions.add_parser("train-interleave-raw", help="fit and preview a broadband interleave filter from RAW files")
    for option in ("--train-tone", "--validate-tone"):
        train_raw.add_argument(option, action="append", nargs=3, required=True, metavar=("HERTZ", "FIRST_ADC", "RAW"),
                               help="measured frequency, high or low first ADC, and RAW with gain and skew reset")
    collect = actions.add_parser("collect-zero", help="sweep grounded inputs and write a complete software-zero profile")
    verify = actions.add_parser("verify-zero", help="report residuals with an installed software-zero profile")
    for action in (collect, verify):
        action.add_argument("device", type=Path, help=DEVICE_HELP)
        action.add_argument("--captures", type=int, default=2, help="fresh captures at each range and position")
        action.add_argument("--grounded", action="store_true", help="confirm both inputs are disconnected from the circuit and grounded")
    collect.add_argument("output", type=Path, help="new scope_zero.json file")
    verify.add_argument("--tolerance-codes", type=float, default=1.0, help="maximum absolute error in ADC codes")
    zero_point = actions.add_parser("calibrate-zero-point", help="measure, apply and verify one software-zero point")
    zero_point.add_argument("device", type=Path, help=DEVICE_HELP)
    zero_point.add_argument("--channel", type=int, choices=(1, 2), default=1)
    zero_point.add_argument("--captures", type=int, default=3, help="fresh verification captures after applying")
    zero_point.add_argument("--tolerance-codes", type=float, default=1.0)
    zero_point.add_argument("--grounded", action="store_true", help="confirm the selected input is grounded")
    zero_point.add_argument("--save", action="store_true", help="save the active profile after verification passes")
    calibration = actions.add_parser("calibration-snapshot", help="record live profiles for a restart comparison")
    calibration.add_argument("device", type=Path, help=DEVICE_HELP)
    calibration.add_argument("--profile", choices=("gain", "zero", "both"), default="both")
    reload_check = actions.add_parser("compare-calibration-reload", help="verify that active profiles survived a restart")
    reload_check.add_argument("before", type=Path)
    reload_check.add_argument("after", type=Path)
    interleave = actions.add_parser("verify-interleave", help="check both interleaved ADCs against a steady DC reference")
    interleave.add_argument("device", type=Path, help=DEVICE_HELP)
    interleave.add_argument("--captures", type=int, default=5)
    interleave.add_argument("--reference-v", type=float, required=True, help="measured voltage at the CH1 probe tip")
    interleave.add_argument("--voltage-tolerance-v", type=float, required=True, help="maximum absolute error for each ADC")
    interleave.add_argument("--balance-tolerance-codes", type=float, default=1.0, help="maximum difference between ADC means")
    interleave.add_argument("--fir-signature", type=int, help="require the same FIR signature in every verified waveform")
    skew = actions.add_parser("verify-interleave-timing", help="check interleave timing skew and gain using a sine wave")
    skew.add_argument("device", type=Path, help=DEVICE_HELP)
    skew.add_argument("--captures", type=int, default=5)
    skew.add_argument("--frequency-hz", type=float, required=True, help="measured external sine frequency")
    skew.add_argument("--skew-tolerance-ns", type=float, required=True, help="maximum error in alternating sample spacing")
    skew.add_argument("--gain-tolerance-pct", type=float, default=5.0, help="maximum relative ADC amplitude difference")
    skew.add_argument("--fir-signature", type=int, help="require the same FIR signature in every verified waveform")
    clock = actions.add_parser("verify-sample-rate", help="check the exported sample clock against an external sine")
    clock.add_argument("device", type=Path, help=DEVICE_HELP)
    clock.add_argument("--channel", type=int, choices=(1, 2), default=1)
    clock.add_argument("--frequency-hz", type=float, required=True, help="independently measured sine frequency")
    clock.add_argument("--tolerance-ppm", type=float, required=True, help="maximum absolute sample rate error")
    counter = actions.add_parser("verify-counter", help="check the hardware frequency counter against an external reference")
    counter.add_argument("device", type=Path, help=DEVICE_HELP)
    counter.add_argument("--channel", type=int, choices=(1, 2), default=1)
    counter.add_argument("--frequency-hz", type=float, required=True, help="independently measured input frequency")
    counter.add_argument("--tolerance-ppm", type=float, required=True, help="maximum absolute counter error")
    counter.add_argument("--observations", type=int, default=5, help="number of counter observations, 1.1 seconds apart")
    args = parser.parse_args()
    try:
        if args.action == "record":
            if not math.isfinite(args.seconds) or args.seconds <= 0:
                raise ValueError("--seconds must be positive and finite")
            if args.burst_overlap is not None and args.adc_repair is not None:
                raise ValueError("record ADC repair and burst overlap comparisons separately")
            with open_device(args.device) as device:
                overlap = None if args.burst_overlap is None else int(args.burst_overlap == "on")
                repair = None if args.adc_repair is None else int(args.adc_repair == "on")
                with temporary_burst_switch(device, "ACQ:BURS:OVER", overlap), \
                        temporary_burst_switch(device, "ACQ:BURS:REP", repair):
                    run = record(device, args.seconds, args.carlosc_stages, args.verify_frame, args.carlosc_burst,
                                 args.capture_timing, args.latency_samples, args.verify_frequency, args.verify_trigger,
                                 args.usb_waveforms, with_burst_overlap=overlap is not None,
                                 with_stall_history=args.stall_history, core_mhz=args.core_mhz,
                                 settings_interval=args.settings_interval, fir_signature=args.fir_signature,
                                 adc_repair=repair, with_awg=args.awg_load, with_stream=args.carlosc_stream)
                print(json.dumps(run, indent=2))
                if args.verify_trigger and not run["frame"]["trigger"]["pass"]:
                    return 1
        elif args.action in ("zero-profile", "gain-profile", "verify-gain"):
            def recordings(paths):
                return ((path, json.loads(path.read_text())) for path in paths)
            if args.action == "zero-profile":
                profile = zero_profile(recordings(args.recordings), args.all_positions)
            elif args.action == "gain-profile":
                base = json.loads(args.base.read_text()) if args.base else None
                profile = gain_profile(recordings(args.ground), recordings(args.reference), args.channel, args.reference_v, base)
            else:
                result = verify_gain(recordings(args.ground), recordings(args.reference), args.channel,
                                     args.reference_v, args.tolerance_v)
                print(json.dumps(result, indent=2))
                return 0 if result["pass"] else 1
            with args.output.open("x") as destination:
                json.dump(profile, destination, separators=(",", ":"))
                destination.write("\n")
        elif args.action == "verify-raw":
            report = verify_raw_capture(args.file, args.samples_per_channel, args.dc_reference,
                                        args.dc_tolerance_v, args.clock_reference, args.clock_tolerance_ppm,
                                        sample_rate_hz=args.sample_rate_hz, trigger_index=args.trigger_index,
                                        balance_tolerance_codes=args.balance_tolerance_codes,
                                        interleave_offset_codes=args.interleave_offset_codes,
                                        interleave_frequency_hz=args.interleave_frequency_hz,
                                        skew_tolerance_ns=args.skew_tolerance_ns, gain_tolerance_pct=args.gain_tolerance_pct,
                                        uncorrected_first_adc=args.uncorrected_first_adc,
                                        adc_bus_glitch_limit=args.adc_bus_glitch_limit, sine_reference=args.sine_reference,
                                        sine_residual_limit_codes=args.sine_residual_limit_codes,
                                        sine_outlier_limit=args.sine_outlier_limit)
            print(json.dumps(report, indent=2))
            return 0 if report["pass"] else 1
        elif args.action == "verify-interleave":
            with open_device(args.device) as device:
                result = verify_interleave_dc(device, args.captures, args.reference_v,
                                              args.voltage_tolerance_v, args.balance_tolerance_codes, fir_signature=args.fir_signature)
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action == "compare-interleave-raw":
            result = compare_interleave_raw([(float(hz), Path(before), Path(after)) for hz, before, after in args.tone])
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action == "train-interleave-raw":
            training = [(float(hz), adc, Path(path)) for hz, adc, path in args.train_tone]
            validation = [(float(hz), adc, Path(path)) for hz, adc, path in args.validate_tone]
            result = train_interleave_raw(training, validation)
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action == "verify-interleave-timing":
            with open_device(args.device) as device:
                result = verify_interleave_timing(device, args.captures, args.frequency_hz,
                                                 args.skew_tolerance_ns, args.gain_tolerance_pct, fir_signature=args.fir_signature)
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action == "verify-sample-rate":
            with open_device(args.device) as device:
                result = verify_sample_rate(device, args.channel, args.frequency_hz, args.tolerance_ppm)
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action == "verify-counter":
            with open_device(args.device) as device:
                result = verify_counter(device, args.channel, args.frequency_hz, args.tolerance_ppm, args.observations)
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action == "calibration-snapshot":
            with open_device(args.device) as device:
                saved = calibration_snapshot(device, args.profile)
            print(json.dumps(saved, indent=2))
        elif args.action == "compare-calibration-reload":
            result = compare_calibration_reload(json.loads(args.before.read_text()), json.loads(args.after.read_text()))
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action == "calibrate-zero-point":
            if not args.grounded:
                raise ValueError("ground the selected input and pass --grounded to confirm")
            with open_device(args.device) as device:
                result = calibrate_zero_point(device, args.channel, args.captures, args.tolerance_codes, save=args.save)
            print(json.dumps(result, indent=2))
            return 0 if result["pass"] else 1
        elif args.action in ("collect-zero", "verify-zero"):
            if not args.grounded:
                raise ValueError("ground both inputs and pass --grounded to confirm")
            if args.action == "verify-zero":
                with open_device(args.device) as device:
                    result = verify_zero(device, args.captures, args.tolerance_codes)
                print(json.dumps(result, indent=2))
                return 0 if result["pass"] else 1
            if args.output.exists():
                raise FileExistsError(f"output already exists: {args.output}")
            with open_device(args.device) as device:
                profile = collect_zero(device, args.captures)
            with args.output.open("x") as destination:
                json.dump(profile, destination, separators=(",", ":"))
                destination.write("\n")
        else:
            passed = compare(json.loads(args.baseline.read_text()), json.loads(args.candidate.read_text()),
                             args.waveform_aa, args.dc_reference, args.dc_tolerance_v,
                             frequency_references=args.frequency_reference, frequency_tolerance=args.frequency_tolerance_hz,
                             with_burst_overlap=args.burst_overlap, with_fir=args.interleave_fir,
                             with_adc_repair=args.adc_repair, core_mhz=args.core_mhz, with_stream=args.carlosc_stream)
            return 0 if passed else 1
    except (OSError, ValueError, TypeError, KeyError, InvalidOperation) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
