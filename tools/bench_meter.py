#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Record and compare ZT703S meter packet cadence over Linux USBTMC or CDC serial."""

import argparse
import json
import math
import time
from decimal import Decimal, DecimalException, InvalidOperation
from pathlib import Path
from statistics import median

if __package__:
    from .scpi_device import DEVICE_HELP, open_device, recording_device, verify_same_usb_unit
    from .bench_scope import counters, is_carlosc, query, read_latches, report_latency_samples, send, LATCH_POLL_SECONDS
    from .compare_timing import p95
else:
    from scpi_device import DEVICE_HELP, open_device, recording_device, verify_same_usb_unit
    from bench_scope import counters, is_carlosc, query, read_latches, report_latency_samples, send, LATCH_POLL_SECONDS
    from compare_timing import p95


RESULT_FIELDS = (
    "function", "primary_si", "status", "secondary_si", "secondary_quantity", "range",
    "auto", "hold", "relative", "sequence", "device_us",
)
METER_FUNCTIONS = ("dc-volts", "ac-volts", "resistance", "continuity", "diode", "capacitance",
                   "dc-amps", "ac-amps", "dc-millivolts", "ac-millivolts", "dc-milliamps", "ac-milliamps",
                   "temperature")
FUNCTION_HEADERS = ("VOLT:DC", "VOLT:AC", "RES", "CONT", "DIOD", "CAP", "CURR:DC", "CURR:AC",
                    "MVOL:DC", "MVOL:AC", "MCUR:DC", "MCUR:AC", "TEMP")
FREQUENCY_QUANTITY = 5  # Quantity::Frequency in the structured meter reply on both firmwares.
LATENCY_STAGES = ("key", "scope", "meter_packet", "meter_function", "range_estimate", "range_refined")
LATENCY_FIELDS = tuple(f"{stage}_{field}" for stage in LATENCY_STAGES for field in ("count", "last_ms", "max_ms")) + (
    "coalesced_keys",
)
PACKET_STAGES = ("packet_to_submit", "submit_to_latch", "packet_to_latch")
PACKET_STAGE_FIELDS = ("timed_latches",) + tuple(
    f"{kind}_{stage}_us" for stage in PACKET_STAGES for kind in ("last", "max")
)
PACKET_HISTORY_COMMAND = "SYST:PERF:DMM:PACK:HIST?"


def result(device):
    fields = query(device, "SYST:DMM:RES?").split(",")
    if len(fields) != len(RESULT_FIELDS):
        raise ValueError("SYST:DMM:RES?: expected an eleven-field reply")
    decoded = {}
    try:
        for name, value in zip(RESULT_FIELDS, fields):
            if name.endswith("_si"):
                if value.upper() == "NAN":
                    decoded[name] = None
                elif Decimal(value).is_finite():
                    decoded[name] = value
                else:
                    raise ValueError
            else:
                decoded[name] = int(value)
        if not 0 <= decoded["sequence"] <= 0xffffffff or decoded["device_us"] < 0:
            raise ValueError
    except (InvalidOperation, ValueError) as exc:
        raise ValueError("SYST:DMM:RES?: malformed result") from exc
    return decoded


def record(device, duration_ns, interval_ns, with_stages=False, with_packet_stages=False, with_latency_samples=False):
    identity = query(device, "*IDN?")
    if query(device, "SYST:MODE?").upper() != "DMM":
        raise ValueError("select meter mode before recording")
    with_packet_stages |= with_latency_samples
    if (with_stages or with_packet_stages) and not is_carlosc(identity):
        raise ValueError("LCD stage counters require the CarlOSC USB bench build")
    if with_stages:
        before = counters(device, "SYST:PERF:LAT?", LATENCY_FIELDS)
    if with_packet_stages:
        packet_before = counters(device, "SYST:PERF:DMM:PACK?", PACKET_STAGE_FIELDS)
        history_cursor = packet_before["timed_latches"]
    samples = []
    latency_samples = []
    start = time.monotonic_ns()
    deadline = start + duration_ns
    next_poll = start
    history_interval = round(LATCH_POLL_SECONDS * 1e9)
    next_history = start + history_interval
    while next_poll < deadline:
        wait = next_poll - time.monotonic_ns()
        if wait > 0:
            time.sleep(wait / 1e9)
        sent = time.monotonic_ns()
        if sent >= deadline:
            break
        sample = result(device)
        received = time.monotonic_ns()
        samples.append(dict(sample, host_ns=received - start, roundtrip_ns=received - sent))
        if with_latency_samples and next_history <= received < deadline:
            history_cursor = read_latches(device, latency_samples, history_cursor, command=PACKET_HISTORY_COMMAND)
            received = time.monotonic_ns()
            next_history = start + ((received - start) // history_interval + 1) * history_interval
        # Wait for the next slot even if a reply missed several intervals.
        next_poll = start + ((received - start) // interval_ns + 1) * interval_ns
    if with_packet_stages:
        packet_after = counters(device, "SYST:PERF:DMM:PACK?", PACKET_STAGE_FIELDS)
        if with_latency_samples:
            read_latches(device, latency_samples, history_cursor, packet_after["timed_latches"], command=PACKET_HISTORY_COMMAND)
    if with_stages:
        after = counters(device, "SYST:PERF:LAT?", LATENCY_FIELDS)
    if query(device, "SYST:MODE?").upper() != "DMM":
        raise ValueError("the instrument left meter mode during recording")
    recording = {**recording_device(device, identity),
                 "duration_ns": duration_ns, "interval_ns": interval_ns, "samples": samples}
    if with_stages:
        recording["latency"] = {"before": before, "after": after}
        latch_intervals(recording["latency"])
    if with_packet_stages:
        recording["packet_stages"] = {"before": packet_before, "after": packet_after}
        packet_latches(recording["packet_stages"])
        if with_latency_samples:
            recording["packet_stages"]["latency_samples"] = latency_samples
    summarize(recording)
    return recording


def transition_state(reading):
    return {name: reading[name] for name in ("function", "range", "auto")}


def live_transition_reading(reading):
    return not (reading["status"] or reading["hold"] or reading["relative"]) and reading["primary_si"] is not None


def transition_reference(reference, tolerance):
    if (reference is None) != (tolerance is None):
        raise ValueError("provide both --reference-si and --tolerance-si")
    if reference is None:
        return None
    reference, tolerance = Decimal(reference), Decimal(tolerance)
    if not reference.is_finite() or not tolerance.is_finite() or tolerance < 0:
        raise ValueError("expected a finite reference and a finite, nonnegative tolerance")
    return reference, tolerance


def within_transition_reference(reading, accuracy):
    value = Decimal(reading["primary_si"])
    reference, tolerance = accuracy
    return value.is_finite() and abs(value - reference) <= tolerance


def timed_transition(device, before, command, target, interval_ns, window_ns, accuracy=None):
    start = time.monotonic_ns()
    deadline = start + window_ns
    send(device, command)
    polls = 0
    first_numeric = None
    outside = 0
    previous = before
    latency, matched = None, None
    while time.monotonic_ns() < deadline:
        reading = result(device)
        observed = time.monotonic_ns()
        polls += 1
        if reading["hold"] or reading["relative"]:
            raise ValueError("HOLD or REL changed during the meter transition")
        advance = (reading["sequence"] - previous["sequence"]) & 0xffffffff
        if (observed <= deadline and 0 < advance < 0x80000000 and reading["device_us"] > previous["device_us"] and
                live_transition_reading(reading) and all(reading[key] == expected for key, expected in target.items())):
            if first_numeric is None:
                first_numeric = observed - start
            if not accuracy or within_transition_reference(reading, accuracy):
                latency, matched = observed - start, reading
                break
            previous = reading
            outside += 1
        next_poll = start + ((observed - start) // interval_ns + 1) * interval_ns
        wait = min(next_poll, deadline) - time.monotonic_ns()
        if wait > 0:
            time.sleep(wait / 1e9)
    trial = {"latency_ns": latency, "polls": polls, "result": matched}
    if accuracy:
        trial.update(first_numeric_ns=first_numeric, outside_tolerance=outside)
    return trial


def restore_transition_source(device, original, command):
    if query(device, "*OPC?") != "1":
        raise ValueError("meter transition operation did not finish")
    send(device, command)
    if query(device, "*OPC?") != "1":
        raise ValueError("meter could not restore the source setting")
    restored = result(device)
    if original["auto"] in (0, 1) and (restored["auto"] != original["auto"] or
                                         (not original["auto"] and restored["range"] != original["range"])):
        if original["auto"] == 1:
            send(device, "AUTO ON")
        elif original["range"]:
            send(device, f"RANG {original['range']}")
        if query(device, "*OPC?") != "1":
            raise ValueError("meter could not restore the source range")
        restored = result(device)
    if not live_transition_reading(restored) or transition_state(restored) != transition_state(original):
        raise ValueError("meter did not return to the original live function and range")
    return restored


def record_transitions(device, *, to_function, to_range, trials, interval_ns, window_ns, reference=None, tolerance=None):
    if trials < 1 or not 0 < interval_ns < window_ns or (to_function is None) == (to_range is None):
        raise ValueError("select one destination and provide a positive trial count and polling interval shorter than the window")
    accuracy = transition_reference(reference, tolerance)
    identity = query(device, "*IDN?")
    if query(device, "SYST:MODE?").upper() != "DMM":
        raise ValueError("select meter mode before recording")
    if int(query(device, "*STB?")) & 4:
        raise ValueError("SCPI errors are pending before the meter transition")
    original = result(device)
    fn = original["function"]
    if not live_transition_reading(original) or not 0 <= fn < len(METER_FUNCTIONS):
        raise ValueError("start with a live numeric meter reading and HOLD and REL off")
    ranges = None
    if to_function is not None:
        dest = METER_FUNCTIONS.index(to_function)
        if dest == fn:
            raise ValueError("destination function is already active")
        command, restore = f"CONF:{FUNCTION_HEADERS[dest]}", f"CONF:{FUNCTION_HEADERS[fn]}"
        target = {"function": dest}
    else:
        fields = query(device, "SYST:DMM:RANG:LIST?").split(",")
        ranges = [Decimal(field) for field in fields[1:]]
        if int(fields[0]) != len(ranges) or any(not value.is_finite() or value <= 0 for value in ranges):
            raise ValueError("SYST:DMM:RANG:LIST?: invalid range list")
        if (original["auto"] or not 1 <= original["range"] <= len(ranges) or
                not 1 <= to_range <= len(ranges) or to_range == original["range"]):
            raise ValueError("start on a known manual range and select a different supported destination range")
        command, restore = f"RANG {to_range}", f"RANG {original['range']}"
        target = {"function": fn, "range": to_range, "auto": 0}
    readings = []
    before = original
    for _ in range(trials):
        try:
            readings.append(timed_transition(device, before, command, target, interval_ns, window_ns, accuracy))
        finally:
            before = restore_transition_source(device, original, restore)
        if int(query(device, "*STB?")) & 4:
            raise ValueError("the meter reported a SCPI error during a transition")
    if query(device, "SYST:MODE?").upper() != "DMM":
        raise ValueError("the instrument left meter mode during recording")
    recording = {**recording_device(device, identity),
                 "source": transition_state(original), "target": target,
                 "ranges_si": [str(value.normalize()) for value in ranges] if ranges is not None else None,
                 "interval_ns": interval_ns, "window_ns": window_ns, "trials": readings}
    if accuracy:
        recording.update(reference_si=str(accuracy[0]), tolerance_si=str(accuracy[1]))
    return recording


def compare_transitions(baseline, candidate):
    same_unit = verify_same_usb_unit(baseline, candidate)
    matching = ("transport", "source", "target", "ranges_si", "interval_ns", "window_ns")
    if any(baseline[key] != candidate[key] for key in matching) or len(baseline["trials"]) != len(candidate["trials"]):
        raise ValueError("match the source, destination, range list, transport, polling interval, window and trial count")
    runs = (baseline, candidate)
    references = [transition_reference(run.get("reference_si"), run.get("tolerance_si")) for run in runs]
    if references[0] != references[1]:
        raise ValueError("recordings must use the same transition reference and tolerance")
    accuracy = references[0]
    outcomes = set()
    for run in runs:
        for trial in run["trials"]:
            latency = trial["latency_ns"]
            reading = trial["result"]
            if accuracy:
                first, outside = trial["first_numeric_ns"], trial["outside_tolerance"]
                if type(outside) is not int or not 0 <= outside <= trial["polls"]:
                    raise ValueError("recording contains an invalid out-of-tolerance packet count")
                if first is None:
                    valid_first = outside == 0 and latency is None
                else:
                    valid_first = type(first) is int and 0 <= first <= run["window_ns"]
                    valid_first = valid_first and (outside > 0 if latency is None else type(latency) is int and first <= latency)
                if not valid_first:
                    raise ValueError("recording contains invalid numeric transition observations")
            if latency is None and reading is None:
                continue
            if (type(latency) is not int or not 0 <= latency <= run["window_ns"] or
                    not reading or not live_transition_reading(reading) or
                    any(reading[key] != value for key, value in run["target"].items()) or
                    (accuracy and not within_transition_reference(reading, accuracy))):
                raise ValueError("recording contains an invalid transition result")
            outcomes.add(tuple(transition_state(reading).values()))
    if len(outcomes) > 1:
        raise ValueError("observed transitions must end on the same function, range and autorange setting")
    print("USB fingerprints match." if same_unit else "USB fingerprint unavailable for at least one recording.")
    if accuracy:
        print(f"Transition reference {accuracy[0]:g}, tolerance ±{accuracy[1]:g} in reading units")
    all_verified = True
    for label, run in zip(("Baseline", "Candidate"), runs):
        values = sorted(trial["latency_ns"] / 1e6 for trial in run["trials"] if trial["latency_ns"] is not None)
        print(f"{label} {run['instrument']}: {len(values)}/{len(run['trials'])} observed within the window")
        if accuracy:
            numeric = sorted(trial["first_numeric_ns"] / 1e6 for trial in run["trials"]
                             if trial["first_numeric_ns"] is not None)
            outside = sum(trial["outside_tolerance"] > 0 for trial in run["trials"])
            print(f"  Numeric result seen in {len(numeric)} trials, out-of-tolerance packets in {outside} trials")
            if numeric:
                print(f"  Command to first numeric result: {median(numeric):.3f} ms median")
            all_verified &= len(values) == len(run["trials"])
        if values:
            result_label = "first in-tolerance result" if accuracy else "observed numeric result"
            print(f"  Command to {result_label}: {median(values):.3f} ms median, "
                  f"{p95(values):.3f} ms p95, {values[-1]:.3f} ms max")
    paired = sorted((b["latency_ns"] - a["latency_ns"]) / 1e6
                    for a, b in zip(baseline["trials"], candidate["trials"])
                    if a["latency_ns"] is not None and b["latency_ns"] is not None)
    if paired:
        print(f"Candidate minus baseline: {median(paired):+.3f} ms median over {len(paired)} paired trials")
    else:
        print("No paired transitions were observed within the window")
    return bool(paired) and all_verified


def summarize(recording):
    samples = recording["samples"]
    if len(samples) < 2:
        raise ValueError("need at least two meter polls")
    first = samples[0]
    settings = first["function"], first["auto"], first["relative"]
    manual_range = first["range"] if first["auto"] == 0 else None
    if first["status"] != 0 or not 0 <= settings[0] < len(METER_FUNCTIONS):
        raise ValueError("start with a live numeric reading")
    elapsed = samples[-1]["host_ns"] - first["host_ns"]
    if elapsed <= 0:
        raise ValueError("invalid host observation window")
    prior = first
    unique = missed = unavailable = 0
    gaps = []
    last_numeric = first
    longest_numeric_gap_ns = longest_poll_gap_ns = 0
    for sample in samples:
        if sample["hold"] or (sample["function"], sample["auto"], sample["relative"]) != settings:
            raise ValueError("function, range mode or relative setting changed, or HOLD is active")
        if manual_range is not None and sample["status"] == 0 and sample["range"] != manual_range:
            raise ValueError("manual range changed during recording")
        if sample["device_us"] < prior["device_us"] or sample["host_ns"] < prior["host_ns"]:
            raise ValueError("meter or host timestamps went backwards")
        longest_poll_gap_ns = max(longest_poll_gap_ns, sample["host_ns"] - prior["host_ns"])
        unavailable += sample["status"] != 0
        advance = (sample["sequence"] - prior["sequence"]) & 0xffffffff
        device_gap = sample["device_us"] - prior["device_us"]
        if advance > 0x7fffffff or bool(advance) != bool(device_gap):
            raise ValueError("inconsistent meter packet sequence")
        if advance:
            unique += 1
            missed += advance - 1
            if advance == 1:
                gaps.append(device_gap / 1000)
        if sample["status"] == 0 and sample["sequence"] != last_numeric["sequence"]:
            longest_numeric_gap_ns = max(longest_numeric_gap_ns, sample["host_ns"] - last_numeric["host_ns"])
            last_numeric = sample
        prior = sample

    longest_numeric_gap_ns = max(longest_numeric_gap_ns, samples[-1]["host_ns"] - last_numeric["host_ns"])
    gaps.sort()
    replies = sorted(sample["roundtrip_ns"] / 1e6 for sample in samples)
    device_span = samples[-1]["device_us"] - first["device_us"]
    return (*settings, manual_range), {
        "polls": len(samples), "packets": unique, "skipped": missed, "unavailable": unavailable,
        "packets_per_second": unique * 1e9 / elapsed,
        "device_packets_per_second": (unique + missed) * 1e6 / device_span if device_span else None,
        "median_interval_ms": median(gaps) if gaps else None,
        "p95_interval_ms": p95(gaps), "p95_roundtrip_ms": p95(replies),
        "longest_numeric_gap_ns": longest_numeric_gap_ns, "longest_poll_gap_ns": longest_poll_gap_ns,
    }


def latch_intervals(detail):
    before, after = detail["before"], detail["after"]
    intervals = []
    for stage in LATENCY_STAGES[2:]:
        count, last, maximum = (f"{stage}_{suffix}" for suffix in ("count", "last_ms", "max_ms"))
        events = after[count] - before[count]
        if events < 0 or after[maximum] < before[maximum]:
            raise ValueError("meter latency counters reset or wrapped during capture")
        intervals.append((stage, events, after[last], after[maximum]))
    return intervals


def packet_latches(detail):
    before, after = detail["before"], detail["after"]
    count = after["timed_latches"] - before["timed_latches"]
    if count < 0 or any(after[field] < before[field] for field in PACKET_STAGE_FIELDS if field.startswith("max_")):
        raise ValueError("meter packet stage counters reset or wrapped during capture")
    return count, [(stage, after[f"last_{stage}_us"], after[f"max_{stage}_us"]) for stage in PACKET_STAGES]


def reference_accuracy(recording, reference, *, frequency=False):
    errors = []
    last_sequence = None
    active_range = recording["samples"][0]["range"]
    for sample in recording["samples"]:
        if sample["relative"]:
            raise ValueError("turn REL off for a meter reference check")
        if sample["status"] or sample["primary_si"] is None:
            raise ValueError("reference check requires live numeric readings throughout the recording")
        if sample["range"] != active_range:
            raise ValueError("meter range changed during the reference check")
        if frequency and (sample["secondary_quantity"] != FREQUENCY_QUANTITY or sample["secondary_si"] is None):
            raise ValueError("frequency check requires a live secondary frequency on both recordings; send FUNC2 FREQ")
        value = Decimal(sample["secondary_si"] if frequency else sample["primary_si"])
        if not value.is_finite() or (frequency and value <= 0):
            raise ValueError("reference check received an invalid reading")
        if sample["sequence"] != last_sequence:
            errors.append(value - reference)
            last_sequence = sample["sequence"]
    if len(errors) < 2:
        raise ValueError("reference check needs at least two distinct meter packets")
    return active_range, len(errors), median(errors), max(map(abs, errors))


def compare(baseline, candidate, reference=None, tolerance=None, *, frequency_reference=None,
            frequency_tolerance=None, expected_function=None, max_numeric_gap_ms=None):
    if max_numeric_gap_ms is not None and (not math.isfinite(max_numeric_gap_ms) or max_numeric_gap_ms <= 0):
        raise ValueError("--max-numeric-gap-ms must be positive and finite")
    same_unit = verify_same_usb_unit(baseline, candidate)
    if baseline.get("transport", "usbtmc") != candidate.get("transport", "usbtmc"):
        raise ValueError("recordings must use the same USB transport")
    if any(baseline[key] != candidate[key] for key in ("duration_ns", "interval_ns")):
        raise ValueError("recordings must use the same duration and polling interval")
    first, a = summarize(baseline)
    second, b = summarize(candidate)
    if first != second:
        raise ValueError("recordings must use the same function, ranges and relative setting")
    if expected_function is not None and first[0] != METER_FUNCTIONS.index(expected_function):
        raise ValueError(f"recordings must use {expected_function}")
    references = []
    for value, limit, frequency in ((reference, tolerance, False), (frequency_reference, frequency_tolerance, True)):
        if value is None:
            continue
        results = [reference_accuracy(run, value, frequency=frequency) for run in (baseline, candidate)]
        if results[0][0] != results[1][0]:
            raise ValueError("reference recordings must use the same settled meter range")
        references.append((value, limit, "Hz" if frequency else "in reading units", results))
    print("USB fingerprints match." if same_unit else "USB fingerprint unavailable for at least one recording.")
    print(f"{'Run':<12}{'Seen/s':>10}{'Device/s':>10}{'Seen':>8}{'Skipped':>9}{'Non-numeric':>13}"
          f"{'Median ms':>12}{'P95 ms':>10}{'USB p95 ms':>13}")
    active = True
    for name, run, values in (("Baseline", baseline, a), ("Candidate", candidate, b)):
        def field(key):
            value = values[key]
            return f"{value:.3f}" if value is not None else "—"

        print(f"{name:<12}{values['packets_per_second']:>10.3f}{field('device_packets_per_second'):>10}{values['packets']:>8}"
              f"{values['skipped']:>9}{values['unavailable']:>13}{field('median_interval_ms'):>12}"
              f"{field('p95_interval_ms'):>10}{field('p95_roundtrip_ms'):>13}")
        print(f"  {run['instrument']} ({values['polls']} polls over {run.get('transport', 'usbtmc').upper()})")
        numeric_gap = Decimal(values["longest_numeric_gap_ns"]) / 1_000_000
        print(f"  Longest host gap without a new numeric result: {numeric_gap:.3f} ms "
              f"(longest gap between replies: {values['longest_poll_gap_ns'] / 1e6:.3f} ms)")
        if max_numeric_gap_ms is not None and numeric_gap > max_numeric_gap_ms:
            print(f"  FAIL: numeric result gap exceeds {max_numeric_gap_ms:g} ms")
            active = False
        if not values["packets"]:
            print("  FAIL: no new meter packets during the measurement window")
            active = False
        if "latency" in run:
            print("  Meter-to-LCD latch timings (events in run, last ms, maximum ms since boot)")
            for stage, count, last, maximum in latch_intervals(run["latency"]):
                if count:
                    print(f"    {stage.replace('_', ' ')}: {count}, {last}, {maximum}")
                else:
                    print(f"    {stage.replace('_', ' ')}: no events")
        if "packet_stages" in run:
            detail = run["packet_stages"]
            count, stages = packet_latches(detail)
            print(f"  Meter packet display stages ({count} latches in run)")
            if count:
                for stage, last, maximum in stages:
                    print(f"    {stage.replace('_', ' ')}: {last} µs last, {maximum} µs maximum since boot")
            if "latency_samples" in detail:
                report_latency_samples(detail["latency_samples"], detail["before"]["timed_latches"],
                                       detail["after"]["timed_latches"], PACKET_STAGES)
    passed = active
    for value, limit, unit, results in references:
        print(f"Meter reference {value:g}, tolerance ±{limit:g} {unit}")
        for name, (active_range, count, bias, worst) in zip(("Baseline", "Candidate"), results):
            outcome = "PASS" if worst <= limit else "FAIL"
            print(f"  {name}: {outcome}, {count} packets, range {active_range or 'unreported'}, "
                  f"median error {bias:+g}, maximum absolute error {worst:g}")
            passed &= worst <= limit
    return passed


def finite_decimal(text):
    try:
        value = Decimal(text)
    except InvalidOperation as exc:
        raise argparse.ArgumentTypeError("expected a finite decimal") from exc
    if not value.is_finite():
        raise argparse.ArgumentTypeError("expected a finite decimal")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    collect = actions.add_parser("record")
    collect.add_argument("device", type=Path, help=DEVICE_HELP)
    collect.add_argument("--seconds", type=float, default=30)
    collect.add_argument("--poll-ms", type=float, default=50)
    collect.add_argument("--carlosc-stages", action="store_true", help="also record CarlOSC's LCD latch counters")
    collect.add_argument("--packet-stages", action="store_true", help="record CarlOSC's microsecond meter display stages")
    collect.add_argument("--latency-samples", action="store_true", help="sample CarlOSC packet-to-LCD latency for in-run percentiles")
    transition = actions.add_parser("transition", help="time SCPI transitions from the current live meter setting")
    transition.add_argument("device", type=Path, help=DEVICE_HELP)
    destination = transition.add_mutually_exclusive_group(required=True)
    destination.add_argument("--to-function", choices=METER_FUNCTIONS)
    destination.add_argument("--to-range", type=int, help="one-based manual range index from SYST:DMM:RANG:LIST?")
    transition.add_argument("--trials", type=int, default=10)
    transition.add_argument("--poll-ms", type=float, default=20)
    transition.add_argument("--timeout-ms", type=float, default=8000)
    transition.add_argument("--reference-si", type=finite_decimal, help="known destination reading in SI units")
    transition.add_argument("--tolerance-si", type=finite_decimal, help="maximum absolute error for the destination reading")
    transition_compare = actions.add_parser("compare-transitions", help="compare matched command-to-result recordings")
    transition_compare.add_argument("baseline", type=Path)
    transition_compare.add_argument("candidate", type=Path)
    compare_args = actions.add_parser("compare")
    compare_args.add_argument("baseline", type=Path)
    compare_args.add_argument("candidate", type=Path)
    compare_args.add_argument("--reference-si", type=finite_decimal, help="known reference in the result's units")
    compare_args.add_argument("--tolerance-si", type=finite_decimal, help="maximum allowed absolute error in the same units")
    compare_args.add_argument("--reference-hz", type=finite_decimal, help="known secondary frequency of the AC input")
    compare_args.add_argument("--tolerance-hz", type=finite_decimal, help="maximum allowed absolute secondary frequency error")
    compare_args.add_argument("--function", choices=METER_FUNCTIONS, help="require this meter function in both recordings")
    compare_args.add_argument("--max-numeric-gap-ms", type=finite_decimal,
                              help="maximum host-observed time without a new numeric reading, including the last reply")
    args = parser.parse_args()
    try:
        if args.action == "record":
            if not all(math.isfinite(value) and value > 0 for value in (args.seconds, args.poll_ms)):
                raise ValueError("duration and poll interval must be positive and finite")
            duration, interval = round(args.seconds * 1e9), round(args.poll_ms * 1e6)
            if not 0 < interval < duration:
                raise ValueError("poll interval must be shorter than the recording duration")
            with open_device(args.device) as device:
                print(json.dumps(record(device, duration, interval, args.carlosc_stages, args.packet_stages,
                                        args.latency_samples), indent=2))
        elif args.action == "transition":
            if not all(math.isfinite(value) and value > 0 for value in (args.poll_ms, args.timeout_ms)):
                raise ValueError("poll interval and timeout must be positive and finite")
            with open_device(args.device) as device:
                print(json.dumps(record_transitions(device, to_function=args.to_function, to_range=args.to_range,
                                                    trials=args.trials, interval_ns=round(args.poll_ms * 1e6),
                                                    window_ns=round(args.timeout_ms * 1e6), reference=args.reference_si,
                                                    tolerance=args.tolerance_si), indent=2))
        elif args.action == "compare-transitions":
            return 0 if compare_transitions(json.loads(args.baseline.read_text()),
                                            json.loads(args.candidate.read_text())) else 1
        else:
            if (args.reference_si is None) != (args.tolerance_si is None):
                raise ValueError("provide both --reference-si and --tolerance-si")
            if args.tolerance_si is not None and args.tolerance_si < 0:
                raise ValueError("--tolerance-si must be nonnegative")
            if (args.reference_hz is None) != (args.tolerance_hz is None):
                raise ValueError("provide both --reference-hz and --tolerance-hz")
            if args.reference_hz is not None and (args.reference_hz <= 0 or args.tolerance_hz < 0):
                raise ValueError("--reference-hz must be positive and --tolerance-hz must be nonnegative")
            return 0 if compare(json.loads(args.baseline.read_text()), json.loads(args.candidate.read_text()),
                                args.reference_si, args.tolerance_si, frequency_reference=args.reference_hz,
                                frequency_tolerance=args.tolerance_hz, expected_function=args.function,
                                max_numeric_gap_ms=args.max_numeric_gap_ms) else 1
    except (OSError, ValueError, TypeError, KeyError, OverflowError, DecimalException) as exc:
        parser.error(str(exc))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
