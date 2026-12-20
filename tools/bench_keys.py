#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Record and report CarlOSC keypad-to-LCD latch timing over Linux USBTMC or CDC serial."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

if __package__:
    from .scpi_device import DEVICE_HELP, open_device, recording_device
    from .bench_meter import LATENCY_FIELDS
    from .bench_scope import counters, is_carlosc, query, read_latches, report_latency_samples, sample_latches
else:
    from scpi_device import DEVICE_HELP, open_device, recording_device
    from bench_meter import LATENCY_FIELDS
    from bench_scope import counters, is_carlosc, query, read_latches, report_latency_samples, sample_latches


KEY_NAMES = ("F1", "F2", "F3", "F4", "REL", "AUTO/RANGE", "HOLD/SAVE", "MODE", "Up", "Down", "Left", "Right", "MENU")
KEY_STAGES = ("key_to_submit", "submit_to_latch", "key_to_latch")
KEY_FIELDS = ("timed_latches",) + tuple(f"{kind}_{stage}_us" for stage in KEY_STAGES for kind in ("last", "max"))
KEY_HISTORY = "SYST:PERF:KEY:HIST?"


def record(device, duration):
    identity = query(device, "*IDN?")
    if not is_carlosc(identity):
        raise ValueError("key stage history requires the CarlOSC USB bench build")
    before = counters(device, "SYST:PERF:LAT?", LATENCY_FIELDS)
    start = counters(device, "SYST:PERF:KEY?", KEY_FIELDS)["timed_latches"]
    samples, cursor = sample_latches(device, duration, start, command=KEY_HISTORY)
    end = counters(device, "SYST:PERF:KEY?", KEY_FIELDS)["timed_latches"]
    if end < cursor:
        raise ValueError("key latch counter reset during recording")
    read_latches(device, samples, cursor, end, command=KEY_HISTORY)
    after = counters(device, "SYST:PERF:LAT?", LATENCY_FIELDS)
    coalesced = after["coalesced_keys"] - before["coalesced_keys"]
    if coalesced < 0:
        raise ValueError("coalesced key counter reset during recording")
    return {**recording_device(device, identity),
            "duration_s": duration, "start_latches": start, "end_latches": end, "coalesced_keys": coalesced,
            "latency_samples": samples}


def report(recording):
    samples = recording["latency_samples"]
    start, end = recording["start_latches"], recording["end_latches"]
    coalesced = recording["coalesced_keys"]
    if not 0 <= start <= end <= 0xffffffff or coalesced < 0:
        raise ValueError("invalid key counters")
    keys = Counter()
    for _, key, *_ in samples:
        if not 0 <= key < len(KEY_NAMES):
            raise ValueError(f"unknown key ID {key}")
        keys[key] += 1
    print(f"{recording['instrument']} over {recording.get('transport', 'usbtmc').upper()}")
    report_latency_samples(samples, start, end, KEY_STAGES)
    print(f"  Coalesced key actions: {coalesced}")
    print(f"  Missing history entries: {end - start - len(samples)}")
    if keys:
        labels = ", ".join(f"{KEY_NAMES[key]} {keys[key]}" for key in sorted(keys))
        print(f"  Latches by key: {labels}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    collect = actions.add_parser("record")
    collect.add_argument("device", type=Path, help=DEVICE_HELP)
    collect.add_argument("--seconds", type=float, default=30)
    summarize = actions.add_parser("report")
    summarize.add_argument("recordings", type=Path, nargs="+")
    args = parser.parse_args()
    try:
        if args.action == "record":
            if not math.isfinite(args.seconds) or args.seconds <= 0:
                raise ValueError("duration must be positive and finite")
            with open_device(args.device) as device:
                print(json.dumps(record(device, args.seconds), indent=2))
        else:
            for path in args.recordings:
                print(path)
                report(json.loads(path.read_text()))
    except (OSError, ValueError, TypeError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
