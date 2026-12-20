#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Compare two captures of the same ZT703S bench workload."""

import argparse
import csv
import math
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path
from statistics import median


@dataclass
class Trace:
    stimuli: list
    updates: list
    tagged: bool
    end: float | None = None


def read_trace(path, allow_empty=False):
    events = {"stimulus": [], "update": []}
    trials = set()
    previous = -math.inf
    end = None
    with path.open(newline="", encoding="utf-8-sig") as file:
        rows = csv.DictReader(file)
        fields = rows.fieldnames or []
        if len(fields) != len(set(fields)) or set(fields) not in ({"time_ms", "event"}, {"time_ms", "event", "trial"}):
            raise ValueError(f"{path}: expected time_ms,event or time_ms,event,trial header")
        tagged = "trial" in fields
        same_time = set()
        for line, row in enumerate(rows, 2):
            try:
                time = float(row["time_ms"])
                event = row["event"]
                trial = row["trial"].strip() if tagged else ""
                if None in row or end is not None or not math.isfinite(time) or time < previous:
                    raise ValueError
                if time != previous:
                    same_time.clear()
                if event == "end" and not trial:
                    end = time
                else:
                    key = (event, trial)
                    if (tagged and not trial) or key in same_time:
                        raise ValueError
                    if tagged and event == "stimulus":
                        if trial in trials:
                            raise ValueError
                        trials.add(trial)
                    if tagged and event == "update" and trial not in trials:
                        raise ValueError
                    events[event].append((time, trial))
                    same_time.add(key)
            except (AttributeError, ValueError, TypeError, KeyError) as exc:
                raise ValueError(f"{path}:{line}: expected a sorted stimulus, update, or final end marker with a valid trial") from exc
            previous = time
    if not any(events.values()) and not allow_empty:
        raise ValueError(f"{path}: trace contains no events")
    return Trace(events["stimulus"], events["update"], tagged, end)


def latency_trials(trace, window):
    updates = [time for time, _ in trace.updates]
    observed_until = trace.end
    if observed_until is None:
        # A marker proves observation through its timestamp. Tail silence
        # needs an explicit end marker to distinguish a miss from a short trace.
        observed_until = max(updates[-1] if updates else -math.inf,
                             trace.stimuli[-1][0] if trace.stimuli else -math.inf)
    first_by_trial = {}
    if trace.tagged:
        for time, trial in trace.updates:
            first_by_trial.setdefault(trial, time)
    else:
        update_times = set(updates)
        for (earlier, _), (later, _) in zip(trace.stimuli, trace.stimuli[1:]):
            deadline = earlier + window
            if later < deadline or (later == deadline and later in update_times):
                raise ValueError("untagged latency response windows overlap; add trial IDs or space the stimuli farther apart")
    results = {}
    for index, (onset, trial) in enumerate(trace.stimuli):
        deadline = onset + window
        next_onset = trace.stimuli[index + 1][0] if index + 1 < len(trace.stimuli) else math.inf
        if trace.tagged:
            response = first_by_trial.get(trial, math.inf)
        else:
            i = bisect_left(updates, onset)
            response = updates[i] if i < len(updates) and updates[i] < next_onset else math.inf
            deadline = min(deadline, next_onset)
        matched = math.isfinite(response) and response <= deadline
        censored = not matched and observed_until < deadline
        results[trial if trace.tagged else index] = (response - onset if matched else None, censored)
    return results


def latency_distribution(delays):
    delays = sorted(delays)
    return median(delays) if delays else None, p95(delays), delays[-1] if delays else None


def p95(sorted_values):
    return sorted_values[math.ceil(len(sorted_values) * 0.95) - 1] if sorted_values else None


def summarize_updates(updates, duration):
    gaps = sorted(later - earlier for earlier, later in zip(updates, updates[1:]))
    longest = gaps[-1] if gaps else None
    if duration is None:
        elapsed = updates[-1] - updates[0] if gaps else 0
        rate = 1000 * len(gaps) / elapsed if elapsed else None
    else:
        rate = 1000 * len(updates) / duration
        longest = max(updates[0], duration - updates[-1], longest or 0) if updates else duration
    return rate, p95(gaps), longest


def rate_duration(baseline, candidate, requested):
    if baseline.end is None and candidate.end is None:
        return requested
    if baseline.end is None or candidate.end is None:
        raise ValueError("supply an end marker in both sustained-rate traces")
    if baseline.end <= 0 or baseline.end != candidate.end:
        raise ValueError("sustained-rate end markers must match at a positive timestamp")
    if requested is not None and requested != baseline.end:
        raise ValueError("sustained-rate end markers must match --duration-ms")
    return baseline.end


def print_row(name, count, values):
    fields = "".join(f"{value:>13.3f}" if value is not None else f"{'—':>13}" for value in values)
    print(f"{name:<10} {count:>9}{fields}")


def report_deadlines(baseline, candidate, deadlines):
    print("Responses by deadline, on trials observed on both firmwares")
    print(f"{'Deadline ms':>12} {'OpenOSC':>9} {'CarlOSC':>9} {'Only OpenOSC':>13} {'Only CarlOSC':>13} {'Incomplete':>12}")
    for deadline in sorted(set(deadlines)):
        first, second = latency_trials(baseline, deadline), latency_trials(candidate, deadline)
        paired = baseline_hits = candidate_hits = baseline_only = candidate_only = 0
        for trial, (before, first_short) in first.items():
            after, second_short = second[trial]
            if first_short or second_short:
                continue
            baseline_hit, candidate_hit = before is not None, after is not None
            paired += 1
            baseline_hits += baseline_hit
            candidate_hits += candidate_hit
            baseline_only += baseline_hit and not candidate_hit
            candidate_only += candidate_hit and not baseline_hit
        print(f"{deadline:>12.3f} {f'{baseline_hits}/{paired}':>9} {f'{candidate_hits}/{paired}':>9} "
              f"{baseline_only:>13} {candidate_only:>13} {len(first) - paired:>12}")


def report_latency(baseline, candidate, window, deadlines=()):
    if baseline.tagged != candidate.tagged:
        raise ValueError("use trial IDs in both latency traces or in neither")
    first, second = latency_trials(baseline, window), latency_trials(candidate, window)
    if first.keys() != second.keys():
        raise ValueError("latency traces must contain the same trials")
    print(f"{'Firmware':<10} {'Matched':>9} {'Median ms':>13} {'P95 ms':>13} {'Max ms':>13}")
    for name, results in (("OpenOSC", first), ("CarlOSC", second)):
        delays = [delay for delay, _ in results.values() if delay is not None]
        censored = sum(short for _, short in results.values())
        print_row(name, f"{len(delays)}/{len(results)}", latency_distribution(delays))
        print(f"  {len(results) - len(delays) - censored} missed, {censored} ended before the response window closed")

    deltas = []
    only_first = only_second = 0
    for trial, (before, first_short) in first.items():
        after, second_short = second[trial]
        if before is not None and after is not None:
            deltas.append(after - before)
        elif not first_short and not second_short:
            only_first += before is not None
            only_second += after is not None
    print(f"  Fully observed trials with a response only on OpenOSC: {only_first}; only on CarlOSC: {only_second}")
    print("Paired change in ms (CarlOSC minus OpenOSC)")
    print_row("Delta", len(deltas), latency_distribution(deltas))
    if deadlines:
        report_deadlines(baseline, candidate, deadlines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("openosc", type=Path)
    parser.add_argument("carlosc", type=Path)
    parser.add_argument("--max-latency-ms", type=float, default=1000)
    parser.add_argument("--deadline-ms", type=float, action="append", default=[],
                        help="compare response counts by this deadline in paired trials; repeat for multiple deadlines")
    parser.add_argument("--duration-ms", type=float,
                        help="common sustained-rate observation window; matching end markers can provide it instead")
    args = parser.parse_args()
    if not math.isfinite(args.max_latency_ms) or args.max_latency_ms <= 0:
        parser.error("--max-latency-ms must be positive and finite")
    if any(not math.isfinite(value) or not 0 < value <= args.max_latency_ms for value in args.deadline_ms):
        parser.error("--deadline-ms must be positive and at most --max-latency-ms")
    duration = args.duration_ms
    if duration is not None and (not math.isfinite(duration) or duration <= 0):
        parser.error("--duration-ms must be positive and finite")
    try:
        baseline = read_trace(args.openosc, allow_empty=True)
        candidate = read_trace(args.carlosc, allow_empty=True)
        if baseline.stimuli or candidate.stimuli:
            if duration is not None:
                raise ValueError("--duration-ms requires update-only traces")
            report_latency(baseline, candidate, args.max_latency_ms, args.deadline_ms)
            return
        if args.deadline_ms:
            raise ValueError("--deadline-ms requires latency traces with stimuli")
        if baseline.tagged or candidate.tagged:
            raise ValueError("trial IDs require latency traces with stimuli")
        duration = rate_duration(baseline, candidate, duration)
        if duration is not None:
            for path, trace in ((args.openosc, baseline), (args.carlosc, candidate)):
                updates = [time for time, _ in trace.updates]
                if updates and (updates[0] < 0 or updates[-1] >= duration):
                    raise ValueError(f"{path}: update timestamps must be in [0, {duration}) ms")
        elif not baseline.updates or not candidate.updates:
            raise ValueError("empty sustained-rate traces require --duration-ms or matching end markers")
        print(f"{'Firmware':<10} {'Updates':>9} {'Updates/s':>13} {'P95 gap ms':>13} {'Max idle ms':>13}")
        for name, trace in (("OpenOSC", baseline), ("CarlOSC", candidate)):
            updates = [time for time, _ in trace.updates]
            print_row(name, len(updates), summarize_updates(updates, duration))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
