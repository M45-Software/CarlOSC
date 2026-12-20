# SPDX-License-Identifier: MPL-2.0
import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools import compare_timing


class CompareTimingTest(unittest.TestCase):
    def read(self, csv, allow_empty=False):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory, "trace.csv")
            path.write_text(csv, encoding="utf-8")
            return compare_timing.read_trace(path, allow_empty)

    def test_tagged_trials_pair_their_own_response_and_exclude_short_observations(self):
        base = self.read("""time_ms,event,trial
0,stimulus,A
15,stimulus,B
22,update,B
25,update,A
45,stimulus,C
60,stimulus,D
80,end,
""")
        candidate = self.read("""time_ms,event,trial
0,stimulus,B
9,update,B
16,stimulus,A
30,update,A
45,stimulus,C
48,update,C
60,stimulus,D
65,update,D
90,end,
""")
        self.assertEqual(compare_timing.latency_trials(base, 30), {
            "A": (25, False), "B": (7, False), "C": (None, False), "D": (None, True),
        })
        with contextlib.redirect_stdout(io.StringIO()) as output:
            compare_timing.report_latency(base, candidate, 30, [30, 15, 5])
        report = output.getvalue()
        self.assertIn("1 missed, 1 ended before the response window closed", report)
        self.assertIn("only on OpenOSC: 0; only on CarlOSC: 1", report)
        delta = next(line for line in report.splitlines() if line.startswith("Delta"))
        self.assertEqual(delta.split(), ["Delta", "2", "-4.500", "2.000", "2.000"])
        budget_rows = [line.split() for line in report.splitlines()[-3:]]
        self.assertEqual(budget_rows, [
            ["5.000", "0/4", "2/4", "0", "2", "0"],
            ["15.000", "1/4", "4/4", "0", "3", "0"],
            ["30.000", "2/3", "3/3", "0", "1", "1"],
        ])

    def test_trace_without_end_reports_unobserved_tail_as_incomplete(self):
        header = "time_ms,event,trial\n"
        events = "0,stimulus,A\n20,stimulus,B\n23,update,B\n40,stimulus,C\n"
        expected = {"A": (None, False), "B": (3, False), "C": (None, True)}
        self.assertEqual(compare_timing.latency_trials(self.read(header + events), 10), expected)
        expected["C"] = (None, False)
        self.assertEqual(compare_timing.latency_trials(self.read(header + events + "50,end,\n"), 10), expected)

    def test_legacy_keeps_matches_inside_the_stimulus_window(self):
        run = self.read("""time_ms,event
0,stimulus
10,stimulus
12,update
25,stimulus
35,update
""")
        self.assertEqual(compare_timing.latency_trials(run, 10), {0: (None, False), 1: (2, False), 2: (10, False)})
        empty = self.read("time_ms,event\n", allow_empty=True)
        self.assertEqual(compare_timing.summarize_updates(empty.updates, 30), (0, None, 30))

    def test_untagged_runs_reject_overlapping_response_windows(self):
        for second in (9, 10):
            trace = self.read(f"time_ms,event\n0,stimulus\n{second},stimulus\n10,update\n")
            with self.subTest(second=second), self.assertRaisesRegex(ValueError, "add trial IDs"):
                compare_timing.latency_trials(trace, 10)

    def test_rate_comparison_accepts_matching_end_markers_including_zero_updates(self):
        with tempfile.TemporaryDirectory() as directory:
            baseline, candidate = (Path(directory, name) for name in ("baseline.csv", "candidate.csv"))
            baseline.write_text("time_ms,event\n30,end\n")
            candidate.write_text("time_ms,event\n10,update\n20,update\n30,end\n")
            args = ["compare_timing", str(baseline), str(candidate)]
            with patch("sys.argv", args), contextlib.redirect_stdout(io.StringIO()) as output:
                compare_timing.main()
            rows = output.getvalue().splitlines()
            self.assertEqual(rows[1].split(), ["OpenOSC", "0", "0.000", "—", "30.000"])
            self.assertEqual(rows[2].split(), ["CarlOSC", "2", "66.667", "10.000", "10.000"])
            for marker, options, error in (
                ("", [], "both sustained-rate traces"),
                ("29,end\n", [], "must match at a positive timestamp"),
                ("30,end\n", ["--duration-ms", "31"], "must match --duration-ms"),
            ):
                candidate.write_text(f"time_ms,event\n20,update\n{marker}")
                with self.subTest(marker=marker, options=options), patch("sys.argv", args + options):
                    with contextlib.redirect_stderr(io.StringIO()) as output, self.assertRaises(SystemExit):
                        compare_timing.main()
                self.assertIn(error, output.getvalue())

    def test_rejects_invalid_trial_markers_and_mismatched_workloads(self):
        header = "time_ms,event,trial\n"
        for trace in ("1,update,missing\n", "1,stimulus,A\n2,stimulus,A\n", "2,end,\n3,stimulus,A\n"):
            with self.subTest(trace=trace), self.assertRaisesRegex(ValueError, "valid trial"):
                self.read(header + trace)
        with self.assertRaisesRegex(ValueError, "same trials"):
            compare_timing.report_latency(self.read(header + "1,stimulus,A\n"),
                                          self.read(header + "1,stimulus,B\n"), 10)

    def test_cli_accepts_deadlines_only_inside_latency_window(self):
        with tempfile.TemporaryDirectory() as directory:
            baseline, candidate = (Path(directory, name) for name in ("baseline.csv", "candidate.csv"))
            for path in (baseline, candidate):
                path.write_text("time_ms,event\n0,stimulus\n10,update\n20,end\n")
            args = ["compare_timing", str(baseline), str(candidate), "--max-latency-ms", "10"]
            with patch("sys.argv", args + ["--deadline-ms", "10"]), contextlib.redirect_stdout(io.StringIO()) as output:
                compare_timing.main()
            self.assertEqual(output.getvalue().splitlines()[-1].split(), ["10.000", "1/1", "1/1", "0", "0", "0"])
            with patch("sys.argv", args + ["--deadline-ms", "11"]), contextlib.redirect_stderr(io.StringIO()) as output:
                with self.assertRaises(SystemExit):
                    compare_timing.main()
            self.assertIn("at most --max-latency-ms", output.getvalue())
