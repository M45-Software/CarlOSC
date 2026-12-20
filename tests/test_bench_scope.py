# SPDX-License-Identifier: MPL-2.0
import contextlib
import gzip
import io
import json
import math
import os
import pty
import select
import struct
import termios
import unittest
import zlib
from decimal import Decimal
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from tools import backup_preferences, bench_keys, bench_meter, bench_scope, scpi_device


PREAMBLE = b"9,2\nCHAN1,0,0,4,1,0.00000031,-0.00000062,0,0.01,2,128\nCHAN2,0,0,4,1,3.1e-7,-6.2e-7,0,0.02,-1,128\n"
FRAME = PREAMBLE + bytes((0, 130, 255, 10, 127, 130, 120, 10))


def block(payload):
    return f"#{9}{len(payload):09}".encode("ascii") + payload + b"\n"


def waveform_frame(*channels, rate=20000, origin=0):
    preamble = f"9,{len(channels)}\n"
    for index, samples in enumerate(channels, 1):
        preamble += f"CHAN{index},0,0,{len(samples)},1,{1 / rate},{origin},0,0.01,0,128\n"
    return preamble.encode("ascii") + b"".join(channels)


class CdcBenchTransportTest(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = pty.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, self.slave)
        self.path = os.ttyname(self.slave)

    def requests(self, count):
        data = bytearray()
        while len(data) < count:
            ready, _, _ = select.select([self.master], [], [], 1)
            self.assertTrue(ready, "timed out waiting for the bench commands")
            data.extend(os.read(self.master, count - len(data)))
        return bytes(data)

    def test_raw_port_frames_text_and_binary_between_partial_reads(self):
        saved = termios.tcgetattr(self.slave)
        with scpi_device.open_device(self.path, timeout=1) as device:
            self.assertEqual(device.transport, "cdc")
            payload = bytes(range(256))
            wire = b"CARLOSC,ZT703S,0,0.1\r\n" + block(payload) + b"1\n"
            self.assertEqual(os.write(self.master, wire), len(wire))
            read = os.read
            with patch("tools.scpi_device.os.read", side_effect=lambda fd, n: read(fd, min(7, n))):
                self.assertEqual(bench_scope.query(device, "*IDN?"), "CARLOSC,ZT703S,0,0.1")
                self.assertEqual(bench_scope.definite_block(device, "WAV:FRAM?", 256), payload)
                self.assertEqual(bench_scope.query(device, "*OPC?"), "1")
            expected = b"*IDN?\nWAV:FRAM?\n*OPC?\n"
            self.assertEqual(self.requests(len(expected)), expected)
        self.assertEqual(termios.tcgetattr(self.slave), saved)

    def test_preference_download_and_no_reply_deadline(self):
        with scpi_device.open_device(self.path, timeout=0.02) as device:
            for owner, size in ((0x43525051, 20), (0x4352505d, 156), (0x4352505e, 156), (0x4352505f, 192),
                                (0x43525060, 300)):
                payload = struct.pack("<II", owner, 0).ljust(size - 4, b"\0")
                prefs = payload + struct.pack("<I", zlib.crc32(payload) | int(size == 20))
                os.write(self.master, prefs.hex().encode() + b"\n")
                self.assertEqual(backup_preferences.download(device), prefs)
                self.assertEqual(self.requests(11), b"SYST:PREF?\n")
            with self.assertRaisesRegex(TimeoutError, "serial reply"):
                device.read(64)

    def test_rejects_oversized_binary_reply_from_header(self):
        with scpi_device.open_device(self.path, timeout=1) as device:
            os.write(self.master, b"#6999999")
            with self.assertRaisesRegex(ValueError, "block exceeds"):
                bench_scope.definite_block(device, "WAV:FRAM?", 256)

    def test_physical_usb_identity_is_stable_across_firmware_and_transport(self):
        with TemporaryDirectory() as directory:
            sysfs = Path(directory)
            usb = sysfs / "usb-device"
            tty_node = usb / "usb-interface" / "tty" / "ttyACM0"
            tmc_node = usb / "other-interface" / "usbmisc" / "usbtmc0"
            tty_node.mkdir(parents=True)
            tmc_node.mkdir(parents=True)
            for character, node in ((os.fstat(self.slave), tty_node), (os.stat("/dev/null"), tmc_node)):
                (sysfs / f"{os.major(character.st_rdev)}:{os.minor(character.st_rdev)}").symlink_to(node)
            (usb / "idVendor").write_text("0483\n")
            (usb / "idProduct").write_text("5740\n")
            (usb / "serial").write_text("0123456789ABCDEF00123456\n")
            with patch.object(scpi_device, "SYSFS_CHAR_DEVICES", sysfs):
                with scpi_device.open_device(self.path) as device:
                    carlosc = scpi_device.recording_device(device, "CARLOSC,ZT703S,0,0.1")
                (usb / "serial").write_text("m45software.com:CarlOSC-0123456789ABCDEF00123456\n")
                with scpi_device.open_device(self.path) as device:
                    prefixed = scpi_device.recording_device(device, carlosc["instrument"])
                self.assertTrue(scpi_device.verify_same_usb_unit(carlosc, prefixed))
                (usb / "idProduct").write_text("572a\n")
                (usb / "serial").write_text("0123456789abcdef00123456\n")
                with scpi_device.open_device("/dev/null") as device:
                    openosc = scpi_device.recording_device(device, "OPENOSC,ZT703S,0,0.22.7")
                    self.assertEqual(openosc["transport"], "usbtmc")
                self.assertEqual(carlosc["transport"], "cdc")
                self.assertNotIn("0123456789abcdef00123456", json.dumps(openosc))
                self.assertTrue(scpi_device.verify_same_usb_unit(carlosc, openosc))
                (usb / "serial").write_text("0123456789abcdef00123457\n")
                with scpi_device.open_device("/dev/null") as device:
                    another = scpi_device.recording_device(device, openosc["instrument"])
                (usb / "idProduct").write_text("ffff\n")
                self.assertIsNone(scpi_device.usb_fingerprint(self.slave))
                self.assertFalse(scpi_device.verify_same_usb_unit(carlosc, {}))
                for compare in (bench_scope.compare, bench_scope.compare_calibration_reload,
                                bench_meter.compare, bench_meter.compare_transitions):
                    with self.assertRaisesRegex(ValueError, "different physical USB instruments"):
                        compare(carlosc, another)
                with self.assertRaisesRegex(ValueError, "invalid USB fingerprint"):
                    scpi_device.verify_same_usb_unit({"usb_fingerprint": []}, openosc)


class ScopeLatchHistoryTest(unittest.TestCase):
    def test_ring_merge_trims_to_the_measured_window(self):
        command = "SYST:PERF:SCOP:HIST?"

        def history(count):
            kept = min(count, bench_scope.LATCH_HISTORY)
            frames = b"".join(struct.pack("<4I", i * 3, 0xfffffff6, 20, i + 100)
                              for i in range(count - kept + 1, count + 1))
            return block(struct.pack("<I", count) + frames)

        device = Instrument({command: [history(32), history(34), history(100)]})
        samples = []
        previous = bench_scope.read_latches(device, samples, 30)
        self.assertEqual(samples, [[31, 93, 30, 111, 141], [32, 96, 30, 112, 142]])
        previous = bench_scope.read_latches(device, samples, previous)
        self.assertEqual([row[0] for row in samples], [31, 32, 33, 34])
        bench_scope.read_latches(device, samples, previous, limit=98)
        self.assertEqual([row[0] for row in samples], [31, 32, 33, 34, *range(37, 99)])

        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            bench_scope.report_latency_samples(samples, 30, 98)
        self.assertIn("66/68 timed latches", output.getvalue())
        self.assertIn("capture to submit: 30 / 30 / 30", output.getvalue())

    def test_invalid_history_is_rejected(self):
        command = "SYST:PERF:SCOP:HIST?"
        with self.assertRaisesRegex(ValueError, "length disagrees"):
            bench_scope.read_latches(Instrument({command: block(struct.pack("<I", 1))}), [], 0)
        with self.assertRaisesRegex(ValueError, "reset or wrapped"):
            bench_scope.read_latches(Instrument({command: block(struct.pack("<I", 0))}), [], 1)


class Instrument:
    def __init__(self, responses, chunk=7):
        self.responses = responses
        self.chunk = chunk
        self.pending = b""
        self.commands = []

    def write(self, request):
        if self.pending:
            raise AssertionError("previous reply was not fully read")
        command = request.decode("ascii").strip()
        self.commands.append(command)
        reply = self.responses.get(command, b"")
        self.pending = reply.pop(0) if isinstance(reply, list) else reply
        return len(request)

    def read(self, limit):
        # Split the block prefix, length and payload across different host reads.
        size = min(limit, self.chunk)
        answer, self.pending = self.pending[:size], self.pending[size:]
        return answer


class ScopeCounterBenchTest(unittest.TestCase):
    def instrument(self, quality, readings, **overrides):
        return Instrument({
            "*IDN?": b"OpenOSC,ZT703S,0,v0.22.7\n", "SYST:MODE?": b"SCOP\n",
            "TRIG:EDGE:SOUR?": b"CHAN2\n", "CHAN2:DISP?": b"1\n", "OUTP?": b"0\n",
            "SYST:PERF?": b"1000,200000000,0,0,0,0,0\n",
            "MEAS:FCNT:QUAL?": quality, "CHAN2:FCNT?": readings, **overrides,
        }, chunk=1024)

    def test_counter_measurements_report_signed_ppm_and_use_only_queries(self):
        device = self.instrument([b"CLEAN,0\n"] * 2 + [b"FILTERED,2\n"] * 2,
                                 [b"999.9\n", b"1000.02\n"])
        with patch.object(bench_scope.time, "sleep") as sleep:
            report = bench_scope.verify_counter(device, 2, 1000, 110, 2)
        self.assertTrue(report["pass"])
        self.assertEqual(report["qualified_observations"], 2)
        self.assertAlmostEqual(report["median_error_ppm"], -40)
        self.assertAlmostEqual(report["max_abs_error_ppm"], 100)
        self.assertEqual(report["core_hz"], 200_000_000)
        self.assertEqual(report["observations"][1]["quality_after"], ["FILTERED", 2])
        sleep.assert_called_once_with(1.1)
        self.assertTrue(all(command.endswith("?") for command in device.commands))

    def test_counter_unavailable_unstable_and_out_of_tolerance_fail(self):
        cases = (
            ([b"NAN\n", b"NAN\n"], b"NAN\n", 0),
            ([b"CLEAN,0\n", b"CHANGING,0\n"], b"1000\n", 0),
            ([b"UNCERTAIN,0\n", b"UNCERTAIN,0\n"], b"1000\n", 0),
            ([b"CLEAN,0\n", b"CLEAN,0\n"], b"1001\n", 1),
        )
        for quality, reading, qualified in cases:
            with self.subTest(quality=quality, reading=reading):
                report = bench_scope.verify_counter(self.instrument(quality, reading), 2, 1000, 100, 1)
                self.assertFalse(report["pass"])
                self.assertEqual(report["qualified_observations"], qualified)

    def test_counter_rejects_wrong_source_or_clock_change(self):
        wrong_source = self.instrument(b"CLEAN,0\n", b"1000\n", **{"TRIG:EDGE:SOUR?": b"CHAN1\n"})
        with self.assertRaisesRegex(ValueError, "enabled trigger source"):
            bench_scope.verify_counter(wrong_source, 2, 1000, 100, 1)
        changed_clock = self.instrument(b"CLEAN,0\n", b"1000\n", **{
            "SYST:PERF?": [b"1000,200000000,0,0,0,0,0\n", b"2000,64000000,0,0,0,0,0\n"],
        })
        with self.assertRaisesRegex(ValueError, "core clock changed"):
            bench_scope.verify_counter(changed_clock, 2, 1000, 100, 1)


class ScopeSampleClockTest(unittest.TestCase):
    def test_sample_clock_check_uses_pinned_channel_and_absolute_ppm_error(self):
        rate, frequency, depth = 20000, 997, 4096
        for ppm, expected_pass in ((-75, True), (725, False)):
            with self.subTest(ppm=ppm):
                actual = rate * (1 + ppm / 1e6)
                reference = bytes(round(120 + 70 * math.sin(math.tau * i * frequency / actual + 0.7))
                                  for i in range(depth))
                response = {cmd: b"0\n" if numeric else b"DC\n"
                            for cmd, numeric in bench_scope.SCOPE_SETTINGS.values()}
                response.update({
                    "*IDN?": b"OpenOSC,DS1052,0,v0.22.7\n", "TRIG:STAT?": b"RUN\n",
                    "TRIG:MODE?": b"EDGE\n", "CHAN1:DISP?": b"1\n", "CHAN2:DISP?": b"1\n",
                    "ACQ:MDEP?": f"{depth}\n".encode(), "ACQ:SRAT?": f"{rate}\n".encode(),
                    "WAV:SEQ?": b"9\n", "WAV:TIM?": b"0\n",
                    "WAV:FRAM?": block(waveform_frame(bytes([128]) * depth, reference, rate=rate)),
                })
                device = Instrument(response, chunk=1024)
                result = bench_scope.verify_sample_rate(device, 2, frequency, 150)
                self.assertEqual(result["sequence"], 9)
                self.assertFalse(result["device_timing_verified"])
                self.assertAlmostEqual(result["rate_error_ppm"], ppm, delta=15)
                self.assertEqual(result["pass"], expected_pass)
                self.assertEqual(device.commands.count("WAV:SNAP"), 2)

                response["WAV:SEQ?"] = b"10\n"
                stale = Instrument(response, chunk=1024)
                with self.assertRaisesRegex(ValueError, "different capture"):
                    bench_scope.verify_sample_rate(stale, 2, frequency, 150)
                self.assertEqual(stale.commands[-1], "WAV:SNAP")

    def test_sample_clock_check_rejects_clipping_and_nonsinusoidal_input(self):
        short = bytes([80, 180]) * 16
        with self.assertRaisesRegex(ValueError, "32 reference cycles"):
            bench_scope.sample_clock_statistics(short, 1 / 20000, 1000)
        clipped = bytes([0] * 10 + [255] * 10) * 50
        with self.assertRaisesRegex(ValueError, "clipped"):
            bench_scope.sample_clock_statistics(clipped, 1 / 20000, 1000)
        square = bytes([50] * 10 + [200] * 10) * 50
        with self.assertRaisesRegex(ValueError, "clean reference sine"):
            bench_scope.sample_clock_statistics(square, 1 / 20000, 1000)


class BurstRateTest(unittest.TestCase):
    def test_validates_dual_and_interleaved_bursts_at_both_clocks(self):
        depth, count = 128, 10
        for clock in (200_000_000, 280_000_000):
            for interleaved in (False, True):
                for word_ticks in (2, 4):
                    ticks = word_ticks // (2 if interleaved else 1)
                    with self.subTest(clock=clock, interleaved=interleaved, ticks=ticks):
                        adc = {"timer_hz": clock, "timer_ticks": ticks, "decimation": 1, "dma_blocks": 0,
                               "record_depth": depth, "block_samples": 2 * depth, "dropped_blocks": 0, "dma_faults": 0}
                        workload = {"samples_per_channel": str(depth), "sample_rate_hz": str(clock // ticks)}
                        initial = dict.fromkeys(bench_scope.BURST_FIELDS, 0)
                        final = initial | {"completed": count, "sample_pairs": count * 2 * depth}
                        before = {"adc": adc, "burst": initial, "burst_sampled_at_ns": 0}
                        after = {"adc": adc, "burst": final, "burst_sampled_at_ns": 2_000_000_000}
                        counts, measured = bench_scope.burst_rates(before, after, workload, interleaved)
                        self.assertEqual(counts["completed"], count)
                        self.assertEqual(measured, 5)
                        with self.assertRaisesRegex(ValueError, "active CarlOSC burst plan"):
                            bench_scope.burst_rates(before, after, workload | {"sample_rate_hz": "40000000"}, interleaved)
                        with self.assertRaisesRegex(ValueError, "ADC plan changed"):
                            bench_scope.burst_rates(before, after | {"adc": adc | {"timer_ticks": ticks + 1}},
                                                   workload, interleaved)


class RecoveryRawCaptureTest(unittest.TestCase):
    @staticmethod
    def capture(payload, mask=3, version=3, layout=0, rate=20000, ticks=1, offset=2.5, sequence=9):
        header = bytearray(160)
        header[:8] = b"OSCRAW1\0"
        depth = len(payload) // (2 if mask == 3 else 1)
        struct.pack_into("<HHIIIIIQII", header, 8, 160, version, len(payload), depth,
                         depth + 16, depth, sequence, 25000, rate, ticks)
        header[48:52] = bytes((layout, 2, mask, 0))
        struct.pack_into("<IIIddHBBH", header, 52, 1000, 10, 1, 0.01, -0.5, 226, 0, 1, 72)
        struct.pack_into("<IIIddHBBH", header, 92, 1000, 1, 1, 0.02, 2, 227, 0, 1, 80)
        struct.pack_into("<IQ", header, 132, depth // 2, 1000000)
        if version == 4:
            struct.pack_into("<fB", header, 144, offset, 1)
        struct.pack_into("<I", header, 152, zlib.crc32(payload))
        struct.pack_into("<I", header, 156, zlib.crc32(header[:156]))
        return bytes(header) + payload

    def test_offline_filter_profile_uses_newest_calibrated_nor_slot(self):
        identity = 0x51f2

        def slot(sequence, shift):
            record = bytearray(156)
            struct.pack_into("<II", record, 0, 0x4352505e, sequence)
            struct.pack_into("<H", record, 90, identity)
            struct.pack_into("<b", record, 151, shift)
            struct.pack_into("<I", record, 152, zlib.crc32(record[:152]))
            return record.ljust(4096, b"\xff")

        channel = {"calibrated": True, "coupling": "DC", "calibration_crc16": identity, "analog_position": 80,
                   "zero_code": -0.5, "millivolts_per_division": 1000}
        report = {"pass": True, "fir_taps_q15": [80, -200, 100, 160, -510, 0, 30, 40, -90], "zero_q8": -128,
                  "setup": {"sample_ticks": 2, "sample_timer_hz": 280_000_000, "interleave_offset_codes": 5.0,
                            "channels": {"CHAN1": channel}}}
        with TemporaryDirectory() as folder:
            root = Path(folder)
            for name, sequence, shift in (("CARLP0.BIN", 0xffffffff, 4), ("CARLP1.BIN", 1, 5)):
                (root / name).write_bytes(slot(sequence, shift))
            source = backup_preferences.read_source(root)
            self.assertEqual(source[151], 5)
            profile = backup_preferences.add_interleave_fir(source, report, "burst")
            self.assertEqual(backup_preferences.validate_record(profile), 0x4352505f)
            self.assertEqual(len(profile), 192)
            self.assertEqual(profile[8:152], source[8:152])
            fields = struct.unpack_from("<IIIHh9hH", profile, 152)
            self.assertEqual(fields, (2, 280_000_000, 6 | 80 << 8 | 5 << 16 | 1 << 24, identity, -128,
                                      *report["fir_taps_q15"], 0))
            library = profile
            for position in (81, 82, 83):
                channel["analog_position"] = position
                library = backup_preferences.add_interleave_fir(library, report, "burst")
            self.assertEqual(backup_preferences.validate_record(library), 0x43525060)
            self.assertEqual(library[152:188], profile[152:188])
            channel["analog_position"] = 84
            with self.assertRaisesRegex(ValueError, "all four"):
                backup_preferences.add_interleave_fir(library, report, "burst")
            channel["analog_position"] = 81
            report["fir_taps_q15"][0] = 17
            replaced = backup_preferences.add_interleave_fir(library, report, "burst")
            self.assertEqual(replaced[152:188], library[152:188])
            self.assertEqual(struct.unpack_from("<h", replaced, 204)[0], 17)
            self.assertEqual(replaced[224:296], library[224:296])
            channel["calibration_crc16"] ^= 1
            with self.assertRaisesRegex(ValueError, "calibration differs"):
                backup_preferences.add_interleave_fir(source, report, "burst")
            channel["calibration_crc16"] = identity
            fast_source = bytearray(source)
            struct.pack_into("<I", fast_source, 144, 13 << 22)
            struct.pack_into("<I", fast_source, 152, zlib.crc32(fast_source[:152]))
            fast_report = report | {"setup": report["setup"] | {"sample_ticks": 1, "interleave_offset_codes": -4}}
            fast_profile = backup_preferences.add_interleave_fir(fast_source, fast_report, "burst")
            self.assertEqual(struct.unpack_from("<I", fast_profile, 152)[0], 1)
            cursors = struct.pack("<HHBBBB", 270, 202, 36, 144, 3, 1)
            readouts = struct.pack("<II", 0x4E107352, 3)
            trigger_levels = struct.pack("<I6i", 0x0102, 170, -520, 750, 12, -15, 25)
            math = struct.pack("<I", 2 | 1 << 2 | 3 << 3 | 6 << 7 | 10 << 11)
            markers = struct.pack("<I", 6)
            viewport = struct.pack("<ii", -4, -2)
            reduction = struct.pack("<I", 2)
            for flags, extension in ((0x80000000, cursors), (0x20000000, readouts), (0xA0000000, cursors + readouts),
                                     (0x00002200, b""), (0x00000080, b""), (0x10000200, trigger_levels), (0x08000000, math),
                                     (0x04000000, markers), (0x00800000, viewport), (0x00200000, reduction),
                                     (0xBCA00000, cursors + readouts + trigger_levels + math + markers + viewport + reduction)):
                tagged = bytearray(slot(2, 5)[:152] + extension)
                struct.pack_into("<I", tagged, 0, 0x4352505e | flags)
                tagged.extend(struct.pack("<I", zlib.crc32(tagged)))
                (root / "CARLP1.BIN").write_bytes(tagged.ljust(4096, b"\xff"))
                tagged = backup_preferences.read_source(root)
                self.assertEqual(tagged[152:-4], extension)
                tagged_profile = backup_preferences.add_interleave_fir(tagged, report, "burst")
                self.assertEqual(backup_preferences.validate_record(tagged_profile), 0x4352505f | flags)
                self.assertEqual(tagged_profile[152:188], backup_preferences.add_interleave_fir(source, report, "burst")[152:188])
                self.assertEqual(tagged_profile[188:-4], extension)
            dimmed = bytearray(source)
            struct.pack_into("<I", dimmed, 0, 0x4102105E)
            struct.pack_into("<I", dimmed, len(dimmed) - 4, zlib.crc32(dimmed[:-4]))
            self.assertEqual(backup_preferences.validate_record(dimmed), 0x4102105E)
            self.assertEqual(backup_preferences.validate_record(backup_preferences.add_interleave_fir(dimmed, report, "burst")),
                             0x4102105F)
            with self.assertRaisesRegex(ValueError, "offset or factory"):
                backup_preferences.add_interleave_fir(source, fast_report, "burst")
            (root / "CARLP1.BIN").write_bytes(slot(1, 5)[:-1])
            with self.assertRaisesRegex(ValueError, "offset or factory"):
                backup_preferences.add_interleave_fir(backup_preferences.read_source(root), report, "burst")

    def test_raw_checks_calibrated_probe_tip_values_in_deep_capture(self):
        depth = 114688
        capture = self.capture(bytes((244, 14)) * depth)
        with TemporaryDirectory() as folder:
            root = Path(folder)
            plain = root / "CARL0000.RAW"
            packed = root / "CARL0000.RAW.GZ"
            plain.write_bytes(capture)
            packed.write_bytes(gzip.compress(capture))
            reports = [bench_scope.verify_raw_capture(path, depth, [("CHAN1", -1.15), ("CHAN2", 0.24)], 0.001,
                                                      trigger_index=depth // 2)
                       for path in (plain, packed)]
            self.assertEqual(*reports)
            result = reports[0]
            self.assertTrue(result["pass"])
            self.assertEqual(result["trigger_index"], depth // 2)
            self.assertTrue(result["trigger_index_pass"])
            self.assertEqual(result["channels"]["CHAN1"]["mean_code"], -12)
            self.assertAlmostEqual(result["channels"]["CHAN1"]["mean_v"], -1.15)
            self.assertAlmostEqual(result["channels"]["CHAN2"]["mean_v"], 0.24)
            self.assertFalse(bench_scope.verify_raw_capture(plain, depth + 1)["pass"])
            self.assertFalse(bench_scope.verify_raw_capture(plain, depth, trigger_index=depth // 2 - 1)["pass"])
            with self.assertRaisesRegex(ValueError, "zero-based sample index"):
                bench_scope.verify_raw_capture(plain, depth, trigger_index=depth)
            self.assertFalse(bench_scope.verify_raw_capture(plain, references=[("CHAN1", 1.15)], tolerance=0.001)["pass"])
            with patch("sys.argv", ["bench_scope.py", "verify-raw", str(packed), "--samples-per-channel", str(depth),
                                    "--trigger-index", str(depth // 2)]), \
                    contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(bench_scope.main(), 0)
            self.assertEqual(json.loads(output.getvalue())["samples_per_channel"], depth)

    def test_interleaved_raw_payload_and_sample_clock(self):
        rate, frequency = 20000, 997
        waveform = bytes(round(120 + 70 * math.sin(math.tau * i * frequency / rate)) ^ 128 for i in range(4096))
        capture = self.capture(waveform, mask=1, version=4, layout=2, rate=rate)
        with TemporaryDirectory() as folder:
            path = Path(folder) / "openosc.raw"
            path.write_bytes(capture)
            report = bench_scope.verify_raw_capture(path, clock_reference=("CHAN1", frequency), clock_tolerance=150)
            self.assertTrue(report["pass"])
            self.assertAlmostEqual(report["channels"]["CHAN1"]["mean_code"], -8, delta=0.2)
            self.assertEqual(report["interleave_offset_codes"], 2.5)
            self.assertEqual(report["source_layout"], 2)

    def test_raw_sine_residual_checks_single_adc_errors_below_rms_limit(self):
        rate, frequency = 140_000_000, 10_000_000
        samples = bytearray(round(128 + 65 * math.cos(math.tau * i * frequency / rate)) for i in range(4096))
        sample_index = 140
        with TemporaryDirectory() as folder:
            path = Path(folder) / "dual.raw.gz"
            def save():
                payload = bytes(byte for code in samples for byte in (0, code ^ 128))
                path.write_bytes(gzip.compress(self.capture(payload, rate=2 * rate, ticks=2)))

            save()
            command = ["bench_scope.py", "verify-raw", str(path), "--sample-rate-hz", str(rate),
                       "--sine-reference", f"CHAN2={frequency}", "--sine-residual-limit-codes", "2"]
            with patch("sys.argv", command), contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(bench_scope.main(), 0)
                sine = json.loads(output.getvalue())["sine_reference"]
            self.assertEqual(sine["outlier_count"], 0)
            self.assertLess(sine["phases"]["single_adc"]["max_abs_residual_codes"], 0.6)

            samples[sample_index] += 25
            save()
            with patch("sys.argv", command), contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(bench_scope.main(), 1)
                sine = json.loads(output.getvalue())["sine_reference"]
            phase = sine["phases"]["single_adc"]
            self.assertTrue(phase["fit_valid"])
            self.assertEqual(sine["outlier_count"], 1)
            self.assertEqual(phase["first_outliers"][0]["sample_index"], sample_index)
            self.assertAlmostEqual(phase["max_abs_residual_codes"], 25, delta=0.5)
            self.assertTrue(bench_scope.verify_raw_capture(path, clock_reference=("CHAN2", frequency),
                                                            clock_tolerance=150)["pass"])
            with patch("sys.argv", command + ["--sine-outlier-limit", "1"]), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(bench_scope.main(), 0)

    def test_raw_sine_residual_separates_interleaved_adc_phases(self):
        rate, frequency = 280_000_000, 20_000_000
        samples = bytearray()
        for index in range(4096):
            center, peak, phase = (122, 55, 0.08) if index & 1 else (137, 67, -0.06)
            samples.append(round(center + peak * math.cos(math.tau * index * frequency / rate + phase)))
        with TemporaryDirectory() as folder:
            path = Path(folder) / "interleaved.raw"
            def verify(**limits):
                path.write_bytes(self.capture(bytes(code ^ 128 for code in samples), mask=1, layout=2,
                                              version=4, rate=rate, ticks=1))
                return bench_scope.verify_raw_capture(path, sine_reference=("CHAN1", frequency),
                                                       sine_residual_limit_codes=2, **limits)

            self.assertTrue(verify()["pass"])
            samples[701] = 255
            report = verify(sine_outlier_limit=1)
            first, second = (report["sine_reference"]["phases"][name] for name in ("first_phase", "second_phase"))
            self.assertTrue(first["fit_valid"])
            self.assertEqual(first["outlier_count"], 0)
            self.assertEqual(second["rail_samples"], 1)
            self.assertEqual(second["first_outliers"][0]["sample_index"], 701)
            self.assertFalse(report["pass"])
            with self.assertRaisesRegex(ValueError, "absent"):
                bench_scope.verify_raw_capture(path, sine_reference=("CHAN2", frequency), sine_residual_limit_codes=2)
            with self.assertRaisesRegex(ValueError, "together"):
                bench_scope.verify_raw_capture(path, sine_reference=("CHAN1", frequency))

    def test_raw_checks_nominal_burst_rate_exactly(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "burst.raw.gz"
            for mask, ticks, samples_per_second in ((3, 4, 70_000_000), (3, 2, 140_000_000),
                                                     (1, 2, 140_000_000), (1, 1, 280_000_000)):
                capture = self.capture(bytes((244, 14)) * 128, mask=mask, version=4 if mask == 1 else 3,
                                       layout=2 if mask == 1 else 0, rate=280_000_000, ticks=ticks)
                path.write_bytes(gzip.compress(capture))
                for expected, status in ((samples_per_second, 0), (samples_per_second + 1, 1)):
                    with patch("sys.argv", ["bench_scope.py", "verify-raw", str(path),
                                            "--sample-rate-hz", str(expected)]), \
                            contextlib.redirect_stdout(io.StringIO()) as output:
                        self.assertEqual(bench_scope.main(), status)
                    report = json.loads(output.getvalue())
                    self.assertEqual(report["sample_rate_hz"], samples_per_second)
                    self.assertEqual(report["sample_timer_hz"], 280_000_000)
                    self.assertEqual(report["sample_ticks"], ticks)
                    self.assertEqual(report["sample_rate_pass"], status == 0)
                    self.assertEqual(report["pass"], status == 0)

    def test_raw_checks_applied_interleave_offset_and_each_phase(self):
        capture = self.capture(bytes((246, 250)) * 128, mask=1, version=4, layout=2,
                               rate=280_000_000, ticks=2, offset=5)
        references = [("CHAN1", -0.75)]
        with TemporaryDirectory() as folder:
            path = Path(folder) / "interleaved.raw.gz"
            path.write_bytes(gzip.compress(capture))
            command = ["bench_scope.py", "verify-raw", str(path), "--sample-rate-hz", "140000000",
                       "--interleave-offset-codes", "5", "--dc-reference", "CHAN1=-0.75", "--dc-tolerance-v", "0.21",
                       "--balance-tolerance-codes", "4"]
            with patch("sys.argv", command), contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(bench_scope.main(), 0)
            report = json.loads(output.getvalue())
            self.assertTrue(report["interleave_offset_pass"])
            self.assertEqual(report["interleave_balance"]["second_minus_first_codes"], 4)
            self.assertEqual(report["interleave_balance"]["first_phase"]["count"], 128)
            self.assertAlmostEqual(report["interleave_balance"]["first_phase"]["mean_v"], -0.95)
            self.assertAlmostEqual(report["interleave_balance"]["second_phase"]["mean_v"], -0.55)

            mismatch = bench_scope.verify_raw_capture(path, interleave_offset_codes=4)
            self.assertFalse(mismatch["pass"])
            self.assertFalse(mismatch["interleave_offset_pass"])
            for voltage, balance in ((0.21, 3.9), (0.19, 5)):
                failed = bench_scope.verify_raw_capture(path, references=references, tolerance=voltage,
                                                       balance_tolerance_codes=balance)
                self.assertTrue(failed["channels"]["CHAN1"]["dc_reference"]["pass"])
                self.assertFalse(failed["interleave_balance"]["pass"])
                self.assertFalse(failed["pass"])
            with self.assertRaisesRegex(ValueError, "CHAN1 DC reference"):
                bench_scope.verify_raw_capture(path, balance_tolerance_codes=4)
            path.write_bytes(self.capture(bytes((246, 250)) * 128))
            self.assertFalse(bench_scope.verify_raw_capture(path, interleave_offset_codes=0)["pass"])
            with self.assertRaisesRegex(ValueError, "both ADC phases"):
                bench_scope.verify_raw_capture(path, references=references, tolerance=0.5, balance_tolerance_codes=4)

    def test_raw_rejects_corrupt_length_and_checksums(self):
        capture = self.capture(bytes((244, 14)) * 128)
        broken_header = capture[:48] + b"\xff" + capture[49:]
        broken_data = capture[:-1] + b"\xff"
        with TemporaryDirectory() as folder:
            path = Path(folder) / "broken.raw"
            for data, reason in ((broken_header, "header CRC"), (broken_data, "payload CRC"),
                                 (capture[:-1], "payload length"), (capture + b"\0", "payload length"),
                                 (gzip.compress(capture)[:-1], "incomplete gzip")):
                path.write_bytes(data)
                with self.assertRaisesRegex(ValueError, reason):
                    bench_scope.verify_raw_capture(path)

    def test_multi_tone_raw_interleave_checks_image_suppression(self):
        rate = 140_000_000
        frequencies = (6e6, 17e6, 31e6, 42e6, 60e6)

        def waveform(frequency, mismatch, phase, sequence, offset=5):
            payload = bytearray()
            for index in range(4096):
                angle = math.tau * index * frequency / rate + 0.1
                amplitude = 60
                if index & 1:
                    amplitude *= 1 + mismatch
                    angle += phase
                payload.append(round(128 + amplitude * math.cos(angle)) ^ 128)
            return self.capture(payload, mask=1, layout=2, version=4, rate=2 * rate, ticks=2,
                                offset=offset, sequence=sequence)

        with TemporaryDirectory() as folder:
            tones = []
            command = ["bench_scope.py", "compare-interleave-raw"]
            for index, frequency in enumerate(frequencies):
                before = Path(folder) / f"{index}-before.raw"
                after = Path(folder) / f"{index}-after.raw.gz"
                before.write_bytes(waveform(frequency, 0.10, 0.12, index * 2))
                after.write_bytes(gzip.compress(waveform(frequency, 0.01, 0.01, index * 2 + 1)))
                tones.append((frequency, before, after))
                command += ["--tone", str(frequency), str(before), str(after)]
            with patch("sys.argv", command), contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(bench_scope.main(), 0)
            report = json.loads(output.getvalue())
            self.assertEqual(report["setup"]["sample_timer_hz"], 280_000_000)
            self.assertGreater(report["median_improvement_db"], 15)
            self.assertAlmostEqual(report["tones"][-1]["before_image_dbc"], -22.3, delta=0.3)
            self.assertAlmostEqual(report["tones"][-1]["after_image_dbc"], -43.0, delta=1)
            self.assertTrue(all(row["pass"] for row in report["tones"]))

            after.write_bytes(waveform(frequency, 0.2, 0.24, 9))
            result = bench_scope.compare_interleave_raw(tones)
            self.assertGreater(result["median_improvement_db"], 15)
            self.assertFalse(result["tones"][-1]["pass"])
            self.assertFalse(result["pass"])
            with patch("sys.argv", command), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(bench_scope.main(), 1)

            after.write_bytes(waveform(frequency, 0.01, 0.01, 9, offset=6))
            with self.assertRaisesRegex(ValueError, "ADC offset changed"):
                bench_scope.compare_interleave_raw(tones)
            after.write_bytes(before.read_bytes())
            with self.assertRaisesRegex(ValueError, "fresh capture"):
                bench_scope.compare_interleave_raw(tones)
            with self.assertRaisesRegex(ValueError, "five distinct"):
                bench_scope.compare_interleave_raw(tones[:4])
            with self.assertRaisesRegex(ValueError, "underdetermined"):
                bench_scope.fit_interleave_phases(bytes(4096), 1 / rate, rate / 4, max_frequency=0.5)

    def test_raw_bus_glitch_audit_checks_each_channel_and_interleaved_sample_order(self):
        # Candidates at 0, 2 and 8. The +127 plateau and +63 beside +9 are real signal shapes.
        signed = (127, -8, 63, 8, 127, 127, 63, 0, 127, 0, 9, 63, 0, 0)
        ch1 = bytes(code & 255 for code in signed)
        dual = bytes(code for point in zip(ch1, bytes(len(ch1))) for code in point)
        with TemporaryDirectory() as folder:
            path = Path(folder) / "burst.RAW"
            command = ["bench_scope.py", "verify-raw", str(path), "--adc-bus-glitch-limit"]
            for layout, mask, payload in ((0, 3, dual), (2, 1, ch1)):
                with self.subTest(layout=layout):
                    capture = self.capture(payload, mask=mask, layout=layout, version=4 if layout == 2 else 3,
                                           rate=280_000_000, ticks=1 if layout == 2 else 2)
                    path.write_bytes(capture)
                    with patch("sys.argv", command + ["2"]), contextlib.redirect_stdout(io.StringIO()) as output:
                        self.assertEqual(bench_scope.main(), 1)
                        report = json.loads(output.getvalue())
                    self.assertFalse(report["pass"])
                    expected = [{"sample_index": index, "code": signed[index]} for index in (0, 2, 8)]
                    scan = report["channels"]["CHAN1"]["adc_bus_glitches"]
                    self.assertEqual(scan, {"candidate_count": 3, "first_candidates": expected,
                                            "limit": 2, "pass": False})
                    if mask == 3:
                        self.assertEqual(report["channels"]["CHAN2"]["adc_bus_glitches"]["candidate_count"], 0)
                    self.assertTrue(bench_scope.verify_raw_capture(path, adc_bus_glitch_limit=3)["pass"])
                    self.assertEqual(path.read_bytes(), capture)
            with self.assertRaisesRegex(ValueError, "nonnegative"):
                bench_scope.verify_raw_capture(path, adc_bus_glitch_limit=-1)

    def test_raw_bus_glitch_audit_bounds_candidate_details(self):
        scan = bench_scope.adc_bus_glitch_candidates(bytes((128, 191)) * 20)
        self.assertEqual(scan["candidate_count"], 20)
        self.assertEqual(len(scan["first_candidates"]), 16)
        self.assertEqual(scan["first_candidates"][-1], {"sample_index": 31, "code": 63})
        self.assertEqual(bench_scope.adc_bus_glitch_candidates(bytes((255,)))["candidate_count"], 0)

    def test_raw_interleave_timing_checks_both_phases_without_assuming_adc_order(self):
        rate, tone = 140_000_000, 19_700_000
        omega = math.tau * tone
        seconds_late = 0.45e-9
        with TemporaryDirectory() as folder:
            path = Path(folder) / "interleaved.raw.gz"
            command = ["bench_scope.py", "verify-raw", str(path), "--sample-rate-hz", str(rate),
                       "--interleave-frequency-hz", str(tone), "--skew-tolerance-ns", "0.5",
                       "--gain-tolerance-pct", "6"]
            for first_late in (False, True):
                samples = bytearray()
                for index in range(4096):
                    late = bool(index % 2) != first_late
                    t = index / rate + (seconds_late if late else 0)
                    center, amplitude = (116, 63) if late else (135, 60)
                    samples.append(round(center + amplitude * math.cos(omega * t + 0.2)) ^ 128)
                capture = self.capture(samples, mask=1, layout=2, version=4, rate=2 * rate, ticks=2)
                path.write_bytes(gzip.compress(capture))
                first_adc = "low" if first_late else "high"
                with patch("sys.argv", command + ["--uncorrected-first-adc", first_adc]), \
                        contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(bench_scope.main(), 0)
                result = json.loads(output.getvalue())["interleave_timing"]
                expected = -0.45 if first_late else 0.45
                self.assertAlmostEqual(result["second_minus_first_skew_ns"], expected, delta=0.005)
                self.assertAlmostEqual(result["first_to_second_ns"], 1e9 / rate + expected, delta=0.005)
                self.assertAlmostEqual(result["gain_mismatch_pct"], 5, delta=0.05)
                self.assertEqual(result["suggested_panel_gain_ppm"], 1050000)
                self.assertEqual(result["suggested_panel_skew_ps"], 450)
                opposite = "high" if first_late else "low"
                inverse = bench_scope.verify_raw_capture(path, interleave_frequency_hz=tone,
                                                         skew_tolerance_ns=0.5, gain_tolerance_pct=6,
                                                         uncorrected_first_adc=opposite)["interleave_timing"]
                self.assertIn(inverse["suggested_panel_gain_ppm"], (952000, 953000))
                self.assertEqual(inverse["suggested_panel_skew_ps"], -450)

                for skew, gain in ((0.4, 6), (0.5, 4)):
                    result = bench_scope.verify_raw_capture(path, interleave_frequency_hz=tone,
                                                            skew_tolerance_ns=skew, gain_tolerance_pct=gain)
                    self.assertTrue(result["interleave_timing"]["fit_valid"])
                    self.assertFalse(result["pass"])

                samples[0] = 255 ^ 128
                path.write_bytes(self.capture(samples, mask=1, layout=2, version=4, rate=2 * rate, ticks=2))
                result = bench_scope.verify_raw_capture(path, interleave_frequency_hz=tone,
                                                        skew_tolerance_ns=0.5, gain_tolerance_pct=6,
                                                        uncorrected_first_adc=first_adc)
                self.assertEqual(result["interleave_timing"]["first_phase"]["rail_samples"], 1)
                self.assertFalse(result["interleave_timing"]["fit_valid"])
                self.assertNotIn("suggested_panel_skew_ps", result["interleave_timing"])
                self.assertFalse(result["pass"])

            with self.assertRaisesRegex(ValueError, "together"):
                bench_scope.verify_raw_capture(path, interleave_frequency_hz=tone)
            with self.assertRaisesRegex(ValueError, "eight cycles"):
                bench_scope.verify_raw_capture(path, interleave_frequency_hz=rate / 4,
                                               skew_tolerance_ns=1, gain_tolerance_pct=10)
            path.write_bytes(self.capture(samples, mask=1, layout=3, rate=2 * rate, ticks=2))
            with self.assertRaisesRegex(ValueError, "interleaved CH1"):
                bench_scope.verify_raw_capture(path, interleave_frequency_hz=tone,
                                               skew_tolerance_ns=1, gain_tolerance_pct=10)

    def test_train_raw_interleave_filter_validates_on_independent_tones(self):
        rate = 140_000_000
        train_frequencies = (2, 12, 24, 39, 54, 66)
        verify_frequencies = (6, 17, 31, 42, 60)

        def capture(mhz, index, skew_ns=0.22):
            high_first = index % 2 == 0
            omega = math.tau * mhz * 1e6
            samples = bytearray()
            for point in range(4096):
                high = (point % 2 == 0) == high_first
                adjust = skew_ns * 1e-9 if high else 0
                amplitude = 60 * (1.065 - 0.04 * (mhz / 66)**2) if high else 60
                samples.append(round(128 + amplitude * math.cos(omega * (point / rate + adjust) + 0.21)) ^ 128)
            return self.capture(samples, version=4, mask=1, layout=2, rate=2 * rate, ticks=2, offset=5, sequence=index)

        with TemporaryDirectory() as folder:
            command = ["bench_scope.py", "train-interleave-raw"]
            entries = []
            for index, mhz in enumerate(train_frequencies + verify_frequencies):
                path = Path(folder) / f"{mhz}.raw.gz"
                path.write_bytes(gzip.compress(capture(mhz, index)))
                adc = "high" if index % 2 == 0 else "low"
                entries.append((mhz * 1e6, adc, path))
                option = "--train-tone" if index < len(train_frequencies) else "--validate-tone"
                command += [option, str(mhz * 1e6), adc, str(path)]
            training, validation = entries[:6], entries[6:]
            with patch("sys.argv", command), contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(bench_scope.main(), 0)
            report = json.loads(output.getvalue())
            self.assertEqual(report["training_frequencies_hz"], [mhz * 1e6 for mhz in train_frequencies])
            self.assertEqual(len(report["fir_taps_q15"]), 9)
            self.assertLessEqual(sum(map(abs, report["fir_taps_q15"])), 8192)
            self.assertGreater(report["median_improvement_db"], 12)
            self.assertTrue(report["pass"])

            # A tone whose imbalance reverses should fail validation even with a passing median.
            validation[-1][2].write_bytes(capture(verify_frequencies[-1], len(entries) - 1, skew_ns=-0.22))
            report = bench_scope.train_interleave_raw(training, validation)
            self.assertGreater(report["median_improvement_db"], 12)
            self.assertFalse(report["tones"][-1]["pass"])
            self.assertFalse(report["pass"])

            with self.assertRaisesRegex(ValueError, "distinct"):
                bench_scope.train_interleave_raw(training, validation[:-1] + training[:1])
            with self.assertRaisesRegex(ValueError, "fresh capture"):
                bench_scope.train_interleave_raw(training, validation[:-1] + [(60e6, "high", training[0][2])])
            for index, ((_, _, path), mhz) in enumerate(zip(training, train_frequencies)):
                path.write_bytes(capture(mhz, index, skew_ns=0.65))
            with self.assertRaisesRegex(ValueError, "Q15 tap norm limit"):
                bench_scope.train_interleave_raw(training, validation)


class MeterLatchHistoryTest(unittest.TestCase):
    def test_function_transition_rejects_replayed_packet_and_restores_manual_range(self):
        source = b"0,1.25,0,NAN,0,1,0,0,0,4294967295,6000\n"
        stale = b"1,1.20,0,NAN,0,2,1,0,0,4294967295,6000\n"
        target = b"1,1.20,0,NAN,0,2,1,0,0,0,6020\n"
        restored_auto = b"0,1.25,0,NAN,0,1,1,0,0,1,6060\n"
        restored = b"0,1.25,0,NAN,0,1,0,0,0,2,6100\n"
        device = Instrument({"*IDN?": b"OpenOSC,DS1052,0,v0.22.7\n", "SYST:MODE?": b"DMM\n", "*STB?": b"0\n",
                             "SYST:DMM:RES?": [source, stale, target, restored_auto, restored], "*OPC?": b"1\n"}, chunk=1024)
        now = 0

        def sleep(seconds):
            nonlocal now
            now += round(seconds * 1e9)

        with patch.object(bench_meter.time, "sleep", side_effect=sleep), \
                patch.object(bench_meter.time, "monotonic_ns", side_effect=lambda: now):
            run = bench_meter.record_transitions(device, to_function="ac-volts", to_range=None, trials=1,
                                                 interval_ns=20_000_000, window_ns=100_000_000)
        self.assertEqual(run["trials"][0]["latency_ns"], 20_000_000)
        self.assertEqual(run["trials"][0]["result"]["sequence"], 0)
        actions = [command for command in device.commands if not command.endswith("?")]
        self.assertEqual(actions, ["CONF:VOLT:AC", "CONF:VOLT:DC", "RANG 1"])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_meter.compare_transitions(run, run))
        self.assertIn("over 1 paired trials", output.getvalue())
        wrong = json.loads(json.dumps(run))
        wrong["trials"][0]["result"]["range"] = 3
        with self.assertRaisesRegex(ValueError, "same function, range and autorange"):
            bench_meter.compare_transitions(run, wrong)

    def test_manual_range_transition_records_timeout_and_restores_source(self):
        source = b"0,1.25,0,NAN,0,1,0,0,0,9,6000\n"
        wrong = b"0,1.25,0,NAN,0,2,1,0,0,10,6100\n"  # New range reported, but still in Auto.
        restored = b"0,1.25,0,NAN,0,1,0,0,0,11,6200\n"
        device = Instrument({"*IDN?": b"CarlOSC,ZT703S,0,0.1.0\n", "SYST:MODE?": b"DMM\n", "*STB?": b"0\n",
                             "SYST:DMM:RANG:LIST?": b"2,2.50,25\n",
                             "SYST:DMM:RES?": [source, wrong, wrong, restored], "*OPC?": b"1\n"}, chunk=1024)
        now = 0

        def sleep(seconds):
            nonlocal now
            now += round(seconds * 1e9)

        with patch.object(bench_meter.time, "sleep", side_effect=sleep), \
                patch.object(bench_meter.time, "monotonic_ns", side_effect=lambda: now):
            run = bench_meter.record_transitions(device, to_function=None, to_range=2, trials=1,
                                                 interval_ns=20_000_000, window_ns=40_000_000)
        self.assertEqual(run["ranges_si"], ["2.5", "25"])
        self.assertEqual(run["trials"], [{"latency_ns": None, "polls": 2, "result": None}])
        actions = [command for command in device.commands if not command.endswith("?")]
        self.assertEqual(actions, ["RANG 2", "RANG 1"])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertFalse(bench_meter.compare_transitions(run, run))
        self.assertIn("0/1 observed", output.getvalue())

    def test_transition_times_first_in_tolerance_reading(self):
        source = b"0,1.250,0,NAN,0,1,0,0,0,9,6000\n"
        outside = b"0,1.261,0,NAN,0,2,0,0,0,11,6200\n"
        replayed = b"0,1.250,0,NAN,0,2,0,0,0,10,6100\n"
        target = b"0,1.255,0,NAN,0,2,0,0,0,12,6300\n"
        restored = b"0,1.250,0,NAN,0,1,0,0,0,13,6400\n"
        runs = []
        for last in (target, outside):
            device = Instrument({"*IDN?": b"CarlOSC,ZT703S,0,0.1.0\n", "SYST:MODE?": b"DMM\n", "*STB?": b"0\n",
                                 "SYST:DMM:RANG:LIST?": b"2,2.5,25\n",
                                 "SYST:DMM:RES?": [source, outside, outside, replayed, last, restored],
                                 "*OPC?": b"1\n"}, chunk=1024)
            now = 0

            def sleep(seconds):
                nonlocal now
                now += round(seconds * 1e9)

            with patch.object(bench_meter.time, "sleep", side_effect=sleep), \
                    patch.object(bench_meter.time, "monotonic_ns", side_effect=lambda: now):
                run = bench_meter.record_transitions(device, to_function=None, to_range=2, trials=1,
                                                     interval_ns=20_000_000, window_ns=80_000_000,
                                                     reference=Decimal("1.250"), tolerance=Decimal("0.005"))
            trial = run["trials"][0]
            self.assertEqual(trial["first_numeric_ns"], 0)
            self.assertEqual(trial["outside_tolerance"], 1)
            self.assertEqual(trial["latency_ns"], 60_000_000 if last == target else None)
            self.assertIn("RANG 1", device.commands)
            runs.append(run)
        passed, timed_out = runs
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_meter.compare_transitions(passed, passed))
            self.assertFalse(bench_meter.compare_transitions(passed, timed_out))
        self.assertIn("first in-tolerance result: 60.000 ms", output.getvalue())
        self.assertIn("out-of-tolerance packets in 1 trials", output.getvalue())
        with self.assertRaisesRegex(ValueError, "same transition reference and tolerance"):
            bench_meter.compare_transitions(passed, dict(passed, tolerance_si="0.01"))
        corrupted = json.loads(json.dumps(passed))
        corrupted["trials"][0]["result"]["primary_si"] = "1.261"
        with self.assertRaisesRegex(ValueError, "invalid transition result"):
            bench_meter.compare_transitions(passed, corrupted)

    def test_meter_cadence_separates_host_observation_from_device_sequence_progress(self):
        samples = [
            dict(function=0, status=0, range=2, auto=1, hold=0, relative=0, roundtrip_ns=1000,
                 sequence=sequence, device_us=stamp, host_ns=host)
            for sequence, stamp, host in (
                (0xfffffffe, 1_000_000, 100_000_000),
                (0xfffffffe, 1_000_000, 400_000_000),
                (1, 1_750_000, 900_000_000),
                (2, 2_000_000, 1_100_000_000),
            )
        ]
        run = {"samples": samples}
        _, result = bench_meter.summarize(run)
        self.assertEqual((result["packets"], result["skipped"]), (2, 2))
        self.assertEqual(result["packets_per_second"], 2)
        self.assertEqual(result["device_packets_per_second"], 4)
        self.assertEqual(result["p95_interval_ms"], 250)
        self.assertEqual(result["longest_numeric_gap_ns"], 800_000_000)
        _, duplicate_only = bench_meter.summarize({"samples": samples[:2]})
        self.assertIsNone(duplicate_only["device_packets_per_second"])
        live = dict(run, instrument="OpenOSC", duration_ns=2_000_000_000, interval_ns=500_000_000)
        stalled = dict(live, instrument="CarlOSC", samples=samples[:2])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertFalse(bench_meter.compare(live, stalled))
        self.assertIn("no new meter packets", output.getvalue())
        with self.assertRaisesRegex(ValueError, "same USB transport"):
            bench_meter.compare(live, dict(live, transport="cdc"))
        samples[-1]["device_us"] = samples[-2]["device_us"]
        with self.assertRaisesRegex(ValueError, "inconsistent meter packet sequence"):
            bench_meter.summarize(run)

    def test_meter_numeric_gap_budget_includes_nonnumeric_packets_and_the_final_reply(self):
        samples = [
            dict(function=0, range=2, auto=1, hold=0, relative=0, roundtrip_ns=1000,
                 sequence=sequence, device_us=stamp, host_ns=ms * 1_000_000, status=status)
            for sequence, stamp, ms, status in ((10, 5000, 0, 0), (11, 105000, 100, 0), (11, 105000, 200, 0),
                                                 (12, 305000, 300, 6), (12, 305000, 500, 7))
        ]
        baseline = dict(instrument="OpenOSC", duration_ns=600_000_000, interval_ns=100_000_000,
                        samples=[dict(sample, status=0) for sample in samples])
        candidate = dict(baseline, instrument="CarlOSC", samples=samples)
        _, controls = bench_meter.summarize(baseline)
        _, affected = bench_meter.summarize(candidate)
        self.assertEqual(controls["packets_per_second"], affected["packets_per_second"])
        self.assertEqual(controls["device_packets_per_second"], affected["device_packets_per_second"])
        self.assertEqual(controls["longest_numeric_gap_ns"], 200_000_000)
        self.assertEqual((affected["longest_numeric_gap_ns"], affected["longest_poll_gap_ns"]), (400_000_000, 200_000_000))
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_meter.compare(baseline, candidate, max_numeric_gap_ms=Decimal("400")))
            self.assertFalse(bench_meter.compare(baseline, candidate, max_numeric_gap_ms=Decimal("399.999")))
        self.assertIn("400.000 ms (longest gap between replies: 200.000 ms)", output.getvalue())
        self.assertIn("FAIL: numeric result gap exceeds 399.999 ms", output.getvalue())
        for invalid in (0, float("inf")):
            with self.assertRaisesRegex(ValueError, "must be positive and finite"):
                bench_meter.compare(baseline, candidate, max_numeric_gap_ms=invalid)

    def test_reference_comparison_checks_secondary_frequency_and_expected_function(self):
        def recording(instrument, frequency):
            return {
                "instrument": instrument, "duration_ns": 2_000_000_000, "interval_ns": 500_000_000,
                "samples": [
                    {"sequence": sequence, "device_us": stamp * 1000 + 371, "host_ns": i * 500_000_000,
                     "roundtrip_ns": 1000, "function": 1, "status": 0, "range": 2, "auto": 1, "hold": 0,
                     "relative": 0, "primary_si": "1.250", "secondary_quantity": 5, "secondary_si": rate}
                    for i, (sequence, stamp, rate) in enumerate(((20, 10, "400"), (20, 10, "400"),
                                                               (21, 1010, frequency)))
                ],
            }

        baseline = recording("OpenOSC", "399.99")
        candidate = recording("CarlOSC", "400.08")
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertFalse(bench_meter.compare(baseline, candidate, Decimal("1.25"), Decimal("0.005"),
                                                 frequency_reference=Decimal("400"),
                                                 frequency_tolerance=Decimal("0.05"), expected_function="ac-volts"))
        self.assertIn("Candidate: PASS, 2 packets", output.getvalue())
        self.assertIn("Candidate: FAIL, 2 packets", output.getvalue())
        self.assertIn("maximum absolute error 0.08", output.getvalue())
        with self.assertRaisesRegex(ValueError, "recordings must use dc-volts"):
            bench_meter.compare(baseline, candidate, expected_function="dc-volts")
        candidate["samples"][1]["secondary_quantity"] = 1
        with self.assertRaisesRegex(ValueError, "FUNC2 FREQ"):
            bench_meter.compare(baseline, candidate, frequency_reference=Decimal("400"),
                                frequency_tolerance=Decimal("0.05"))

    def test_record_measures_latch_distribution_without_double_counting(self):
        def history(count):
            rows = b"".join(struct.pack("<4I", 10 + i, i * 100, i * 100 + 20, i * 100 + 100)
                            for i in range(1, count + 1))
            return block(struct.pack("<I", count) + rows)

        device = Instrument({
            "*IDN?": b"CarlOSC,ZT703S,0,0.1.0\n",
            "SYST:MODE?": b"DMM\n",
            "SYST:DMM:RES?": [f"0,1,0,NAN,0,1,1,0,0,{11 + i},{1000 * i}\n".encode() for i in range(6)],
            "SYST:PERF:DMM:PACK?": [b"1,20,20,80,80,100,100\n", b"4,20,20,80,80,100,100\n"],
            bench_meter.PACKET_HISTORY_COMMAND: [history(2), history(3), history(5)],
        }, chunk=1024)
        now = 0

        def sleep(seconds):
            nonlocal now
            now += round(seconds * 1e9)

        with patch.object(bench_meter.time, "sleep", side_effect=sleep), \
                patch.object(bench_meter.time, "monotonic_ns", side_effect=lambda: now):
            recording = bench_meter.record(device, 600_000_000, 100_000_000, with_latency_samples=True)
        self.assertEqual(recording["packet_stages"]["latency_samples"],
                         [[2, 12, 20, 80, 100], [3, 13, 20, 80, 100], [4, 14, 20, 80, 100]])
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertTrue(bench_meter.compare(recording, recording))
        self.assertIn("3/3 timed latches", output.getvalue())
        self.assertIn("packet to latch: 100 / 100 / 100", output.getvalue())


class KeyLatchHistoryTest(unittest.TestCase):
    def test_record_merges_history_and_reports_missing_and_coalesced_keys(self):
        def history(count):
            kept = min(count, bench_scope.LATCH_HISTORY)
            rows = b"".join(struct.pack("<4I", 6, 0xfffffff6, 20, 120)
                            for _ in range(kept))
            return block(struct.pack("<I", count) + rows)

        device = Instrument({
            "*IDN?": b"CarlOSC,ZT703S,0,0.1.0\n",
            "SYST:PERF:LAT?": [b"0," * 18 + b"3\n", b"0," * 18 + b"5\n"],
            "SYST:PERF:KEY?": [b"1,30,30,100,100,130,130\n", b"69,30,30,100,100,130,130\n"],
            bench_keys.KEY_HISTORY: [history(3), history(70)],
        }, chunk=1024)
        now = 0.0

        def sleep(seconds):
            nonlocal now
            now += seconds

        with patch.object(bench_scope.time, "monotonic", side_effect=lambda: now), \
                patch.object(bench_scope.time, "sleep", side_effect=sleep):
            recording = bench_keys.record(device, 0.5)
        samples = recording["latency_samples"]
        self.assertEqual([row[0] for row in samples], [2, 3, *range(7, 70)])
        self.assertTrue(all(row[1:] == [6, 30, 100, 130] for row in samples))
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            bench_keys.report(recording)
        self.assertIn("65/68 timed latches", output.getvalue())
        self.assertIn("key to latch: 130 / 130 / 130", output.getvalue())
        self.assertIn("Coalesced key actions: 2", output.getvalue())
        self.assertIn("Missing history entries: 3", output.getvalue())
        self.assertIn("Latches by key: HOLD/SAVE 65", output.getvalue())

    def test_record_rejects_other_firmware_before_querying_key_counters(self):
        device = Instrument({"*IDN?": b"OpenOSC,ZT703S,0,0.22.7\n"}, chunk=1024)
        with self.assertRaisesRegex(ValueError, "requires the CarlOSC USB bench build"):
            bench_keys.record(device, 1)
        self.assertEqual(device.commands, ["*IDN?"])


class WaveformBenchTest(unittest.TestCase):
    def setUp(self):
        self.workload = {
            "samples_per_channel": "4", "sample_rate_hz": "3225806.451613",
            "ch1_enabled": "1", "ch2_enabled": "1",
        }

    def test_full_frame_and_calibration(self):
        device = Instrument({"WAV:FRAM?": block(FRAME)})
        frame = bench_scope.verify_frame(device, self.workload)
        self.assertEqual(device.commands, ["WAV:SNAP", "WAV:FRAM?", "WAV:SNAP"])
        self.assertEqual(frame["sequence"], 9)
        self.assertEqual(frame["samples_per_channel"], 4)
        self.assertEqual(frame["time_origin_s"], -0.00000062)
        first, second = (frame["channels"][name] for name in ("CHAN1", "CHAN2"))
        self.assertAlmostEqual(first["minimum_v"], -1.30)
        self.assertAlmostEqual(first["maximum_v"], 1.25)
        self.assertAlmostEqual(first["mean_v"], -0.3125)
        self.assertAlmostEqual(first["mean_code"], -29.25)
        self.assertEqual(first["rail_samples"], 2)
        self.assertAlmostEqual(second["peak_to_peak_v"], 2.40)
        self.assertAlmostEqual(second["mean_v"], -0.605)
        self.assertEqual(second["rail_samples"], 0)

    def test_rejects_partial_or_mismatched_frames(self):
        for payload in (
            FRAME[:-1],
            FRAME.replace(b"CHAN2", b"CHAN1"),
            FRAME.replace(b"CHAN1,0,0", b"CHAN1,0,1"),
            FRAME.replace(b"3.1e-7", b"3.2e-7"),
        ):
            with self.subTest(payload=payload), self.assertRaisesRegex(ValueError, "expected a full raw frame"):
                bench_scope.frame_summary(payload, self.workload)
        with self.assertRaisesRegex(ValueError, "expected a full raw frame"):
            bench_scope.frame_summary(FRAME, dict(self.workload, samples_per_channel="8"))

    def test_stream_accepts_fresh_frames_across_sequence_wrap(self):
        first = FRAME.replace(b"9,2\n", b"4294967295,2\n", 1)
        second = FRAME.replace(b"9,2\n", b"0,2\n", 1)
        times = [0, 40_000_000, 50_000_000, 90_000_000, 100_000_000]
        device = Instrument({"WAV:FRAM?": [block(first), block(second)]}, chunk=1024)
        with patch.object(bench_scope.time, "monotonic_ns", side_effect=times):
            result = bench_scope.stream_waveforms(device, self.workload, 0.08, "raw")
        self.assertEqual(device.commands, ["WAV:FRAM?", "WAV:FRAM?"])
        self.assertEqual(result, {"mode": "raw", "requested_ns": 80_000_000, "elapsed_ns": 100_000_000,
                                  "replies": 2, "sample_bytes": 16, "p50_reply_ns": 40_000_000,
                                  "p95_reply_ns": 40_000_000})
        device = Instrument({"WAV:FRAM?": block(FRAME)}, chunk=1024)
        with patch.object(bench_scope.time, "monotonic_ns", side_effect=times):
            with self.assertRaisesRegex(ValueError, "duplicate frame"):
                bench_scope.stream_waveforms(device, self.workload, 0.08, "raw")

    def test_stream_checks_preview_layout_and_min_max_order(self):
        workload = dict(self.workload, samples_per_channel="512", sample_rate_hz="20000")
        header = b"8,2\nCHAN1,0,1,256,1,0.0001,0,0,0.1,0,128\nCHAN2,0,1,256,1,0.0001,0,0,0.1,0,128\n"
        command = "WAV:VIEW? 320"
        good = bytes((100, 140)) * 512
        device = Instrument({command: block(header + good)})
        with patch.object(bench_scope.time, "monotonic_ns", side_effect=[0, 400_000, 500_000]):
            self.assertEqual(bench_scope.stream_waveforms(device, workload, 0.0003, "preview")["sample_bytes"], 1024)
        for response, error in ((header + bytes((140, 100)) + good[2:], "inverted min/max"),
                                (header + good[:-1], "expected a full min/max preview")):
            device = Instrument({command: block(response)})
            with patch.object(bench_scope.time, "monotonic_ns", side_effect=[0, 400_000]):
                with self.assertRaisesRegex(ValueError, error):
                    bench_scope.stream_waveforms(device, workload, 0.0003, "preview")

    def test_edge_frequencies_from_full_frame(self):
        chatter = bytes([70] * 4 + [111, 130, 120, 131, 127, 140] + [190] * 4 + [121] * 2 + [70] * 4)
        second = bytes([35] * 15 + [142] * 5) * 12
        workload = dict(self.workload, samples_per_channel="240", sample_rate_hz="20000")
        frame = bench_scope.frame_summary(waveform_frame(chatter * 12, second), workload)
        for channel in frame["channels"].values():
            self.assertAlmostEqual(channel["edge_frequency_hz"], 1000)
            self.assertEqual(channel["edge_periods"], 11)

    def test_raw_trigger_origin_must_match_the_requested_position_and_edge(self):
        workload = dict(self.workload, samples_per_channel="128", sample_rate_hz="20000", trigger_mode="EDGE",
                        trigger_sweep="NORM", roll_auto="0", trigger_source="CHAN2", trigger_slope="NEG",
                        pretrigger_pct="50", trigger_level_v="0.025")
        flat = bytes([190] * 128)
        falling = bytes([180] * 63 + [70] * 65)
        late = bytes([180] * 69 + [70] * 59)
        for source, origin_index, crossing, passed in (
                (falling, 63, 63, True), (falling, 62, 63, True), (late, 63, None, False),
                (late, 69, 69, False), (falling, 0, None, False), (falling, 63.5, None, False),
                (falling[::-1], 64, None, False)):
            with self.subTest(origin_index=origin_index, crossing=crossing, passed=passed):
                frame = waveform_frame(flat, source, origin=-origin_index / 20000)
                result = bench_scope.frame_summary(frame, workload, with_trigger=True)["trigger"]
                self.assertEqual(result["expected_sample"], 63)
                self.assertEqual(result["crossing_sample"], crossing)
                self.assertEqual(result["threshold_code"], 130.5)
                self.assertEqual(result["pass"], passed)
        frame = waveform_frame(flat, falling, origin=-63 / 20000)
        with self.assertRaisesRegex(ValueError, "Edge/Normal"):
            bench_scope.frame_summary(frame, dict(workload, trigger_sweep="AUTO"), with_trigger=True)
        with self.assertRaisesRegex(ValueError, "at least one sample before"):
            bench_scope.frame_summary(frame, dict(workload, pretrigger_pct="0"), with_trigger=True)

    def test_frequency_requires_resolved_periodic_edges(self):
        for samples in (
            bytes([100] * 128),
            bytes([126] * 8 + [130] * 8) * 8,
            bytes([50] * 10 + [150] * 10) * 3,
            bytes([50] * 3 + [150] * 3) * 20,
            bytes([50] * 10 + [150] * 10 + [50] * 10 + [150] * 20) * 5,
        ):
            with self.subTest(samples=samples):
                frequency, _ = bench_scope.edge_frequency(samples, min(samples), max(samples), 1e-6)
                self.assertIsNone(frequency)

    def test_firmware_frequency_queries_share_frame_and_restore_source(self):
        measured = b"1000," + b"NAN," * 14 + b"0,EDGE\n"
        unavailable = b"NAN," * 15 + b"1,NONE\n"
        expected = ["WAV:SNAP", "WAV:FRAM?", "WAV:SOUR?", "WAV:MEAS? REC", "WAV:SEQ?",
                    "WAV:SOUR CHAN2", "WAV:MEAS? REC", "WAV:SEQ?", "WAV:SOUR CHAN1", "WAV:SNAP"]
        for mismatch in (False, True):
            device = Instrument({
                "WAV:FRAM?": block(FRAME), "WAV:SOUR?": b"CHAN1\n",
                "WAV:MEAS? REC": [measured, unavailable],
                "WAV:SEQ?": [b"9\n", b"10\n" if mismatch else b"9\n"],
            }, chunk=1024)
            if mismatch:
                with self.assertRaisesRegex(ValueError, "belongs to a different waveform"):
                    bench_scope.verify_frame(device, self.workload, with_frequency=True)
            else:
                frame = bench_scope.verify_frame(device, self.workload, with_frequency=True)
                self.assertEqual(frame["firmware_frequencies"], {
                    "CHAN1": {"frequency_hz": 1000.0, "source": "EDGE", "clipped": False},
                    "CHAN2": {"frequency_hz": None, "source": "NONE", "clipped": True},
                })
            self.assertEqual(device.commands, expected)

    def test_rejects_invalid_block_boundaries(self):
        for reply, error in (
            (b"NAN\n", "no binary frame"),
            (b"#1x", "invalid block length"),
            (b"#9999999999", "unexpected frame length"),
            (block(FRAME)[:-1], "incomplete binary reply"),
            (block(FRAME)[:-1] + b"x", "missing block terminator"),
        ):
            with self.subTest(reply=reply), self.assertRaisesRegex(ValueError, error):
                bench_scope.verify_frame(Instrument({"WAV:FRAM?": reply}), self.workload)

    def test_capture_timing_pairs_only_the_same_frame(self):
        responses = {
            "WAV:FRAM?": block(FRAME),
            "WAV:STAMP?": b"9,4294967,4294967286,1,20,100\n",
            "WAV:KEY?": b"8,9,4294967286,0,4,0x00100102\n",
        }
        frame = bench_scope.verify_frame(Instrument(responses, chunk=1024), self.workload, with_timing=True)
        self.assertEqual(frame["timing"]["capture_to_submit_us"], 30)
        self.assertEqual(frame["timing"]["submit_to_latch_us"], 80)
        self.assertEqual(frame["timing"]["capture_to_latch_us"], 110)
        self.assertEqual(frame["timing"]["capture_start_us"], 4294967286)

        responses["SYST:PERF:SCOP:FRAM?"] = b"41,10,80,120,200\n"
        responses["WAV:STAMP?"] = b"9,4294967,4294967286,0,0,0\n"
        frame = bench_scope.verify_frame(Instrument(responses, chunk=1024), self.workload, with_timing=True)
        self.assertEqual(frame["timing"]["latest_latched_sequence"], 10)
        self.assertNotIn("capture_to_latch_us", frame["timing"])

        responses["WAV:STAMP?"] = b"10,4294967,80,0,0,0\n"
        device = Instrument(responses, chunk=1024)
        with self.assertRaisesRegex(ValueError, "different waveform"):
            bench_scope.verify_frame(device, self.workload, with_timing=True)
        self.assertEqual(device.commands[-1], "WAV:SNAP")

        responses["WAV:STAMP?"] = b"9,4294967,80,1,79,200\n"
        responses["WAV:KEY?"] = b"8,9,4294967376,0,4,0x00100102\n"
        with self.assertRaisesRegex(ValueError, "invalid latch timestamp order"):
            bench_scope.verify_frame(Instrument(responses, chunk=1024), self.workload, with_timing=True)

        responses["WAV:STAMP?"] = b"9,4294967,80,0,0,0\n"
        responses["WAV:KEY?"] = b"8,9,4294967346,0,4,0x00100102\n"
        with self.assertRaisesRegex(ValueError, "disagree on the captured interval"):
            bench_scope.verify_frame(Instrument(responses, chunk=1024), self.workload, with_timing=True)


class ScopeBenchTest(unittest.TestCase):
    def record(self, identity, aa=None, frame=False, trigger="EDGE", burst=False, overrides=None, samples=False,
               verify_trigger=False, usb_waveforms=None, overlap=False, stalls=False, core_mhz=None,
               settings_interval=None, fir_signature=None, adc_repair=None, awg=False, stream=False):
        responses = {command: b"1\n" if numeric else b"DC\n"
                     for command, numeric in bench_scope.workload_fields(trigger).values()}
        responses.update({
            "*IDN?": identity,
            "SYST:MODE?": b"SCOP\n",
            "TRIG:STAT?": b"RUN\n",
            "TRIG:MODE?": f"{trigger}\n".encode("ascii"),
            "OUTP?": b"0\n",
            "CHAN1:OFFS?": b"0\n",
            "CHAN2:OFFS?": b"0\n",
            "CHAN1:OFFS:DIG?": b"0\n",
            "CHAN2:OFFS:DIG?": b"0\n",
            "ACQ:INT?": b"0\n",
            "ACQ:INT:STAT?": b"0,136\n",
            "ACQ:INT:MATC?": b"0\n",
            "ACQ:INT:GAIN?": b"1000000\n",
            "ACQ:INT:SKEW?": b"0\n",
            "SYST:PERF?": [b"1000,200000000,100,60,50,100,20\n",
                           b"2000,200000000,250,150,100,200,50\n"],
        })
        if aa is not None:
            responses["DISP:WAV:AA?"] = aa
            responses["SYST:PERF:ADC?"] = b"200000000,200,1,256,512,100,0,0,1\n"
        if frame or fir_signature is not None:
            responses.update({"ACQ:MDEP?": b"4\n", "ACQ:SRAT?": b"3225806.451613\n",
                              "WAV:FRAM?": block(FRAME), "SYST:CAL:SCOP?": b"NOMINAL\n",
                              "SYST:CAL:FACT?": b"0,0,0,0,0,0\n", "SYST:CAL:PWM?": b"0\n",
                              "SYST:CAL:GAIN?": b"0\n", "WAV:POS?": b"9,80,80\n", "WAV:SCAL?": b"9,1000,1000\n",
                              "WAV:PROB?": b"9,1,1\n", "WAV:COUP?": b"9,0,0\n", "WAV:INT?": b"9,0\n",
                              "WAV:INT:GAIN?": b"9,1000000\n",
                              "WAV:INT:SKEW?": b"9,0\n"})
        if burst or overlap or adc_repair is not None:
            responses.update({
                "ACQ:MDEP?": b"512\n", "ACQ:SRAT?": b"100000000\n",
                "SYST:PERF:SCOP?": [b"20,10,20,10,20,20,40\n", b"50,11,20,12,20,23,40\n"],
                "SYST:PERF:ADC?": b"200000000,2,1,1024,512,0,0,0,0\n",
                "SYST:PERF:ADC:YIEL?": b"0,0\n",
                "SYST:PERF:BURS?": [b"40,40960,300,400,5,39\n", b"100,102400,200,500,10,95\n"],
            })
        responses.update(overrides or {})
        device = Instrument(responses, chunk=1024)
        now = 0

        def sleep(seconds):
            nonlocal now
            now += seconds

        with patch.object(bench_scope.time, "sleep", side_effect=sleep):
            clock = patch.object(bench_scope.time, "monotonic", side_effect=lambda: now) if settings_interval else contextlib.nullcontext()
            with clock:
                run = bench_scope.record(device, 0.1 if samples or overlap or adc_repair is not None else 1,
                                         with_frame=frame, with_burst=burst,
                                         with_latency_samples=samples, with_trigger=verify_trigger, usb_waveforms=usb_waveforms,
                                         with_burst_overlap=overlap, with_stall_history=stalls, core_mhz=core_mhz,
                                         settings_interval=settings_interval, fir_signature=fir_signature,
                                         adc_repair=adc_repair, with_awg=awg, with_stream=stream)
        return run, device.commands

    def test_in_run_settings_audit_rejects_changes_and_matches_poll_load(self):
        openosc = b"OpenOSC,ZT703S,0,v0.22.7\n"
        carlosc = b"CarlOSC,ZT703S,0,0.1.0\n"
        baseline, commands = self.record(openosc, settings_interval=0.25)
        candidate, _ = self.record(carlosc, b"0\n", settings_interval=0.25)
        self.assertEqual(baseline["settings_audit"], {"interval_s": 0.25, "checks_s": [0.25, 0.5, 0.75]})
        first, last = (i for i, command in enumerate(commands) if command == "SYST:PERF?")
        self.assertEqual(commands[first:last].count("TIM:SCAL?"), 3)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(baseline, candidate))
        self.assertIn("Scope settings checked 3 times", output.getvalue())
        legacy = {key: value for key, value in candidate.items() if key != "settings_audit"}
        with self.assertRaisesRegex(ValueError, "same --settings-interval"):
            bench_scope.compare(baseline, legacy)
        with self.assertRaisesRegex(ValueError, "same USB transport"):
            bench_scope.compare(baseline, dict(candidate, transport="cdc"))
        fewer = dict(candidate, settings_audit={"interval_s": 0.25, "checks_s": [0.25, 0.75]})
        with self.assertRaisesRegex(ValueError, "same nonzero number"):
            bench_scope.compare(baseline, fewer)
        with self.assertRaisesRegex(ValueError, "scope settings changed at 0.250 s: timebase_s"):
            self.record(openosc, settings_interval=0.25, overrides={"TIM:SCAL?": [b"1\n", b"2\n", b"1\n"]})
        with self.assertRaisesRegex(ValueError, "acquisition stopped during a settings audit"):
            self.record(openosc, settings_interval=0.25, overrides={"TRIG:STAT?": [b"RUN\n", b"STOP\n", b"RUN\n"]})
        with self.assertRaisesRegex(ValueError, "shorter than --seconds"):
            self.record(openosc, settings_interval=1)
        with self.assertRaisesRegex(ValueError, "without waveform streaming or latency polling"):
            self.record(openosc, settings_interval=0.25, usb_waveforms="raw")

    def test_awg_loaded_scope_recording_checks_output_table_and_dac_counters(self):
        openosc = b"OpenOSC,ZT703S,0,v0.22.7\n"
        carlosc = b"CarlOSC,ZT703S,0,0.1.0\n"
        awg = {"OUTP?": b"1\n", "SOUR:FUNC?": b"ARB\n", "SOUR:ARB:SRAT?": b"10000000\n",
               "SOUR:ARB:POIN?": b"4\n", "SOUR:ARB:DATA?": block(struct.pack("<4H", 1000, 2000, 3000, 2000))}

        def recording(identity, **changes):
            controls = awg | {"SYST:PERF:GEN?": b"1,0\n", "SYST:PERF:GEN:FAULT?": b"0\n",
                              "SYST:PERF?": [b"1000,280000000,100,60,50,100,20\n",
                                             b"2000,280000000,250,150,100,200,50\n"]} | changes
            return self.record(identity, b"0\n" if identity == carlosc else None, awg=True, settings_interval=0.25,
                               overrides=controls)

        baseline, commands = recording(openosc)
        candidate, _ = recording(carlosc)
        self.assertEqual(commands.count("SOUR:ARB:DATA?"), 2)
        self.assertEqual(commands.count("SOUR:ARB:SRAT?"), 5)
        self.assertEqual(candidate["awg_load"]["before"], {"starts": 1, "retunes": 0, "faults": 0})
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(baseline, candidate))
        self.assertIn("4 points at 10,000,000 requested S/s", output.getvalue())
        with self.assertRaisesRegex(ValueError, "scope settings changed.*generator_output"):
            recording(openosc, **{"OUTP?": [b"1\n", b"0\n"]})
        with self.assertRaisesRegex(ValueError, "AWG settings changed"):
            recording(openosc, **{"SOUR:ARB:SRAT?": [b"10000000\n", b"6250000\n"]})
        with self.assertRaisesRegex(ValueError, "started, retuned, or faulted"):
            recording(carlosc, **{"SYST:PERF:GEN:FAULT?": [b"0\n", b"1\n"]})
        with self.assertRaisesRegex(ValueError, "AWG rate, point count, or table changed"):
            recording(openosc, **{"SOUR:ARB:DATA?": [awg["SOUR:ARB:DATA?"], block(bytes(8))]})
        different, _ = recording(openosc, **{"SOUR:ARB:DATA?": block(bytes(8))})
        with self.assertRaisesRegex(ValueError, "match the AWG sample rate and table"):
            bench_scope.compare(different, candidate)

    def test_scope_recording_requires_live_scope_at_both_boundaries(self):
        identity = b"OpenOSC,ZT703S,0,v0.22.7\n"
        run, commands = self.record(identity)
        self.assertEqual(run["requested_seconds"], 1)
        first_mode, last_mode = (i for i, command in enumerate(commands) if command == "SYST:MODE?")
        snapshots = [i for i, command in enumerate(commands) if command == "SYST:PERF?"]
        self.assertLess(first_mode, snapshots[0])
        self.assertGreater(last_mode, snapshots[1])
        with self.assertRaisesRegex(ValueError, "open Scope"):
            self.record(identity, overrides={"SYST:MODE?": b"DMM\n"})
        with self.assertRaisesRegex(ValueError, "Scope was closed"):
            self.record(identity, frame=True, overrides={"SYST:MODE?": [b"SCOP\n", b"GEN\n"]})
        with self.assertRaisesRegex(ValueError, "acquisition stopped"):
            self.record(identity, overrides={"TRIG:STAT?": [b"RUN\n", b"STOP\n"]})

    def test_scope_recording_can_require_the_intended_core_clock(self):
        for identity, aa in ((b"OpenOSC,ZT703S,0,v0.22.7\n", None), (b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n")):
            with self.subTest(identity=identity):
                run, commands = self.record(identity, aa, core_mhz=200, overrides={"SYST:CLOC:MODE?": b"200\n"})
                self.assertEqual(run["after"]["core_hz"], 200_000_000)
                self.assertLess(commands.index("SYST:CLOC:MODE?"), commands.index("SYST:PERF?"))
                with self.assertRaisesRegex(ValueError, "instrument reports 64 MHz"):
                    self.record(identity, aa, core_mhz=200, overrides={"SYST:CLOC:MODE?": b"64\n"})
                with self.assertRaisesRegex(ValueError, "core clock disagrees"):
                    self.record(identity, aa, core_mhz=200, overrides={
                        "SYST:CLOC:MODE?": b"200\n", "SYST:PERF?": b"1000,64000000,100,60,50,100,20\n",
                    })

    def test_matched_clock_comparison_and_verified_streaming_path(self):
        baseline, _ = self.record(b"OpenOSC,ZT703S,0,v0.22.7\n")
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        counters = {
            "SYST:PERF:ADC?": [b"200000000,200,1,256,512,100,0,0,1\n",
                               b"200000000,200,1,256,512,150,0,0,1\n"],
            "SYST:PERF:BURS?": b"5,5120,300,400,5,4\n",
        }
        candidate, commands = self.record(identity, b"0\n", stream=True, overrides={
            **counters, "SYST:PERF:ADC?": counters["SYST:PERF:ADC?"][:],
        })
        self.assertEqual(commands.count("SYST:PERF:BURS?"), 2)
        self.assertEqual(candidate["stream_bursts"]["before"], candidate["stream_bursts"]["after"])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(baseline, candidate, core_mhz=200, with_stream=True))
        self.assertIn("Verified streaming acquisition: 50 completed DMA blocks, no new bursts", output.getvalue())
        unverified = {key: value for key, value in candidate.items() if key != "stream_bursts"}
        with self.assertRaisesRegex(ValueError, "requiring verified streaming"):
            bench_scope.compare(baseline, unverified, with_stream=True)
        candidate["after"]["core_hz"] = 64_000_000
        with self.assertRaisesRegex(ValueError, "candidate recording did not stay at the required 200 MHz"):
            bench_scope.compare(baseline, candidate, core_mhz=200)
        with self.assertRaisesRegex(ValueError, "requires CarlOSC"):
            self.record(b"OpenOSC,ZT703S,0,v0.22.7\n", stream=True)
        with self.assertRaisesRegex(ValueError, "no new bursts"):
            self.record(identity, b"0\n", stream=True, overrides=counters | {
                "SYST:PERF:BURS?": [b"5,5120,300,400,5,4\n", b"6,6144,300,400,5,5\n"],
            })
        with self.assertRaisesRegex(ValueError, "completed CarlOSC streaming DMA blocks"):
            self.record(identity, b"0\n", stream=True,
                        overrides=counters | {"SYST:PERF:ADC?": b"200000000,200,1,256,512,100,0,0,1\n"})

    def test_scope_comparison_requires_matching_duration_and_live_plots(self):
        baseline, _ = self.record(b"OpenOSC,ZT703S,0,v0.22.7\n")
        candidate, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n")
        candidate["after"]["projections"] += 12
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(baseline, candidate))
        self.assertIn("Candidate minus baseline: +0.000 captures/s, +12.000 waveform plots/s", output.getvalue())
        with self.assertRaisesRegex(ValueError, "same --seconds"):
            bench_scope.compare(baseline, dict(candidate, requested_seconds=2))
        for counter, description in (("captures", "captures"), ("projections", "waveform plots"),
                                     ("display_frames", "LCD updates")):
            stagnant = dict(candidate, after=dict(candidate["after"], **{counter: candidate["before"][counter]}))
            with self.subTest(counter=counter), contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertFalse(bench_scope.compare(baseline, stagnant))
                self.assertIn(f"FAIL: no {description}", output.getvalue())

    def test_scope_comparison_requires_clean_carlosc_adc_window(self):
        baseline, openosc_commands = self.record(b"OpenOSC,ZT703S,0,0.22.7\n")
        self.assertNotIn("SYST:PERF:ADC?", openosc_commands)
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        before = b"200000000,200,1,256,512,100,9,2,4\n"
        after = b"200000000,200,1,256,512,200,9,2,4\n"
        clean, commands = self.record(identity, b"0\n", overrides={"SYST:PERF:ADC?": [before, after]})
        adc_command, scope_command = "SYST:PERF:ADC?", "SYST:PERF?"
        self.assertEqual([cmd for cmd in commands if cmd in (adc_command, scope_command)],
                         [adc_command, scope_command, scope_command, adc_command])
        self.assertNotIn("diagnostics", clean)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(baseline, clean))
        self.assertIn("ADC DMA loss counters unavailable", output.getvalue())
        self.assertIn("DMA drops: 0, faults: 0", output.getvalue())
        for field in ("dropped_blocks", "dma_faults"):
            with self.subTest(field=field), contextlib.redirect_stdout(io.StringIO()) as output:
                snapshots = clean["adc"]
                lossy = dict(clean, adc=dict(snapshots, after=dict(snapshots["after"], **{field: snapshots["after"][field] + 1})))
                self.assertFalse(bench_scope.compare(baseline, lossy))
                self.assertIn("ADC DMA loss invalidates the scope comparison", output.getvalue())
                self.assertNotIn("Candidate minus baseline", output.getvalue())
        legacy = {key: value for key, value in clean.items() if key != "adc"}
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertFalse(bench_scope.compare(baseline, legacy))
        self.assertIn("record the CarlOSC run again", output.getvalue())
        for finish, pattern in ((after.replace(b",200,", b",201,", 1), "ADC plan changed"),
                                (after.replace(b",200,9,2,", b",99,9,2,"), "ADC counters reset")):
            with self.subTest(finish=finish), self.assertRaisesRegex(ValueError, pattern):
                self.record(identity, b"0\n", overrides={"SYST:PERF:ADC?": [before, finish]})

    def test_stall_history_separates_old_entries_and_reports_truncation(self):
        identity = b"OpenOSC,DS1052,0,v0.22.7\n"
        run, commands = self.record(identity, stalls=True, overrides={
            "SYST:STAL?": [b"2,1200,20:70:,100:1200:PF\n", b"3,1200,20:70:,100:1200:PF,800:55:S\n"],
        })
        before = commands.index("SYST:STAL?")
        self.assertEqual(commands[before:before + 4], ["SYST:STAL?", "SYST:PERF?", "SYST:PERF?", "SYST:STAL?"])
        self.assertEqual(run["stalls"], {"count": 1, "longest_since_boot_ms": 1200,
                                        "entries": [{"started_at_ms": 800, "duration_ms": 55, "causes": "S"}]})
        newer, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", stalls=True, overrides={
            "SYST:STAL?": [b"0,0\n", b"12,1450,700:1450:F\n"],
        })
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(run, newer))
        self.assertIn("Stalls in run: 12 (1 retained)", output.getvalue())
        self.assertIn("Auto capture gap, 1450 ms", output.getvalue())
        with self.assertRaisesRegex(ValueError, "reset during recording"):
            self.record(identity, stalls=True, overrides={"SYST:STAL?": [b"1,55,800:55:S\n", b"0,0\n"]})
        with self.assertRaisesRegex(ValueError, "invalid stall timing"):
            bench_scope.stall_snapshot(Instrument({"SYST:STAL?": b"1,50,800:55:\n"}, chunk=1024))

    def test_trigger_verification_checks_both_firmwares(self):
        controls = {"ACQ:MDEP?": b"128\n", "ACQ:SRAT?": b"20000\n", "ACQ:ROLL?": b"0\n",
                    "TRIG:POS?": b"50\n", "TRIG:SWE?": b"NORM\n", "TRIG:EDGE:SOUR?": b"CHAN1\n",
                    "TRIG:EDGE:SLOP?": b"POS\n", "TRIG:EDGE:LEV?": b"0\n"}
        square = bytes([100] * 63 + [170] * 65)
        flat = bytes([100] * 128)
        controls["WAV:FRAM?"] = block(waveform_frame(square, flat, origin=-63 / 20000))
        baseline, _ = self.record(b"OpenOSC,ZT703S,0,0.22.7\n", overrides=controls, verify_trigger=True)
        candidate, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True,
                                   overrides=controls, verify_trigger=True)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(baseline, candidate))
            candidate["frame"]["trigger"]["pass"] = False
            self.assertFalse(bench_scope.compare(baseline, candidate))
        self.assertIn("PASS: CHAN1 POS trigger", output.getvalue())
        self.assertIn("FAIL: CHAN1 POS trigger", output.getvalue())
        del candidate["frame"]["trigger"]
        with self.assertRaisesRegex(ValueError, "--verify-trigger for both"):
            bench_scope.compare(baseline, candidate)

    def test_usb_workload_comparison_requires_matching_streams(self):
        controls = {"ACQ:MDEP?": b"4\n", "ACQ:SRAT?": b"3225806.451613\n", "WAV:FRAM?": block(FRAME),
                    "*STB?": b"0\n"}
        with patch.object(bench_scope.time, "monotonic_ns", side_effect=[0, 500_000_000, 1_000_000_000]):
            run, commands = self.record(b"OpenOSC,ZT703S,0,0.22.7\n", overrides=controls, usb_waveforms="raw")
        self.assertEqual(commands[commands.index("*STB?"):][:7],
                         ["*STB?", "WAV:SNAP", "SYST:PERF?", "WAV:FRAM?", "SYST:PERF?", "WAV:SNAP", "*STB?"])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(run, run))
        self.assertIn("USB raw, 1 replies in 1.000 s", output.getvalue())
        self.assertIn("p95 500.000 ms", output.getvalue())
        with self.assertRaisesRegex(ValueError, "same --usb-waveforms mode and duration"):
            bench_scope.compare(run, dict(run, usb_waveforms={}))
        with self.assertRaisesRegex(ValueError, "same USB transport"):
            bench_scope.compare(run, dict(run, transport="cdc"))
        legacy = dict(run)
        del legacy["transport"]
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(bench_scope.compare(legacy, run))
        with patch.object(bench_scope.time, "monotonic_ns", side_effect=[0, 500_000_000, 1_000_000_000]):
            with self.assertRaisesRegex(ValueError, "SCPI error during"):
                self.record(b"OpenOSC,ZT703S,0,0.22.7\n", overrides=controls | {"*STB?": [b"0\n", b"4\n"]},
                            usb_waveforms="raw")

    def test_record_adds_window_samples_when_requested(self):
        rows = struct.pack("<9I", 2, 19, 80, 90, 150, 20, 180, 200, 280)
        run, commands = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", samples=True, overrides={
            "SYST:PERF:SCOP?": [b"1,10,10,60,60,70,70\n", b"2,20,20,80,80,100,100\n"],
            "SYST:PERF:ADC?": b"64000000,64,1,256,512,0,0,0,0\n",
            "SYST:PERF:ADC:YIEL?": b"0,0\n",
            "SYST:PERF:SCOP:HIST?": block(rows),
        })
        self.assertEqual(run["diagnostics"]["latency_samples"], [[2, 20, 20, 80, 100]])
        self.assertEqual(commands.count("SYST:PERF:SCOP:HIST?"), 1)

    def test_record_checks_aa_without_changing_it(self):
        run, commands = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"1\n")
        self.assertEqual(run["waveform_aa"], 1)
        reads = [i for i, command in enumerate(commands) if command == "DISP:WAV:AA?"]
        snapshots = [i for i, command in enumerate(commands) if command == "SYST:PERF?"]
        self.assertEqual(len(reads), 2)
        self.assertLess(reads[0], snapshots[0])
        self.assertGreater(reads[1], snapshots[1])
        self.assertTrue(all(command.endswith("?") for command in commands))
        with self.assertRaisesRegex(ValueError, "changed during recording"):
            self.record(b"CarlOSC,ZT703S,0,0.1.0\n", [b"0\n", b"1\n"])

    def test_explicit_off_on_comparison_and_openosc_compatibility(self):
        openosc, commands = self.record(b"OpenOSC,ZT703S,0,0.22.7\n")
        self.assertNotIn("DISP:WAV:AA?", commands)
        self.assertNotIn("waveform_aa", openosc)
        off, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n")
        on, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"1\n")
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            bench_scope.compare(openosc, off)
            bench_scope.compare(off, on, with_aa=True)
        self.assertIn("waveform AA off", output.getvalue())
        self.assertIn("waveform AA 4-bit", output.getvalue())
        with self.assertRaisesRegex(ValueError, "match waveform anti-aliasing"):
            bench_scope.compare(openosc, on)
        with self.assertRaisesRegex(ValueError, "off followed by one with it on"):
            bench_scope.compare(on, off, with_aa=True)

    def test_interleave_is_checked_on_both_firmwares(self):
        identity = b"OpenOSC,DS1052,0,0.22.7\n"
        responses = {"ACQ:INT?": b"AUTO\n", "ACQ:INT:STAT?": b"1,0\n"}
        active, commands = self.record(identity, overrides=responses)
        self.assertEqual(active["interleave"], {"mode": "AUTO", "active": 1, "blockers": 0, "gain_timing_match": 0})
        self.assertEqual(commands.count("ACQ:INT:STAT?"), 2)
        self.assertEqual(commands.count("ACQ:INT:MATC?"), 2)
        carlosc_identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        normal, commands = self.record(carlosc_identity, b"0\n")
        self.assertEqual(commands.count("ACQ:INT?"), 2)
        active_carlosc, _ = self.record(carlosc_identity, b"0\n", overrides=responses)
        normal_openosc, _ = self.record(identity)
        for first, second in ((active, normal), (normal, active), (normal_openosc, active_carlosc)):
            with self.assertRaisesRegex(ValueError, "match active ADC interleave"):
                bench_scope.compare(first, second)
        with self.assertRaisesRegex(ValueError, "both interleaved runs with --verify-frame"):
            bench_scope.compare(active, active_carlosc)
        del active["interleave"]
        with self.assertRaisesRegex(ValueError, "again to capture their interleave state"):
            bench_scope.compare(normal, active)
        with self.assertRaisesRegex(ValueError, "interleave state changed"):
            self.record(identity, overrides=responses | {"ACQ:INT:STAT?": [b"1,0\n", b"0,4\n"]})
        with self.assertRaisesRegex(ValueError, "inconsistent interleave status"):
            self.record(identity, overrides=responses | {"ACQ:INT:STAT?": b"1,4\n"})
        with self.assertRaisesRegex(ValueError, "interleave state changed"):
            self.record(identity, overrides=responses | {"ACQ:INT:MATC?": [b"0\n", b"1\n"]})

    def test_compares_two_verified_interleaved_captures(self):
        rate = 200_000_000
        settings = {"CHAN2:DISP?": b"0\n", "ACQ:INT?": b"1\n", "ACQ:INT:STAT?": b"1,0\n",
                    "ACQ:MDEP?": b"128\n", "ACQ:SRAT?": f"{rate}\n".encode("ascii"),
                    "WAV:FRAM?": block(waveform_frame(bytes([128] * 128), rate=rate))}
        base, _ = self.record(b"OpenOSC,DS1052,0,0.22.7\n", frame=True, overrides=settings)
        carl, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True, overrides=settings | {
            "WAV:INT?": b"9,1\n", "WAV:INT:OFFS?": b"9,0,1,-3\n",
        })
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(base, carl))
        self.assertIn("CH1 interleaved, gain/timing match off", output.getvalue())
        self.assertIn("ADC offset correction -3 codes", output.getvalue())
        base["before"]["core_hz"] = 280_000_000
        with self.assertRaisesRegex(ValueError, "match the core clock"):
            bench_scope.compare(base, carl)
        base["before"]["core_hz"] = 200_000_000
        base["interleave"]["gain_timing_match"] = 1
        with self.assertRaisesRegex(ValueError, "match interleave gain and timing correction"):
            bench_scope.compare(base, carl)
        base["interleave"]["gain_timing_match"] = 0
        base["frame"]["sample_interval_s"] *= 2
        with self.assertRaisesRegex(ValueError, "only CHAN1 at the recorded rate and depth"):
            bench_scope.compare(base, carl)
        base["frame"]["sample_interval_s"] /= 2
        carl["frame"]["interleave"]["gain_ppm"] = 1050000
        with self.assertRaisesRegex(ValueError, "match the gain correction"):
            bench_scope.compare(base, carl)
        carl["interleave"]["gain_timing_match"] = 1
        bench_scope.validate_interleaved_comparison([carl, carl])
        other = carl | {"frame": carl["frame"] | {"interleave": carl["frame"]["interleave"] | {"skew_ps": 350}}}
        with self.assertRaisesRegex(ValueError, "match the timing correction"):
            bench_scope.validate_interleaved_comparison([carl, other])

    def test_interleave_recording_checks_scalar_settings_and_pinned_capture(self):
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        rate = 200_000_000
        responses = {"CHAN2:DISP?": b"0\n", "ACQ:INT?": b"1\n", "ACQ:INT:STAT?": b"1,0\n",
                     "ACQ:INT:MATC?": b"1\n", "ACQ:INT:GAIN?": b"1050000\n", "ACQ:INT:SKEW?": b"-350\n",
                     "ACQ:MDEP?": b"128\n", "ACQ:SRAT?": f"{rate}\n".encode(),
                     "WAV:FRAM?": block(waveform_frame(bytes([128] * 128), rate=rate)),
                     "WAV:INT?": b"9,1\n", "WAV:INT:OFFS?": b"9,0,1,-3\n",
                     "WAV:INT:GAIN?": b"9,1050000\n", "WAV:INT:SKEW?": b"9,-350\n"}
        run, commands = self.record(identity, b"0\n", frame=True, overrides=responses, settings_interval=0.25)
        self.assertEqual((run["interleave"]["gain_ppm"], run["interleave"]["skew_ps"]), (1050000, -350))
        self.assertEqual(commands.count("ACQ:INT:SKEW?"), 5)
        with self.assertRaisesRegex(ValueError, "gain or skew changed during recording"):
            self.record(identity, b"0\n", overrides=responses | {"ACQ:INT:GAIN?": [b"1050000\n", b"1060000\n"]})
        with self.assertRaisesRegex(ValueError, "gain or skew changed at 0.250 s"):
            self.record(identity, b"0\n", settings_interval=0.25,
                        overrides=responses | {"ACQ:INT:SKEW?": [b"-350\n", b"-400\n", b"-350\n"]})
        with self.assertRaisesRegex(ValueError, "waveform does not match the recorded interleave gain or skew"):
            self.record(identity, b"0\n", frame=True, overrides=responses | {"WAV:INT:SKEW?": b"9,-400\n"})

    def test_interleave_correction_must_belong_to_the_verified_capture(self):
        replies = {"WAV:INT?": b"9,1\n", "WAV:INT:OFFS?": b"9,0,1,-5\n", "WAV:INT:GAIN?": b"9,1100000\n",
                   "WAV:INT:SKEW?": b"9,-1000\n"}
        self.assertEqual(bench_scope.frame_interleave(Instrument(replies, chunk=1024), 9, 1),
                         {"active": 1, "high_adc_first": 0, "offset_calibrated": 1, "offset_codes": -5,
                          "gain_ppm": 1100000, "skew_ps": -1000})
        with self.assertRaisesRegex(ValueError, "recorded interleave state"):
            bench_scope.frame_interleave(Instrument(replies, chunk=1024), 9, 0)
        with self.assertRaisesRegex(ValueError, "pinned waveform"):
            bench_scope.frame_interleave(Instrument(replies | {"WAV:INT:OFFS?": b"10,0,1,-5\n"}, chunk=1024), 9, 1)
        with self.assertRaisesRegex(ValueError, "invalid offset"):
            bench_scope.frame_interleave(Instrument(replies | {"WAV:INT:OFFS?": b"9,0,0,-5\n"}, chunk=1024), 9, 1)

    def test_fir_benchmark_pins_signature_and_isolates_off_on_comparison(self):
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        base_responses = {"CHAN2:DISP?": b"0\n", "ACQ:INT?": b"1\n", "ACQ:INT:STAT?": b"1,0\n",
                          "ACQ:MDEP?": b"128\n", "ACQ:SRAT?": b"200000000\n",
                          "WAV:FRAM?": block(waveform_frame(bytes([128] * 128), rate=200000000)),
                          "WAV:INT?": b"9,1\n", "WAV:INT:OFFS?": b"9,0,1,-3\n"}

        def controls(signature):
            return base_responses | {"ACQ:INT:MATC?": f"{int(bool(signature))}\n".encode(),
                                     "ACQ:INT:FIR?": f"{signature}\n".encode(),
                                     "WAV:INT:FIR?": f"9,{signature}\n".encode()}

        old, _ = self.record(identity, b"0\n", overrides=controls(0), fir_signature=0, settings_interval=0.25)
        new, commands = self.record(identity, b"0\n", overrides=controls(123), fir_signature=123, settings_interval=0.25)
        self.assertEqual(commands.count("ACQ:INT:FIR?"), 5)
        self.assertEqual(commands.count("WAV:INT:FIR?"), 1)
        self.assertEqual(new["interleave"]["fir_signature"], 123)
        self.assertEqual(new["frame"]["interleave"]["fir_signature"], 123)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(new, new))
            self.assertTrue(bench_scope.compare(old, new, with_fir=True))
        self.assertIn("Broadband FIR signature 123", output.getvalue())
        with self.assertRaisesRegex(ValueError, "requires FIR off in the baseline"):
            bench_scope.compare(new, old, with_fir=True)
        same_version, _ = self.record(identity, b"0\n", overrides=controls(124), fir_signature=124, settings_interval=0.25)
        with self.assertRaisesRegex(ValueError, "match the recorded FIR signatures"):
            bench_scope.compare(new, same_version)
        with self.assertRaisesRegex(ValueError, "pinned waveform does not match"):
            self.record(identity, b"0\n", fir_signature=123, overrides=controls(123) | {"WAV:INT:FIR?": b"10,123\n"})
        with self.assertRaisesRegex(ValueError, "pinned waveform does not match"):
            self.record(identity, b"0\n", fir_signature=123, overrides=controls(123) | {"WAV:INT:FIR?": b"9,124\n"})
        with self.assertRaisesRegex(ValueError, "FIR signature changed"):
            self.record(identity, b"0\n", fir_signature=123, settings_interval=0.25,
                        overrides=controls(123) | {"ACQ:INT:FIR?": [b"123\n", b"124\n"]})
        with self.assertRaisesRegex(ValueError, "ADC interleave state changed"):
            self.record(identity, b"0\n", fir_signature=123, overrides=controls(123) | {"ACQ:INT:FIR?": [b"123\n", b"124\n"]})
        new["frame"]["interleave"]["offset_codes"] = 4
        with self.assertRaisesRegex(ValueError, "match the ADC offset"):
            bench_scope.compare(old, new, with_fir=True)

    def test_interleave_checks_resolve_both_phases_and_apply_dc_and_timing_limits(self):
        def instrument(low_adc=128, frames=None, fir=None, gain=1000000):
            responses = {command: b"0\n" if numeric else b"DC\n"
                         for command, numeric in bench_scope.SCOPE_SETTINGS.values()}
            first = bytes((127, low_adc, 129, low_adc)) * 32
            second = bytes((low_adc, 127, low_adc, 129)) * 32
            if frames is not None:
                first, second = frames
            responses.update({
                "*IDN?": b"CarlOSC,ZT703S,0,0.1.0\n", "SYST:MODE?": b"SCOP\n", "TRIG:STAT?": b"RUN\n",
                "TRIG:MODE?": b"EDGE\n", "TIM:SCAL?": b"2.5e-8\n", "CHAN1:DISP?": b"1\n", "CHAN1:SCAL?": b"1\n",
                "CHAN1:PROB?": b"1\n", "ACQ:SRAT?": b"200000000\n", "ACQ:MDEP?": b"128\n",
                "ACQ:INT?": b"1\n", "ACQ:INT:STAT?": b"1,0\n", "ACQ:INT:MATC?": b"0\n", "ACQ:INT:OFFS?": b"-5\n",
                "ACQ:INT:GAIN?": b"1000000\n", "WAV:INT:GAIN?": [b"9,1000000\n", b"10,1000000\n"],
                "ACQ:INT:SKEW?": b"0\n", "WAV:INT:SKEW?": [b"9,0\n", b"10,0\n"],
                "WAV:FRAM?": [block(waveform_frame(first, rate=200000000)),
                              block(b"10" + waveform_frame(second, rate=200000000)[1:])],
                "WAV:INT?": [b"9,1\n", b"10,1\n"], "WAV:INT:OFFS?": [b"9,1,1,-5\n", b"10,0,1,-5\n"],
                "WAV:SCAL?": [b"9,1000,1000\n", b"10,1000,1000\n"], "WAV:PROB?": [b"9,1,1\n", b"10,1,1\n"],
            })
            if gain != 1000000:
                responses["ACQ:INT:MATC?"] = b"1\n"
                responses["ACQ:INT:GAIN?"] = f"{gain}\n".encode()
                responses["WAV:INT:GAIN?"] = [f"9,{gain}\n".encode(), f"10,{gain}\n".encode()]
            if fir is not None:
                responses["ACQ:INT:MATC?"] = b"1\n"
                responses["ACQ:INT:FIR?"] = f"{fir}\n".encode()
                responses["WAV:INT:FIR?"] = [f"9,{fir}\n".encode(), f"10,{fir}\n".encode()]
            return Instrument(responses, chunk=1024)

        aligned = instrument(128)
        result = bench_scope.verify_interleave_dc(aligned, 2, 0, 0.025, 1)
        self.assertTrue(result["pass"])
        self.assertEqual(result["low_adc_zero_q8"], 0)
        self.assertEqual([row["high_adc_first"] for row in result["captures"]], [1, 0])
        for row in result["captures"]:
            self.assertEqual(row["high_adc"]["rms_noise_codes"], 1)
            self.assertEqual(row["low_adc"]["rms_noise_codes"], 0)
        self.assertTrue(all(command.endswith("?") or command == "WAV:SNAP" for command in aligned.commands))
        imbalanced = bench_scope.verify_interleave_dc(instrument(130), 2, 0, 0.025, 1)
        self.assertFalse(imbalanced["pass"])
        self.assertTrue(all(row["low_adc"]["pass"] and row["low_minus_high_codes"] == 2 for row in imbalanced["captures"]))
        clipped = bench_scope.verify_interleave_dc(instrument(255), 2, 0, 2, 256)
        self.assertFalse(clipped["pass"])
        self.assertTrue(all(row["low_adc"]["rail_samples"] == 64 for row in clipped["captures"]))

        tone = 18_125_000

        def timing_capture(high_first, skew_ns, low_amplitude=41):
            data = []
            for index in range(128):
                high = (index % 2 == 0) == high_first
                time_s = index / 200000000 + (0 if high else skew_ns * 1e-9)
                code = (133 if high else 122) + (39 if high else low_amplitude) * math.cos(math.tau * tone * time_s + 2.9)
                data.append(round(code))
            return bytes(data)

        for skew_ns, limit, expected in ((0.5, 0.75, True), (-1.5, 0.75, False)):
            frames = [timing_capture(phase, skew_ns) for phase in (True, False)]
            result = bench_scope.verify_interleave_timing(instrument(frames=frames), 2, tone, limit, 6)
            self.assertEqual(result["pass"], expected)
            self.assertAlmostEqual(result["suggested_high_adc_gain_ppm"], 1000000 * 41 / 39, delta=5000)
            if abs(skew_ns) <= 1.25:
                self.assertAlmostEqual(result["suggested_high_adc_skew_ps"], skew_ns * 1000, delta=80)
            else:
                self.assertNotIn("suggested_high_adc_skew_ps", result)
            for capture in result["captures"]:
                sine = capture["sine"]
                self.assertTrue(sine["fit_valid"])
                self.assertAlmostEqual(sine["skew_ns"], skew_ns, delta=0.08)
                self.assertAlmostEqual(sine["high_to_low_ns"], 5 + skew_ns, delta=0.08)
                self.assertAlmostEqual(sine["low_minus_high_gain_pct"], 100 * (41 / 39 - 1), delta=0.5)
        flat = bench_scope.verify_interleave_timing(instrument(), 2, tone, 1, 5)
        self.assertFalse(flat["pass"])
        self.assertFalse(flat["captures"][0]["sine"]["fit_valid"])
        with self.assertRaisesRegex(ValueError, "eight cycles"):
            bench_scope.verify_interleave_timing(instrument(), 2, 1_000_000, 1, 5)
        filtered = instrument(frames=[timing_capture(phase, 0.1, 39) for phase in (True, False)], fir=123)
        report = bench_scope.verify_interleave_timing(filtered, 2, tone, 0.25, 5, fir_signature=123)
        self.assertTrue(report["pass"])
        self.assertNotIn("suggested_high_adc_gain_ppm", report)
        self.assertNotIn("suggested_high_adc_skew_ps", report)
        self.assertTrue(all(row["fir_signature"] == 123 for row in report["captures"]))
        gain_only = instrument(frames=[timing_capture(phase, 0.5) for phase in (True, False)], gain=1050000)
        report = bench_scope.verify_interleave_timing(gain_only, 2, tone, 0.75, 6)
        self.assertTrue(report["pass"])
        self.assertNotIn("suggested_high_adc_gain_ppm", report)
        self.assertAlmostEqual(report["suggested_high_adc_skew_ps"], 500, delta=80)

    def test_dc_reference_tolerance_and_clipping(self):
        openosc, _ = self.record(b"OpenOSC,ZT703S,0,0.22.7\n")
        carlosc, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n")
        for run in (openosc, carlosc):
            run["settings"].update(samples_per_channel="4", sample_rate_hz="3225806.451613")
            run["frame"] = bench_scope.frame_summary(FRAME, run["settings"])
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertTrue(bench_scope.compare(openosc, carlosc, references=[("CHAN2", -0.600)], tolerance=0.010))
            self.assertFalse(bench_scope.compare(openosc, carlosc, references=[("CHAN2", -0.600)], tolerance=0.001))
            self.assertFalse(bench_scope.compare(openosc, carlosc, references=[("CHAN1", -0.3125)], tolerance=0.001))
        self.assertIn("PASS: mean -0.605 V", output.getvalue())
        self.assertIn("(clipped)", output.getvalue())
        with self.assertRaisesRegex(ValueError, "positive, finite"):
            bench_scope.compare(openosc, carlosc, references=[("CHAN2", -0.600)])
        carlosc["settings"]["ch2_coupling"] = openosc["settings"]["ch2_coupling"] = "AC"
        with self.assertRaisesRegex(ValueError, "select DC coupling"):
            bench_scope.compare(openosc, carlosc, references=[("CHAN2", -0.600)], tolerance=0.01)

    def test_frequency_reference_tolerance_clipping_and_missing_estimate(self):
        openosc, _ = self.record(b"OpenOSC,ZT703S,0,0.22.7\n")
        carlosc, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n")
        square = bytes([65] * 10 + [180] * 10) * 12
        clipped = bytes([0] * 10 + [180] * 10) * 12
        flat = bytes([128] * len(square))
        for run, second in ((openosc, clipped), (carlosc, square)):
            run["settings"].update(samples_per_channel=str(len(square)), sample_rate_hz="20000")
            run["frame"] = bench_scope.frame_summary(waveform_frame(square, second), run["settings"])
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertTrue(bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1001)],
                                                frequency_tolerance=2))
            self.assertFalse(bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1001)],
                                                 frequency_tolerance=0.5))
            self.assertFalse(bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN2", 1000)],
                                                 frequency_tolerance=1))
            carlosc["frame"] = bench_scope.frame_summary(waveform_frame(flat, square), carlosc["settings"])
            self.assertFalse(bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1000)],
                                                 frequency_tolerance=1))
        self.assertIn("PASS: raw edge frequency (11 periods) 1000 Hz", output.getvalue())
        self.assertIn("(clipped)", output.getvalue())
        self.assertIn("FAIL: raw edge frequency (0 periods) unavailable", output.getvalue())
        with self.assertRaisesRegex(ValueError, "positive, finite"):
            bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1000)])
        del carlosc["frame"]["channels"]["CHAN1"]["edge_frequency_hz"]
        with self.assertRaisesRegex(ValueError, "record both runs again"):
            bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1000)], frequency_tolerance=1)

        carlosc["frame"] = bench_scope.frame_summary(waveform_frame(square, square), carlosc["settings"])
        carlosc["frame"]["firmware_frequencies"] = {"CHAN1": {"frequency_hz": 1000.0, "source": "EDGE", "clipped": False}}
        with self.assertRaisesRegex(ValueError, "use --verify-frequency for both"):
            bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1000)], frequency_tolerance=1)
        openosc["frame"]["firmware_frequencies"] = {"CHAN1": {"frequency_hz": 1000.0, "source": "CNT", "clipped": False}}
        with contextlib.redirect_stdout(output):
            self.assertFalse(bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1000)],
                                                 frequency_tolerance=1))
            openosc["frame"]["firmware_frequencies"]["CHAN1"]["source"] = "SPEC"
            self.assertTrue(bench_scope.compare(openosc, carlosc, frequency_references=[("CHAN1", 1000)],
                                                frequency_tolerance=1))
        self.assertIn("FAIL: firmware frequency (CNT)", output.getvalue())
        self.assertIn("PASS: firmware frequency (SPEC)", output.getvalue())

    def test_cross_firmware_compare_requires_centered_enabled_channels(self):
        offsets = {"CHAN2:OFFS?": b"-0.5\n"}
        openosc, _ = self.record(b"OpenOSC,DS1052,0,v0.22.7\n", overrides=offsets)
        carlosc, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", overrides=offsets)
        with self.assertRaisesRegex(ValueError, "center CHAN2"):
            bench_scope.compare(openosc, carlosc)
        centered, _ = self.record(b"OpenOSC,DS1052,0,v0.22.7\n")
        digital, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", overrides={"CHAN2:OFFS:DIG?": b"-0.5\n"})
        with self.assertRaisesRegex(ValueError, "center CHAN2"):
            bench_scope.compare(centered, digital)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(bench_scope.compare(carlosc, carlosc))
            for run in (openosc, carlosc):
                run["settings"]["ch2_enabled"] = "0"
            self.assertTrue(bench_scope.compare(openosc, carlosc))

    def test_frame_records_carlosc_scale_source(self):
        baseline, commands = self.record(b"OpenOSC,ZT703S,0,0.22.7\n", frame=True)
        self.assertNotIn("SYST:CAL:SCOP?", commands)
        candidate, commands = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True)
        self.assertIn("SYST:CAL:SCOP?", commands)
        self.assertEqual(candidate["frame"]["scale_source"], "NOMINAL")
        self.assertEqual(candidate["frame"]["factory_calibration"]["valid"], 0)
        self.assertEqual(candidate["frame"]["hardware_zero"], 0)
        self.assertEqual(candidate["frame"]["user_gain"], 0)
        self.assertEqual(candidate["frame"]["analog_positions"], {"CHAN1": 80, "CHAN2": 80})
        self.assertEqual(candidate["frame"]["analog_ranges_mv"], {"CHAN1": 1000, "CHAN2": 1000})
        self.assertEqual(candidate["frame"]["probe_ratios"], {"CHAN1": 1, "CHAN2": 1})
        position = commands.index("WAV:POS?")
        self.assertEqual(commands[position - 2:position + 5],
                         ["WAV:FRAM?", "WAV:INT?", "WAV:POS?", "WAV:SCAL?", "WAV:PROB?", "WAV:COUP?", "WAV:SNAP"])
        self.assertEqual(candidate["frame"]["coupling"], {"CHAN1": "DC", "CHAN2": "DC"})
        with self.assertRaisesRegex(ValueError, "different waveform"):
            self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True, overrides={"WAV:POS?": b"8,80,80\n"})
        with self.assertRaisesRegex(ValueError, "captured ratio"):
            self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True, overrides={"WAV:PROB?": b"9,10,1\n"})
        with self.assertRaisesRegex(ValueError, "CHAN1 captured analog range"):
            self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True, overrides={"WAV:SCAL?": b"9,500,1000\n"})
        with self.assertRaisesRegex(ValueError, "CHAN2 captured analog position"):
            self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True, overrides={"WAV:POS?": b"9,80,81\n"})
        for reply, error in ((b"8,0,0\n", "different waveform"), (b"9,0,2\n", "0 for DC or 1 for AC"),
                             (b"9,0,1\n", "CHAN2 captured coupling")):
            with self.subTest(reply=reply), self.assertRaisesRegex(ValueError, error):
                self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True, overrides={"WAV:COUP?": reply})
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            bench_scope.compare(baseline, candidate)
        self.assertIn("voltage scale nominal", output.getvalue())

    def test_frame_matches_noncenter_analog_positions_in_probe_tip_units(self):
        run, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", frame=True, overrides={
            "CHAN1:SCAL?": b"10\n", "CHAN1:PROB?": b"10\n", "CHAN1:OFFS?": b"0.5\n",
            "CHAN2:OFFS?": b"-0.1\n", "WAV:POS?": b"9,79,82\n", "WAV:PROB?": b"9,10,1\n",
            "CHAN2:COUP?": b"AC\n", "WAV:COUP?": b"9,0,1\n",
        })
        self.assertEqual(run["frame"]["analog_ranges_mv"]["CHAN1"], 1000)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(bench_scope.compare(run, run))
        older = dict(run, frame=dict(run["frame"], analog_positions={"CHAN1": 80, "CHAN2": 82}))
        with self.assertRaisesRegex(ValueError, "CHAN1 captured analog position"):
            bench_scope.compare(run, older)
        older = dict(run, frame=dict(run["frame"], probe_ratios={"CHAN1": 1, "CHAN2": 1}))
        with self.assertRaisesRegex(ValueError, "CHAN1 captured probe ratio"):
            bench_scope.compare(run, older)
        older = dict(run, frame=dict(run["frame"], coupling={"CHAN1": "DC", "CHAN2": "DC"}))
        with self.assertRaisesRegex(ValueError, "CHAN2 captured coupling"):
            bench_scope.compare(run, older)

    def test_qualified_workload_requires_matching_band_and_timing(self):
        fields = {"TRIG:WHEN?": b"LESS\n", "TRIG:TIME:LOW?": b"0.000001\n",
                  "TRIG:TIME:UPP?": b"0.00001\n", "TRIG:LEV:LOW?": b"-0.1\n", "TRIG:LEV:HIGH?": b"0.1\n"}
        baseline, commands = self.record(b"OpenOSC,ZT703S,0,0.22.7\n", trigger="SLOP", overrides=fields)
        candidate, _ = self.record(b"CarlOSC,ZT703S,0,0.1.0\n", b"0\n", trigger="SLOP", overrides=fields)
        self.assertNotIn("TRIG:EDGE:LEV?", commands)
        self.assertEqual(candidate["settings"]["trigger_condition"], "LESS")
        self.assertEqual(candidate["settings"]["trigger_max_s"], "0.00001")
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(bench_scope.compare(baseline, candidate))
        candidate["settings"]["trigger_high_v"] = "0.2"
        candidate["settings"]["trigger_max_s"] = "0.00002"
        with self.assertRaisesRegex(ValueError, "trigger_high_v.*trigger_max_s"):
            bench_scope.compare(baseline, candidate)

    def test_burst_requires_completions_without_streaming(self):
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        run, commands = self.record(identity, b"0\n", burst=True)
        self.assertEqual(commands.count("SYST:PERF:BURS?"), 2)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertTrue(bench_scope.compare(run, run))
        self.assertIn("Burst completions: 60", output.getvalue())
        self.assertIn("61440 sample pairs", output.getvalue())
        with self.assertRaisesRegex(ValueError, "active CarlOSC burst plan"):
            self.record(identity, b"0\n", burst=True, overrides={"ACQ:SRAT?": b"25000000\n"})
        with self.assertRaisesRegex(ValueError, "continuous burst acquisition"):
            self.record(identity, b"0\n", burst=True, overrides={"SYST:PERF:ADC?": [
                b"200000000,2,1,1024,512,0,0,0,0\n", b"200000000,2,1,1024,512,1,0,0,0\n"]})

        controls = {"CHAN2:DISP?": b"0\n", "ACQ:INT?": b"1\n", "ACQ:INT:STAT?": b"1,0\n",
                    "ACQ:SRAT?": b"200000000\n", "SYST:PERF:ADC?": b"200000000,1,1,1024,512,0,0,0,0\n",
                    "WAV:FRAM?": block(waveform_frame(bytes([128] * 512), rate=200000000)),
                    "WAV:INT?": b"9,1\n", "WAV:INT:OFFS?": b"9,1,0,0\n"}
        interleaved, _ = self.record(identity, b"0\n", burst=True, frame=True, overrides=controls)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(interleaved, interleaved))
        self.assertIn("61440 CH1 samples", output.getvalue())

    def test_burst_overlap_ab_checks_fills_display_history_and_dma_faults(self):
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        controls = {"TRIG:SWE?": b"AUTO\n"}
        for enabled in (0, 1):
            history = struct.pack("<I", 50) + b"".join(
                struct.pack("<4I", ((i - 35) * (1 + enabled)) & 0xffffffff, 80, 90, 150 - enabled * 20)
                for i in range(1, 51))
            controls["SYST:PERF:SCOP:HIST?"] = block(history)
            state = f"{enabled}\n".encode("ascii")
            controls["ACQ:BURS:OVER?"] = state
            controls["SYST:PERF:BURS:OVER?"] = [b"8\n", b"58\n" if enabled else b"8\n"]
            run, commands = self.record(identity, b"0\n", overlap=True, overrides=controls)
            self.assertEqual(commands.count("ACQ:BURS:OVER?"), 2)
            self.assertEqual(len(run["diagnostics"]["latency_samples"]), 30)
            if enabled:
                on = run
            else:
                off = run
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(off, on, with_burst_overlap=True))
            recorded = on["diagnostics"]["latency_samples"].pop(0)
            with self.assertRaisesRegex(ValueError, "requires every timed display sample"):
                bench_scope.compare(off, on, with_burst_overlap=True)
            on["diagnostics"]["latency_samples"].insert(0, recorded)
            row = on["diagnostics"]["latency_samples"][1]
            sequence = row[1]
            for invalid in (recorded[1], (recorded[1] - 1) & 0xffffffff):
                row[1] = invalid
                with self.assertRaisesRegex(ValueError, "sequences did not advance"):
                    bench_scope.compare(off, on, with_burst_overlap=True)
            row[1] = sequence
            on["diagnostics"]["after"]["adc"]["dma_faults"] += 1
            self.assertFalse(bench_scope.compare(off, on, with_burst_overlap=True))
        self.assertIn("armed fills 0/50", output.getvalue())
        self.assertIn("-20 µs capture-to-latch p95", output.getvalue())
        self.assertIn("Off: 30/30 (100.0%), 0 skipped", output.getvalue())
        self.assertIn("On: 30/59 (50.8%), 29 skipped", output.getvalue())
        with self.assertRaisesRegex(ValueError, "off for the baseline and on for the candidate"):
            bench_scope.compare(on, off, with_burst_overlap=True)
        controls["SYST:PERF:BURS:OVER?"] = [b"8\n", b"8\n"]
        with self.assertRaisesRegex(ValueError, "counters do not match the requested mode"):
            self.record(identity, b"0\n", overlap=True, overrides=controls)
        with self.assertRaisesRegex(ValueError, "needs Auto or Normal"):
            self.record(identity, b"0\n", overlap=True, overrides={"TRIG:SWE?": b"SING\n"})

    def test_burst_overlap_restores_previous_mode_on_recording_error(self):
        device = Instrument({"ACQ:BURS:OVER?": [b"1\n", b"0\n", b"1\n"]}, chunk=1024)
        with self.assertRaisesRegex(ValueError, "recording failed"):
            with bench_scope.temporary_burst_switch(device, "ACQ:BURS:OVER", 0):
                raise ValueError("recording failed")
        self.assertEqual(device.commands, ["ACQ:BURS:OVER?", "ACQ:BURS:OVER 0", "ACQ:BURS:OVER?",
                                           "ACQ:BURS:OVER 1", "ACQ:BURS:OVER?"])

    def test_adc_repair_ab_records_counters_and_rejects_incomparable_runs(self):
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        controls = {"TRIG:SWE?": b"AUTO\n", "ACQ:SRAT?": b"140000000\n", "ACQ:BURS:OVER?": b"1\n",
                    "SYST:PERF:ADC?": b"280000000,2,1,1024,512,0,0,0,0\n"}
        runs = []
        for enabled in (0, 1):
            history = struct.pack("<I", 50) + b"".join(
                struct.pack("<4I", i, 80, 90, 150 + enabled * 10) for i in range(1, 51))
            controls["SYST:PERF:SCOP:HIST?"] = block(history)
            controls["SYST:PERF?"] = [b"1000,280000000,100,60,50,100,20\n", b"2000,280000000,250,150,100,200,50\n"]
            controls["ACQ:BURS:REP?"] = f"{enabled}\n".encode("ascii")
            controls["SYST:PERF:BURS:REP?"] = [b"2,70,100\n", b"7,80,100\n" if enabled else b"2,0,100\n"]
            run, commands = self.record(identity, b"0\n", adc_repair=enabled, overrides=controls)
            self.assertEqual(commands.count("ACQ:BURS:REP?"), 2)
            runs.append(run)
        off, on = runs
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertTrue(bench_scope.compare(off, on, with_adc_repair=True))
            on["diagnostics"]["latency_samples"].pop()
            with self.assertRaisesRegex(ValueError, "every timed display sample"):
                bench_scope.compare(off, on, with_adc_repair=True)
        self.assertIn("corrected codes 0/5", output.getvalue())
        self.assertIn("repair cycles off/on 0/80", output.getvalue())
        self.assertIn("+10 µs capture-to-latch p95", output.getvalue())
        with self.assertRaisesRegex(ValueError, "off for the baseline and on for the candidate"):
            bench_scope.compare(on, off, with_adc_repair=True)
        on["adc_repair"]["overlap_enabled"] = 0
        with self.assertRaisesRegex(ValueError, "match burst overlap"):
            bench_scope.compare(off, on, with_adc_repair=True)

    def test_adc_repair_restores_prior_setting_on_error(self):
        device = Instrument({"ACQ:BURS:REP?": [b"1\n", b"0\n", b"1\n"]})
        with self.assertRaisesRegex(ValueError, "recording failed"):
            with bench_scope.temporary_burst_switch(device, "ACQ:BURS:REP", 0):
                raise ValueError("recording failed")
        self.assertEqual(device.commands, ["ACQ:BURS:REP?", "ACQ:BURS:REP 0", "ACQ:BURS:REP?",
                                           "ACQ:BURS:REP 1", "ACQ:BURS:REP?"])

    def test_interleaved_burst_overlap_checks_depth_and_corrections(self):
        identity = b"CarlOSC,ZT703S,0,0.1.0\n"
        history = struct.pack("<I", 50) + b"".join(struct.pack("<4I", i, 80, 90, 150) for i in range(1, 51))
        controls = {"TRIG:SWE?": b"NORM\n", "ACQ:MDEP?": b"32768\n", "ACQ:SRAT?": b"200000000\n",
                    "ACQ:INT?": b"1\n", "ACQ:INT:STAT?": b"1,0\n", "CHAN2:DISP?": b"0\n",
                    "SYST:PERF:ADC?": b"200000000,1,1,65536,32768,0,0,0,0\n",
                    "SYST:PERF:SCOP:HIST?": block(history),
                    "WAV:FRAM?": block(waveform_frame(bytes([128] * 32768), rate=200000000)),
                    "WAV:INT?": b"9,1\n", "WAV:INT:OFFS?": b"9,1,1,-2\n"}
        runs = []
        for enabled in (0, 1):
            controls["SYST:PERF:BURS?"] = [b"40,2621440,300,400,5,39\n", b"100,6553600,200,500,10,95\n"]
            controls["ACQ:BURS:OVER?"] = f"{enabled}\n".encode("ascii")
            controls["SYST:PERF:BURS:OVER?"] = [b"8\n", b"58\n" if enabled else b"8\n"]
            run, _ = self.record(identity, b"0\n", frame=True, overlap=True, overrides=controls)
            runs.append(run)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(bench_scope.compare(*runs, with_burst_overlap=True))
        runs[1]["frame"]["interleave"]["offset_codes"] = 1
        with self.assertRaisesRegex(ValueError, "match interleave offset and skew"):
            bench_scope.compare(*runs, with_burst_overlap=True)
        controls["ACQ:MDEP?"] = b"65536\n"
        with self.assertRaisesRegex(ValueError, "at most 32,768"):
            self.record(identity, b"0\n", overlap=True, overrides=controls)

    def grounded_runs(self):
        runs = []
        for mv in bench_scope.VOLTAGE_RANGES_MV:
            settings = {"trigger_mode": "EDGE", "generator_output": "0", "trigger_sweep": "AUTO",
                        "samples_per_channel": "128"}
            channels = {}
            for ch, mean in ((1, 4.5), (2, -2.25)):
                prefix = f"ch{ch}"
                settings.update({f"{prefix}_enabled": "1", f"{prefix}_coupling": "DC", f"{prefix}_probe": "1",
                                 f"{prefix}_offset_v": "0", f"{prefix}_volts_per_div": str(mv / 1000)})
                channels[f"CHAN{ch}"] = {"mean_code": mean, "minimum_code": int(mean - 1), "maximum_code": int(mean + 1),
                                         "variance_codes2": 0.5, "rail_samples": 0}
            runs.append((f"{mv}.json", {
                "instrument": "CarlOSC,ZT703S,0,0.1.0", "settings": settings,
                "frame": {"samples_per_channel": 128, "scale_source": "FACTORY", "hardware_zero": 0,
                          "factory_calibration": {"valid": 1, "crc16": 15795, "ch1_scale": 1, "ch2_scale": 1},
                          "channels": channels},
            }))
        return runs

    def gain_runs(self):
        _, ground = self.grounded_runs()[6]
        ground["settings"].update(samples_per_channel="32768", ch1_probe="10", ch1_volts_per_div="10")
        ground["frame"].update(user_gain=0, sequence=1, samples_per_channel=32768,
                               analog_positions={"CHAN1": 80}, analog_ranges_mv={"CHAN1": 1000},
                               probe_ratios={"CHAN1": 10})
        ground["frame"]["channels"]["CHAN1"].update(volts_per_code=0.375, drift_codes=0.1, zero_byte=132)

        def capture(sequence, code=None):
            run = json.loads(json.dumps(ground))
            run["frame"]["sequence"] = sequence
            if code is not None:
                run["frame"]["channels"]["CHAN1"].update(mean_code=code, minimum_code=int(code) - 1,
                                                           maximum_code=int(code) + 1)
            return f"{sequence}.json", run

        return [capture(1), capture(2)], [capture(3, -75.5), capture(4, -75.5)]

    def test_gain_calibration_uses_raw_span_and_preserves_other_cells(self):
        ground, ref = self.gain_runs()
        profile = bench_scope.gain_profile(ground, ref, 1, -33)
        self.assertEqual(profile["factory_crc16"], 15795)
        self.assertEqual(profile["gain"][0][6], 1.1)
        self.assertEqual(profile["gain"][1], [1] * 11)
        profile["gain"][1][4] = 0.98
        result = bench_scope.gain_profile(ground, ref, 1, -30, profile)
        self.assertEqual(result["gain"][0][6], 1)
        self.assertEqual(result["gain"][1][4], 0.98)
        self.assertEqual(profile["gain"][0][6], 1.1)
        with self.assertRaisesRegex(ValueError, "re-enable"):
            bench_scope.gain_profile(ground, ref, 1, -30, dict(profile, enabled=False))

    def test_gain_calibration_rejects_unusable_captures(self):
        ground, ref = self.gain_runs()
        with self.assertRaisesRegex(ValueError, "65,536 samples"):
            bench_scope.gain_profile(ground[:1], ref, 1, -30)
        with self.assertRaisesRegex(ValueError, "fresh captures"):
            bench_scope.gain_profile(ground, [ref[0], ref[0]], 1, -30)
        with self.assertRaisesRegex(ValueError, "wrong polarity"):
            bench_scope.gain_profile(ground, ref, 1, 30)
        with self.assertRaisesRegex(ValueError, "40 to 110 codes"):
            bench_scope.gain_profile(ground, ref, 1, -1)
        with self.assertRaisesRegex(ValueError, "outside the supported gain"):
            bench_scope.gain_profile(ground, ref, 1, -40)
        reading = ref[0][1]["frame"]["channels"]["CHAN1"]
        reading["drift_codes"] = 1.01
        with self.assertRaisesRegex(ValueError, "drifting"):
            bench_scope.gain_profile(ground, ref, 1, -30)
        reading["drift_codes"] = 0.5
        ref[0][1]["frame"]["user_gain"] = 1
        with self.assertRaisesRegex(ValueError, "unmodified factory gain"):
            bench_scope.gain_profile(ground, ref, 1, -30)

    def test_calibration_rejects_other_board_even_with_same_factory_crc(self):
        ground, reference = self.gain_runs()
        ground[-1][1]["usb_fingerprint"] = "a" * 64
        reference[0][1]["usb_fingerprint"] = "b" * 64
        with self.assertRaisesRegex(ValueError, "different physical USB instruments"):
            bench_scope.gain_profile(iter(ground), iter(reference), 1, -30)

        zero = self.grounded_runs()
        zero[0][1]["usb_fingerprint"] = "a" * 64
        zero[-1][1]["usb_fingerprint"] = "b" * 64
        with self.assertRaisesRegex(ValueError, "different physical USB instruments"):
            bench_scope.zero_profile(iter(zero))

    def test_verify_gain_reports_span_and_absolute_errors(self):
        ground, reference = self.gain_runs()
        with self.assertRaisesRegex(ValueError, "active user gain profile"):
            bench_scope.verify_gain(ground, reference, 1, -33, 0.1)
        for _, run in ground + reference:
            run["frame"]["user_gain"] = 1
            run["frame"]["channels"]["CHAN1"].update(volts_per_code=0.4125, zero_byte=132.5)
        result = bench_scope.verify_gain(ground, reference, 1, -33, 0.1)
        self.assertTrue(result["pass"])
        self.assertEqual(result["factory_crc16"], 15795)
        self.assertEqual(result["millivolts_per_division"], 1000)
        self.assertAlmostEqual(result["span"]["mean_v"], -33)

        # A shared zero error leaves the gain correct but invalidates both absolute readings.
        for _, run in ground + reference:
            run["frame"]["channels"]["CHAN1"]["zero_byte"] = 132
        result = bench_scope.verify_gain(ground, reference, 1, -33, 0.1)
        self.assertTrue(result["span"]["pass"])
        self.assertFalse(result["ground"]["pass"])
        self.assertFalse(result["reference"]["pass"])
        self.assertFalse(result["pass"])

    def test_verify_gain_command_checks_each_capture(self):
        ground, reference = self.gain_runs()
        for _, run in ground + reference:
            run["frame"]["user_gain"] = 1
            run["frame"]["channels"]["CHAN1"].update(volts_per_code=0.4125, zero_byte=132.5)
        reference[0][1]["frame"]["channels"]["CHAN1"]["mean_code"] = -76
        reference[1][1]["frame"]["channels"]["CHAN1"]["mean_code"] = -75

        with TemporaryDirectory() as folder:
            def save(runs):
                for name, run in runs:
                    path = Path(folder) / name
                    path.write_text(json.dumps(run))
                    yield str(path)
            args = ["bench_scope.py", "verify-gain", "--channel", "1", "--reference-v", "-33",
                    "--ground", *save(ground), "--reference", *save(reference), "--tolerance-v"]
            for tolerance, expected in (("0.1", 1), ("0.25", 0)):
                with patch("sys.argv", [*args, tolerance]), contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(bench_scope.main(), expected)
                report = json.loads(output.getvalue())
                self.assertAlmostEqual(report["reference"]["error_v"], 0)
                self.assertAlmostEqual(report["reference"]["max_absolute_error_v"], 0.20625)
                self.assertEqual(report["pass"], not expected)

    def test_zero_profile_uses_grounded_center_codes(self):
        runs = self.grounded_runs()
        profile = bench_scope.zero_profile(runs)
        self.assertEqual(profile["factory_crc16"], 15795)
        self.assertEqual(profile["millivolts_per_division"], bench_scope.VOLTAGE_RANGES_MV)
        self.assertTrue(all(row == [0, 0, 0, 4.5, 0, 0, 0] for row in profile["zero_codes"][0]))
        self.assertTrue(all(row == [0, 0, 0, -2.25, 0, 0, 0] for row in profile["zero_codes"][1]))
        with self.assertRaisesRegex(ValueError, "missing grounded ranges"):
            bench_scope.zero_profile(runs[:-1])
        runs[-1][1]["frame"]["channels"]["CHAN1"]["variance_codes2"] = 10
        with self.assertRaisesRegex(ValueError, "noisy, clipped"):
            bench_scope.zero_profile(runs)

    def test_zero_profile_rejects_other_factory_pwm_and_drift(self):
        runs = self.grounded_runs()
        frame = runs[-1][1]["frame"]
        frame["factory_calibration"]["crc16"] ^= 1
        with self.assertRaisesRegex(ValueError, "factory CRC differs"):
            bench_scope.zero_profile(runs)
        frame["factory_calibration"]["crc16"] ^= 1
        frame["hardware_zero"] = 1
        with self.assertRaisesRegex(ValueError, "hardware zero must be inactive"):
            bench_scope.zero_profile(runs)
        frame["hardware_zero"] = 0
        _, drifting = self.grounded_runs()[-1]
        drifting["frame"]["channels"]["CHAN1"].update(mean_code=6, minimum_code=5, maximum_code=7)
        with self.assertRaisesRegex(ValueError, "drift by more than one code"):
            bench_scope.zero_profile(runs + [("repeat.json", drifting)])

    def test_zero_profile_calibrates_all_analog_positions(self):
        runs = []
        for y in bench_scope.ZERO_POSITIONS:
            for name, run in self.grounded_runs():
                settings = run["settings"]
                frame = run["frame"]
                frame["analog_positions"] = {"CHAN1": y, "CHAN2": 160 - y}
                frame["factory_calibration"].update(ch1_gain=0, ch2_gain=160)
                for ch, (channel, position) in enumerate(frame["analog_positions"].items(), start=1):
                    volts = bench_scope.Decimal(settings[f"ch{ch}_volts_per_div"])
                    settings[f"ch{ch}_offset_v"] = str(volts * (80 - position) / 20)
                    nominal = round((80 - position) * 160 * 256 / (120 if ch == 1 else 160)) / 256
                    residual = 4.5 + (position - 80) / 20 if ch == 1 else -2.25
                    mean = nominal + residual
                    frame["channels"][channel].update(mean_code=mean, minimum_code=mean - 1, maximum_code=mean + 1)
                runs.append((f"{y}-{name}", run))
        profile = bench_scope.zero_profile(runs, all_positions=True)
        self.assertTrue(all(row == [1.5, 2.5, 3.5, 4.5, 5.5, 6.5, 7.5] for row in profile["zero_codes"][0]))
        self.assertTrue(all(row == [-2.25] * 7 for row in profile["zero_codes"][1]))
        with self.assertRaisesRegex(ValueError, "missing grounded ranges"):
            bench_scope.zero_profile(runs[:-1], all_positions=True)
        frame = runs[-1][1]["frame"]
        frame["analog_positions"]["CHAN1"] = 80
        with self.assertRaisesRegex(ValueError, "captured analog position"):
            bench_scope.zero_profile(runs, all_positions=True)
        frame["analog_positions"]["CHAN1"] = 140
        frame["channels"]["CHAN1"].update(mean_code=-65, minimum_code=-66, maximum_code=-64)
        with self.assertRaisesRegex(ValueError, "extrapolated endpoint"):
            bench_scope.zero_profile(runs, all_positions=True)

    def test_calibration_reload_checks_uptime_and_every_profile_cell(self):
        ranges = list(bench_scope.VOLTAGE_RANGES_MV)
        base = {"schema": 1, "enabled": True, "factory_crc16": 15795, "millivolts_per_division": ranges}
        gain = dict(base, gain=[[1.05] * len(ranges) for _ in (1, 2)])
        zero = dict(base, positions=list(bench_scope.ZERO_POSITIONS),
                    zero_codes=[[[-15.9961] * 7 for _ in ranges] for _ in (1, 2)])
        self.assertGreater(len(json.dumps(zero)), 1024)

        def capture(at_ms, uptime_ms):
            def performance(uptime):
                return f"{uptime},200000000,0,0,0,0,0\n".encode("ascii")

            device = Instrument({
                "*IDN?": b"CarlOSC,ZT703S,0,0.1.0\n", "SYST:CAL:FACT?": b"1,15795,120,120,1,1\n",
                "SYST:CAL:GAIN?": b"1\n", "SYST:CAL:ZERO?": b"1\n",
                "SYST:CAL:GAIN:PROF?": json.dumps(gain).encode("ascii") + b"\n",
                "SYST:CAL:ZERO:PROF?": json.dumps(zero).encode("ascii") + b"\n",
                "SYST:PERF?": [performance(uptime_ms), performance(uptime_ms + 2)],
            }, chunk=4096)
            with patch.object(bench_scope.time, "monotonic_ns",
                              side_effect=[(at_ms + offset) * 1000000 for offset in range(4)]):
                return bench_scope.calibration_snapshot(device, "both")

        before = capture(6000, 2000)
        after = capture(11000, 1000)
        report = bench_scope.compare_calibration_reload(before, after)
        self.assertTrue(report["pass"])
        self.assertTrue(report["restart_observed"])

        without_restart = capture(11000, 7000)
        with self.assertRaisesRegex(ValueError, "does not show a scope restart"):
            bench_scope.compare_calibration_reload(before, without_restart)
        wrap_ms = 1 << 32
        before_wrap = capture(wrap_ms + 6000, wrap_ms - 4000)
        after_wrap = capture(wrap_ms + 12000, 2000)
        with self.assertRaisesRegex(ValueError, "counter wrap"):
            bench_scope.compare_calibration_reload(before_wrap, after_wrap)

        after["profiles"]["gain"]["profile"]["gain"][1][-1] = 1.0
        report = bench_scope.compare_calibration_reload(before, after)
        self.assertFalse(report["pass"])
        self.assertFalse(report["profiles"]["gain"]["cells_match"])
        self.assertTrue(report["profiles"]["zero"]["pass"])
        after["profiles"]["zero"]["active"] = False
        self.assertFalse(bench_scope.compare_calibration_reload(before, after)["profiles"]["zero"]["pass"])
        after["host_boot_id"] = "different"
        with self.assertRaisesRegex(ValueError, "same instrument and Linux boot"):
            bench_scope.compare_calibration_reload(before, after)

    def test_calibrate_zero_point_reads_fresh_raw_frames_before_saving(self):
        for actual, should_save in ((30, True), (32, False)):
            with self.subTest(actual=actual):
                sequences = (11, 12, 13)
                replies = {command: b"0\n" if numeric else b"DC\n"
                           for command, numeric in bench_scope.SCOPE_SETTINGS.values()}
                replies.update({
                    "*IDN?": b"CarlOSC,ZT703S,0,0.1.0\n", "SYST:MODE?": b"SCOP\n", "TRIG:STAT?": b"RUN\n",
                    "TRIG:MODE?": b"EDGE\n", "TRIG:SWE?": b"AUTO\n",
                    "ACQ:MDEP?": b"128\n", "ACQ:SRAT?": b"20000\n",
                    "CHAN1:DISP?": b"1\n", "CHAN1:PROB?": b"1\n", "CHAN1:SCAL?": b"1\n", "CHAN1:OFFS?": b"1\n",
                    "SYST:CAL:PWM?": b"0\n", "ACQ:INT?": b"0\n", "ACQ:INT:STAT?": b"0,128\n",
                    "SYST:CAL:FACT?": b"1,15795,0,0,1,1\n", "WAV:SOUR?": b"CHAN2\n",
                    "SYST:CAL:ZERO:MEAS?": b"11,3.33203125\n",
                    "SYST:ERR?": b'0,"No error"\n', "*OPC?": b"1\n",
                    "WAV:FRAM?": [block(f"{seq},1\nCHAN1,0,0,128,1,0.00005,0,0,0.0375,30,128\n".encode("ascii") +
                                        bytes([128 + actual] * 128)) for seq in sequences],
                    "WAV:POS?": [f"{seq},60,80\n".encode("ascii") for seq in sequences],
                    "WAV:SCAL?": [f"{seq},1000,1000\n".encode("ascii") for seq in sequences],
                    "WAV:PROB?": [f"{seq},1,1\n".encode("ascii") for seq in sequences],
                    "WAV:COUP?": [f"{seq},0,0\n".encode("ascii") for seq in sequences],
                    "WAV:INT?": [f"{seq},0\n".encode("ascii") for seq in sequences],
                })
                device = Instrument(replies, chunk=1024)
                result = bench_scope.calibrate_zero_point(device, 1, 2, 1, save=True)
                self.assertEqual(result["pass"], should_save)
                self.assertEqual(result["saved"], should_save)
                self.assertEqual(result["max_absolute_error_codes"], actual - 30)
                self.assertEqual([capture["sequence"] for capture in result["captures"]], [12, 13])
                self.assertIn("SYST:CAL:ZERO:APPL 11", device.commands)
                self.assertEqual("SYST:CAL:ZERO:SAVE" in device.commands, should_save)
                self.assertEqual(device.commands[-1], "WAV:SOUR CHAN2")
                if should_save:
                    self.assertGreater(device.commands.index("SYST:CAL:ZERO:SAVE"),
                                       max(i for i, command in enumerate(device.commands) if command == "WAV:FRAM?"))

    def test_collect_zero_sweep_restores_scales_and_positions(self):
        _, initial_run = self.grounded_runs()[0]
        initial = dict(initial_run["settings"], sample_rate_hz="1000000", ch1_volts_per_div="0.2",
                       ch2_volts_per_div="0.5", ch2_offset_v="-0.5")
        replies = {"*IDN?": initial_run["instrument"], "SYST:MODE?": "SCOP", "TRIG:STAT?": "AUTO",
                   "SYST:CAL:SCOP?": "FACTORY", "SYST:CAL:PWM?": "0",
                   "CHAN1:SCAL?": "0.2", "CHAN1:OFFS?": "0", "CHAN2:SCAL?": "0.5", "CHAN2:OFFS?": "-0.5"}
        factory = dict(initial_run["frame"]["factory_calibration"], ch1_gain=0, ch2_gain=0)

        for scenario in ("collect", "clipped", "verify", "outside tolerance", "inactive"):
            read = 0
            replies["SYST:CAL:ZERO?"] = "0" if scenario == "inactive" else "1"

            def capture(device, workload, *, with_positions, with_ranges):
                nonlocal read
                self.assertTrue(with_positions and with_ranges)
                read += 1
                volts = bench_scope.Decimal(workload["ch1_volts_per_div"])
                position = int(80 - bench_scope.Decimal(workload["ch1_offset_v"]) * 20 / volts)
                mv = int(volts * 1000)
                nominal = round((80 - position) * 160 * 256 / 120) / 256
                ranges = {"CHAN1": mv, "CHAN2": mv if read != 1 else 1000}
                channels = {name: {"mean_code": nominal + bias, "minimum_code": nominal - 3,
                                   "maximum_code": nominal + 3, "variance_codes2": 0.5,
                                   "rail_samples": int(scenario == "clipped" and read == 2),
                                   "zero_byte": 128 + nominal + (0 if scenario == "outside tolerance" and read == 2 else bias * 0.875)}
                            for name, bias in (("CHAN1", 2), ("CHAN2", -1))}
                return {"sequence": 2 if read <= 3 else read, "samples_per_channel": 128, "analog_ranges_mv": ranges,
                        "analog_positions": {"CHAN1": position, "CHAN2": position}, "channels": channels}

            with (patch.object(bench_scope, "query", side_effect=lambda _, command: replies[command]),
                  patch.object(bench_scope, "counters", return_value=factory),
                  patch.object(bench_scope, "settings", return_value=initial),
                  patch.object(bench_scope, "send") as writes,
                  patch.object(bench_scope, "verify_frame", side_effect=capture),
                  patch.object(bench_scope.time, "sleep")):
                if scenario == "inactive":
                    with self.assertRaisesRegex(ValueError, "load the software zero profile"):
                        bench_scope.verify_zero(None, 2, 1)
                    writes.assert_not_called()
                    continue
                if scenario == "clipped":
                    with self.assertRaisesRegex(ValueError, "noisy, clipped"):
                        bench_scope.collect_zero(None, 2)
                    self.assertEqual(writes.call_count, 2)
                else:
                    if scenario == "collect":
                        result = bench_scope.collect_zero(None, 2)
                        self.assertTrue(all(row == [2] * 7 for row in result["zero_codes"][0]))
                        self.assertTrue(all(row == [-1] * 7 for row in result["zero_codes"][1]))
                    else:
                        result = bench_scope.verify_zero(None, 2, 1)
                        self.assertEqual(result["pass"], scenario == "verify")
                        self.assertEqual(result["max_absolute_error_codes"], 0.25 if scenario == "verify" else 2)
                        self.assertEqual(len(result["results"]), 154)
                    self.assertEqual(writes.call_count, 78)
                    self.assertEqual(read, 156)
                self.assertEqual(writes.call_args.args[1], ":CHAN1:SCAL 0.2;:CHAN1:OFFS 0;:CHAN2:SCAL 0.5;:CHAN2:OFFS -0.5")


if __name__ == "__main__":
    unittest.main()
