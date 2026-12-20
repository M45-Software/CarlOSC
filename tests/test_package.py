# SPDX-License-Identifier: MPL-2.0
import contextlib
import io
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools import package


class PackageTest(unittest.TestCase):
    def image(self):
        payload = struct.pack("<II", 0x2001FF00, package.VECTOR + 9) + b"example data"
        return package.package(payload), len(payload)

    def test_validates_checksums_and_recovery_board(self):
        image, size = self.image()
        self.assertEqual(package.check_image(image), (package.firmware_label(), size))
        for offset, message in ((357, "header CRC"), (16, "different board"), (-1, "payload CRC")):
            with self.subTest(offset=offset), self.assertRaisesRegex(ValueError, message):
                corrupt = bytearray(image)
                corrupt[offset] ^= 1
                package.check_image(corrupt)

    def test_readback_detects_missing_commit_marker_and_changed_payload(self):
        image, _ = self.image()
        package.check_readback(image, image + bytes(32))
        for offset in (0, package.HEADER + 3):
            with self.subTest(offset=offset), self.assertRaisesRegex(ValueError, f"0x{package.APPLICATION + offset:08X}"):
                corrupt = bytearray(image)
                corrupt[offset] ^= 128
                package.check_readback(image, corrupt)
        with self.assertRaisesRegex(ValueError, "at least"):
            package.check_readback(image, image[:-1])

    def test_cli_verifies_readback_and_checks_factory_data_without_printing_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            app, dump, before, after = (root / name for name in ("app.OSC", "dump.bin", "before.bin", "after.bin"))
            image, _ = self.image()
            app.write_bytes(image)
            dump.write_bytes(image + bytes(8))
            data = bytes(package.FACTORY_BYTES)
            before.write_bytes(data)
            after.write_bytes(data)
            args = ["package.py", "--check", str(app), "--readback", str(dump),
                    "--factory-before", str(before), "--factory-after", str(after)]
            with patch("sys.argv", args), contextlib.redirect_stdout(io.StringIO()) as output:
                package.main()
            self.assertIn("Application flash matches the package", output.getvalue())
            self.assertIn("Factory backups match byte for byte", output.getvalue())
            after.write_bytes(data[:-1] + b"x")
            with patch("sys.argv", args), contextlib.redirect_stderr(io.StringIO()) as error, self.assertRaises(SystemExit):
                package.main()
            self.assertIn("Factory block differs", error.getvalue())
            with self.assertRaisesRegex(ValueError, "128 KiB"):
                package.check_factory(data, data[:-1])
