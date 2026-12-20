# SPDX-License-Identifier: MPL-2.0
import io
import tempfile
import unittest
from pathlib import Path

from tools import device_files


class Port:
    """Scripted CDC replies with short reads like a serial driver."""

    def __init__(self, responses):
        self.responses = dict(responses)
        self.reply = io.BytesIO()

    def write(self, data):
        if self.reply.read():
            raise AssertionError("Previous reply was not consumed")
        self.reply = io.BytesIO(self.responses[data.decode("ascii").strip()])
        return len(data)

    def read(self, size):
        return self.reply.read(min(257, size))

    def read_until(self, terminator, size):
        return self.reply.readline(size)


class DeviceFilesTest(unittest.TestCase):
    ok = b'0,"No error"\n'

    def test_catalog_pages(self):
        port = Port({'MMEM:CAT? "LOGS",0': b'2,1,"test,1.csv",8\n',
                     'MMEM:CAT? "LOGS",1': b'2,1,"B.CSV",0\n', "SYST:ERR?": self.ok})
        self.assertEqual(list(device_files.catalog(port, "LOGS")), [("test,1.csv", 8), ("B.CSV", 0)])

    def test_download_preserves_bytes_and_rejects_failed_transfers(self):
        data = bytes(range(256)) * 190
        block = b"#5" + str(len(data)).encode() + data + b"\n"
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture"
            for reply, status, success in [(b"#10\n", self.ok, b""), (block, self.ok, data),
                                           (block[:-8], self.ok, None),
                                           (block, b'-250,"Storage error"\n', None)]:
                with self.subTest(size=len(reply), status=status):
                    path.write_bytes(b"previous")
                    port = Port({'MMEM:DATA? "CAPTURES/A.RAW"': reply, "SYST:ERR?": status})
                    if success is None:
                        with self.assertRaises((OSError, ValueError)):
                            device_files.download(port, "CAPTURES/A.RAW", path)
                        self.assertEqual(path.read_bytes(), b"previous")
                    else:
                        self.assertEqual(device_files.download(port, "CAPTURES/A.RAW", path), len(success))
                        self.assertEqual(path.read_bytes(), success)
                    self.assertEqual(list(path.parent.iterdir()), [path])
