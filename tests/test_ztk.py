# SPDX-License-Identifier: MPL-2.0
import unittest

from tools import ztk


class ZtkTest(unittest.TestCase):
    def test_published_stock_header(self):
        # Header from the manufacturer's v1.6.27 download.
        header = bytes.fromhex("d8600b00b90400004f53433745463931")
        self.assertEqual(ztk.encode_header(745688, 1209), header)
        self.assertEqual(ztk.inspect(header + bytes(745688)), (745688, 1209))

    def test_rejects_truncated_wrong_model_and_mismatched_lengths(self):
        body = bytes(8)
        header = ztk.encode_header(8, 0xabcd)
        for data in (b"", header[:-1], header[:-1] + b"2" + body,
                     header + body[:-1], header + body + body,
                     ztk.HEADER.pack(0, 1, ztk.MODEL),
                     ztk.HEADER.pack(7, 1, ztk.MODEL) + body[:-1]):
            with self.subTest(size=len(data)), self.assertRaises(ValueError):
                ztk.inspect(data)

    def test_header_word_bounds(self):
        for word in (-1, 1 << 32):
            with self.assertRaises(ValueError):
                ztk.encode_header(8, word)

    def test_first_two_blocks_of_v1627(self):
        # The stock package starts with the Cortex-M initial SP and Thumb vectors.
        vectors = bytes.fromhex("00f7012081030208b1c4020855b40208")
        on_disk = bytes.fromhex("283126a79a1c424530994273778a0c84")
        self.assertEqual(ztk.pack(vectors)[16:], on_disk)
        self.assertEqual(ztk.ztk_codec.transform(on_disk, ztk.MODEL, decode=True), vectors)

    def test_rejects_unrecognized_device_tag(self):
        package = bytearray(ztk.pack(bytes(range(16))))
        package[8:16] = b"UNKNOWN!"
        with self.assertRaisesRegex(ValueError, "ZT703S model tag"):
            ztk.unpack(package)

    def test_final_block_padding(self):
        for extra in range(8):
            image = bytes(range(16 + extra))
            decoded = ztk.unpack(ztk.pack(image))
            self.assertEqual(decoded, image + b'\xff' * (-extra % 8))
            ztk.verify_binary(decoded, image)

    def test_size_limits(self):
        for length in (0, 7, ztk.MAX_PAYLOAD + 1):
            with self.subTest(length=length), self.assertRaises(ValueError):
                ztk.pack(bytes(length))
        self.assertEqual(len(ztk.pad_application(bytes(ztk.MAX_PAYLOAD - 1))), ztk.MAX_PAYLOAD)
        with self.assertRaises(ValueError):
            ztk.encode_header(ztk.MAX_PAYLOAD + 8, 0)

    def test_rejects_damaged_payload_or_checksum(self):
        original = ztk.pack(bytes(range(32)))
        for i in (4, 6, 24):
            with self.subTest(offset=i), self.assertRaises(ValueError):
                damaged = bytearray(original)
                damaged[i] ^= 1
                ztk.unpack(bytes(damaged))

    def test_full_comparison_covers_data_beyond_wrapped_factory_count(self):
        image = bytes(range(16)) + bytes(65536)
        original = ztk.pack(image)
        last = ztk.pack(b'abcdefgh')[16:]
        decoded = ztk.unpack(original[:-8] + last)
        with self.assertRaisesRegex(ValueError, "differs"):
            ztk.verify_binary(decoded, image)
