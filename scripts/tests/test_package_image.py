#!/usr/bin/env python3
"""scripts/package_image.py: format 2 packages (image and CJK font pack) as Recovery checks them, and
the format 1 image inside them that tools program.

  python3 -m unittest discover -s scripts/tests
"""
from pathlib import Path
import struct
import sys
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import board_config  # noqa: E402
import font_pack  # noqa: E402
import package_image as pi  # noqa: E402

def program(size=4096):
    body = struct.pack("<II", 0x2001FF00, pi.LOAD_ADDRESS + 0x101) + bytes((i * 7 + 3) & 255 for i in range(size - 8))
    return body


def fonts(size=3000):
    """A minimal pack Recovery accepts: the header and one face of `size` bytes."""
    return font_pack.pack([(12, False, bytes(i & 255 for i in range(size)))])


def recrc(data):
    """The package header's CRC after an edit (a header that is consistent, only its content wrong)."""
    data = bytearray(data)
    struct.pack_into("<I", data, pi.PACKAGE_HEADER_BYTES - 4, zlib.crc32(data[:pi.PACKAGE_HEADER_BYTES - 4]))
    return bytes(data)


class Bundle(unittest.TestCase):
    def setUp(self):
        self.board = board_config.load("zt703s")
        self.other = board_config.load("zt706s")
        self.image = pi.package(pi.add_trailer(program(), self.board), "1.2.3", self.board)
        self.pack = fonts()
        self.data = pi.bundle(self.image, [(pi.RESOURCE_FONTS, self.pack)], self.board)

    def test_layout(self):
        self.assertEqual(self.data[:8], b"OPENOSC2")
        self.assertEqual(len(self.data), pi.PACKAGE_HEADER_BYTES + len(self.image) + len(self.pack))
        self.assertEqual(self.data[pi.PACKAGE_HEADER_BYTES:pi.PACKAGE_HEADER_BYTES + len(self.image)], self.image)
        image, resources = pi.unbundle(self.data, self.board)
        self.assertEqual((image, resources), (self.image, [(pi.RESOURCE_FONTS, self.pack)]))
        self.assertEqual(pi.image_section(self.data, self.board), self.image)
        self.assertEqual(pi.image_section(self.image, self.board), self.image) # Format 1 as it is.

    def test_without_resources(self):
        data = pi.bundle(self.image, [], self.board)
        self.assertEqual(pi.unbundle(data, self.board), (self.image, []))

    def test_rejects_what_recovery_rejects(self):
        cases = {
            "wrong board": lambda d: pi.unbundle(d, self.other),
            "short": lambda d: pi.unbundle(d[:200], self.board),
            "truncated resource": lambda d: pi.unbundle(d[:-1], self.board),
            "extra byte": lambda d: pi.unbundle(d + b"\0", self.board),
            "header CRC": lambda d: pi.unbundle(d[:20] + bytes([d[20] ^ 1]) + d[21:], self.board),
            "image byte": lambda d: pi.unbundle(d[:2000] + bytes([d[2000] ^ 1]) + d[2001:], self.board),
            "font byte": lambda d: pi.unbundle(d[:-5] + bytes([d[-5] ^ 1]) + d[-4:], self.board),
            "format 3": lambda d: pi.unbundle(recrc(d[:8] + struct.pack("<I", 3) + d[12:]), self.board),
            "unknown kind": lambda d: pi.unbundle(recrc(d[:36] + struct.pack("<I", 7) + d[40:]), self.board),
            "gap": lambda d: pi.unbundle(recrc(d[:40] + struct.pack("<I", struct.unpack_from("<I", d, 40)[0] + 1) + d[44:]), self.board),
            "reserved byte": lambda d: pi.unbundle(recrc(d[:200] + b"\1" + d[201:]), self.board),
        }
        for name, case in cases.items():
            with self.subTest(name), self.assertRaises(ValueError):
                case(self.data)

    def test_refuses_to_build_invalid_packages(self):
        with self.assertRaises(ValueError):
            pi.bundle(self.image, [(pi.RESOURCE_FONTS, self.pack)], self.other)
        with self.assertRaises(ValueError):
            pi.bundle(self.image, [(pi.RESOURCE_FONTS, self.pack)] * 2, self.board)
        with self.assertRaises(ValueError):
            pi.bundle(self.image, [(9, self.pack)], self.board)
        with self.assertRaises(ValueError):
            pi.bundle(self.image, [(pi.RESOURCE_FONTS, b"")], self.board)
        with self.assertRaises(ValueError):
            pi.bundle(self.image[:-1], [], self.board)
        with self.assertRaises(ValueError): # Data Recovery's font header check refuses.
            pi.bundle(self.image, [(pi.RESOURCE_FONTS, b"OSCFONT1" + bytes(100))], self.board)

    def test_vc152s_rejects_old_factory_slot(self):
        old = bytearray(program())
        struct.pack_into("<I", old, 4, 0x08020381)
        with self.assertRaisesRegex(ValueError, "reset vector"):
            pi.package(old, "1.2.3", board_config.load("vc152s"))

    def test_vc152s_package_with_font_resource(self):
        board = board_config.load("vc152s")
        image = pi.package(pi.add_trailer(program(), board), "1.2.3", board)
        resources = [(pi.RESOURCE_FONTS, self.pack)]
        data = pi.bundle(image, resources, board)
        self.assertEqual(pi.unbundle(data, board), (image, resources))
        for other in (self.board, self.other):
            with self.subTest(board=other.id), self.assertRaises(ValueError):
                pi.unbundle(data, other)

    def test_image_checked_as_recovery_checks_it(self):
        def sealed(edit):
            image = bytearray(self.image)
            edit(image)
            struct.pack_into("<I", image, 28, zlib.crc32(image[pi.HEADER_BYTES:]))
            header = bytearray(image[:pi.HEADER_BYTES])
            struct.pack_into("<I", header, 64, 0)
            struct.pack_into("<I", image, 64, zlib.crc32(header))
            return bytes(image)
        pi.check_image(sealed(lambda image: None), self.board)
        unterminated = sealed(lambda image: image.__setitem__(slice(32, 64), b"v" * 32))
        no_vector = sealed(lambda image: struct.pack_into("<I", image, pi.HEADER_BYTES + 4, pi.LOAD_ADDRESS))
        bad_stack = sealed(lambda image: struct.pack_into("<I", image, pi.HEADER_BYTES, 0x24000000))
        for name, image in (("version", unterminated), ("reset vector", no_vector), ("stack", bad_stack)):
            with self.subTest(name), self.assertRaises(ValueError):
                pi.check_image(image, self.board)

    def test_font_pack_checked_as_the_firmware_checks_it(self):
        font_pack.check(self.pack)
        broken = {
            "short": self.pack[:40],
            "size": self.pack[:-1],
            "header CRC": self.pack[:20] + bytes([self.pack[20] ^ 1]) + self.pack[21:],
            "magic": b"OSCFONT2" + self.pack[8:],
        }
        for name, data in broken.items():
            with self.subTest(name), self.assertRaises(ValueError):
                font_pack.check(data)

    def test_old_recovery_finds_no_format_1_image(self):
        # Recovery before format 2 compares the first eight bytes with OPENOSC1 (.OSC) and looks for a
        # board marker at the end of a .BIN: neither matches, so it erases nothing.
        self.assertNotEqual(self.data[:8], b"OPENOSC1")
        self.assertIsNone(pi.read_trailer(self.data))


if __name__ == "__main__":
    unittest.main()
