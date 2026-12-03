from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import vc152s_swd as swd


class FlashSpans(unittest.TestCase):
    def setUp(self):
        self.backup = bytes(range(256)) * (swd.FLASH_SIZE // 256)
        self.flash = bytearray(self.backup)
        self.small = b"\x3a" * (swd.SECTOR - 16)
        self.large = b"\x67" * (2 * swd.SECTOR + 16)

    def write(self, desired, expected):
        offset = swd.APP - swd.FLASH
        self.assertEqual(self.flash[offset:offset + len(expected)], expected)
        with tempfile.TemporaryDirectory() as directory:
            for address, _, data in swd.flash_chunks(Path(directory), desired, expected):
                start = address - swd.FLASH
                self.flash[start:start + len(data)] = data

    def install(self, image, previous=None):
        _, desired, expected = swd.flash_spans(self.backup, image, previous)
        self.write(desired, expected)

    def test_grow_with_nonblank_stock_tail(self):
        self.install(self.small)
        offset = swd.APP - swd.FLASH
        self.assertEqual(self.flash[offset + swd.SECTOR:offset + 3 * swd.SECTOR],
                         self.backup[offset + swd.SECTOR:offset + 3 * swd.SECTOR])
        self.install(self.large, self.small)
        self.assertEqual(self.flash[offset:offset + len(self.large)], self.large)
        self.assertEqual(self.flash[offset + 3 * swd.SECTOR:], self.backup[offset + 3 * swd.SECTOR:])

    def test_shrink_then_restore_full_backup(self):
        self.install(self.large)
        self.install(self.small, self.large)
        original, installed, _ = swd.flash_spans(self.backup, self.small)
        self.write(original, installed)
        self.assertEqual(self.flash, self.backup)
