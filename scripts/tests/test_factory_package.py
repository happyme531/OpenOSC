from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bin_to_ztk import MODELS, ZtkContainer


class FactoryPackage(unittest.TestCase):
    def test_vc152s_flash_word(self):
        # The VC152S loader decoded these two blocks and computed 0xe92a.
        vectors = bytes.fromhex("00ff0120d1020208")
        expected = bytes.fromhex("100000002ae9000050544c314f534331"
                                 "776aa4e31f97b1d27e5502ae83c38637")
        model = MODELS["152"]
        self.assertEqual(model.filename, "VC152REC.PTS")
        self.assertEqual(ZtkContainer.pack(vectors, model), expected)
        self.assertEqual(ZtkContainer.unpack(expected, model), vectors + b"\xff" * 8)
