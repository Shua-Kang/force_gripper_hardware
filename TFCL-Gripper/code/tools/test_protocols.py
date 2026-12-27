import unittest
import numpy as np
from sensors import flexitac_side, detect_active_rows, load_devices, MAGIC, FRAME
from read_loadcell import newtons, parse


class ProtocolTests(unittest.TestCase):
    def test_hx711(self):
        self.assertEqual(parse(b"left,123,-120\r\n", "left"), -120)
        self.assertIsNone(parse(b"# starting", "right"))
        with self.assertRaises(ValueError):
            parse(b"right,123,30", "left")
        with self.assertRaises(ValueError):
            parse(b"left,123,8388607", "left")

    def test_force(self):
        self.assertEqual(newtons(-500, -250), 2)
        for k in (0, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                newtons(5, k)

    def test_tactile(self):
        for side, tag, offset in (("left", b"L", 4), ("right", b"R", 0)):
            header = MAGIC + tag
            self.assertEqual(flexitac_side(header + bytes(FRAME) + header), side)
            self.assertIsNone(flexitac_side(header + bytes(FRAME)))
            data = np.zeros((16, 32))
            data[offset:offset+12] = 1
            self.assertEqual(detect_active_rows(data), slice(offset, offset+12))
            self.assertEqual(load_devices()["loadcell_"+side]["side"], side)


if __name__ == "__main__":
    unittest.main()
