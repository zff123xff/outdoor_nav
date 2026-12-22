"""JPEG preview tests without ROS or hardware."""
import importlib.util
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace
import unittest

from PIL import Image

spec = importlib.util.spec_from_file_location(
    "preview", Path(__file__).resolve().parents[1] / "scripts/rtsp_camera_preview.py")
preview = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preview)


class PreviewTests(unittest.TestCase):
    def test_padded_rgb8_and_aspect_ratio(self):
        msg = SimpleNamespace(width=8, height=4, step=28, encoding="rgb8",
                              data=(bytes([255, 0, 0] * 8) + bytes(4)) * 4)
        data = preview.encode_rgb8(msg, 4, 4, 90)
        with Image.open(BytesIO(data)) as decoded:
            self.assertEqual(decoded.size, (4, 2))
            red, green, blue = decoded.getpixel((0, 0))
            self.assertGreater(red, 230)
            self.assertLess(max(green, blue), 20)

    def test_reject_invalid_input(self):
        msg = SimpleNamespace(width=8, height=4, step=23, encoding="rgb8",
                              data=bytes(23 * 4))
        with self.assertRaises(ValueError):
            preview.encode_rgb8(msg, 4, 4, 70)


if __name__ == "__main__":
    unittest.main()
