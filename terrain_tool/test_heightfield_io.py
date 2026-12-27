import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

import terrain_generator as terrain


class HeightFieldIoTests(unittest.TestCase):
    def setUp(self):
        self.generator = terrain.TerrainGenerator.__new__(terrain.TerrainGenerator)
        self.generator.asset = ET.Element("asset")
        self.generator.worldbody = ET.Element("worldbody")

    def assert_no_field(self):
        self.assertEqual(len(self.generator.asset), 0)
        self.assertEqual(len(self.generator.worldbody), 0)

    def test_unreadable_source(self):
        with patch.object(terrain.cv2, "imread", return_value=None):
            with self.assertRaisesRegex(OSError, "source.png"):
                self.generator.AddHeighFieldFromImage(input_img="source.png")
        self.assert_no_field()

    def test_failed_output_does_not_register_a_height_field(self):
        image = np.zeros((8, 8, 3), dtype=np.uint8)
        with patch.object(terrain.cv2, "imread", return_value=image), \
                patch.object(terrain.cv2, "imwrite", return_value=False):
            with self.assertRaisesRegex(OSError, "converted.png"):
                self.generator.AddHeighFieldFromImage(
                    input_img="source.png", output_hfield_image="converted.png")
            with self.assertRaisesRegex(OSError, "generated.png"):
                self.generator.AddPerlinHeighField(
                    image_width=8, img_height=8, output_hfield_image="generated.png")
        self.assert_no_field()
