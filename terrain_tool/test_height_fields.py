import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import terrain_generator


class TestHeightFields(unittest.TestCase):
    def setUp(self):
        with patch.object(terrain_generator, "INPUT_SCENE_PATH", Path(__file__).with_name("scene.xml")):
            self.terrain = terrain_generator.TerrainGenerator()

    @patch.object(terrain_generator.cv2, "imwrite", return_value=True)
    @patch.object(terrain_generator.cv2, "imread", return_value=np.zeros((4, 4, 3), dtype=np.uint8))
    def test_repeated_fields_have_independent_references(self, read, write):
        for i in range(2):
            self.terrain.AddPerlinHeighField(
                image_width=4, img_height=4, output_hfield_image=f"noise{i}.png")
            self.terrain.AddHeighFieldFromImage(
                input_img="input.png", output_hfield_image=f"terrain{i}.png")
        fields = self.terrain.asset.findall("hfield")
        names = [field.get("name") for field in fields]
        self.assertEqual(names[:2], ["perlin_hfield", "image_hfield"])
        self.assertEqual(len(set(names)), 4)
        geoms = self.terrain.worldbody.findall("geom")[-4:]
        self.assertEqual([g.get("hfield") for g in geoms], names)

    @patch.object(terrain_generator.cv2, "imwrite", return_value=True)
    def test_reused_output_is_rejected_before_overwriting(self, write):
        self.terrain.AddPerlinHeighField(image_width=4, img_height=4)
        with self.assertRaisesRegex(ValueError, "height_field.png"):
            self.terrain.AddPerlinHeighField(image_width=4, img_height=4)
        write.assert_called_once()
        self.assertEqual(len(self.terrain.asset.findall("hfield")), 1)
