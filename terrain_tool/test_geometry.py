import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np

import terrain_generator


class TestGeometry(unittest.TestCase):
    def test_default_size_compiles(self):
        scene = Path(__file__).with_name("scene.xml")
        with patch.object(terrain_generator, "INPUT_SCENE_PATH", scene):
            terrain = terrain_generator.TerrainGenerator()

        for shape in ("box", "ellipsoid", "plane", "sphere", "capsule", "cylinder"):
            with self.subTest(shape=shape):
                if shape == "box":
                    terrain.AddGeometry()
                else:
                    terrain.AddGeometry(geo_type=shape)
                geom = terrain.worldbody.findall("geom")[-1]
                self.assertEqual(geom.get("type"), shape)
                # Compile the generated geometry without loading any robot meshes.
                xml = "<mujoco><worldbody>" + ET.tostring(geom, encoding="unicode") + "</worldbody></mujoco>"
                model = mujoco.MjModel.from_xml_string(xml)
                if shape in ("box", "ellipsoid"):
                    np.testing.assert_allclose(model.geom_size[0], [0.05, 0.05, 0.05])
