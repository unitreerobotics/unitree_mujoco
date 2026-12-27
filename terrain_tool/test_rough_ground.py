import unittest
import xml.etree.ElementTree as ET

import numpy as np

import terrain_generator as terrain


class RoughGroundTests(unittest.TestCase):
    def test_spacing_starts_between_boxes(self):
        origin = [4.0, -3.0, 1.0]
        for yaw in (0.0, np.pi / 2):
            generator = terrain.TerrainGenerator.__new__(terrain.TerrainGenerator)
            generator.worldbody = ET.Element("worldbody")
            generator.AddRoughGround(
                init_pos=origin, euler=[0, 0, yaw], nums=[2, 3],
                box_size=[0.2, 0.2, 0.4], separation=[0.5, 0.75],
                box_size_rand=[0, 0, 0], box_euler_rand=[0, 0, 0],
                separation_rand=[0, 0],
            )
            positions = [np.fromstring(g.get("pos"), sep=" ") for g in generator.worldbody]
            expected = []
            for i in range(2):
                for j in range(3):
                    x, y = i * 0.5, j * 0.75
                    if yaw:
                        x, y = -y, x
                    expected.append([4 + x, -3 + y, 0.8])
            np.testing.assert_allclose(positions, expected)
