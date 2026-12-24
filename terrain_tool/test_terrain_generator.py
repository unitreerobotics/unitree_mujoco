import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import terrain_generator


class TestStairPosition(unittest.TestCase):
    def test_init_pos_translates_each_step(self):
        scene = Path(__file__).with_name("scene.xml")
        with patch.object(terrain_generator, "INPUT_SCENE_PATH", scene):
            terrain = terrain_generator.TerrainGenerator()
        for add_stairs in (terrain.AddStairs, terrain.AddSuspendStairs):
            with self.subTest(generator=add_stairs.__name__):
                offset = [2.0, -1.0, 0.75]
                for position in ([0.0, 0.0, 0.0], offset):
                    add_stairs(init_pos=position, yaw=0.5, stair_nums=3)
                boxes = terrain.worldbody.findall("geom")[-6:]
                for base, shifted in zip(boxes[:3], boxes[3:]):
                    start = np.fromstring(base.get("pos"), sep=" ")
                    end = np.fromstring(shifted.get("pos"), sep=" ")
                    np.testing.assert_allclose(end - start, offset)
                    self.assertEqual(base.get("size"), shifted.get("size"))
                    self.assertEqual(base.get("quat"), shifted.get("quat"))
