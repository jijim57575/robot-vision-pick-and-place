"""옮길 때 높이가 가장 높은 물건보다 늘 위에 있는지, 모르면 원래 높이로 가는지 확인한다."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "app"))
import job  # noqa: E402
import pick_engine  # noqa: E402

Z = pick_engine.carry_z


class Carry(unittest.TestCase):
    def test_off_keeps_the_old_height(self):
        self.assertEqual(Z({}, 200, 8, 28.5, 7), 200)

    def test_auto_adds_what_hangs_and_the_spare(self):
        self.assertEqual(Z({"CARRY_AUTO": True, "CARRY_SPARE_MM": 20}, 200, 8, 28.5, 7), 63.5)

    def test_unknown_height_goes_high(self):
        self.assertEqual(Z({"CARRY_AUTO": True}, 200, 8, None, 7), 200)
        self.assertEqual(Z({"CARRY_MM": 60}, 200, 8, None, 7), 200)

    def test_hand_height_is_raised_over_the_tallest(self):
        self.assertEqual(Z({"CARRY_MM": 40}, 200, 8, 60, 7), 85)
        self.assertEqual(Z({"CARRY_MM": 100}, 200, 8, 28.5, 7), 108)

    def test_never_above_the_old_height(self):
        self.assertEqual(Z({"CARRY_AUTO": True}, 200, 8, 190, 7), 200)

    def test_tallest_reads_the_photo_and_the_list(self):
        floor = np.full((200, 200), 380.0, np.float32)
        depth = floor.copy()
        depth[50:90, 50:90] = 380 - 41  # 넘어져서 세워진 테이프. 목록에는 없다
        depth[150, 150] = 100  # 잡음 한 점
        o = {"item": "a", "size": [40, 40, 26], "flat": False}
        self.assertAlmostEqual(job.tallest({"objects": [o]}, depth, floor, [{"id": "a"}]), 41, places=0)
        self.assertEqual(job.tallest({"objects": [o]}, depth, floor, [{"id": "a", "size": [40, 40, 55]}]), 55)
        self.assertIsNone(job.tallest({"objects": [{**o, "item": None, "flat": True}]}, depth, floor, []))


if __name__ == "__main__":
    unittest.main()
