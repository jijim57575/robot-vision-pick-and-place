"""반복 시험: 되돌릴 자리가 겹치지 않는지, 성공률을 부풀리지 않는지 확인한다."""

import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "app"))
import repeat  # noqa: E402


class Eye:
    """1 mm가 5 px인 똑바른 카메라."""

    def __init__(self, _root):
        pass

    def px_per_mm(self):
        return 5.0

    def on_table(self, _floor, u, v):
        return u / 5, v / 5

    def unseen(self, x, y):
        return x, y


class Repeat(unittest.TestCase):
    def test_places_never_touch(self):
        sizes, spots = [21.5, 21.5, 34.0], [{"x_mm": 225.0, "y_mm": y} for y in (25.0, 99.0, 173.0)]
        with mock.patch.object(repeat.job, "Eye", Eye):
            for seed in range(30):
                got = repeat.scatter(Path(), np.ones((1024, 1280)), sizes, spots, sizes, lambda x, y: x > 30, seed)
                self.assertIsNotNone(got)
                for i, a in enumerate(got):
                    self.assertGreater(a[0], 30)
                    self.assertGreaterEqual(min(a[0], a[1], 256 - a[0], 204.8 - a[1]), sizes[i] + repeat.EDGE_MM[-1] - 0.1)
                    self.assertTrue(all(math.dist(a, b) >= sizes[i] + sizes[j] + repeat.GAP_MM for j, b in enumerate(got) if j != i))
                    self.assertTrue(all(math.dist(a, (s["x_mm"], s["y_mm"])) >= repeat.SPOT_FAR_MM for s in spots))
            self.assertIsNone(repeat.scatter(Path(), np.ones((1024, 1280)), sizes, spots, sizes, lambda *_: False, 1))

    def test_rate_counts_every_stop(self):
        with tempfile.TemporaryDirectory() as d:
            root, info = Path(d), {"물건 수": 3}
            repeat.finished(root, "a", **info, **{"맞게 담은 수": 3, "확인까지(초)": 60, "담은 시간(초)": 50})
            repeat.stopped(root, "b", "놓지 못함", False, **info, **{"맞게 담은 수": 1})
            repeat.stopped(root, "c", "놓지 못함", False, **info, **{"맞게 담은 수": 1})
            repeat.finished(root, "c", **info, **{"맞게 담은 수": 3, "확인까지(초)": 200, "담은 시간(초)": 190})
            repeat.stopped(root, "d", "정지했습니다", True, **info, **{"맞게 담은 수": 0})
            got = repeat.summary(repeat.rows(root))
            self.assertEqual((got["tries"], got["good"], got["rate"], got["human"]), (3, 1, 33, 1))
            self.assertEqual((got["time"], got["items"], got["right"]), (60, 9, 7))  # 멈췄다 끝낸 회의 시간은 평균에 넣지 않는다


class Told(unittest.TestCase):
    """로봇이 놓은 자리의 물건을 못 알아봤을 때만, 자리와 크기가 맞으면 놓은 물건으로 본다."""

    ITEM = {"id": "tire", "name": "타이어", "class": 2, "size": [60.0, 60.0, 20.0]}

    def look(self, side, u=250.0, other=None, item=None):
        import cv2

        class Cam(Eye):
            k, t = {"fx": 500.0}, np.array([[0, 0, 0, 0]] * 2 + [[0, 0, 0, 120.0]] + [[0, 0, 0, 1]])

            def seen(self, x, y):
                return x, y

            def spot_pixel(self, s, _floor):
                return s["x_mm"] * 5, s["y_mm"] * 5, 0.0

            def to_pixel(self, x, y, _z):
                return x * 5, y * 5

        r = round(side * 2.5)
        region = cv2.circle(np.zeros((500, 500), np.uint8), (round(u), 250), r, 1, -1)
        o = {"region": region, "u": u, "v": 250.0, "rect": ((u, 250), (2 * r, 2 * r), 0.0)}
        floor = np.full((500, 500), 120.0)
        repeat.job.tell_placed([o], floor - 20 * region, floor, [item or self.ITEM], Cam(None), [{"x_mm": 50.0, "y_mm": 50.0, "item": "tire"}], lambda _o: other)
        return o.get("told")

    def test_trust_only_when_place_and_size_fit(self):
        self.assertEqual(self.look(60), "tire")
        self.assertIsNone(self.look(20))  # 너무 작다
        self.assertIsNone(self.look(60, u=350.0))  # 자리에서 벗어났다
        self.assertIsNone(self.look(60, other={"id": "gray"}))  # 등록한 다른 물건으로 알아봤다


if __name__ == "__main__":
    unittest.main()
