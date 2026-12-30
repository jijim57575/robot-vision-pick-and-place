"""주문 지우기와, 옆 물건에 안 닿게 놓는 순서·각도 시험."""

import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
sys.path[:0] = [str(SRC / "app")]
import job  # noqa: E402
import orders  # noqa: E402

SPOTS = [{"id": f"c{n}", "x_mm": x, "y_mm": -213.4} for n, x in ((1, 295.6), (2, 221.6), (3, 147.6))]


class Orders(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.ids = [orders.add(self.root, "가", ["타이어"], ["1번"], ["타이어"])["id"] for _ in range(3)]

    def test_remove_keeps_a_copy_and_number(self) -> None:
        orders.mark(self.root, self.ids[2], orders.CANCEL)
        self.assertEqual(orders.remove(self.root, [self.ids[2]]), 1)
        self.assertEqual([o["id"] for o in orders.listing(self.root)], self.ids[:2])
        self.assertIn(self.ids[2], (self.root / "app/orders/deleted.csv").read_text(encoding="utf-8-sig"))
        self.assertNotIn(orders.add(self.root, "가", ["타이어"], ["1번"], ["타이어"])["id"], self.ids)

    def test_working_order_stays(self) -> None:
        orders.mark(self.root, self.ids[0], orders.DOING)
        with self.assertRaises(orders.OrderError):
            orders.remove(self.root, self.ids)
        self.assertEqual(len(orders.listing(self.root)), 3)


class Place(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "calibration").mkdir()
        (root / "calibration" / "robot.json").write_text(json.dumps({"tool_rotation_deg": [-180, 0, -95.16]}))
        shutil.copy(SRC / "settings.json", root)
        self.make = lambda r, spin=True: job.PlaceOrder(root, dict(zip(("c1", "c2", "c3"), r)), dict.fromkeys(("c1", "c2", "c3"), spin))

    def test_middle_is_never_last(self) -> None:
        """타이어 셋: 가운데 칸을 마지막에 남기지 않고, 모든 칸을 넉넉하게 채운다."""
        p, filled, left = self.make([33.75] * 3), [], SPOTS[:]
        while left:
            s = max(left, key=lambda s: p.worst(s, filled, left))
            self.assertEqual(p.best(s, filled)[0], job.ROOM_GOOD_MM)
            filled, left = [*filled, s], [t for t in left if t is not s]
        self.assertNotEqual(filled[-1]["id"], "c2")

    def test_between_two_tires_is_refused(self) -> None:
        self.assertEqual(self.make([33.75] * 3).turns(SPOTS[1], [SPOTS[0], SPOTS[2]]), [])

    def test_only_round_items_turn(self) -> None:
        self.assertEqual(self.make([21.5] * 3, False).best(SPOTS[1], [SPOTS[2]])[1], 0)


if __name__ == "__main__":
    unittest.main()
