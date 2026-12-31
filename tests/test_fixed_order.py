"""고정 주문: 저장한 뒤 다시 읽어도 남는지, 켰을 때만 칸이 정해지는지 확인한다."""

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "app"))
import job  # noqa: E402
import orders  # noqa: E402

JOB = {"spots": [{"id": f"c{n}", "name": f"{n}번"} for n in (1, 2, 3)], "items": [{"id": "g", "name": "회색"}, {"id": "t", "name": "타이어"}]}


class Fixed(unittest.TestCase):
    def test_kept_and_used_only_when_on(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            self.assertEqual(job.fixed_want(JOB, root), {})
            orders.set_fixed(root, True, ["회색", "", "타이어"], ["회색", "타이어"])
            self.assertEqual(job.fixed_want(JOB, root), {"c1": "g", "c3": "t"})
            orders.set_fixed(root, False, ["회색", "", "타이어"], ["회색", "타이어"])
            self.assertEqual(job.fixed_want(JOB, root), {})
            self.assertEqual(orders.fixed(root)["names"], ["회색", "", "타이어"])
            with self.assertRaises(orders.OrderError):
                orders.set_fixed(root, True, ["", "", ""], ["회색"])
            with self.assertRaises(orders.OrderError):
                orders.set_fixed(root, True, ["모름", "", ""], ["회색"])


if __name__ == "__main__":
    unittest.main()
