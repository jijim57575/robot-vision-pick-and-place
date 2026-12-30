"""조명이 달라도 같은 회색으로 보고, 회색을 검정으로 보지 않는지 확인한다. 값은 12월 30일 실제 사진에서 잰 것이다."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "app"))
import job  # noqa: E402

JOB = {"items": [
    {"id": "black", "name": "검정 테이프", "class": 2, "samples": [[26.4, 4.3, 15.1], [5.4, 0.8, 0.9], [18.7, 2.3, 1.0]], "spots": [], "on": True},
    {"id": "gray", "name": "회색 테이프", "class": 2, "samples": [[57.4, 3.5, 4.2]], "size": [42.4, 43.3, 27.7], "spots": [], "on": True},
]}


class SameGray(unittest.TestCase):
    def name(self, color, with_gray=True):
        items = JOB["items"] if with_gray else JOB["items"][:1]
        found = job.match({"items": items}, 2, color, [42.3, 43.6, 27.3])
        return found and found["name"]

    def test_gray_under_the_lamp(self):
        for color in ([85.2, 3.4, 0.0], [59.3, 3.8, 4.5], [46.0, 3.0, 3.0]):
            self.assertEqual(self.name(color), "회색 테이프")

    def test_gray_is_not_black(self):
        for color in ([46.0, 3.0, 3.0], [57.4, 3.5, 4.2], [85.2, 3.4, 0.0]):
            self.assertIsNone(self.name(color, with_gray=False))


if __name__ == "__main__":
    unittest.main()
