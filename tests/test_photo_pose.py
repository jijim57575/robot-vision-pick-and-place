"""촬영 자세 옮기기와 「칸이 타공판 끝에 걸림」 안내 시험. 로봇과 카메라 없이 돈다.

실행(저장소 폴더에서): python -m unittest discover -s tests -v
"""

import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

SRC = Path(__file__).resolve().parent.parent / "src"
sys.path.insert(0, str(SRC / "app"))
import app as robot_app  # noqa: E402
import job  # noqa: E402

W, H, HOLE_PX = 1280, 1024, 30


def plate(right: int = W, bright: bool = False) -> np.ndarray:
    """구멍 뚫린 판 사진. right(px) 오른쪽은 판이 없는 어두운 바닥. bright면 오른쪽 아래가 조명으로 하얗게 뜬다."""
    img = np.full((H, W), 110, np.uint8)
    for v in range(15, H, HOLE_PX):
        for u in range(15, W, HOLE_PX):
            cv2.circle(img, (u, v), 8, 30, -1)
    if bright:
        v, u = np.mgrid[0:H, 0:W]
        img = np.clip(img + 170.0 * np.exp(-(((u - 1100) / 300) ** 2 + ((v - 800) / 300) ** 2)), 0, 255).astype(np.uint8)
    img[:, right:] = 45
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


class PhotoPose(unittest.TestCase):
    def setUp(self) -> None:
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.root = Path(self.dir.name)
        shutil.copytree(SRC / "calibration", self.root / "calibration", ignore=shutil.ignore_patterns("__pycache__", "captures"))
        shutil.copytree(SRC / "gripper", self.root / "gripper", ignore=shutil.ignore_patterns("__pycache__", "captures"))
        (self.root / "app").mkdir()
        self.shots = self.root / "vision" / "captures"
        self.shots.mkdir(parents=True)
        shutil.copy(SRC / "vision" / "captures" / "floor_depth.tiff", self.shots)
        self.app = robot_app.App(self.root, True)
        self.eye = job.Eye(self.root)

    def spots(self, u: float, size: float | None = None) -> None:
        """칸 하나를 사진의 (u, 가운데)에 두고, 그 칸에 지름 size인 물건을 놓게 한다."""
        x, y = self.eye.on_plane(u, H / 2, robot_app.TABLE_Z_MM)
        x, y = self.eye.unseen(x, y)
        item = {"id": "a", "name": "물건", "class": 2, "color": "#000000", "samples": [[1, 1, 1]], "spots": ["c1"], "on": True, **({"size": [size, size, 28]} if size else {})}
        (self.root / "app" / "job.json").write_text(json.dumps({"spots": [{"id": "c1", "name": "1번", "x_mm": x, "y_mm": y}], "items": [item]}, ensure_ascii=False), encoding="utf-8")

    def off(self, img: np.ndarray) -> list[tuple[str, str]]:
        cv2.imwrite(str(self.shots / "table.png"), img)
        return [(o["side"], o["to"]) for o in self.app._spots_off_plate()]

    def test_spot_inside_plate(self) -> None:
        self.spots(900)
        self.assertEqual(self.off(plate(1200)), [])

    def test_spot_over_right_edge(self) -> None:
        self.spots(1140)
        self.assertEqual(self.off(plate(1200)), [("오른쪽", "왼쪽")])

    def test_bigger_item_needs_more_room(self) -> None:
        """테이프는 들어가지만 타이어는 걸치는 자리."""
        self.spots(1075)
        self.assertEqual(self.off(plate(1200)), [])
        self.spots(1075, 67.5)
        self.assertEqual(self.off(plate(1200)), [("오른쪽", "왼쪽")])

    def test_bright_light_is_not_edge(self) -> None:
        self.spots(1000)
        self.assertEqual(self.off(plate(bright=True)), [])

    def test_side_outside_photo_is_unknown(self) -> None:
        """사진 밖으로 나간 쪽은 판 밖이라고 하지 않는다."""
        self.spots(1240)
        self.assertEqual(self.off(plate()), [])

    def test_no_holes_no_warning(self) -> None:
        self.spots(900)
        self.assertEqual(self.off(np.full((H, W, 3), 110, np.uint8)), [])

    def ask(self, app, **body) -> str:
        with self.assertRaises(robot_app.Reply) as e:
            app.nudge_home({"confirm": True, "estop_ok": True, **body})
        return e.exception.reason

    def test_straight_with_sideways_is_refused(self) -> None:
        """로봇에 연결하기 전에 막는다."""
        self.app._wait_pose_problem = lambda: self.fail("로봇에 연결하려 했다")
        self.assertIn("같이 할 수 없습니다", self.ask(self.app, dx=0, dy=20, straight=True))

    def test_straight_with_up_down_is_allowed(self) -> None:
        self.app._wait_pose_problem = lambda: "여기까지 옴"
        self.assertEqual(self.ask(self.app, dx=10, dy=0, straight=True), "여기까지 옴")

    def test_too_far_and_nothing(self) -> None:
        self.assertIn("30 mm", self.ask(self.app, dx=31, dy=0))
        self.assertIn("30 mm", self.ask(self.app))

    def test_practice_mode_never_moves(self) -> None:
        self.assertIn("실제 장비 모드", self.ask(robot_app.App(self.root, False), dx=5))


if __name__ == "__main__":
    unittest.main()
