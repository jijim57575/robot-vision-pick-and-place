"""타이어처럼 굵고 가운데가 뚫린 물건의 가운데 찾기와 대기위치 2번 시험. 로봇과 카메라 없이 돈다."""

import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

SRC = Path(__file__).resolve().parent.parent / "src"
sys.path[:0] = [str(SRC / "app"), str(SRC / "vision"), str(SRC / "robot_sim")]
import app as robot_app  # noqa: E402
import job  # noqa: E402
import pick_engine  # noqa: E402
import pick_target  # noqa: E402


def rim(cx: float, cy: float, r: float, a0: float = 0, a1: float = 360) -> np.ndarray:
    t = np.radians(np.arange(a0, a1, 0.5))
    return np.column_stack([cx + r * np.cos(t), cy + r * np.sin(t)])


class KnownCircle(unittest.TestCase):
    def test_cut_by_corner(self) -> None:
        """반 바퀴만 보여도 굵기를 알면 가운데를 1 px 안으로 찾는다. 잡음 점이 섞여도 된다."""
        noise = np.random.default_rng(1).uniform((950, 0), (1270, 320), (60, 2))
        c, r = pick_target.known_circle(np.vstack([rim(1136, 136, 184, 50, 200), noise]), [184 * 2])
        self.assertLess(np.hypot(c[0] - 1136, c[1] - 136), 1.0)
        self.assertEqual(r, 184)

    def test_picks_matching_size(self) -> None:
        self.assertEqual(pick_target.known_circle(rim(600, 500, 150, 0, 170), [368, 300])[1], 150)

    def test_other_size_is_refused(self) -> None:
        self.assertIsNone(pick_target.known_circle(rim(600, 500, 120, 0, 200), [368]))

    def test_short_arc_is_refused(self) -> None:
        self.assertIsNone(pick_target.known_circle(rim(600, 500, 184, 0, 80), [368]))

    def test_arc_over_zero(self) -> None:
        self.assertAlmostEqual(pick_target.arc_deg(np.vstack([rim(0, 0, 50, 300, 360), rim(0, 0, 50, 0, 60)]), np.zeros(2)), 120, delta=1.5)


class Kind(unittest.TestCase):
    def test_big_character_or_tape_is_new(self) -> None:
        for label in (1, 2):
            self.assertEqual(job.true_class(label, [67.5, 67.5, 28]), job.NEW_CLASS)
            self.assertEqual(job.true_class(label, [42, 43, 27]), label)

    def test_tylenol_stays(self) -> None:
        self.assertEqual(job.true_class(3, [39, 70, 39]), 3)


class FakeDo:
    """켠 신호 조합을 차례로 적는 가짜 로봇."""

    def __init__(self) -> None:
        self.now, self.sent = [0] * 4, []

    def set_do(self, n: int, on: int) -> None:
        self.now[n] = on
        if on:
            self.sent.append(tuple(self.now))


class WideOpen(unittest.TestCase):
    def setUp(self) -> None:
        self.io = pick_engine._load_gripper_io(SRC)
        for name in ("DO_GAP_S", "DO_HOLD_S", "DO_STEP_S"):
            old = getattr(self.io, name)
            setattr(self.io, name, 0.0)
            self.addCleanup(setattr, self.io, name, old)
        wait, pick_engine.gripper_wait_s = pick_engine.gripper_wait_s, lambda root: 0.0
        self.addCleanup(setattr, pick_engine, "gripper_wait_s", wait)
        self.robot = FakeDo()
        self.gripper = self.io.RealGripper(self.robot, (0, 1, 2, 3), 1, 2)

    def test_thick_item(self) -> None:
        """대기 1번 → 대기 2번으로 더 벌리고 → 파지 2번으로 잡고 → 놓을 때는 대기 1번."""
        g, w = self.io.GRIP_SIGNALS, self.io.WAIT_SIGNALS
        pick_engine.open_for(self.gripper, 2, SRC)
        self.gripper.grip()
        self.gripper.release_once()
        self.assertEqual(self.robot.sent, [w[1], w[2], g[2], w[1]])

    def test_open_never_closes(self) -> None:
        """「그리퍼 열기」는 고른 번호의 벌리는 신호 하나만 보낸다."""
        pick_engine.open_for(self.gripper, 2, SRC, first=False)
        self.assertEqual(self.robot.sent, [self.io.WAIT_SIGNALS[2]])

    def test_tape_is_unchanged(self) -> None:
        pick_engine.open_for(self.gripper, 1, SRC)
        self.assertEqual(self.robot.sent, [self.io.WAIT_SIGNALS[1]])


class WhichWait(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for name in ("calibration", "gripper"):
            shutil.copytree(SRC / name, self.root / name, ignore=shutil.ignore_patterns("__pycache__", "captures"))
        (self.root / "app").mkdir()
        item = {"class": 2, "color": "#000000", "samples": [[1, 1, 1]], "on": True}
        items = [{**item, "id": "tire", "name": "타이어", "spots": ["c1"], "size": [67.5, 67.5, 28.5]}, {**item, "id": "tape", "name": "테이프", "spots": ["c2"], "size": [42, 43, 27]}]
        (self.root / "app" / "job.json").write_text(json.dumps({"spots": [], "items": items}), encoding="utf-8")
        self.app = robot_app.App(self.root, True)

    def test_only_thick_items_open_wide(self) -> None:
        self.assertAlmostEqual(self.app._own_grip("tire")["wide_mm"], 111 + 2 * 5.7)
        self.assertEqual(self.app._own_grip("tire")["grip"], 2)
        self.assertNotIn("wide_mm", self.app._own_grip("tape"))

    def test_saved_wait_wins(self) -> None:
        """「그리퍼 맞추기」에서 저장한 대기 번호가 굵기보다 앞선다."""
        path = self.root / "app" / "job.json"
        work = json.loads(path.read_text(encoding="utf-8"))
        work["items"][0]["wait"], work["items"][1]["wait"] = 1, 2
        path.write_text(json.dumps(work), encoding="utf-8")
        self.assertNotIn("wide_mm", self.app._own_grip("tire"))
        self.assertIn("wide_mm", self.app._own_grip("tape"))

    def test_changed_wait_position(self) -> None:
        (self.root / "app" / "grip_table.json").write_text('{"w2": 45}')
        self.assertAlmostEqual(self.app._own_grip("tire")["wide_mm"], 111 + 2 * 7)


if __name__ == "__main__":
    unittest.main()
