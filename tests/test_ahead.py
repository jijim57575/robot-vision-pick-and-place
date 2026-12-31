"""나르는 동안 다음 물건을 계산하는 기능: 이미 벌어졌는지 판단하기, 미리 만든 경로 보관하기."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "app"))
import pick_engine  # noqa: E402


def robot(di, do):
    return SimpleNamespace(status=lambda _port: {"input": di, "output": do})


GRIPPER = SimpleNamespace(_dos=(1, 0, 2, 3), _wait=(1, 0, 0, 0))  # 대기 1번은 DO 1만 켠다


class Ahead(unittest.TestCase):
    def test_open_only_when_signal_and_position_match(self):
        self.assertTrue(pick_engine._is_open(robot([1, 0, 0], [0, 1, 0, 0]), GRIPPER))
        self.assertFalse(pick_engine._is_open(robot([0, 0, 1], [0, 1, 0, 0]), GRIPPER))  # 벌어졌다는 신호가 없음
        self.assertFalse(pick_engine._is_open(robot([1, 0, 0], [1, 0, 0, 0]), GRIPPER))  # 다른 폭(대기 2번)으로 벌어져 있음
        self.assertFalse(pick_engine._is_open(SimpleNamespace(), GRIPPER))  # 신호를 못 읽음

    def test_kept_plan_cannot_move_the_robot(self):
        pick_engine.put_plan({"token": "a", "used": False, "real": True})
        kept = pick_engine.keep_plan()
        self.assertFalse(pick_engine.execute("a", True)["ok"])
        self.assertEqual(kept["token"], "a")
        pick_engine.discard()

    def test_late_position_is_read_again(self):
        """막 멈춘 로봇의 위치가 늦게 와도 기다렸다가 출발하고, 정말 벗어나 있으면 멈춘다."""
        def start(seen):
            place = lambda z: SimpleNamespace(x_mm=0.0, y_mm=0.0, z_mm=z)  # noqa: E731
            pick_engine._AWAY["pose"] = place(64.0)
            io = SimpleNamespace(to_tip=lambda _limits, pose: pose, SafetyError=RuntimeError)
            bot = SimpleNamespace(tool_pose=lambda: place(seen.pop(0) if len(seen) > 1 else seen[0]))
            pick_engine._require_start(io, bot, None, True)

        start([57.0, 61.0, 64.0])
        with self.assertRaises(RuntimeError):
            start([50.0])


if __name__ == "__main__":
    unittest.main()
