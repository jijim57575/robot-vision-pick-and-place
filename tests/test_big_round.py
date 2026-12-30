"""타이어처럼 굵고 가운데가 뚫린 물건의 가운데 찾기와 대기위치 2번 시험. 로봇과 카메라 없이 돈다."""

import ast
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

    def test_always_wait_2(self) -> None:
        """벌리고 놓을 때 늘 대기 2번을 두 번씩 보내고, 닫는 신호는 보내지 않는다."""
        w = self.io.WAIT_SIGNALS[2]
        self.gripper = self.io.RealGripper(self.robot, (0, 1, 2, 3), self.io.WAIT_PRESET, 2)
        pick_engine.open_for(self.gripper, None, SRC)
        self.gripper.grip()
        self.gripper.release()
        self.assertEqual(self.robot.sent, [w, w, self.io.GRIP_SIGNALS[2], w, w])

    def test_tape_uses_wait_1(self) -> None:
        """물건에 정한 대기 번호로 처음 벌릴 때와 놓을 때 모두 벌린다."""
        class Io:
            RealGripper, WAIT_SIGNALS, GRIP_SIGNALS = self.io.RealGripper, self.io.WAIT_SIGNALS, self.io.GRIP_SIGNALS
            connect_gripper = staticmethod(lambda real, limits, robot, name: self.io.RealGripper(robot, (0, 1, 2, 3), 2, 1))
        load, pick_engine._load_gripper_io = pick_engine._load_gripper_io, lambda root: Io
        self.addCleanup(setattr, pick_engine, "_load_gripper_io", load)
        g = pick_engine.connect_gripper(True, None, self.robot, SRC, "테이프", 1, 1)
        pick_engine.open_for(g, None, SRC)
        g.grip()
        g.release()
        w = self.io.WAIT_SIGNALS[1]
        self.assertEqual(self.robot.sent, [w, w, self.io.GRIP_SIGNALS[1], w, w])

    def test_chosen_number_is_for_once(self) -> None:
        w = self.io.WAIT_SIGNALS
        pick_engine.open_for(self.gripper, 2, SRC)
        self.gripper.release_once()
        self.assertEqual(self.robot.sent, [w[2], w[2], w[1]])


class GripDoubt(unittest.TestCase):
    """놓은 물건이 사진에 없으면 사람이 그리퍼를 볼 때까지 움직이지 않는다."""

    def test_stays_until_confirmed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ("calibration", "gripper", "vision", "motion", "robot_sim"):
                shutil.copytree(SRC / name, root / name, ignore=shutil.ignore_patterns("__pycache__", "*.pt", "*.npz", "captures"))
            (root / "app").mkdir()
            shutil.copy(SRC / "settings.json", root)
            app = robot_app.App(root, True)
            app._failed_checks = lambda: 0
            app._doubt_path().write_text("주황 테이프: 안 보입니다", encoding="utf-8")
            for again in range(2):
                out = app.prepare({"auto": True})
                self.assertEqual((out["ok"], out["stage"]), (False, "그리퍼"))
            app.grip_empty({"confirm": True, "estop_ok": True})
            self.assertEqual(app._grip_doubt(), "")


class GripSignals(unittest.TestCase):
    """그리퍼가 DI로 보내는 오류를 읽는다."""

    def said(self, di: list[int], opened: bool = False) -> str:
        class Robot:
            def status(self, topic: str) -> dict:
                return {"input": di + [0] * 5, "output": [1, 0, 0, 0, 0, 0, 0, 0]}
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "app").mkdir()
            why = pick_engine.check_grip(Path(tmp), Robot(), "놓은 뒤", opened)
            self.assertIn("DI", (Path(tmp) / "app" / "status_log.jsonl").read_text(encoding="utf-8"))
            return why

    def test_error_stops(self) -> None:
        self.assertIn("오류", self.said([0, 0, 1]))

    def test_no_error(self) -> None:
        for di in ([1, 0, 0], [0, 1, 0], [0, 0, 0]):
            self.assertEqual(self.said(di), "")

    def test_open_needs_done_signal(self) -> None:
        old, pick_engine.OPEN_DONE_S = pick_engine.OPEN_DONE_S, 0.0
        self.addCleanup(setattr, pick_engine, "OPEN_DONE_S", old)
        self.assertEqual(self.said([1, 0, 0], True), "")
        self.assertIn("벌어졌다는 신호", self.said([0, 0, 0], True))

    def test_grip_fail_signal_does_not_stop(self) -> None:
        """잘 물고도 「잡기 실패」가 올 수 있다. 닫은 뒤에는 멈추지 않는다."""
        class Robot:
            def status(self, topic: str) -> dict:
                return {"input": [0, 0, 1, 0, 0, 0, 0, 0], "output": [0, 0, 0, 1]}
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "app").mkdir()
            self.assertEqual(pick_engine.check_grip(Path(tmp), Robot(), "닫은 뒤"), "")

    def test_open_is_sent_once_more(self) -> None:
        """오류가 켜져 있으면 벌리는 신호를 한 번 더 보내고, 그때 벌어지면 그대로 간다."""
        old, pick_engine.OPEN_DONE_S = pick_engine.OPEN_DONE_S, 0.0
        self.addCleanup(setattr, pick_engine, "OPEN_DONE_S", old)
        for after, said in (([1, 0, 0], ""), ([0, 0, 1], "한 번 더 보냄")):
            state = {"di": [0, 0, 1], "sent": 0}

            class Robot:
                def status(self, topic: str) -> dict:
                    return {"input": state["di"] + [0] * 5, "output": [1, 0, 0, 0]}

            def again() -> None:
                state.update(di=after, sent=state["sent"] + 1)
            with tempfile.TemporaryDirectory() as tmp:
                (Path(tmp) / "app").mkdir()
                why = pick_engine.check_grip(Path(tmp), Robot(), "내려가기 전 벌린 뒤", True, again)
            self.assertEqual(state["sent"], 1)
            self.assertTrue(said in why if said else why == "")

    def test_unknown_robot(self) -> None:
        self.assertIsNone(pick_engine.grip_signals(object()))


class AfterCheck(unittest.TestCase):
    """담기지 않았을 때 다음 물건으로 넘어가지 않는다."""

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "app").mkdir()
        item = {"class": 2, "color": "#000000", "samples": [[1, 1, 1]], "on": True, "spots": []}
        (root / "app" / "job.json").write_text(json.dumps({"spots": [], "items": [{**item, "id": "orange", "name": "주황"}]}), encoding="utf-8")
        for name in ("calibration", "gripper"):
            shutil.copytree(SRC / name, root / name, ignore=shutil.ignore_patterns("__pycache__", "captures"))
        self.app = robot_app.App(root, True)

    def run_of(self, reason: str) -> dict:
        r = {"item": "주황", "spot": "c2", "slot": "2번", "seen": False, "ok": True, "reason": reason}
        self.app.runs.append(r)
        return r

    def test_visible_item_is_retried_once(self) -> None:
        for why in self.app.RETRY:
            self.app.runs.clear()
            self.assertEqual(self.app._after_check([self.run_of(f"{why}: 설명")])["item"], "orange")
            self.assertIn("두 번", self.app._after_check([self.run_of(f"{why}: 설명")])["stop"])

    def test_anything_else_stops(self) -> None:
        for why in ("사진에 안 보임", "알아보지 못함", "다른 물건으로 보임", "윤곽을 못 찾음"):
            self.app.runs.clear()
            self.assertIn("stop", self.app._after_check([self.run_of(f"{why}: 설명")]))

    def test_all_good(self) -> None:
        self.assertEqual(self.app._after_check([]), {})


class GripNumber(unittest.TestCase):
    def test_thick_items_use_grip_2(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ("calibration", "gripper"):
                shutil.copytree(SRC / name, root / name, ignore=shutil.ignore_patterns("__pycache__", "captures"))
            (root / "app").mkdir()
            item = {"class": 2, "color": "#000000", "samples": [[1, 1, 1]], "on": True}
            items = [{**item, "id": "tire", "name": "타이어", "spots": [], "size": [67.5, 67.5, 28.5]}, {**item, "id": "tape", "name": "테이프", "spots": [], "size": [42, 43, 27]}]
            (root / "app" / "job.json").write_text(json.dumps({"spots": [], "items": items}), encoding="utf-8")
            app = robot_app.App(root, True)
            self.assertEqual(app._own_grip("tire"), {"grip": 2})
            self.assertEqual(app._own_grip("tape"), {"wait": 1})



class StandInFront(unittest.TestCase):
    """「잡기 직전에 멈추기」는 칸에 놓인 물건에도 갈 수 있어야 한다."""

    def row(self, x0: int, x1: int, y0: int, y1: int, **more) -> dict:
        return {"item": "a", "inside": True, "flat": False, "state": "placed", "outline": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], **more}

    def test_placed_is_fine(self) -> None:
        self.assertTrue(job.can_hold(self.row(100, 300, 100, 300)))

    def test_known_circle_cut_by_edge(self) -> None:
        self.assertTrue(job.can_hold(self.row(956, 1337, 757, 1137, inside=False, state="edge")))

    def test_clipped_outline_has_no_center(self) -> None:
        self.assertFalse(job.can_hold(self.row(1100, 1279, 300, 640, inside=False, state="edge")))




class GrayIsNotBlack(unittest.TestCase):
    """12/30 회색 3D 출력물을 검정 테이프로 봤다. 색값은 모두 실제 사진에서 나왔다."""
    BLACK = ([26.4, 4.3, 15.1], [5.4, 0.8, 0.9], [18.7, 2.3, 1.0])

    def gap(self, seen: list[float]) -> float:
        return min(job.color_gap(seen, s) for s in self.BLACK)

    def test_gray_print(self) -> None:
        for seen in ([46.1, 3.0, 4.3], [49.5, 3.4, 4.2], [59.6, 3.6, 4.4]):
            self.assertGreater(self.gap(seen), job.COLOR_MAX)

    def test_black_tape(self) -> None:
        for seen in ([3.7, 0.2, 0.3], [15.1, 1.3, 4.3], [18.3, 0.5, 9.1]):
            self.assertLess(self.gap(seen), job.COLOR_MAX)


class NoTwins(unittest.TestCase):
    def test_no_method_is_defined_twice(self) -> None:
        """같은 이름을 두 번 쓰면 앞의 것이 말없이 사라진다. 「새 버전 적용」이 그렇게 안 된 적이 있다(12/30)."""
        for path in SRC.rglob("*.py"):
            tree = ast.parse(path.read_text(encoding="utf-8"))
            for box in [tree, *(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef))]:
                names = [n.name for n in box.body if isinstance(n, ast.FunctionDef)]
                self.assertEqual(sorted({n for n in names if names.count(n) > 1}), [], path.name)


if __name__ == "__main__":
    unittest.main()