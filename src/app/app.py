"""픽앤플레이스 앱 — 각 단계 결과를 읽어 점검하고, 촬영 → 검출 → 경로 → 확인 → 동작으로 물체를 집어 옮긴다.

실행: python app.py            연습 모드 (연습 장면·연습 로봇·연습 그리퍼. 아무것도 움직이지 않는다)
      python app.py real       실제 장비 모드 (카메라, HCR-3A, 그리퍼. 조가 스스로 실행한다)
      python app.py real nooffset   calibration 보정(offset.json)이 있어도 빼고 간다. offset.json이 없으면 nooffset 없이도 보정 없이 가고, 준비 점검 M7이 경고로 알린다
      --port 8765                다른 포트로 연다
      --no-browser               브라우저를 자동으로 열지 않는다
- 이 컴퓨터(127.0.0.1)에서만 열린다. 화면은 app/ 폴더, API는 /api/ 아래다
- 로봇은 화면의 「동작」(경로 검사 통과 + 비상정지 확인 + 확인 번호)과 「촬영 대기 자세로 보내기」에서만 움직인다
- 한 번에 한 요청만 실행한다. 실행 중 다른 요청은 「실행 중」으로 거절한다
- 놓을 곳은 클래스마다 motion place.json의 한 자리다. 앱은 그 파일을 고치지 않는다
- 실제 장비 모드는 「동작」 한 번마다 demo_log.csv에 한 줄을 더한다(시연 기록). 연습 모드는 demo_log.csv를 건드리지 않는다
"""

import frozen

frozen.keep()  # 다른 파일을 불러오기 전에 부른다

import csv
import re
import importlib.util
import io
import os
import subprocess
import json
import math
import sys
import threading
import time
import traceback
import webbrowser
import zipfile
from datetime import datetime
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import ModuleType
from typing import ClassVar
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

import clearance
import files
import grasp_view
import job
import orders
import lights
import pick_engine
import readiness
import repeat

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent  # src/
APP_DIR = HERE / "web"
FIXED_WHO = "고정 주문"  # 고정 주문으로 만든 주문의 주문자 칸. 시험 결과는 이 주문만 센다
CARRY_TOP_MM = 192  # 옮길 때 원래 높이(작업대에서 mm). motion/move_path.py의 SAFE_Z_MM 200에서 작업대 높이 약 8을 뺀 값
SPEED_LOW_MM_S, SPEED_TOP_MM_S = 10, 100  # 화면에서 고를 수 있는 이동 속도
HOME_RZ_DEG = -95.16  # 촬영 자세의 손목 각도. 사진 각도와는 상관없고, 집기 시험을 통과한 턱 방향을 그대로 쓴다
TABLE_Z_MM = 7.6  # 작업대(타공판) 윗면의 로봇 좌표 높이. 카메라가 처지기 전 빈 작업대 사진에서 잰 값
HOST = "127.0.0.1"
PORT = 8765
LEARN_MIN = 4  # 학습에 필요한 사진 수. vision/learn.py의 MIN_LESSONS와 같다
PACK_MAX = 400 * 1024 * 1024  # 「가져오기」로 받는 파일의 크기 상한
EDGE_MM = 7.0  # 물건 테두리 안쪽으로 이만큼의 띠가 매끈하면 물건이 타공판 밖으로 걸친다. 구멍 간격(6 mm)보다 넓어야 한다
SMOOTH = 8.0  # 구멍 무늬의 세기(밝기 0~255의 표준편차)가 이보다 작으면 타공판이 아니다
ERROR_KEY = re.compile(r"\d{8}/\d{6}_\d{1,2}")
SHOT_KEEP_S = 6.0  # 반복 시험에서 확인 사진을 다음 일에 이어 쓰는 시간
ODD_STATES = ("unknown", "edge", "tall", "size", "shape")  # 못 알아봤거나 이대로는 못 집는 물건
PACK_NAME = re.compile(r"(lessons|photos/\d{8})/[0-9_a-z]{1,40}\.(jpg|png|json)")
BODY_MAX = 64 * 1024
OBJECT_MM = 3.0  # 연습 장면 지우기: 바닥보다 이만큼 높거나 depth가 빈 픽셀을 물체로 본다
BORN = time.time_ns()  # 화면이 앱이 다시 켜졌는지 알아보는 번호
THIN_WAIT = 1  # BIG_MM보다 가는 물건(테이프)은 대기위치 1번(38 mm)으로 벌리고, 나머지는 2번(43.7 mm)으로 벌린다
BIG_MM, BIG_GRIP = 53, 2  # 이보다 굵은 물건은 파지위치 2번으로 잡는다. JRT 프로그램의 2번에 타이어용 폭을 저장해 두었다. 「장비 시험」에 파지위치 표를 적으면 그 표를 따른다
BUSY = "실행 중입니다. 지금 실행이 끝난 뒤 다시 누르세요."
NOT_CONFIRMED = "확인이 빠졌습니다. 비상정지 버튼 옆에 사람이 있는지 확인하고 다시 누르세요. 로봇은 움직이지 않았습니다."


class Reply(Exception):
    """요청을 여기서 끝내고 학생 말 한 줄로 답한다(로봇·파일은 그대로)."""

    def __init__(self, reason: str, status: int = 200) -> None:
        super().__init__(reason)
        self.reason, self.status = reason, status


def _load(path: Path, name: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise Reply(f"{path.as_posix()}가 없습니다.")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def erase_target(sample_dir: Path, u: float, v: float) -> int:
    """연습 장면에서 (u, v)에 있는 물체를 바닥으로 지운다(로봇이 옮긴 것처럼). 지운 픽셀 수를 돌려준다.

    물체 = 바닥 depth보다 OBJECT_MM 이상 높거나 depth가 빈 픽셀 중 바깥 윤곽이 (u, v)를 둘러싼 덩어리. 옆 물체와 붙어 있으면 함께 지워진다.
    """
    color = cv2.imread(str(sample_dir / "scene_color.png"))
    depth = cv2.imread(str(sample_dir / "scene_depth.tiff"), cv2.IMREAD_UNCHANGED)
    floor = cv2.imread(str(sample_dir / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED)
    if color is None or depth is None or floor is None:
        raise Reply("연습 장면 파일(scene_color.png, scene_depth.tiff, floor_depth.tiff)이 없습니다. 「새 장면」으로 다시 시작하세요.")
    with np.errstate(invalid="ignore"):
        raised = ~np.isfinite(depth) | (floor - depth > OBJECT_MM)
    raised = cv2.morphologyEx(raised.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    # 테이프처럼 가운데가 뚫린 물체도 찾도록, 바깥 윤곽 안에 (u, v)가 들어가는 덩어리 중 가장 큰 것을 구멍까지 채운다
    contours, _ = cv2.findContours(raised, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    around = [c for c in contours if cv2.pointPolygonTest(c, (float(u), float(v)), False) >= 0]
    if not around:
        raise Reply(f"연습 장면의 (u {u:.0f}, v {v:.0f})에서 물체를 찾지 못해 지우지 못했습니다. 「새 장면」으로 다시 시작하세요.")
    solid = cv2.drawContours(np.zeros_like(raised), [max(around, key=cv2.contourArea)], -1, 1, cv2.FILLED)
    mask = cv2.dilate(solid, np.ones((21, 21), np.uint8)) > 0
    new_color, new_depth = pick_engine.erase_object(color, depth, floor, mask)
    cv2.imwrite(str(sample_dir / "scene_color.png"), new_color)
    cv2.imwrite(str(sample_dir / "scene_depth.tiff"), new_depth)
    return int(mask.sum())




def photo_fill(photo: Path, mask: Path) -> str | None:
    """작업대에 펼친 사진에서 목표 물체를 들어낸 자리를 덮을 색(#rrggbb): 마스크 바깥 둘레 띠(폭 7 px)의 가운데 값.

    마스크(vision target_mask.png)가 없거나 비었거나 사진과 크기가 다르면 None이고, 그러면 디지털 트윈은 사진 속 물체를 옮기지 않는다.
    """
    img, region = cv2.imread(str(photo)), cv2.imread(str(mask), cv2.IMREAD_GRAYSCALE)
    if img is None or region is None or region.shape != img.shape[:2]:
        return None
    ring = (cv2.dilate(region, np.ones((15, 15), np.uint8)) > 0) & (region == 0)
    if not region.any() or not ring.any():
        return None
    b, g, r = (int(v) for v in np.median(img[ring], axis=0))
    return f"#{r:02x}{g:02x}{b:02x}"


def twin_objects(csv_path: Path, k: dict, t: np.ndarray, target_uv: tuple[float, float] | None) -> list[dict]:
    """vision objects.csv의 물체마다 베이스 좌표 (가운데 X, Y, 위Z), 크기, 긴 쪽 방향. depth가 없는 물체는 뺀다.

    디지털 트윈 그림용 근사다: 크기는 √넓이(px)를 mm로 바꾼 한 변, 방향은 사진의 긴 쪽 각도를 베이스로 옮긴 것.
    """
    if not csv_path.exists():
        return []

    def to_base(u: float, v: float, z: float) -> np.ndarray:
        return t[:3, :3] @ np.array([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z]) + t[:3, 3]

    out = []
    with open(csv_path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            u, v, z_top, angle, area = (float(row[c]) for c in ("u", "v", "z_top_mm", "angle_deg", "area_px"))
            if not math.isfinite(z_top):
                continue
            c = to_base(u, v, z_top)
            a = math.radians(angle)
            d = to_base(u + 10 * math.cos(a), v + 10 * math.sin(a), z_top) - c
            out.append({
                "no": int(row["no"]), "u": u, "v": v, "class": row["class"], "score": float(row["score"]),
                "x_mm": round(float(c[0]), 1) + 0.0, "y_mm": round(float(c[1]), 1) + 0.0, "z_top_mm": round(float(c[2]), 1) + 0.0,
                "size_mm": round(math.sqrt(area) * z_top / k["fx"], 1), "yaw_deg": round(math.degrees(math.atan2(d[1], d[0])), 1) + 0.0,
                "target": target_uv is not None and abs(u - target_uv[0]) <= 1 and abs(v - target_uv[1]) <= 1,
            })
    return out


def _read_json(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _confirmed(body: dict) -> None:
    if body.get("estop_ok") is not True or body.get("confirm") is not True:
        raise Reply(NOT_CONFIRMED)


class App:
    """요청 하나를 처리하는 함수들과 실행 사이에 남는 상태(옮긴 수, 연습 장면 재사용)."""

    def __init__(self, root: Path, real: bool, nooffset: bool = False) -> None:
        self.root, self.real, self.nooffset = Path(root), real, nooffset
        self.lock = threading.Lock()
        self.placed_at = 0.0
        self.shot_at = 0.0  # 옮길 것이 없다고 확인한 사진을 찍은 때
        self.ahead: dict | None = None  # 로봇이 나르는 동안 미리 계산한 다음 물건
        self.moved = 0
        self.reuse_scene = False  # 연습: 옮긴 물체를 지운 장면을 다시 검출한다(새로 만들면 물체가 되살아난다)
        self.scene = 0  # 연습 장면 번호. 장면의 목표 물체를 다 옮기면 다음 번호로 넘어간다
        self.target_path: Path | None = None
        self.run_all = _load(self.root / "gripper" / "run_all.py", "_app_app_run_all")
        self.log_demo = real  # 실제 장비 실행만 시연 기록에 남긴다. 연습 모드는 demo_log.csv를 쓰지 않는다
        self.demo = datetime.now().strftime("%Y-%m-%d %H:%M")  # 앱을 켠 시각이 시연 하나의 이름이다
        self.demo_runs = 0
        self.stage_s: dict[str, float] = {}
        self.camera_light, self.camera_last = lights.CameraLight(), None  # 상태등: 카메라 응답 기록, 마지막으로 읽은 카메라 상태
        self.stage = ""  # 지금 도는 비전 단계 이름. 화면의 진행 표시가 읽는다
        self.learning: dict = {"on": False, "step": 0, "all": 0, "say": "", "kind": ""}  # 새 물건 학습 진행
        self.hold_item: str | None = None  # 그리퍼를 맞추는 물건 id
        self.auto: dict = {}  # 자동 촬영 진행: 물건, 자리, 로봇이 놓은 곳, 모은 사진 수
        self.cal: dict = {}  # 위치 보정 진행 상태
        self.born, self.odd_shot = time.time(), 0.0  # 앱을 켠 때, 오류 모음에 마지막으로 남긴 사진의 시각
        self.runs: list[dict] = []  # 앱을 켠 뒤 「동작」 한 번마다 한 줄. 작업자·「작업 기록」 화면이 쓴다

    # ---------- 경로·파일 ----------

    def _robot(self):
        robot_io = pick_engine.load_robot_io(self.root)
        return robot_io, robot_io.load_limits(self.root / "calibration" / "robot.json")

    def _stages(self) -> list[tuple[str, Path, list[str], list[Path]]]:
        d8 = self.root / "gripper"
        plan = [
            (name, (d8 / folder).resolve(), [*args, "job"] if name == "검출" else args, [(d8 / out).resolve() for out in outs])
            for name, folder, args, outs in self.run_all.stage_plan(self.real, self.scene)[:3]  # 4단계(모션)는 pick_engine이 한다
        ]
        return plan[1:] if self.reuse_scene and not self.real else plan

    # ---------- 점검 ----------

    def state(self, _body: dict) -> dict:
        return {
            "ok": True, "real": self.real, "busy": self.lock.locked(), "moved": self.moved, "doubt": self._grip_doubt(), "stage": self.stage, "where": pick_engine.NOW["where"], "speed": self._speed(), "speed_max": SPEED_TOP_MM_S,
        }

    def _speed(self) -> float | None:
        return (_read_json(self.root / "app" / "pick_settings.json") or {}).get("TRAVEL_MM_S")

    def set_speed(self, body: dict) -> dict:
        """이동 속도(mm/s)를 바꾼다. 다음에 만드는 경로부터 쓴다. 로봇 속도 상한(robot.json)도 같은 값으로 둬 이보다 빠른 이동은 막힌다."""
        try:
            speed = round(float(body.get("speed")))
        except (TypeError, ValueError):
            raise Reply("속도를 숫자로 적으세요.") from None
        if not SPEED_LOW_MM_S <= speed <= SPEED_TOP_MM_S:
            raise Reply(f"속도는 {SPEED_LOW_MM_S}~{SPEED_TOP_MM_S} mm/s로 정하세요.")
        for path, keys in ((self.root / "calibration" / "robot.json", ("speed_max_mm_s",)), (self.root / "app" / "pick_settings.json", ("TRAVEL_MM_S", "NEAR_MM_S"))):
            data = _read_json(path)
            if data is None:
                raise Reply(f"{path.name}을 읽지 못해 속도를 바꾸지 않았습니다.")
            data.update(dict.fromkeys(keys, float(speed)))
            path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        pick_engine.discard()
        print(f"이동 속도: {speed} mm/s", flush=True)
        return {"ok": True, "speed": speed}

    def _tallest(self) -> float | None:
        """지금 사진에서 가장 높은 곳(작업대에서 mm). 사진이 없거나 높이를 모르는 물건이 있으면 None."""
        view, depth = self._view(), cv2.imread(str(self.image_path("scene").with_name("scene_depth.tiff")), cv2.IMREAD_UNCHANGED)
        if not view or depth is None:
            return None
        floor = self._floor()
        return job.tallest(view, depth, floor, job.load(self.root)["items"]) if floor.shape == depth.shape else None

    def get_carry(self, _body: dict) -> dict:
        """작업자 설정: 물건마다 잰 높이와 옮길 때 높이. 높이는 모두 작업대에서 잰 mm다."""
        cfg, work = pick_engine.read_settings(self.root), job.load(self.root)
        seen: dict[str, list[float]] = {}
        for o in self._view().get("objects") or []:
            if o.get("item") and not o.get("flat"):
                seen.setdefault(o["item"], []).append(o["size"][2])
        shown = {o.get("item") for o in self._view().get("objects") or []}
        rows = [{"name": i["name"], "seen_mm": max(seen[i["id"]]) if i["id"] in seen else None, "known_mm": i.get("tall") or (i.get("size") or [None] * 3)[2], "here": i["id"] in shown} for i in work["items"] if i["on"]]
        normal, top = CARRY_TOP_MM, self._tallest()
        deep = float(cfg.get("GRIP_DEPTH_MM") or 0)
        hang = max((h - deep for h in (r["seen_mm"] or r["known_mm"] for r in rows if r["here"]) if h), default=0.0)
        now = pick_engine.carry_z(cfg, normal, 0.0, top, hang)
        speed = float(cfg.get("TRAVEL_MM_S") or 20)
        return {
            "ok": True, "items": sorted(rows, key=lambda r: not r["here"]), "auto": bool(cfg.get("CARRY_AUTO")), "spare_mm": cfg.get("CARRY_SPARE_MM") or pick_engine.CARRY_SPARE_MM, "height_mm": cfg.get("CARRY_MM") or normal,
            "flat": cfg.get("OUTSIDE_FLAT") is True, "open_go": bool(cfg.get("OPEN_GO")), "ahead": self.ahead_on(), "top_mm": top, "now_mm": round(now), "normal_mm": normal, "saved_s": round(4 * (normal - now) / speed, 1), "speed": speed,
        }

    def ahead_on(self) -> bool:
        return pick_engine.read_settings(self.root).get("AHEAD") is not False

    def set_carry(self, body: dict) -> dict:
        """옮길 때 높이 설정을 저장한다. 다음에 만드는 경로부터 쓴다."""
        path = self.root / "app" / "pick_settings.json"
        cfg = _read_json(path)
        if cfg is None:
            raise Reply("pick_settings.json을 읽지 못해 바꾸지 않았습니다.")
        for key, name, what, low, high in (("spare_mm", "CARRY_SPARE_MM", "여유", pick_engine.CARRY_LEAST_MM, 100), ("height_mm", "CARRY_MM", "옮길 때 높이", 40, CARRY_TOP_MM)):
            if key in body:
                if not job._num(body[key]) or not low <= body[key] <= high:
                    raise Reply(f"{what}은(는) {low:g}~{high:g} mm로 정하세요.".replace("여유은(는)", "여유는").replace("높이은(는)", "높이는"))
                cfg[name] = float(body[key])
        for key, name in (("auto", "CARRY_AUTO"), ("open_go", "OPEN_GO"), ("ahead", "AHEAD"), ("flat", "OUTSIDE_FLAT")):
            if key in body:
                cfg[name] = body[key] is True
        path.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
        pick_engine.discard()
        return self.get_carry({})

    def check(self, _body: dict) -> dict:
        items = readiness.run_all(self.root, self.real, self.nooffset)
        failed = sum(r["status"] == "fail" for r in items)
        return {"ok": failed == 0, "items": items, "passed": sum(r["status"] == "ok" for r in items), "failed": failed, "total": len(items)}

    # ---------- 촬영 → 검출 → 좌표 → 경로 ----------

    def _wait_pose_problem(self) -> str:
        """실제 장비: 촬영 대기 자세(home_joints_deg)에서 벗어나 있으면 이유 한 줄. 상태 포트만 읽고 움직이지 않는다."""
        if not self.real:
            return ""
        robot_io, limits = self._robot()
        if limits.home_joints_deg is None:
            return "촬영 대기 자세가 저장되어 있지 않습니다. src/calibration에서 python save_home.py real을 먼저 실행하세요."
        _, joints = robot_io.read_now(True, limits)
        diff = max(abs(a - b) for a, b in zip(joints, limits.home_joints_deg))
        if diff <= robot_io.HOME_TOL_DEG:
            return ""
        return f"로봇이 촬영 대기 자세가 아닙니다(관절 차이 최대 {diff:.1f}°, 허용 {robot_io.HOME_TOL_DEG}°). 「촬영 대기 자세로 보내기」를 누르세요."

    def _run_stages(self, skip_capture: bool = False) -> tuple[list[dict], dict | None]:
        """촬영·검출·좌표변환을 gripper run_all.py의 run_stage로 돌린다. (단계 결과, 멈췄으면 그 결과)."""
        done: list[dict] = []
        for name, folder, args, outs in self._stages():
            if skip_capture and name == "촬영":
                continue
            if name == "검출":
                self.target_path = outs[0]
            if not pick_engine.thinking_ahead():  # 미리 계산하는 동안 화면에는 로봇이 하는 일을 보인다
                self.stage, pick_engine.NOW["where"] = name, ""
            start = time.monotonic()
            reason = self._stage_fast(name, args, outs)  # 상주 프로그램 하나로 촬영·검출·좌표변환
            if reason is None:
                reason = self.run_all.run_stage(folder, args, outs)
            done.append({"name": name, "ok": not reason, "reason": reason, "seconds": round(time.monotonic() - start, 1)})
            print(f"[시간] 단계 {name}: {time.monotonic() - start:.2f} s (하위 프로그램 실행 포함)", flush=True)
            pick_engine.timing_log(f"단계 {name}", time.monotonic() - start)
            if reason:
                return done, done[-1]
        return done, None

    # ---------- 검출 상주 프로그램 ----------
    _worker: ClassVar[subprocess.Popen | None] = None
    _worker_lock: ClassVar[threading.Lock] = threading.Lock()

    def _get_worker(self) -> subprocess.Popen | None:
        """app/vision_worker.py(촬영·검출·좌표변환 상주)를 한 번 띄우고 살아 있으면 그대로 쓴다. 못 띄우면 None."""
        with App._worker_lock:
            w = App._worker
            if w is not None and w.poll() is None:
                return w
            d9 = self.root / "app"
            if App._worker_error or not (d9 / "vision_worker.py").exists():  # 한 번 못 떴으면 앱을 다시 켤 때까지 예전 방식으로(단계마다 다시 띄우면 매번 기다린다)
                return None
            env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
            w = subprocess.Popen([sys.executable, "-u", "vision_worker.py"], cwd=d9, env=env, stdin=subprocess.PIPE,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
            log = d9 / "vision_worker.log"  # 준비 과정과 오류를 남긴다(상주 프로그램이 안 뜰 때 원인 확인용)
            lines: list[str] = []
            for line in w.stdout:
                if line.startswith("@@READY"):
                    App._worker, App._worker_error = w, ""
                    log.write_text("".join(lines) + "READY\n", encoding="utf-8")
                    return w
                sys.stdout.write(line)
                lines.append(line)
            last = [x.strip() for x in lines if x.strip()]
            App._worker_error = (last[-1] if last else "출력 없음") + f" (전체: {log.as_posix()})"
            log.write_text("".join(lines) + f"종료 코드 {w.wait()}\n", encoding="utf-8")
            print(f"[비전 상주 프로그램이 뜨지 못했습니다] {App._worker_error}", flush=True)
            return None  # 준비 중에 죽었다

    _io_lock: ClassVar[threading.Lock] = threading.Lock()
    _worker_error: ClassVar[str] = ""

    def _worker_cmd(self, cmd: str, outs: list[Path], prefix: str) -> tuple[int, str] | None:
        """상주 프로그램에 명령 한 줄. (코드, 이유). 상주를 못 쓰면 None. [시간] 줄은 timing_log.csv에 prefix를 붙여 남긴다."""
        try:
            w = self._get_worker()
            if w is None:
                return None
            with App._io_lock:
                for out in outs:
                    out.unlink(missing_ok=True)
                w.stdin.write(cmd + "\n")
                w.stdin.flush()
                for line in w.stdout:
                    if line.startswith("@@DONE"):
                        code, _, why = line[7:].strip().partition(" ")
                        return int(code), why
                    if line.strip():  # 상태등이 5초마다 묻는 답의 빈 줄까지 찍으면 터미널이 빈 줄로 가득 찬다
                        sys.stdout.write(line)
                    if prefix and line.startswith("[시간] ") and ": " in line:
                        label, _, rest = line[5:].rpartition(": ")
                        try:
                            pick_engine.timing_log(f"{prefix} {label.strip()}", float(rest.split()[0]))
                        except ValueError:
                            pass
            self._drop_worker()
            return None  # 상주 프로그램이 죽었다
        except (OSError, ValueError) as e:
            print(f"[비전 상주 프로그램과 통신 실패] {type(e).__name__}: {e}", flush=True)
            self._drop_worker()
            return None

    def keep_linked(self) -> None:
        """쉬는 동안 펜던트 스크립트와 연결해 둔다. 로봇은 움직이지 않는다."""
        while self.real:
            pick_engine.warm(self.root, self.lock)
            time.sleep(2.0)

    def close(self) -> None:
        """다시 켜기 전에 카메라와 로봇 연결을 놓는다."""
        w = App._worker
        if w is not None and w.poll() is None:
            try:
                w.stdin.close()  # 상주 프로그램이 카메라를 끊고 스스로 끝난다
                w.wait(10)
            except (OSError, subprocess.TimeoutExpired):
                w.kill()
        pick_engine.release_robot()

    @staticmethod
    def _drop_worker() -> None:
        """상주 프로그램을 확실히 끝낸다. 살려 두면 카메라를 계속 잡고 있어 다음 연결이 실패한다."""
        w, App._worker = App._worker, None
        if w is not None and w.poll() is None:
            w.kill()

    def _stage_fast(self, name: str, args: list[str], outs: list[Path]) -> str | None:
        """촬영·검출·좌표변환을 상주 프로그램으로. 통과 "", 멈춤 이유, 상주를 못 쓰면 None(예전 방식)."""
        if name == "촬영":
            if not self.real:
                return None
            cmd = "capture"
        elif name == "검출":
            cmd = " ".join(["detect", *args[1:]])
        elif name == "좌표변환":
            cmd = " ".join(["tobase", *args[1:]])
        else:
            return None
        res = self._worker_cmd(cmd, outs, name)
        if res is None:
            return None
        code, why = res
        if code != 0:
            return why or f"{name}에 실패했습니다"
        if name == "촬영":  # 사진 파일은 상주 프로그램이 뒤에서 쓴다(좌표변환이 끝날 때 다 써 둠)
            return ""
        missing = [o.as_posix() for o in outs if not o.exists()]
        return f"{missing[0]}가 만들어지지 않았습니다" if missing else ""

    # ---------- 카메라 연결 유지 ON/OFF ----------
    def camera(self, _body: dict) -> dict:
        res = self._worker_cmd("status", [], "")
        if res is None:
            return {"ok": False, "reason": f"비전 상주 프로그램이 뜨지 못했습니다: {App._worker_error or 'app/vision_worker.py 없음'}"}
        try:
            return {"ok": True, **json.loads(res[1] or "{}")}
        except ValueError:
            return {"ok": False, "reason": res[1]}

    def camera_set(self, body: dict) -> dict:
        res = self._worker_cmd("keep on" if body.get("on") else "keep off", [], "")
        if res is None:
            return {"ok": False, "reason": "비전 상주 프로그램이 없습니다."}
        if res[0] != 0:
            return {"ok": False, "reason": res[1]}
        return self.camera({})

    # ---------- 상태등 ----------
    def lights(self, _body: dict) -> dict:
        """화면 맨 위 상태등. 다른 일을 기다리게 하지 않도록 잠금 없이 답하고, 실행 중에는 로봇에 새로 접속하지 않는다."""
        light, busy, w = lights.light, self.lock.locked(), App._worker
        alive = w is not None and w.poll() is None
        if alive:
            ai = light("AI 모델", "ok", "준비됨", "모델을 메모리에 읽어 두었습니다.")
        elif App._worker_lock.locked():
            ai = light("AI 모델", "warn", "읽는 중", "앱을 켠 뒤 처음 한 번만 기다립니다.")
        elif App._worker_error:
            ai = light("AI 모델", "fail", "안 켜짐", App._worker_error)
        else:
            ai = light("AI 모델", "warn", "꺼짐", "다음 「촬영」 때 다시 켭니다.")
        gripper = light("그리퍼", "off", "눈으로 확인", "앱은 그리퍼 완료 신호를 읽지 않습니다. 열림과 집힘은 눈으로 확인하세요.")
        if not self.real:
            rest = [light(n, "off", "연습", "연습 모드라 실제 장비에 연결하지 않습니다.") for n in ("카메라", "로봇", "펜던트", "그리퍼")]
            return {"ok": True, "lights": [*rest, ai], "newer": frozen.newer(), "born": BORN}
        if alive and not App._io_lock.locked():  # 촬영·검출 중이면 끝나기를 기다리지 않고 마지막 값을 쓴다
            data = self.camera({})
            self.camera_last = data if data.get("ok") else None
        if not alive:
            camera = light("카메라", ai["kind"], ai["text"], "AI 모델과 함께 켜집니다. " + ai["tip"])
        elif self.camera_last is None:
            camera = light("카메라", "warn", "확인 중", "카메라 상태를 아직 읽지 못했습니다.")
        else:
            camera = self.camera_light.read(self.camera_last)
        if busy:
            robot = light("로봇", "run", "실행 중", "이번 동작이 끝나면 상태를 다시 읽습니다.")
        else:
            robot = lights.robot_light(*self._robot())
        if busy:
            pendant = light("펜던트", "run", "실행 중")
        elif pick_engine.robot_kept() and robot["text"] not in ("연결 안 됨", "상태 못 읽음"):  # 로봇이 꺼졌으면 남은 연결도 못 믿는다
            pendant = light("펜던트", "ok", "연결됨", "앞 회의 연결을 그대로 씁니다.")
        elif pick_engine.warming():
            pendant = light("펜던트", "warn", "기다리는 중", "펜던트의 브리지 스크립트가 접속하기를 기다립니다. 스크립트가 실행 중이면 곧 연결됩니다.")
        else:
            pendant = light("펜던트", "off", "연결 안 됨", "펜던트에서 브리지 스크립트를 실행해 두세요. 자동으로 연결합니다.")
        return {"ok": True, "lights": [camera, robot, pendant, gripper, ai], "newer": frozen.newer(), "born": BORN}

    # ---------- 새 버전 적용 ----------
    server: ClassVar[ThreadingHTTPServer | None] = None
    again: ClassVar[bool] = False

    def restart(self, _body: dict) -> dict:
        """앱을 스스로 껐다가 다시 켠다. 로봇이 물건 위에서 기다리는 중이면 하지 않는다."""
        if pick_engine.away():
            raise Reply("로봇이 촬영 대기 자세가 아닙니다. 「촬영 대기 자세로 보내기」를 누른 뒤 다시 하세요.")
        if "ROBOT_APP_CHILD" not in os.environ or App.server is None:
            raise Reply("이 방법으로 켠 앱은 스스로 다시 켤 수 없습니다. 터미널에서 Ctrl+C를 누른 뒤 다시 실행하세요.")
        App.again = True
        threading.Timer(0.5, App.server.shutdown).start()
        return {"ok": True}

    def _failed_checks(self) -> str:
        """준비 점검에서 실패한 항목 번호들. 없으면 빈 문자열."""
        return ", ".join(r["id"] for r in readiness.run_all(self.root, self.real, self.nooffset) if r["status"] == "fail")

    def prepare(self, body: dict) -> dict:
        ahead, self.ahead = self.ahead, None
        if ahead:
            ahead["thread"].join()
        self.stage, pick_engine.NOW["where"] = "촬영", ""
        pick_engine.discard()  # 새로 찍다가 멈추면 전에 만든 경로가 남아 있지 않게 먼저 버린다
        pick_engine.RUN_ID[0] = datetime.now().strftime("%H%M%S")  # 시간 기록용 회 번호
        os.environ["AUTO_ENTER"] = "1"  # 앱에서 찍을 때는 Enter를 누르지 않는다
        if ahead and ahead.get("reply") and body.get("same") and pick_engine.away() and not self._grip_doubt():  # 로봇이 앞 물건을 나르는 동안 다 계산해 두었다. 준비 점검은 「동작」 때 한다
            self.stage_s = {}
            pick_engine.put_plan(ahead["plan"])
            pick_engine.timing_log("미리 계산한 것 씀", ahead["seconds"])
            return {**ahead["reply"], "moved": self.moved}
        t0 = time.monotonic()
        failed = self._failed_checks()
        print(f"[시간] 촬영 전 준비 점검: {time.monotonic() - t0:.2f} s", flush=True)
        pick_engine.timing_log("촬영 전 준비 점검", time.monotonic() - t0)
        t0 = time.monotonic()
        if self._grip_doubt():
            return {"ok": False, "stage": "그리퍼", "reason": self._grip_doubt(), "stages": []}
        if failed:
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}. 왼쪽 점검 목록에서 고칠 날을 확인하세요.")
        same = bool(body.get("same")) and pick_engine.away()  # 앞에서 찍은 사진으로 다음 물건을 이어서 옮긴다
        if not same and pick_engine.away() and body.get("auto"):  # 연속 옮기기는 시작할 때 사람이 움직임을 확인했다
            self.stage = "복귀"
            back = pick_engine.return_home(self.root, self.real)
            if back:
                return {"ok": False, "stage": "촬영 대기 자세", "reason": back, "need_home": True, "stages": []}
        problem = "" if same else self._wait_pose_problem()
        if problem:
            return {"ok": False, "stage": "촬영 대기 자세", "reason": problem, "need_home": True, "stages": []}
        print(f"[시간] 촬영 대기 자세 확인: {time.monotonic() - t0:.2f} s", flush=True)
        shot = bool(body.get("follow")) and self.real and time.monotonic() - self.shot_at < SHOT_KEEP_S  # 반복 시험에서 방금 확인하려고 찍은 사진 그대로 다음 일을 시작한다. 그 사이 로봇은 움직이지 않았다
        if not same:
            self._new_scene()
        if shot:
            pick_engine.timing_log("방금 찍은 사진 다시 씀", 0.0)
        stages, stopped = self._run_stages(skip_capture=same or shot)
        self.shot_at = 0.0
        self.stage_s = {s["name"]: s["seconds"] for s in stages}
        if not same or not self.real:
            if self._learn_placed():  # 방금 놓은 물건의 색을 새로 기억했으면 같은 사진으로 다시 판단한다
                again, stopped = self._run_stages(skip_capture=True)
                stages = [s for s in stages if s["name"] == "촬영"] + again
            again = self._after_check(self._confirm_last())
            if again.get("stop"):
                pick_engine.discard()
                return {"ok": False, "stage": "놓은 뒤 확인", "reason": again["stop"], "stages": stages}
            if again.get("item"):  # 같은 사진으로 다시 판단해 그 물건만 고른다
                (self.root / "vision" / "captures" / "again.json").write_text(json.dumps({"item": again["item"]}), encoding="utf-8")
                more, stopped = self._run_stages(skip_capture=True)
                stages = [s for s in stages if s["name"] == "촬영"] + more
                if stopped:
                    pick_engine.discard()
                    return {"ok": False, "stage": "놓은 뒤 확인", "reason": f"{again['why']}. 다시 옮길 수 없어 멈췄습니다: {stopped['reason']}", "stages": stages}
        doubt = self._grip_doubt()
        if doubt:  # 놓은 물건이 사진 어디에도 없으면 아직 물고 있을 수 있다. 그대로 내려가면 다음 물건을 누른다
            pick_engine.discard()
            return {"ok": False, "stage": "그리퍼", "reason": doubt, "stages": stages}
        left = self._left_over()
        if left:
            pick_engine.discard()
            return {"ok": False, "stage": "칸", "reason": f"{', '.join(left)} 칸에 물건이 남아 있습니다.", "left": left, "stages": stages}
        if stopped:
            finished = stopped["name"] == "검출" and "목표 물체(" in stopped["reason"] and "없습니다" in stopped["reason"]
            moved = self.moved
            if finished and not same:
                self.shot_at = time.monotonic()
            if finished and not self.real:  # 다음 「촬영」은 다음 연습 장면으로 처음부터 센다
                self.scene, self.reuse_scene, self.moved = self.scene + 1, False, 0
                pick_engine.reset_slots(self.root)
            return {"ok": False, "done": finished, "moved": moved, "stage": stopped["name"], "reason": stopped["reason"], "stages": stages}
        return self._find_path(stages)

    # ---------- 미리 계산: 로봇이 물건을 나르는 동안 다음 물건의 경로를 만든다 ----------

    def _think_ahead(self, ahead: dict, found: dict, region: np.ndarray, mine: dict | None) -> None:
        """사진 속 물건을 놓을 자리로 옮겨 그리고 다음 물건을 고른다. 안 되면 아무것도 남기지 않고, 그러면 놓은 뒤에 원래대로 계산한다."""
        began = time.monotonic()
        try:
            self._redraw(found, region, mine)
            ahead["drawn"] = True
            stages, stopped = self._run_stages(skip_capture=True)
            reply = None if stopped else self._find_path(stages)
            if reply and reply["ok"]:
                ahead.update(plan=pick_engine.keep_plan(), seconds=time.monotonic() - began, reply=reply)
        except (Exception, SystemExit) as e:  # noqa: BLE001
            print(f"미리 계산하지 못해 놓은 뒤에 다시 합니다: {e}", flush=True)
        finally:
            pick_engine._FROM.clear()

    def settle_ahead(self) -> None:
        """미리 계산하던 것이 있으면 끝나기를 기다렸다가 버린다. 그 사이에 설정이나 사진이 바뀌면 맞지 않는다."""
        ahead, self.ahead = self.ahead, None
        if ahead:
            ahead["thread"].join()
            pick_engine.discard()

    def _scene_files(self) -> list[Path]:
        folder = self.image_path("scene").parent
        return [self.target_path, *(folder / n for n in ("scene_color.png", "scene_depth.tiff", "target_mask.png", "target.png", "job_view.json", "left_uv.json", "skip_uv.json", "put.json")), self.root / "calibration" / "base_target.json"]

    def _redraw(self, found: dict, region: np.ndarray, mine: dict | None) -> None:
        """실제 장비에서 사진 한 장으로 이어서 옮길 때: 옮긴 물건을 사진에서도 놓은 자리로 옮긴다."""
        folder = self.image_path("scene").parent
        job.move_in_scene(folder, region, found["dest"], self.root)
        (folder / "skip_uv.json").unlink(missing_ok=True)  # 옆 물건에 막혀 미룬 것은, 하나 옮길 때마다 다시 해 본다. 막던 것이 치워졌을 수 있다(12/31 11:51 타이어 옆 회색)
        if self.real:
            gone = _read_json(folder / "left_uv.json") or []
            (folder / "left_uv.json").write_text(json.dumps([*gone, [found["u"], found["v"]]]), encoding="utf-8")
            if mine and mine.get("item"):
                (folder / "put.json").write_text(json.dumps({**job.put_list(self.root), found["dest"]["id"]: mine["item"]}), encoding="utf-8")

    def _find_path(self, stages: list[dict]) -> dict:
        """검출이 끝난 사진에서 이번에 집을 물건의 경로를 만든다."""
        t0 = time.monotonic()
        if not pick_engine.thinking_ahead():
            self.stage = "경로"
        dest = (_read_json(self.target_path) or {}).get("dest") if self.target_path else None
        dest = dest and {**dest, "gap_mm": job.RELEASE_GAP_MM, **self._own_grip()}
        p = self._plan(dest)
        for _ in range(3):  # 이미 놓은 물체를 골랐으면 그 물체를 빼고 같은 사진으로 다시 검출
            if p["ok"] or not p["reason"].startswith("@@PLACED") or not self.target_path:
                break
            found = _read_json(self.target_path) or {}
            ex_path = self.root / "vision" / "exclude_uv.json"
            ex = (_read_json(ex_path) if ex_path.exists() else None) or []
            ex = ex if isinstance(ex, list) else []
            ex.append([found.get("u", 0), found.get("v", 0)])
            ex_path.write_text(json.dumps(ex), encoding="utf-8")
            print(p["reason"][9:], "다시 검출합니다.", flush=True)
            more, stopped = self._run_stages(skip_capture=True)
            stages = [s for s in stages if s["name"] == "촬영"] + more
            if stopped:
                finished = stopped["name"] == "검출" and "목표 물체(" in stopped["reason"] and "없습니다" in stopped["reason"]
                return {"ok": False, "done": finished, "moved": self.moved, "stage": stopped["name"], "reason": stopped["reason"], "stages": stages}
            p = pick_engine.plan(self.real, root=self.root, nooffset=self.nooffset)
        stages.append({"name": "경로", "ok": p["ok"], "reason": p["reason"], "seconds": round(time.monotonic() - t0, 1)})  # 경로 시간도 화면에
        base = _read_json(self.root / "calibration" / "base_target.json") or {}
        found = _read_json(self.target_path) if self.target_path else None
        if not p["ok"] and not p["reason"].startswith("@@PLACED"):  # 이 물건은 못 집는다. 같은 사진에서 다른 물건을 찾아본다
            first, seen = self._explain(dict(p)), (base, found)
            view = self._view()
            who = next((o["name"] for o in view.get("objects", []) if o["n"] == view.get("chosen")), "?")
            pick_engine.timing_log(f"건너뜀 {who}: {(first.get('raw') or p['reason'])[:240]}".replace("\n", " "), 0.0)  # 다른 물건부터 옮기고 넘어가면 오류 모음에 안 남아 까닭을 알 수 없었다(12/31 11:44)
            for _ in range(6):
                self._skip()
                more, stopped = self._run_stages(skip_capture=True)
                if stopped:
                    break
                dest = (_read_json(self.target_path) or {}).get("dest")
                p = self._plan(dest and {**dest, "gap_mm": job.RELEASE_GAP_MM, **self._own_grip()})
                if p["ok"]:
                    print(f"못 집는 물건은 건너뜁니다: {first['reason'][:120]}", flush=True)
                    stages.append({"name": "경로", "ok": True, "reason": "", "seconds": 0.0})
                    base = _read_json(self.root / "calibration" / "base_target.json") or {}
                    found = _read_json(self.target_path) if self.target_path else None
                    break
            if not p["ok"]:  # 집을 수 있는 것이 더 없다. 처음 막힌 까닭을 알린다
                p, (base, found) = first, seen
        if p.get("fingers"):
            p["fingers"] = self._finger_marks(p["fingers"])
        return {**p, "stage": "" if p["ok"] else "경로", "stages": stages, "target": found, "base": base, "moved": self.moved}

    def _plan(self, dest: dict | None) -> dict:
        """경로를 만든다. 되돌리는 중이면 로봇이 놓았던 칸 자리에서 집는다. 옆 물건에 안 닿게 손목을 돌려 놓다가 놓는 자리에서 팔이 걸리면, 다음으로 여유가 큰 각도로 다시 만든다."""
        known = self._use_known_spot()
        turns, top = ((dest or {}).get("turns_deg") or [0])[:4], self._tallest() if dest and self.real else None
        for turn in turns:
            p = pick_engine.plan(self.real, root=self.root, nooffset=self.nooffset, dest=dest and {**dest, "turn_deg": turn, "top_mm": top, "known": known})
            if p["ok"] or not re.search(r"경유점 [456]|놓을 자리|놓을 곳", p["reason"]):
                break
        if p["ok"] and turn:
            print(f"옆 물건에 닿지 않게 손목을 {turn:+d}° 돌려 놓습니다.", flush=True)
        return p

    def _use_known_spot(self) -> bool:
        """담은 물건을 되돌릴 때: 1번과 3번 칸은 사진 끝이라 물건이 잘려 가운데가 6 mm쯤 어긋나 보인다. 로봇이 놓은 자리를 이미 아니까 그 좌표로 집는다. 15 mm 넘게 다르면 누가 옮긴 것이므로 사진을 따른다."""
        path = self.root / "calibration" / "base_target.json"
        base = _read_json(path)
        if not base or not job.order_now(self.root).get("back"):
            return False
        eye = job.Eye(self.root)
        near = min((eye.seen(s["x_mm"], s["y_mm"]) for s in job.load(self.root)["spots"]), key=lambda p: math.dist(p, (base["x_mm"], base["y_mm"])))
        if math.dist(near, (base["x_mm"], base["y_mm"])) >= repeat.KNOWN_MM:
            return False
        if (round(near[0], 1), round(near[1], 1)) != (base["x_mm"], base["y_mm"]):
            path.write_text(json.dumps({**base, "x_mm": round(near[0], 1), "y_mm": round(near[1], 1)}, ensure_ascii=False, indent=2), encoding="utf-8")
        return True

    def _new_scene(self) -> None:
        """새로 찍기 전에, 앞 사진에만 맞는 기록을 지운다."""
        for name in ("left_uv.json", "skip_uv.json", "put.json", "again.json", "pick.json"):
            (self.root / "vision" / "captures" / name).unlink(missing_ok=True)

    def set_aside_old(self) -> None:
        """앱을 켤 때, 앱을 끄기 전 사진의 판단을 지금 판단에서 뺀다. 못 알아본 것이 있었으면 오류 모음으로 옮긴다."""
        self._new_scene()
        path = job.view_path(self.root, self.real)
        view = self._view()
        if any(o.get("state") in ODD_STATES for o in view.get("objects", [])):
            self.keep_error("앱을 끄기 전 판단", self._odd_text(view), old=True)
        if path.exists():
            path.write_text("{}", encoding="utf-8")

    # ---------- 오류 모음 ----------

    def _odd_text(self, view: dict) -> str:
        """사진에서 못 알아봤거나 못 집는 물건을 한 줄로."""
        return ", ".join(f"{o['name']}: {job.STATES[o['state']]}" for o in view.get("objects", []) if o.get("state") in ODD_STATES)

    def keep_error(self, kind: str, reason: str, old: bool = False) -> str:
        """오류 하나를 그때의 사진, 판단, 프로그램 버전과 함께 app/errors에 따로 남긴다. 사람이 보는 기록이고, 앱은 물건을 알아볼 때 읽지 않는다."""
        scene, view, now = self.image_path("scene"), self._view(), datetime.now()
        fresh = scene.exists() and (old or scene.stat().st_mtime > self.born)  # 이번에 찍은 사진만 붙인다
        folder = self.root / "app" / "errors" / f"{now:%Y%m%d}"
        folder.mkdir(parents=True, exist_ok=True)
        stem = next(n for n in (f"{now:%H%M%S}_{k}" for k in range(100)) if not (folder / f"{n}.json").exists())
        color = cv2.imread(str(scene)) if fresh else None
        if color is not None:
            cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tofile(str(folder / f"{stem}.jpg"))
        rows = [{k: o.get(k) for k in ("name", "state", "size", "outline")} for o in view.get("objects", [])] if color is not None else []
        shot = datetime.fromtimestamp(scene.stat().st_mtime) if color is not None else None
        one = {"kind": kind, "reason": reason, "version": frozen.version(), "shot": shot and f"{shot:%m/%d %H:%M:%S}", "size": view.get("size") if rows else color is not None and [color.shape[1], color.shape[0]] or None, "objects": rows, "fixed": False, "note": ""}
        (folder / f"{stem}.json").write_text(json.dumps(one, ensure_ascii=False), encoding="utf-8")
        return f"{folder.name}/{stem}"

    def note_reply(self, name: str, reply: dict) -> None:
        """로봇 작업의 답을 보고, 실패했거나 못 알아본 물건이 있으면 오류 모음에 남긴다."""
        kind = {"prepare": "찾기", "look": "찾기", "execute": "옮기기", "go_home": "홈으로 가기"}.get(name)
        reason = str(reply.get("reason") or "")
        if not self.real or kind is None or reply.get("done") or reply.get("need_home") or "「정지」를 눌러" in reason or reason == pick_engine.MISMATCH:
            return
        if name == "execute" and self.runs and not reply.get("ok") and self.runs[-1]["reason"] == reason:
            self.runs[-1]["err"] = self.keep_error(kind, reason)
        elif not reply.get("ok"):
            self.keep_error({"경로": "집는 길", "칸": "칸"}.get(reply.get("stage"), kind), reason)
        elif name in ("prepare", "look") and self._odd_text(self._view()) and self.image_path("scene").stat().st_mtime != self.odd_shot:
            self.odd_shot = self.image_path("scene").stat().st_mtime  # 사진 한 장은 한 번만 남긴다
            self.keep_error("못 알아봄", self._odd_text(self._view()))

    def errors(self, _body: dict) -> dict:
        """오류 모음. 새 것부터 200개."""
        made = []
        for path in sorted((self.root / "app" / "errors").glob("*/*.json"), reverse=True)[:200]:
            one = _read_json(path)
            if one:
                d, t = path.parent.name, path.stem
                made.append({"key": f"{d}/{t}", "time": f"{d[4:6]}/{d[6:]} {t[:2]}:{t[2:4]}:{t[4:6]}", "image": path.with_suffix(".jpg").exists(), **one})
        return {"ok": True, "errors": made, "states": job.STATES}

    def fix_error(self, body: dict) -> dict:
        """오류 하나에 무엇을 고쳤는지 적고, 고쳤음으로 표시한다."""
        key = str(body.get("key") or "")
        path = self.root / "app" / "errors" / f"{key}.json"
        one = _read_json(path) if ERROR_KEY.fullmatch(key) else None
        if not one:
            raise Reply("오류 기록을 찾지 못했습니다. 화면을 새로 고치세요.")
        one.update(fixed=bool(body.get("fixed")), note=str(body.get("note") or "").strip()[:300])
        path.write_text(json.dumps(one, ensure_ascii=False), encoding="utf-8")
        return {"ok": True}

    def errors_file(self) -> bytes:
        """오류와 수정점을 엑셀에서 여는 표(CSV)로."""
        out = io.StringIO()
        w = csv.writer(out)
        w.writerow(["시각", "어디서", "오류", "프로그램 버전", "고쳤나", "수정한 점"])
        safe = lambda v: "'" + v if v[:1] in ("=", "+", "-", "@") else v  # noqa: E731  엑셀이 계산식으로 읽지 않게 한다
        w.writerows([e["time"], e["kind"], safe(e["reason"]), e["version"], "예" if e["fixed"] else "아니오", safe(e["note"])] for e in self.errors({})["errors"])
        return out.getvalue().encode("utf-8-sig")

    def _table_age(self) -> str:
        """빈 작업대를 오늘 찍지 않았으면 찍은 때(예: 12월 28일 17:39). 오늘 찍었거나 연습 모드면 빈 글."""
        path = self.root / "vision" / "captures" / "floor_depth.tiff"
        if not self.real or not path.exists():
            return ""
        at = datetime.fromtimestamp(path.stat().st_mtime)
        return "" if at.date() == datetime.now().date() else f"{at.month}월 {at.day}일 {at:%H:%M}"

    def _skip(self) -> None:
        """이번에 고른 물건을 이 사진에서는 빼고, 다른 물건부터 옮기게 한다."""
        view = self._view()
        mine = next((o for o in view.get("objects", []) if o["n"] == view.get("chosen")), None)
        if mine:
            path = self.root / "vision" / "captures" / "skip_uv.json"
            path.write_text(json.dumps([*job.skip_list(self.root), {"u": mine["u"], "v": mine["v"]}]), encoding="utf-8")

    def _explain(self, p: dict) -> dict:
        """경로를 못 만든 까닭에 사진에 그릴 것을 더한다."""
        if pick_engine.JAWS:
            p.update(self._touching(p["reason"]))
        elif pick_engine.TOUCH.get("at") and p["reason"].startswith("둘레 검사"):
            t, eye, view = pick_engine.TOUCH, job.Eye(self.root), self._view()
            mine = next((o for o in view.get("objects", []) if o["n"] == view.get("chosen")), None)
            at = [round(v, 1) for v in eye.to_pixel(t["at"][0], t["at"][1], TABLE_Z_MM)]
            if mine:
                near = lambda o: math.hypot(o["x_mm"] - t["at"][0], o["y_mm"] - t["at"][1]) < max(o["size"][:2]) / 2 + 12  # noqa: E731
                who = t["who"] or next((o["name"] for o in view["objects"] if o is not mine and near(o)), "높은 물건")
                p["raw"], p["jaws"] = p["reason"], {"rows": [{"no": 0, "bad": True, "corner": [], "hit": at}], "at": [mine["u"], mine["v"]], "mine": mine["name"], "who": who, "part": t["part"]}
        return p

    def _finger_marks(self, found: dict | None) -> dict | None:
        """이번 경로의 손가락 자리를 사진 위 픽셀로 바꾼다. 놓을 칸은 위치 보정 전 자리로 되돌려 그린다."""
        if not found:
            return None
        eye = job.Eye(self.root)
        out = {k: found[k] for k in ("room_mm", "far", "turn") if k in found}
        for key in ("pick", "place"):
            x, y = found[key]["at"]
            dx, dy = (0.0, 0.0) if key == "pick" else [a - b for a, b in zip(eye.seen(x, y), (x, y))]
            spot = lambda x, y: [round(v, 1) for v in eye.to_pixel(x + dx, y + dy, found["z_mm"])]  # noqa: E731, B023
            out[key] = {"at": spot(x, y), "jaws": [[spot(*c) for c in j] for j in found[key]["jaws"]]}
        return out

    def _touching(self, why: str) -> dict:
        """그리퍼 손가락이 무엇에 닿는지. 사진에 그릴 손가락 자리(px)와, 어느 물건을 어느 쪽으로 옮기면 되는지를 돌려준다."""
        found, eye, view = pick_engine.JAWS, job.Eye(self.root), self._view()
        spot = lambda x, y, z=None: [round(v, 1) for v in eye.to_pixel(x, y, found["z_mm"] if z is None else z)]  # noqa: E731
        jaws = [{"no": j["no"], "bad": j["bad"], "corner": [spot(*c) for c in j["corner"]], "hit": j["hit"] and spot(*j["hit"])} for j in found["jaws"]]
        rows = view.get("objects", [])
        mine = next((o for o in rows if o["n"] == view.get("chosen")), None)
        name, who = mine["name"] if mine else "이 물건", None
        for j in (j for j in jaws if j["hit"] and mine):
            near = [(cv2.pointPolygonTest(np.array(o["outline"], np.int32), tuple(j["hit"]), True), o["n"], o) for o in rows if o is not mine]
            if near and max(near)[0] > -30:  # 윤곽에서 30 px(약 5 mm) 안이면 그 물건이다
                who = max(near)[2]
                break
        made = {"jaws": {"rows": jaws, "at": spot(found["x_mm"], found["y_mm"]), "mine": name, "who": who and who["name"]}, "raw": why}
        if who:
            du, dv = who["u"] - mine["u"], who["v"] - mine["v"]
            gap = math.hypot(who["x_mm"] - mine["x_mm"], who["y_mm"] - mine["y_mm"])
            move = max(10, found["reach_mm"] + max(who["size"][:2]) / 2 + 5 - gap)
            way = ("오른쪽" if du > 0 else "왼쪽") if abs(du) >= abs(dv) else ("아래쪽" if dv > 0 else "위쪽")
            made["reason"] = f"집기 전 검사: 사진의 빨간 손가락이 「{who['name']}」에 닿습니다. 「{who['name']}」 위치를 사진에서 {way}으로 {math.ceil(move / 10)} cm 옮기고 다시 시작하세요."
        elif any(j["hit"] for j in jaws):
            made["reason"] = "집기 전 검사: 사진의 빨간 손가락 자리에 등록되지 않은 것이 있습니다. 그것을 치우거나 물건을 빈 곳으로 옮기고 다시 시작하세요."
        return made

    # ---------- 동작 ----------

    def stop(self, _body: dict) -> dict:  # 잠금 없이 받는다(동작 중에도 눌리게)
        (self.root / "app" / "STOP_REQUEST").write_text("stop", encoding="utf-8")
        return {"ok": True, "reason": "정지를 요청했습니다. 지금 하던 이동이 끝나면 다음 경유점으로 가지 않습니다. 이동 중에 바로 세우려면 펜던트 비상정지를 누르세요."}

    def _clear_stop(self) -> None:
        (self.root / "app" / "STOP_REQUEST").unlink(missing_ok=True)

    def execute(self, body: dict) -> dict:
        _confirmed(body)
        if body.get("cont") and (self.root / "app" / "STOP_REQUEST").exists():  # 연속 모드: 촬영·검출 중에 누른 「정지」를 지키고 움직이지 않는다
            self._clear_stop()
            pick_engine.discard()
            raise Reply("「정지」를 눌러 연속 옮기기를 멈췄습니다. 로봇은 움직이지 않았습니다.")
        self._clear_stop()
        t0 = time.monotonic()
        print("[시간] 「동작」 누름", flush=True)
        failed = self._failed_checks()
        if failed:  # 경로를 만든 뒤 설정 파일이 바뀌어 준비 점검이 실패가 됐다. 그 전에 만든 경로로는 움직이지 않는다
            pick_engine.discard()
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}. 고친 뒤 경로를 다시 만드세요. 로봇은 움직이지 않았습니다.")
        print(f"[시간] 동작 전 준비 점검: {time.monotonic() - t0:.2f} s", flush=True)
        pick_engine.timing_log("동작 전 준비 점검", time.monotonic() - t0)
        pick_engine.timing_log("속도(mm/s)", self._speed() or 0)
        stay = bool(body.get("stay"))
        seen = self._view()  # 놓은 뒤 확인에서 「그대로 있는지, 굴러갔는지」를 가리려고 집기 전 자리를 적어 둔다
        mine = next((o for o in seen.get("objects", []) if o["n"] == seen.get("chosen")), None)
        others = [[o["x_mm"], o["y_mm"]] for o in seen.get("objects", []) if mine and o is not mine and o["name"] == mine["name"]]
        found = _read_json(self.target_path) if self.target_path else None
        region = cv2.imread(str(self.image_path("mask")), cv2.IMREAD_GRAYSCALE)
        ahead, before = {}, {}
        if self.real and stay and found and found.get("dest") and region is not None and self.ahead_on():
            before = {p: p.read_bytes() for p in self._scene_files() if p.exists()}  # 놓지 못하고 멈추면 사진과 판단을 되돌린다

            def gripped(pose) -> None:
                pick_engine._FROM["pose"] = pose
                ahead["thread"] = threading.Thread(target=self._think_ahead, args=(ahead, found, region, mine), name=pick_engine.AHEAD_NAME, daemon=True)
                ahead["thread"].start()
        out = pick_engine.execute(str(body.get("token") or ""), self.real, self.root, stay, gripped if before else None)
        if ahead and out["ok"]:
            self.ahead = ahead
        elif ahead:
            ahead["thread"].join()
            pick_engine.discard()
            for p in self._scene_files():
                p.write_bytes(before[p]) if p in before else p.unlink(missing_ok=True)
        if self.log_demo and out["reason"] != pick_engine.MISMATCH:  # 확인 번호가 틀려 거절된 요청은 회가 아니다
            self._log_demo(out)
        if out["reason"] != pick_engine.MISMATCH:
            self.runs.append({
                "n": len(self.runs) + 1, "from": mine and [mine["x_mm"], mine["y_mm"]], "others": others,
                "time": datetime.now().strftime("%H:%M:%S"), "ok": bool(out["ok"]), "slot": (out.get("slot") or {}).get("name", ""),
                "item": (mine or {}).get("name", ""), "spot": (out.get("slot") or {}).get("key"), "seen": None, "seconds": round(sum(self.stage_s.values()) + time.monotonic() - t0 - out.get("home_s", 0.0), 1), "home_s": out.get("home_s", 0.0), "reason": "" if out["ok"] else out["reason"],
            })
        if self.real and not out["ok"] and "멈췄습니다" in out["reason"] and "첫 이동 전" not in out["reason"]:
            self._doubt_path().write_text("옮기다가 멈췄습니다. 그리퍼가 물건을 물고 있거나 닫혀 있을 수 있습니다.", encoding="utf-8")
        self.placed_at = time.monotonic() - out.get("home_s", 0.0)  # 마지막 물건을 놓은 때. 돌아와 확인하는 시간을 뺀 「담은 시간」을 낸다
        if out["ok"]:
            self.moved += 1
            if mine and out.get("slot"):
                job.keep_placed(self.root, mine.get("item"), [mine["x_mm"], mine["y_mm"]], (out["slot"]["x_mm"], out["slot"]["y_mm"]))
            if not self.real or stay:  # 연습이거나 다음 물건을 이어서 옮길 때: 사진 속 물건도 놓은 자리로 옮긴다
                if ahead:
                    ahead["thread"].join()  # 거의 늘 이미 끝나 있다
                    if not ahead.get("drawn"):
                        self.ahead = None
                        for p, data in before.items():
                            p.write_bytes(data)
                if found and not ahead.get("drawn"):
                    if found.get("dest") and region is not None:
                        self._redraw(found, region, mine)
                    else:
                        erase_target(self.target_path.parent, found["u"], found["v"])
                    self.reuse_scene = not self.real
        return {**out, "moved": self.moved}

    def _learn_placed(self) -> bool:
        """로봇이 방금 놓은 칸에 「모르는 물건」이 있으면, 조명 때문에 색이 달라 보인 그 물건이다. 색을 등록에 더한다."""
        view, work, learned = self._view(), job.load(self.root), False
        for last in self.runs:
            if not last["ok"] or last["seen"] is not None:
                continue
            spot = next((s for s in view.get("spots", []) if s["id"] == last["spot"]), None)
            item = next((i for i in work["items"] if i["name"] == last["item"]), None)
            if not spot or not item or spot["holds"] is not None:
                continue
            x, y = job.Eye(self.root).seen(spot["x_mm"], spot["y_mm"])
            o = next((o for o in view["objects"] if o["state"] == "unknown" and o["class"] == item["class"] and math.dist((o["x_mm"], o["y_mm"]), (x, y)) < job.IN_SPOT_MM), None)
            size = item.get("size")
            if o and size and any(abs(a - b) > job.SIZE_TOL_MM for a, b in zip(o["size"][:2], size[:2])):
                continue  # 크기가 다르면 다른 물건을 잘못 본 것이다. 등록한 색에 섞지 않는다
            if o and min(job.color_gap(o["sample"], s) for s in item["samples"]) <= job.LEARN_MAX:
                item["samples"] = [*item["samples"], o["sample"]][-8:]
                learned = True
                print(f"「{item['name']}」의 색을 놓은 자리의 밝기에서도 기억합니다: {o['sample']}", flush=True)
        if learned:
            job.save(job.clean(work, self.root), self.root)
        return learned

    def _doubt_path(self) -> Path:
        return self.root / "app" / "GRIP_CHECK"

    def _grip_doubt(self) -> str:
        """그리퍼가 비었는지 사람이 봐야 하면 그 이유. 앱을 다시 켜도 남는다. 그리퍼 완료 신호를 읽지 않아 앱은 스스로 알 수 없다."""
        path = self._doubt_path()
        return path.read_text(encoding="utf-8") if self.real and path.exists() else ""

    def grip_empty(self, body: dict) -> dict:
        """사람이 그리퍼가 벌어져 있고 비었다고 확인했다."""
        _confirmed(body)
        self._doubt_path().unlink(missing_ok=True)
        return {"ok": True, "reason": ""}

    RETRY = ("집지 못함", "벗어나서 놓임", "칸 밖에 있음")  # 물건이 작업대에 보이므로 그리퍼는 비어 있다. 같은 물건을 한 번만 다시 한다

    def _after_check(self, lost: list[dict]) -> dict:
        """놓은 뒤 확인에서 담기지 않은 것이 있을 때 할 일. 없으면 빈 dict, 한 번 더면 {"item", "why"}, 멈춰야 하면 {"stop"}."""
        for run in lost:
            what = f"{run['item']} → {run['slot']}: {run['reason']}"
            tries = 0
            for r in reversed([r for r in self.runs if r["item"] == run["item"] and r["spot"] == run["spot"]]):  # 이 물건을 이 칸에 연달아 실패한 횟수
                if r["seen"] is not False:
                    break
                tries += 1
            if not run["reason"].startswith(self.RETRY):  # 안 보이거나 무엇인지 모르면 사람이 봐야 한다
                return {"stop": what}
            if tries >= 2:
                return {"stop": f"두 번 해도 담지 못했습니다. {what}"}
        if len(lost) > 1:
            return {"stop": "여러 물건을 담지 못했습니다. " + " / ".join(f"{r['item']}: {r['reason']}" for r in lost)}
        item = lost and next((i["id"] for i in job.load(self.root)["items"] if i["name"] == lost[0]["item"]), None)
        return {"item": item, "why": f"{lost[0]['item']}: {lost[0]['reason']}"} if item else {}

    def _confirm_last(self) -> list[dict]:
        """새로 찍은 사진으로 바로 앞에 옮긴 물체가 정한 자리에 있는지 본다. 정확도는 이 확인 결과로 센다. 이번에 담기지 않은 것으로 밝혀진 회를 돌려준다."""
        view, lost = self._view(), []
        for last in self.runs:  # 한 번 찍고 여러 개를 옮겼으면 모두 이 사진으로 본다
            spot = next((s for s in view.get("spots", []) if s["id"] == last["spot"]), None)
            if last["ok"] and last["seen"] is None and last["spot"] == "aside":  # 비켜 놓은 물건은 칸이 아니라 작업대 어딘가에 보이면 된다
                last["seen"] = any(o["name"] == last["item"] for o in view["objects"])
                if not last["seen"]:
                    last["reason"] = "사진에 안 보임: 비켜 놓은 물건이 보이지 않습니다. 그리퍼에 남아 있는지 확인하세요"
                    self._doubt_path().write_text(f"{last['item']}: 비켜 놓은 뒤 보이지 않습니다. 그리퍼가 아직 물고 있을 수 있습니다.", encoding="utf-8")
                    lost.append(last)
                continue
            if not last["ok"] or last["seen"] is not None or spot is None or spot["u"] is None:
                continue
            held = next((o for o in view["objects"] if o["n"] == spot["holds"]), None)
            last["seen"] = bool(held and held["name"] == last["item"])
            if last["seen"]:
                continue
            last["reason"] = job.why_missing(view, spot, last, job.Eye(self.root))
            lost.append(last)
            if self.real:
                if last["reason"].startswith("사진에 안 보임"):
                    self._doubt_path().write_text(f"{last['item']}: {last['slot']} 칸에도 작업대에도 보이지 않습니다. 그리퍼가 아직 물고 있을 수 있습니다.", encoding="utf-8")
                last["err"] = self.keep_error("놓은 뒤 확인", f"{last['item']} → {last['slot']}: {last['reason']}")
        return lost

    def get_runs(self, _body: dict) -> dict:
        """앱을 켠 뒤의 결과. done은 로봇이 끝까지 움직인 횟수, right는 다음 사진에서 제자리에 있는 것을 확인한 횟수다."""
        names = [i["name"] for i in job.load(self.root)["items"] if i["on"]]
        work = [r for r in self.runs if not r["slot"].startswith("되돌릴 곳")]  # 되돌려 놓은 것은 담은 개수, 시간, 정확도에 넣지 않는다
        done = [r for r in work if r["ok"]]
        counts = {n: sum(r["item"] == n and r["seen"] is not False for r in done) for n in [*names, *(r["item"] for r in done)]}
        average = round(sum(r["seconds"] for r in done) / len(done), 1) if done else None
        return {"ok": True, "runs": self.runs[-50:], "counts": counts, "done": len(done), "right": sum(r["seen"] is True for r in work), "checked": sum(r["seen"] is not None or not r["ok"] for r in work), "stopped": len(work) - len(done), "average_s": average}

    def _log_demo(self, out: dict) -> None:
        """「동작」 한 번을 demo_log.csv 한 줄로 남긴다. 열은 2_summarize_log.py, 5_failure_cases.py가 그대로 읽는 모양이다."""
        self.demo_runs += 1
        done, obj, spot = out["completed"], out.get("object") or {}, out["slot"]
        stages = [self.stage_s.get(s, 0.0) for s in self.run_all.STAGES[:3]]  # 촬영을 건너뛴 회(연습 장면 재사용)는 0
        row = [
            self.demo, self.demo_runs, datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "실제 장비" if self.real else "연습", "",
            "완주" if done else f"4단계 {self.run_all.STAGES[3]}", "" if done else out["reason"], *stages, round(sum(out.get("legs_s") or []), 1) if done else "",
            "기본", *([obj["name"], f"{obj['x_mm']:.1f}", f"{obj['y_mm']:.1f}", f"({spot['x_mm']:.1f}, {spot['y_mm']:.1f})"] if done else [""] * 4),
        ]
        path = self.root / "app" / "demo_log.csv"
        new = not path.exists()
        with path.open("a", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["시연", "회", "시각", "모드", "장면", "결과", "멈춘 이유", *(f"{s}_s" for s in self.run_all.STAGES), "변형", "물체", "물체_X_mm", "물체_Y_mm", "놓을 곳"])
            w.writerow(row)

    def go_home(self, body: dict) -> dict:
        self._clear_stop()
        _confirmed(body)
        robot_io, limits = self._robot()
        if self.real:  # 지금 자세에서 곧게 올라가 홈으로 가는 길도 로봇 몸에서 떨어져 있어야 한다
            pose, joints = robot_io.read_now(True, limits)
            tip = robot_io.to_tip(limits, pose)
            up = robot_io.Pose(tip.x_mm, tip.y_mm, max(tip.z_mm, limits.workspace_mm[2][1]), tip.rotation_deg)
            gap, _ = pick_engine.clearance_checker(self.root, limits).along([tip, up], list(joints), limits.home_joints_deg)
            if gap < clearance.LIMIT_MM:
                raise Reply(f"그리퍼가 로봇 몸에서 {gap:.0f} mm밖에 떨어져 있지 않아 스스로 움직이지 않습니다. 펜던트로 로봇 몸에서 먼 쪽으로 옮긴 뒤 다시 누르세요.")
            pick_engine._check_around(self.root, limits)
        robot = pick_engine.borrow(robot_io, limits, self.real)
        try:
            robot_io.move_home(robot, limits)
        except robot_io.SafetyError as e:
            robot.close()
            raise Reply(f"촬영 대기 자세로 가지 못했습니다: {e}") from None
        pick_engine.give_back(robot, self.real)
        return {"ok": True, "reason": "촬영 대기 자세에 도착했습니다."}

    def start_over(self, body: dict) -> dict:
        """하던 일을 처음부터 다시 할 수 있게 한다. 촬영 대기 자세로 보내고, 앞 사진과 앞에서 옮긴 기록에 기대던 판단을 지운다. 주문은 그대로 두고 빈 칸부터 다시 센다. 물건은 집지 않는다."""
        _confirmed(body)
        self._clear_stop()
        if pick_engine.holding():
            pick_engine.hold_leave()
        self.go_home(body)
        pick_engine.discard()
        self._new_scene()
        job.keep_placed(self.root, None, None, None)
        for r in self.runs:  # 「작업 기록」에는 남기고, 놓은 뒤 확인과 실패 횟수에서는 뺀다
            r["spot"] = None
        path, now = self.root / "app" / "order_now.json", job.order_now(self.root)
        if now.get("back"):  # 되돌리던 중이면 그만둔다
            orders.set_now(self.root, None, {})
        elif now.get("id"):
            path.write_text(json.dumps({**now, "fresh": True}, ensure_ascii=False), encoding="utf-8")
        self._reassign()
        return {**self.get_orders({}), "reason": "촬영 대기 자세에 도착했습니다. 칸을 비우고 「시작」을 누르세요."}

    # 화면에서 목표 클래스(vision pick_target.py의 TARGET)를 바꾼다. 다음 「촬영」부터 쓴다
    TARGET_NAMES: ClassVar[dict[int, str]] = {1: "캐릭터", 2: "테이프", 3: "타이레놀"}

    def _target_file(self) -> Path:
        return self.root / "vision" / "pick_target.py"

    def get_target(self, _body: dict) -> dict:
        import re
        m = re.search(r"(?m)^TARGET = (\d+)", self._target_file().read_text(encoding="utf-8"))
        try:
            pick = json.loads((self.root / "vision" / "pick_choice.json").read_text(encoding="utf-8")).get("pick", "score")
        except (OSError, ValueError):
            pick = "score"
        return {"ok": True, "target": int(m.group(1)) if m else None, "names": self.TARGET_NAMES, "pick": pick}

    def set_pick(self, body: dict) -> dict:  # 같은 클래스가 여럿일 때 고르는 방법
        pick = body.get("pick")
        if pick not in ("score", "left", "right", "top", "bottom"):
            raise Reply(f"모르는 방법입니다: {pick}")
        (self.root / "vision" / "pick_choice.json").write_text(json.dumps({"pick": pick}), encoding="utf-8")
        pick_engine.discard()
        return {"ok": True, "pick": pick}

    def set_target(self, body: dict) -> dict:
        import re
        n = body.get("target")
        if n not in self.TARGET_NAMES:
            raise Reply(f"모르는 클래스 번호입니다: {n}")
        p = self._target_file()
        s, k = re.subn(r"(?m)^TARGET = \d+", f"TARGET = {n}", p.read_text(encoding="utf-8"), count=1)
        if k != 1:
            raise Reply("vision/pick_target.py에서 TARGET 줄을 찾지 못했습니다.")
        p.write_text(s, encoding="utf-8")
        pick_engine.discard()  # 전 클래스로 만든 경로는 버린다
        return {"ok": True, "target": n, "reason": f"목표를 {self.TARGET_NAMES[n]}({n})로 바꿨습니다. 「촬영」을 누르세요."}

    # ---------- 회별 시간 기록 표 ----------
    TIMING_COLS: ClassVar[list[str]] = ["카메라 연결", "촬영", "저장", "검출", "좌표", "경로", "동작 전 점검", "로봇 연결", "이동", "그리퍼", "합계"]
    PLAN_LAPS: ClassVar[tuple[str, ...]] = ("오프셋 적용", "색 판정·놓을 곳·경로 계산", "집는 깊이 검사", "경로 안전 검사", "팔 도달 검사", "집기 전 검사(턱 자리)")

    TIMING_PARTS: ClassVar[list[str]] = ["찍고 찾기", "계산과 점검", "집기", "옮겨 놓기", "그리퍼 여닫기", "홈 복귀"]

    def timing(self, _body: dict) -> dict:
        """app/timing_log.csv를 물건 하나 옮길 때마다 한 줄로 묶는다. 초기화한 뒤의 기록만 있다.

        cols는 표에 쓰는 세부 항목, parts는 그래프에 쓰는 여섯 구간이다. 회 번호가 없는 줄은 위치 보정이라, 경로를 새로 만들 때마다 나눈다."""
        runs: list[dict] = []
        now: dict[str, dict] = {}  # 회 번호 → 지금 채우는 줄
        path = pick_engine.TIMING_LOG
        lines = list(csv.DictReader(path.open(encoding="utf-8-sig"))) if path.exists() else []
        for row in lines:
            rid, label = row.get("회") or "", row.get("항목") or ""
            try:
                sec = float(row.get("초") or "0")
            except ValueError:
                continue
            r = now.get(rid)
            if r is None or (not rid and label == "경로 만들기 시작" and r["이동"]):
                r = now[rid] = {"종류": "작업" if rid else "보정", "날짜": row.get("시각", "")[:10], "시각": row.get("시각", "")[11:19], "속도": None, **{c: 0.0 for c in self.TIMING_COLS}, "parts": dict.fromkeys(self.TIMING_PARTS, 0.0)}
                runs.append(r)
            if label == "속도(mm/s)":
                r["속도"] = sec
                continue
            if label == "단계 촬영":  # 상주 프로그램이 없을 때(예전 방식)만 쓴다. 아래에서 처리
                r["_shot"] = r.get("_shot", 0.0) + sec
                continue
            col = next((c for start, c in (("촬영 카메라 연결", "카메라 연결"), ("촬영 촬영(", "촬영"), ("촬영 사진 저장", "저장")) if label.startswith(start)), None)
            col = col or {"단계 검출": "검출", "단계 좌표변환": "좌표", "동작 전 준비 점검": "동작 전 점검", "로봇 연결": "로봇 연결"}.get(label)
            part = "찍고 찾기" if col in ("카메라 연결", "촬영", "저장", "검출", "좌표") else "계산과 점검"
            stop = re.match(r"경유점 (\d)\(", label)
            if label in self.PLAN_LAPS or label == "충돌 거리 검사":
                col = "경로"
            elif stop:
                col, part = "이동", "집기" if int(stop[1]) <= 3 else "옮겨 놓기"
            elif label == "홈 복귀":
                col, part = "이동", "홈 복귀"
            elif label.startswith("그리퍼") and label != "그리퍼 연결":
                col, part = "그리퍼", "그리퍼 여닫기"
            if col:
                r[col] += sec
                r["합계"] += sec
                r["parts"][part] += sec
        for r in runs:  # 세부 시간이 없는 회(예전 방식)는 촬영 단계 전체를 촬영 칸에
            shot = r.pop("_shot", 0.0)
            if not (r["카메라 연결"] or r["촬영"] or r["저장"]):
                r["촬영"] += shot
                r["합계"] += shot
                r["parts"]["찍고 찾기"] += shot
        rows = [{k: ({p: round(s, 1) for p, s in v.items()} if k == "parts" else round(v, 1) if isinstance(v, float) else v) for k, v in r.items()} for r in runs]
        return {"ok": True, "cols": self.TIMING_COLS, "parts": self.TIMING_PARTS, "rows": rows}

    def timing_reset(self, _body: dict) -> dict:
        """시간 기록을 비운다. 지운 기록은 timing_log_시각.csv로 이름을 바꿔 남긴다."""
        path = pick_engine.TIMING_LOG
        if path.exists():
            path.rename(path.with_name(f"timing_log_{datetime.now():%Y%m%d_%H%M%S}.csv"))
        return {"ok": True, "reason": "시간 기록을 비웠습니다. 이전 기록은 app/timing_log_날짜.csv로 남겼습니다."}

    def reset_slots(self, _body: dict) -> dict:
        self._clear_stop()  # 연속 옮기기를 새로 시작할 때 지난 「정지」가 남아 있지 않게
        pick_engine.reset_slots(self.root)
        return {"ok": True, "reason": "놓을 곳을 모두 비웠습니다. 실제 놓을 곳의 물체도 치웠는지 보세요."}

    # ---------- 장비 테스트 (사람이 누를 때만) ----------

    def test_robot(self, _body: dict) -> dict:
        robot_io, limits = self._robot()
        pose, joints = robot_io.read_now(self.real, limits)
        return {"ok": True, "reason": "로봇 상태를 읽었습니다. 로봇은 움직이지 않았습니다.", "detail": self._status_topics(robot_io, limits), "tool_pose": [pose.x_mm, pose.y_mm, pose.z_mm, *pose.rotation_deg], "joints_deg": list(joints)}

    def _status_topics(self, robot_io, limits) -> str:
        """로봇이 상태 포트로 보내 주는 값 모두. 그리퍼 완료 신호(DI 0~2)가 펜던트 스크립트를 고치지 않아도 오는지 볼 때 쓴다. 받기만 한다."""
        if not self.real:
            return ""
        try:
            robot = robot_io._open_real(limits, False)
        except (robot_io.SafetyError, SystemExit) as e:
            return str(e)
        try:
            time.sleep(1.5)
            return "\n".join(f"{name}: {json.dumps(value, ensure_ascii=False)[:600]}" for name, (_, value) in sorted(dict(robot._latest).items()))
        finally:
            robot.close()

    def test_camera(self, _body: dict) -> dict:
        _, folder, args, outs = self.run_all.stage_plan(self.real, self.scene)[0]
        folder, outs = (self.root / "gripper" / folder).resolve(), [(self.root / "gripper" / o).resolve() for o in outs]
        reason = self.run_all.run_stage(folder, args, outs)
        self.reuse_scene = False  # 연습 장면을 새로 만들었으니 지운 장면은 사라졌다
        return {"ok": not reason, "reason": reason or "사진을 한 장 찍었습니다."}

    def test_gripper(self, body: dict) -> dict:
        _confirmed(body)
        robot_io, limits = self._robot()
        robot = pick_engine.borrow(robot_io, limits, self.real)
        gripper = None
        try:
            gripper = pick_engine.connect_gripper(self.real, limits, robot, self.root)
            wait_s = pick_engine.gripper_wait_s(self.root)  # 다 여닫히기 전에 반대 명령을 주지 않는다
            for step in (gripper.release, gripper.grip, gripper.release):
                step()
                time.sleep(wait_s)
        finally:
            if gripper is not None:
                gripper.disconnect()
            robot.close()
        return {"ok": True, "reason": "그리퍼를 열고 닫고 다시 열었습니다. 완료 신호(DI)는 아직 읽지 않습니다 — 눈으로 확인하세요."}

    # ---------- 놓을 곳 ----------

    def places(self, _body: dict) -> dict:
        """클래스마다 놓을 곳 한 자리와 이미 물체를 놓았는지(used)."""
        box = readiness.place_spots(self.root)["box"]
        work, seen = job.load(self.root), {s["id"]: s for s in self._view().get("spots", [])}
        owned = {s for i in work["items"] if i["on"] for s in i["spots"]}
        classes = [
            {"key": s["id"], "name": s["name"], "x_mm": s["x_mm"], "y_mm": s["y_mm"], "z_mm": seen.get(s["id"], {}).get("z_mm") or 8.0, "used": bool(seen.get(s["id"], {}).get("holds") is not None), "outside": False, "problem": ""}
            for s in work["spots"] if s["id"] in owned
        ]
        return {"ok": True, "problem": "", "box": box, "classes": classes}

    # ---------- 작업 설정: 물체와 자리 ----------

    def _view(self) -> dict:
        """마지막 사진의 판단(job_view.json). 없으면 빈 dict."""
        return _read_json(job.view_path(self.root, self.real)) or {}

    def _floor(self) -> np.ndarray:
        floor = cv2.imread(str(self.root / "vision" / "captures" / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED)
        if floor is None:
            raise Reply("빈 작업대 사진(floor_depth.tiff)이 없습니다. 엔지니어가 빈 작업대를 먼저 찍어야 합니다.")
        return floor

    def get_job(self, _body: dict) -> dict:
        """설정, 자리가 사진에서 보이는 곳, 마지막 사진의 판단."""
        work, floor, eye = job.load(self.root), self._floor(), job.Eye(self.root)
        marks = {}
        for s in work["spots"]:
            at = eye.spot_pixel(s, floor)
            marks[s["id"]] = None if at is None else [round(at[0]), round(at[1])]
        return {"ok": True, "job": work, "marks": marks, "r": round(job.DRAW_MM * eye.px_per_mm()), "gap": round(job.SPOT_GAP_MM * eye.px_per_mm()), "table": self.image_path("table").exists(), "table_old": self._table_age(), "close": self.close_cells(eye), "cell": round(12 * eye.px_per_mm()), "view": self._view(), "size": [floor.shape[1], floor.shape[0]]}

    def save_job(self, body: dict) -> dict:
        try:
            work = job.clean(body.get("job") or {}, self.root)
        except (ValueError, KeyError, TypeError) as e:
            raise Reply(str(e) if isinstance(e, ValueError) else "설정 모양이 맞지 않습니다. 화면을 새로 고치세요.") from None
        self._check_spots_reach(work["spots"])
        job.save(work, self.root)
        pick_engine.discard()  # 바꾸기 전 설정으로 만든 경로는 버린다
        view, depth = self._view(), cv2.imread(str(self.image_path("scene").with_name("scene_depth.tiff")), cv2.IMREAD_UNCHANGED)
        if view.get("objects") and depth is not None:  # 마지막 사진을 새 설정으로 다시 판단한다
            view, _ = job.assign(view["objects"], depth, self._floor(), "score", self.root)
            job.view_path(self.root, self.real).write_text(json.dumps(view, ensure_ascii=False), encoding="utf-8")
        return self.get_job({})

    def add_items(self, body: dict) -> dict:
        """마지막 사진에서 고른 물건을 등록한다. new = [{n, name, spot}]. spot이 "auto"면 빈 칸을 앞에서부터, 없으면 칸 없이."""
        work, view = job.load(self.root), self._view()
        color = cv2.imread(str(self.image_path("scene")))
        seen = {o["n"]: o for o in view.get("objects", [])}
        asked = body.get("new") or []
        if color is None or not asked or any(a.get("n") not in seen for a in asked):
            raise Reply("사진이 바뀌었습니다. 다시 찍고 등록하세요.")
        for k, a in enumerate(asked):
            o, spot, tall = seen[a["n"]], a.get("spot"), a.get("tall")
            learn = o["class"] not in job.MODEL_CLASSES or bool(o.get("item"))  # 이미 다른 물건으로 알아본 것을 새 이름으로 등록하면 그것도 가르칠 물건이다
            tall = float(tall) if job._num(tall) else None
            if o.get("flat") and tall is None:
                raise Reply(f"「{a.get('name')}」의 높이를 카메라가 재지 못했습니다. 자로 잰 높이(mm)를 적으세요. 등록할 물건이 아니면 「등록」을 끄세요.")
            if tall is not None and (o.get("flat") or abs(tall - o["size"][2]) > 2):  # 손으로 적은 높이를 앞으로도 쓴다
                o.update(size=[*o["size"][:2], tall], filled=bool(o.get("flat")), flat=False)
            else:
                tall = None
            if learn and not (job.GRIP_MM[0] <= o["size"][0] and o["size"][1] <= job.GRIP_MM[1]):
                raise Reply(f"크기가 {o['size'][0]:.0f} × {o['size'][1]:.0f} mm라 지금 그리퍼로 잡을 수 없습니다. {job.GRIP_MM[0]:.0f}~{job.GRIP_MM[1]:.0f} mm인 물건만 됩니다.")
            if spot == "auto":
                spot = next((s["id"] for s in work["spots"] if not any(s["id"] in i["spots"] for i in work["items"])), None)
            known = next((i for i in work["items"] if i["name"] == str(a.get("name") or "").strip()), None)
            if known is not None:  # 이미 등록한 물건을 못 알아봤을 때: 새로 만들지 않고 이번 크기와 색을 그 물건에 더한다. 칸과 파지위치는 그대로다
                if o["class"] in job.MODEL_CLASSES and o["class"] != known["class"]:
                    raise Reply(f"「{known['name']}」과 모양이 다릅니다. 다른 이름으로 등록하세요.")
                known["samples"] = [*known["samples"][-7:], o["sample"]]
                known.update({"class": o["class"] if known["class"] in job.MODEL_CLASSES else known["class"], "size": o["size"], "photo": job.photo(color, o["outline"]), "on": True, "learn": bool(known.get("learn") or learn)}, **({"tall": tall} if tall is not None else {}))
                continue
            for i in work["items"]:
                i["spots"] = [s for s in i["spots"] if s != spot]
            work["items"].append({
                "id": f"i{time.time_ns() // 1_000_000}{k}", "name": a.get("name"), "class": o["class"], "color": o["shown"], "samples": [o["sample"]],
                "size": o["size"], "photo": job.photo(color, o["outline"]), "spots": [spot] if spot else [], "on": True, "tall": tall,
                "learn": learn, "seen": o["class"] if o["class"] in job.MODEL_CLASSES else job.NEW_CLASS,
            })
        job.view_path(self.root, self.real).write_text(json.dumps(view, ensure_ascii=False), encoding="utf-8")
        reply = self.save_job({"job": work})
        by_name = {i["name"]: i for i in job.load(self.root)["items"]}
        for a in asked:
            item = by_name.get(str(a.get("name") or "").strip()[:16], {})
            if item.get("learn"):
                job.keep_lesson(color, seen[a["n"]], item, self.root)
        return reply

    # ---------- 새 물건 가르치기 ----------

    def learn_state(self, _body: dict) -> dict:
        """가르칠 물건과 모인 사진 수, 학습 진행."""
        kept, known = job.lessons(self.root), job.load(self.root)["items"]
        items = [{"id": i["id"], "name": i["name"], "count": len(kept.get(i["id"], [])), "done": i["class"] not in (*job.MODEL_CLASSES, job.NEW_CLASS)} for i in known if i.get("learn")]
        return {"ok": True, "need": LEARN_MIN, "most": job.LESSON_MAX, "items": items, **{k: v for k, v in self.learning.items() if k != "proc"}}

    def learn_start(self, _body: dict) -> dict:
        if not any(i["count"] >= LEARN_MIN for i in self.learn_state({})["items"]):
            raise Reply(f"사진이 {LEARN_MIN}장 모인 새 물건이 없습니다. 자리와 방향을 바꿔 더 찍으세요.")
        self.learning = {"on": True, "step": 0, "all": 0, "say": "준비하는 중입니다", "kind": "", "started": time.time()}
        threading.Thread(target=self._learn, daemon=True).start()
        return self.learn_state({})

    def learn_stop(self, _body: dict) -> dict:
        proc = self.learning.get("proc")
        if self.learning.get("on"):
            self.learning["cancel"] = True
            if proc is not None:
                proc.terminate()
        return {"ok": True}

    # ---------- 그리퍼 맞추기: 잡기 직전에 멈춰 벌림과 높이를 맞춘다 ----------

    def _own_grip(self, item_id: str | None = None) -> dict:
        """물건마다 맞춰 저장한 파지 번호와 집는 깊이. 저장한 번호가 없으면 크기에 맞는 번호를 고른다. item_id가 없으면 이번에 집을 물건."""
        if item_id is None:
            view = self._view()
            item_id = next((o["item"] for o in view.get("objects", []) if o["n"] == view.get("chosen")), None)
        item = next((i for i in job.load(self.root)["items"] if i["id"] == item_id), {})
        own = {k: item[k] for k in ("grip", "depth") if k in item}
        auto = None if "grip" in own else self._auto_grip(item) or (BIG_GRIP if not self._grip_table() and item.get("class") != 3 and (self._width(item) or 0) > BIG_MM else None)
        thin = item.get("class") != 3 and 0 < (self._width(item) or 0) <= BIG_MM
        return {**own, **({"grip": auto} if auto else {}), **({"wait": THIN_WAIT} if thin else {})}

    def _grip_table(self) -> dict[int, float]:
        """JRT 파지위치 1~4번에 저장한 위치(mm). 화면에서 적은 것만 있다."""
        data = _read_json(self.root / "app" / "grip_table.json") or {}
        return {int(n): float(v) for n, v in data.items() if n in ("1", "2", "3", "4") and job._num(v) and 0 <= v <= 76}

    def _width(self, item: dict) -> float | None:
        """물건의 짧은 변(mm). 사진에서 잰 값이 있으면 그것을, 없으면 등록할 때 잰 값을 쓴다."""
        seen = next((o.get("size") for o in self._view().get("objects", []) if o.get("item") and o["item"] == item.get("id") and o["state"] != "placed"), None)
        size = seen or item.get("size")
        return float(min(size[:2])) if size else None

    def _auto_grip(self, item: dict) -> int | None:
        if not item or item.get("class") == 3:  # 타이레놀은 긴 물체라 gripper_io.py에 따로 맞춘 번호를 쓴다
            return None
        width, closed = self._width(item), pick_engine._load_gripper_io(self.root).JAW_CLOSED_DIAMETER_MM
        return pick_engine.auto_preset(width, self._grip_table(), closed) if width and closed else None

    def grip_table(self, _body: dict) -> dict:
        table = self._grip_table()
        rows = [{"name": i["name"], "width": self._width(i), "grip": i.get("grip") or self._auto_grip(i), "own": bool(i.get("grip"))} for i in job.load(self.root)["items"]]
        return {"ok": True, "table": {**{str(n): v for n, v in table.items()}, "w2": (_read_json(self.root / "app" / "grip_table.json") or {}).get("w2")}, "items": rows}

    def set_grip_table(self, body: dict) -> dict:
        made = {}
        for n in ("1", "2", "3", "4", "w2"):
            v = (body.get("table") or {}).get(n)
            if v is None:
                continue
            if not job._num(v) or not 0 <= v <= 76:
                raise Reply(f"{'대기위치 2번' if n == 'w2' else f'파지위치 {n}번'}은 0~76 mm로 적으세요. 비워 두면 {'43.7 mm로 봅니다' if n == 'w2' else '그 번호는 쓰지 않습니다'}.")
            made[n] = round(float(v), 2)
        path = self.root / "app" / "grip_table.json"
        path.write_text(json.dumps(made), encoding="utf-8")
        return self.grip_table({})

    def grip_auto(self, body: dict) -> dict:
        """물건에 저장한 파지 번호를 지워 다시 자동으로 고르게 한다."""
        work = job.load(self.root)
        for i in work["items"]:
            i.pop("grip", None)
        job.save(job.clean(work, self.root), self.root)
        return self.grip_table({})

    def move_jaw(self, body: dict) -> dict:
        """그리퍼만 열거나 닫는다. act는 open 또는 close, close면 grip이 파지 위치 번호다."""
        _confirmed(body)
        shut, n = body.get("act") == "close", body.get("grip")
        if body.get("act") not in ("open", "close", "off") or (shut and n not in range(1, 11)):
            raise Reply("모르는 조작입니다.")
        if not shut and n not in (None, 1, 2):
            raise Reply("모르는 조작입니다.")
        self._clear_stop()
        if body["act"] == "off":
            if pick_engine.holding():
                raise Reply("잡기 직전에 멈춰 있을 때는 이미 신호가 모두 꺼져 있습니다.")
            why = pick_engine.jaw(self.root, self.real, off=True)
            if why:
                raise Reply(f"신호를 끄지 못했습니다: {why}")
            return {"ok": True, "reason": "그리퍼 신호 4개를 모두 껐습니다. 이제 JRT 프로그램으로 움직일 수 있습니다."}
        if pick_engine.holding():  # 물건 앞에 서 있는 로봇의 연결을 그대로 쓴다
            return self.hold_do({"act": body["act"], "value": n or 0})  # 번호를 안 고른 「그리퍼 열기」는 지금 번호 그대로 벌린다
        why = pick_engine.jaw(self.root, self.real, n if shut else None, None if shut else n)
        if why:
            raise Reply(f"그리퍼를 {'닫지' if shut else '벌리지'} 못했습니다: {why}")
        if not shut and pick_engine.JAW_SAID[0].startswith("그리퍼가 보낸 신호"):  # 오류 없이 벌렸으면 다시 묻지 않는다
            self._doubt_path().unlink(missing_ok=True)
        return {"ok": True, "reason": f"파지위치 {n}번 신호({pick_engine.preset_dos(n, self.root)})를 보내고 껐습니다. {pick_engine.JAW_SAID[0]}" if shut else f"벌리는 신호를 보내고 껐습니다. {pick_engine.JAW_SAID[0]}"}

    def hold_state(self, _body: dict) -> dict:
        view = pick_engine.hold_view()
        item = next((i for i in job.load(self.root)["items"] if i["id"] == self.hold_item), None)
        return {"ok": True, **view, "item": item and item["name"], "grip": self._own_grip(self.hold_item).get("grip") if item else None, "own": bool((item or {}).get("grip")), "saved_depth": (item or {}).get("depth")}

    def hold_look(self, _body: dict) -> dict:
        """사진을 찍어 알아본 물건 목록을 보여 준다. 로봇은 움직이지 않는다."""
        failed = self._failed_checks()
        if failed:
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}")
        self.look({})
        view = self._view()
        return {"ok": True, "size": view.get("size"), "objects": [
            {"n": o["n"], "name": o["name"], "size": o["size"], "outline": o["outline"], "ok": job.can_hold(o), "why": "" if job.can_hold(o) else "등록하지 않은 물건" if not o["item"] and o["inside"] else job.STATES.get(o["state"], "갈 수 없음")}
            for o in view.get("objects", [])]}

    def hold_start(self, body: dict) -> dict:
        """목록에서 고른 물건(n) 앞으로, 벌린 채 잡는 높이까지 가서 멈춘다. 물건은 잡지 않는다."""
        _confirmed(body)
        self._clear_stop()
        if self._grip_doubt():
            raise Reply(self._grip_doubt())
        o = next((o for o in self._view().get("objects", []) if o["n"] == body.get("n") and job.can_hold(o)), None)
        if o is None:
            raise Reply("고른 물건을 찾지 못했습니다. 사진을 다시 찍고 고르세요.")
        problem = self._wait_pose_problem()
        if problem:
            raise Reply(problem)
        path = self.root / "vision" / "captures" / "pick.json"
        path.write_text(json.dumps([o["u"], o["v"]]), encoding="utf-8")
        try:
            _, stopped = self._run_stages(skip_capture=True)
            if stopped:
                raise Reply(stopped["reason"])
            dest = (_read_json(self.target_path) or {}).get("dest")
            if not dest:
                raise Reply("그 물건으로 가는 길을 만들지 못했습니다. 놓을 칸이 하나도 없으면 「물건·칸 설정」에서 먼저 정하세요.")
            p = self._plan({**dest, "gap_mm": job.RELEASE_GAP_MM, **self._own_grip(), "standing": True})
        finally:
            path.unlink(missing_ok=True)
        if not p["ok"]:
            raise Reply(p["reason"])
        view = self._view()
        self.hold_item = next((o["item"] for o in view.get("objects", []) if o["n"] == view.get("chosen")), None)
        if (self.root / "app" / "STOP_REQUEST").exists():
            self._clear_stop()
            raise Reply("「정지」를 눌러 멈췄습니다. 로봇은 움직이지 않았습니다.")
        out = pick_engine.hold(p["token"], self.real, self.root)
        if not out["ok"]:
            raise Reply(out["reason"])
        return self.hold_state({})

    def hold_do(self, body: dict) -> dict:
        self._clear_stop()
        act, value = body.get("act"), body.get("value") or 0
        if act not in ("close", "open", "z", "up") or not job._num(value) or (act == "z" and abs(value) > 5) or (act == "close" and value not in range(1, 11)) or (act == "open" and value not in (0, 1, 2)):
            raise Reply("모르는 조작입니다.")
        why = pick_engine.hold_do(act, value)
        if why:
            raise Reply(why)
        sent = {"sent": pick_engine.preset_dos(value, self.root)} if act == "close" else {}
        return {**self.hold_state({}), **sent}

    def hold_save(self, body: dict) -> dict:
        """지금 높이와 고른 파지 번호를 이 물건의 값으로 저장한다."""
        view, work = pick_engine.hold_view(), job.load(self.root)
        item = next((i for i in work["items"] if i["id"] == self.hold_item), None)
        if not view["on"] or item is None or body.get("grip") not in range(1, 11):
            raise Reply("저장할 물건이 없습니다. 처음부터 다시 하세요.")
        item.update(grip=body["grip"], depth=view["depth"])
        job.save(job.clean(work, self.root), self.root)
        return self.hold_state({})

    # ---------- 자동 촬영: 로봇이 새 물건을 정한 자리로 옮기며 학습 사진을 찍는다 ----------

    def auto_state(self, _body: dict) -> dict:
        a = self.auto
        return {"ok": True, "name": a.get("name", ""), "kept": a.get("kept", 0), "next": a.get("next", 0), "count": len(a.get("points") or []), "to": a.get("to"), "done": bool(a.get("points")) and a["next"] >= len(a["points"]) and a.get("shot", -1) >= a["next"]}

    def auto_shoot(self, body: dict) -> dict:
        """찍고 가르칠 물건을 찾아 학습 사진으로 남긴다. 로봇은 움직이지 않는다. first면 자리를 새로 정한다."""
        if not self.real:
            raise Reply("자동 촬영은 실제 로봇이 있어야 합니다.")
        if body.get("first"):
            self._clear_stop()
            item = next((i for i in job.load(self.root)["items"] if i["id"] == body.get("item") and i.get("learn")), None)
            if item is None:
                raise Reply("가르칠 물건을 먼저 등록하세요.")
            if not (self.root / "app" / "captures" / "clear_map.json").exists():
                raise Reply("충돌 지도를 만드는 중입니다. 20초쯤 뒤에 다시 누르세요.")
            self.auto = {"item": item["id"], "name": item["name"], "points": None, "next": 0, "at": None, "kept": 0, "size": max(item["size"][:2])}
        a = self.auto
        if not a or (not body.get("first") and not a["points"]):
            raise Reply("자동 촬영을 처음부터 시작하세요.")
        failed = self._failed_checks()
        if failed:
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}")
        problem = self._wait_pose_problem()
        if problem:
            raise Reply(problem)
        os.environ["AUTO_ENTER"] = "1"
        eye = job.Eye(self.root)
        teach = f"teach={a['item']}" + ("" if a["at"] is None else ",{:.0f},{:.0f}".format(*eye.to_pixel(*eye.seen(a["at"]["x_mm"], a["at"]["y_mm"]), a["at"]["z_mm"] + a["tall"])))
        self._new_scene()
        for name, folder, args, outs in self._stages():
            self.stage, args = name, [*args, teach] if name == "검출" else args
            if name == "검출":
                self.target_path = outs[0]
            reason = self._stage_fast(name, args, outs)
            if reason is None:
                reason = self.run_all.run_stage(folder, args, outs)
            if reason:
                a["points"] = None
                raise Reply(reason)
        raw, found = _read_json(self.root / "calibration" / "base_target.json"), _read_json(self.target_path)
        a["tall"] = raw["height_mm"]
        if body.get("first"):
            self._auto_choose((raw["x_mm"], raw["y_mm"]))
        elif math.dist(job.Eye(self.root).seen(a["at"]["x_mm"], a["at"]["y_mm"]), (raw["x_mm"], raw["y_mm"])) > 45:
            a["at"] = None  # 놓다가 미끄러졌다. 다음에는 놓은 자리가 아니라 사진에 보이는 자리에서 집는다
        self._auto_keep(found)
        a["shot"] = a["next"]
        return self.auto_state({})

    def _auto_choose(self, at: tuple[float, float]) -> None:
        """물건이 사진에 다 들어오고 팔이 안전하게 닿는 자리를 고르게 고르고, 지금 물건 자리에서부터 순서를 정한다."""
        old, good, a = _read_json(self.root / "calibration" / "offset.json") or {}, [], self.auto
        for p in job.calib_points(self._floor(), self.root, len(job.TEACH_TURNS), max(job.CALIB_EDGE_MM, a["size"] / 2 + 12)):
            try:
                self._check_spots_reach([{**job.calib_target(p, [], old), "name": "촬영"}])
                good.append(p)
            except Reply:
                continue
        kept = job.lessons(self.root).get(a["item"], [])
        left = [p for p in good if all(math.dist((p["u"], p["v"]), x["at"]) > 70 for x in kept)]  # 멈췄다가 다시 시작하면 이미 찍은 자리는 건너뛴다
        a["points"] = job.order_points(left if left and len(kept) > 1 else good, at)
        if len(good) < LEARN_MIN or not a["points"]:
            count, a["points"] = len(good), None
            raise Reply(f"로봇이 안전하게 놓을 수 있는 자리가 {count}곳뿐입니다. 물건을 사진 가운데로 옮기고 다시 시작하세요.")

    def _auto_keep(self, found: dict) -> None:
        """방금 찍은 사진과 외곽선을 학습 사진으로 남긴다. 로봇이 놓은 물건이므로, 자리마다 달라 보이는 색도 그 물건의 색으로 기억한다."""
        view, work = self._view(), job.load(self.root)
        item = next((i for i in work["items"] if i["id"] == self.auto["item"]), None)
        o = min(view.get("objects") or [], key=lambda o: math.dist((o["u"], o["v"]), (found["u"], found["v"])), default=None)
        color = cv2.imread(str(self.image_path("scene")))
        if item is None or o is None or color is None or not o["inside"]:
            return
        self.auto["kept"] += job.keep_lesson(color, o, item, self.root)
        gap = min(job.color_gap(o["sample"], s) for s in item["samples"])
        if job.COLOR_MAX / 2 < gap <= job.LEARN_MAX:
            item["samples"] = [*item["samples"], o["sample"]][-8:]
            job.save(job.clean(work, self.root), self.root)

    def auto_move(self, body: dict) -> dict:
        """물건을 다음 자리로 옮기고 손목을 돌려 놓는다. 경로마다 도달·충돌 거리 검사를 통과해야 움직인다."""
        _confirmed(body)
        a = self.auto
        if not a.get("points") or a["next"] >= len(a["points"]):
            raise Reply("자동 촬영을 처음부터 시작하세요.")
        to = job.calib_target(a["points"][a["next"]], [], _read_json(self.root / "calibration" / "offset.json") or {})
        self._check_spots_reach([{**to, "name": f"촬영 {a['next'] + 1}번"}])
        dest = {"id": f"t{a['next']}", "name": f"촬영 {a['next'] + 1}", **to, "gap_mm": 2.0, "turn_deg": job.TEACH_TURNS[a["next"]], **self._own_grip(a["item"])}
        if a["at"]:
            dest["from_xy"] = [a["at"]["x_mm"], a["at"]["y_mm"]]
        p = pick_engine.plan(self.real, root=self.root, nooffset=self.nooffset, dest=dest)
        if not p["ok"] and dest["turn_deg"]:  # 돌려 놓을 수 없는 자리면 그대로 놓는다
            p = pick_engine.plan(self.real, root=self.root, nooffset=self.nooffset, dest={**dest, "turn_deg": 0})
        if not p["ok"]:
            raise Reply(p["reason"])
        if (self.root / "app" / "STOP_REQUEST").exists():
            self._clear_stop()
            raise Reply("「정지」를 눌러 멈췄습니다. 로봇은 움직이지 않았습니다.")
        a["to"] = [to["x_mm"], to["y_mm"]]
        out = pick_engine.execute(p["token"], self.real, self.root)
        if not out["ok"]:
            a["points"] = None  # 물건 자리를 더는 정확히 모른다
            raise Reply(out["reason"])
        a["at"], a["next"] = to, a["next"] + 1
        return self.auto_state({})

    def _learn(self) -> None:
        """vision/learn.py를 돌리고, 합격하면 모델을 바꾼다. 도는 동안 잠가서 촬영과 로봇 동작을 막는다. 앞 모델은 날짜를 붙여 남긴다."""
        now = self.learning
        with self.lock:
            try:
                self._close_worker()  # GPU 메모리를 비운다. 끝나면 새 모델로 다시 켠다
                vision, lines, result = self.root / "vision", [], None
                proc = now["proc"] = subprocess.Popen([sys.executable, "-u", "learn.py", *(["--cpu"] if os.environ.get("LEARN_CPU") else [])], cwd=vision, env={**os.environ, "PYTHONIOENCODING": "utf-8"},
                                                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
                if now.get("cancel"):
                    proc.terminate()
                for line in proc.stdout:
                    if line.startswith("@@STEP"):
                        step, count = (int(x) for x in line.split()[1:3])
                        now.update(step=step, all=count, say="배우는 중입니다" if step < count else "시험하는 중입니다")
                    elif line.startswith("@@RESULT"):
                        result = json.loads(line[8:])
                    else:
                        lines.append(line)
                        print(line, end="", flush=True)
                code = proc.wait()
                (self.root / "app" / "learn.log").write_text("".join(lines) + json.dumps(result, ensure_ascii=False), encoding="utf-8")
                if now.get("cancel"):
                    now.update(kind="warn", say="학습을 멈췄습니다. 지금 모델은 그대로입니다")
                elif code or result is None:
                    now.update(kind="fail", say=next((x.strip() for x in reversed(lines) if x.strip()), "알 수 없는 오류") + " 지금 모델은 그대로입니다")
                else:
                    score = f"새 물건 {result['new']['there']}개 중 {result['new']['found']}개, 알던 물건 {result['after']['there']}개 중 {result['after']['found']}개를 맞혔습니다"
                    if result["ok"]:
                        self._swap_model(result["ids"])
                        now.update(kind="ok", say=f"다 배웠습니다. 시험에서 {score}")
                    else:
                        now.update(kind="warn", say=f"시험에 떨어져 지금 모델을 그대로 씁니다. {score}. 사진을 더 모아 다시 하세요")
            except Exception as e:  # noqa: BLE001  이유를 화면에 보인다
                traceback.print_exc()
                now.update(kind="fail", say=f"학습하지 못했습니다: {type(e).__name__}: {e}")
            finally:
                now["on"] = False
        self._get_worker()

    def _swap_model(self, ids: dict[str, int]) -> None:
        vision, work = self.root / "vision", job.load(self.root)
        old = vision / f"model_{datetime.now():%Y%m%d_%H%M%S}.pt"
        (vision / "model.pt").rename(old)
        try:
            (vision / "model_new.pt").rename(vision / "model.pt")
        except OSError:
            old.rename(vision / "model.pt")
            raise
        for item in work["items"]:
            item["class"] = ids.get(item["id"], item["class"])
        job.save(job.clean(work, self.root), self.root)

    def _close_worker(self) -> None:
        """비전 상주 프로그램을 차례대로 끝낸다. 카메라를 놓은 뒤에 끝나야 다음에 바로 연결된다."""
        w, App._worker = App._worker, None
        if w is not None and w.poll() is None:
            try:
                w.stdin.close()
                w.wait(20)
            except (OSError, subprocess.TimeoutExpired):
                w.kill()

    # ---------- 사진 모음, 노트북끼리 옮기기 ----------

    def photos(self, _body: dict) -> dict:
        """최근에 찍은 사진과 그때의 판단. 새 것부터 100장."""
        made = []
        for path in sorted((self.root / "app" / "photos").glob("*/*.json"), reverse=True)[:100]:
            one = _read_json(path)
            if one:
                made.append({"key": f"{path.parent.name}/{path.stem}", "time": f"{path.parent.name[4:6]}/{path.parent.name[6:]} {path.stem[:2]}:{path.stem[2:4]}:{path.stem[4:6]}", "states": job.STATES, **one})
        return {"ok": True, "photos": made}

    def pack(self) -> bytes:
        """등록한 물건, 학습 사진, 최근 사진 200장을 압축 파일 하나로. 모델과 로봇 보정값은 노트북마다 달라 넣지 않는다."""
        out = io.BytesIO()
        with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED) as z:
            z.writestr("items.json", json.dumps(job.load(self.root)["items"], ensure_ascii=False))
            for path in sorted((self.root / "app" / "lessons").glob("*.*")):
                z.write(path, f"lessons/{path.name}")
            for shot in sorted((self.root / "app" / "photos").glob("*/*.json"))[-200:]:
                for path in shot.parent.glob(f"{shot.stem}*"):
                    z.write(path, f"photos/{path.parent.name}/{path.name}")
        return out.getvalue()

    def upload(self, _body: dict) -> dict:
        """최근 사진과 학습 사진을 깃허브의 photos 가지에 올린다. 지금 작업 중인 가지와 파일은 건드리지 않는다(색인을 따로 쓴다)."""
        repo, app_dir, cap = self.root.parent, self.root / "app", self.root / "vision" / "captures"
        index = app_dir / "photos.index"
        env = {**os.environ, "GIT_INDEX_FILE": str(index), "GIT_TERMINAL_PROMPT": "0", **{f"GIT_{who}_{k}": v for who in ("AUTHOR", "COMMITTER") for k, v in (("NAME", "robot-app"), ("EMAIL", "robot-app@users.noreply.github.com"))}}

        def git(*args: str, data: bytes | None = None) -> str:
            out = subprocess.run(["git", *args], cwd=repo, env=env, input=data, capture_output=True, timeout=300, check=False)
            if out.returncode:
                raise Reply(f"깃에 올리지 못했습니다: {out.stderr.decode('utf-8', 'replace').strip()[-300:]}")
            return out.stdout.decode("utf-8", "replace").strip()

        files: dict[str, bytes] = {"items.json": json.dumps(job.load(self.root)["items"], ensure_ascii=False).encode()}
        for path in sorted((app_dir / "lessons").glob("*.*")):
            files[f"lessons/{path.name}"] = path.read_bytes()
        for shot in sorted((app_dir / "photos").glob("*/*.json"))[-40:]:
            for path in shot.parent.glob(f"{shot.stem}*"):
                files[f"photos/{path.parent.name}/{path.name}"] = path.read_bytes()
        for name in ("table.png", "scene_color.png"):
            image = cv2.imread(str(cap / name))
            if image is not None:
                files[f"now/{name[:-4]}.jpg"] = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()
        for name in ("floor_depth.tiff", "scene_depth.tiff"):
            image = cv2.imread(str(cap / name), cv2.IMREAD_UNCHANGED)
            if image is not None:
                files[f"now/{name[:-5]}.png"] = cv2.imencode(".png", (np.nan_to_num(image, nan=0.0, posinf=0.0, neginf=0.0).clip(0, 6500) * 10).astype(np.uint16))[1].tobytes()
        try:
            index.unlink(missing_ok=True)
            here = _read_json(app_dir / "laptop.json") or {"id": f"{time.time_ns() // 1_000_000 % 100000:05d}"}  # 노트북 이름 대신 아무 뜻 없는 번호로 나눈다
            (app_dir / "laptop.json").write_text(json.dumps(here), encoding="utf-8")
            old = git("ls-remote", "origin", "refs/heads/photos").split()
            if old:
                git("fetch", "origin", "photos")
                git("read-tree", old[0])
            lines = [f"100644 {git('hash-object', '-w', '--stdin', data=data)}\t{here['id']}/{name}" for name, data in files.items()]
            git("update-index", "--add", "--index-info", data=("\n".join(lines) + "\n").encode())
            made = git("commit-tree", git("write-tree"), *(["-p", old[0]] if old else []), "-m", f"사진 {datetime.now():%m-%d %H:%M}")
            git("push", "origin", f"{made}:refs/heads/photos")
        except FileNotFoundError:
            raise Reply("이 노트북에 git이 없거나 저장소가 압축 파일로 받은 것이라 올릴 수 없습니다. 「내보내기」를 쓰세요.") from None
        except subprocess.TimeoutExpired:
            raise Reply("5분 안에 올리지 못했습니다. 인터넷을 확인하세요.") from None
        finally:
            index.unlink(missing_ok=True)
        return {"ok": True, "reason": f"사진을 깃에 올렸습니다(photos 가지, {here['id']} 폴더)"}

    def unpack(self, data: bytes) -> dict:
        """pack으로 만든 파일을 더한다. 이미 있는 물건과 사진은 그대로 둔다. 정한 이름과 모양의 파일만 받는다."""
        try:
            with zipfile.ZipFile(io.BytesIO(data)) as z:
                if sum(i.file_size for i in z.infolist()) > 4 * PACK_MAX:
                    raise Reply("파일이 너무 큽니다.")
                items, files = json.loads(z.read("items.json")), {i.filename: z.read(i) for i in z.infolist() if PACK_NAME.fullmatch(i.filename)}
        except (zipfile.BadZipFile, KeyError, ValueError):
            raise Reply("이 앱에서 「내보내기」로 만든 파일이 아닙니다.") from None
        work = job.load(self.root)
        ids, names, added = {i["id"] for i in work["items"]}, {i["name"] for i in work["items"]}, []
        for i in items if isinstance(items, list) else []:
            if not isinstance(i, dict) or i.get("id") in ids or i.get("name") in names:
                continue
            if i.get("class") not in job.MODEL_CLASSES:  # 저쪽 모델이 배운 번호는 이쪽 모델에 없다
                i["class"] = i.get("seen") or job.NEW_CLASS
            added.append({**i, "spots": []})
        try:
            work = job.clean({**work, "items": [*work["items"], *added]}, self.root)
        except (ValueError, KeyError, TypeError, AttributeError):
            raise Reply("파일 안의 물건 정보가 맞지 않습니다.") from None
        count = 0
        for name, raw in files.items():
            path = self.root / "app" / name
            if not path.exists():
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(raw)
                count += name.endswith(".jpg")
        job.save(work, self.root)
        return {"ok": True, "reason": f"물건 {len(added)}개와 사진 {count}장을 가져왔습니다. 놓을 칸은 「설정」에서 정하세요"}

    def column(self, _body: dict) -> dict:
        """사진 오른쪽에 세로 세 칸을 만들고, 지금 사진에 보이는 물건부터 한 칸씩 배정한다. 앞 설정은 날짜를 붙여 남긴다."""
        work, path = job.load(self.root), self.root / "app" / "job.json"
        spots = job.column_spots(self._floor(), self.root)
        self._check_spots_reach(spots)
        if path.exists():
            path.with_name(f"job_{datetime.now():%Y%m%d_%H%M%S}.json").write_bytes(path.read_bytes())
        seen = [o.get("item") for o in self._view().get("objects", [])]
        on = sorted((i["id"] for i in work["items"] if i["on"]), key=lambda i: i not in seen)  # 보이는 것 먼저, 나머지는 등록한 순서
        for item in work["items"]:
            item["spots"] = [spots[on.index(item["id"])]["id"]] if item["id"] in on[: len(spots)] else []
        return self.save_job({"job": {**work, "spots": spots}})

    def _check_spots_reach(self, spots: list[dict]) -> None:
        """자리마다 팔이 닿고 작업 범위 안인지 움직이기 전에 본다."""
        robot_io, limits = self._robot()
        (x0, x1), (y0, y1), (_, z1) = limits.workspace_mm
        for s in spots:
            if not (x0 <= s["x_mm"] <= x1 and y0 <= s["y_mm"] <= y1):
                raise Reply(f"「{s['name']}」 자리는 로봇 작업 범위 밖입니다. 작업대 가운데 쪽을 고르세요.")
            poses = [robot_io.Pose(s["x_mm"], s["y_mm"], z, tuple(limits.tool_rotation_deg)) for z in (z1, limits.z_min_mm + 5)]
            if pick_engine.reach(self.root, self.real, limits, poses)[2]:
                raise Reply(f"「{s['name']}」 자리에는 로봇 팔이 닿지 않습니다. 로봇 쪽으로 옮기세요.")
            gap = self._gap(limits, s["x_mm"], s["y_mm"])
            if gap < clearance.LIMIT_MM:
                raise Reply(f"「{s['name']}」 자리는 로봇 몸에 너무 가깝습니다. 그리퍼가 {gap:.0f} mm까지 다가갑니다(허용 {clearance.LIMIT_MM:.0f} mm). 빨간 구역 밖을 고르세요.")

    def _gap(self, limits, x: float, y: float) -> float:
        checker = pick_engine.clearance_checker(self.root, limits)
        return checker.spot(x, y, limits.workspace_mm[2][1], limits.z_min_mm + 5, tuple(limits.tool_rotation_deg), limits.home_joints_deg)

    def make_clear_map(self) -> None:
        """작업대 어디까지 내려가도 되는지 미리 계산해 captures/clear_map.json에 둔다. 앱을 켤 때 뒤에서 한 번 돈다."""
        path = self.root / "app" / "captures" / "clear_map.json"
        try:
            _, limits = self._robot()
            (x0, x1), (y0, y1), _ = limits.workspace_mm
            cells = [[round(float(x), 1), round(float(y), 1), round(self._gap(limits, float(x), float(y)))] for x in np.arange(x0, x1 + 1, 12) for y in np.arange(y0, y1 + 1, 12)]
        except (SystemExit, OSError, ValueError, TypeError) as e:
            print(f"충돌 지도를 만들지 못했습니다. 경로마다 따로 검사합니다: {e}", flush=True)
            return
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({"cells": cells}), encoding="utf-8")
        self._drop_close_spots(limits)

    def _drop_close_spots(self, limits) -> None:
        """예전에 저장한 자리 가운데 로봇 몸에 너무 가까운 것을 뺀다. 바꾸기 전 설정은 job_날짜.json으로 남긴다."""
        work = job.load(self.root)
        bad = {s["id"]: s["name"] for s in work["spots"] if self._gap(limits, s["x_mm"], s["y_mm"]) < clearance.LIMIT_MM}
        if not bad:
            return
        path = self.root / "app" / "job.json"
        if path.exists():
            path.with_name(f"job_{datetime.now():%Y%m%d_%H%M%S}.json").write_bytes(path.read_bytes())
        work["spots"] = [s for s in work["spots"] if s["id"] not in bad]
        for item in work["items"]:
            item["spots"] = [s for s in item["spots"] if s not in bad]
        job.save(work, self.root)
        print(f"로봇 몸에 너무 가까운 자리를 뺐습니다: {', '.join(bad.values())}", flush=True)

    def close_cells(self, eye) -> list[list[int]]:
        """화면에 빨갛게 칠할 칸(사진 픽셀): 로봇 몸에 너무 가까운 곳."""
        cells = (_read_json(self.root / "app" / "captures" / "clear_map.json") or {}).get("cells", [])
        return [[round(p) for p in eye.to_pixel(*eye.seen(x, y), 8.0)] for x, y, gap in cells if gap < job.CLOSE_MM]

    def reset_job(self, _body: dict) -> dict:
        """처음 설정으로. 지금 설정은 이름을 바꿔 남긴다."""
        path = self.root / "app" / "job.json"
        if path.exists():
            path.rename(path.with_name(f"job_{datetime.now():%Y%m%d_%H%M%S}.json"))
        pick_engine.discard()
        return self.get_job({})

    def new_spot(self, body: dict) -> dict:
        try:
            return {"ok": True, **job.spot_from_pixel(float(body["u"]), float(body["v"]), self._floor(), self.root)}
        except ValueError as e:
            raise Reply(str(e)) from None

    def look(self, body: dict) -> dict:
        """사진을 찍고(keep이면 마지막 사진으로) 무엇이 어디 있는지만 본다. 로봇은 움직이지 않는다."""
        pick_engine.discard()
        os.environ["AUTO_ENTER"] = "1"
        keep = bool(body.get("keep")) and self.image_path("scene").exists()
        if not keep:
            problem = self._wait_pose_problem()
            if problem:
                raise Reply(problem)
            if self.reuse_scene:  # 연습: 다시 찍으면 다음 장면을 보여 준다
                self.scene, self.reuse_scene = self.scene + 1, False
            self._new_scene()
        for name, folder, args, outs in self._stages()[:3]:
            if name not in ("촬영", "검출") or (keep and name == "촬영"):
                continue
            self.stage = name
            if name == "검출":
                self.target_path = outs[0]
            reason = self._stage_fast(name, args, outs)
            if reason is None:
                reason = self.run_all.run_stage(folder, args, outs)
            if reason and not (name == "검출" and "목표 물체(" in reason):
                raise Reply(reason)
            if name == "촬영" and not self.real:
                self.reuse_scene = True  # 「시작」이 지금 보는 장면을 그대로 쓰게 한다
        if body.get("table") and self.real:  # 작업 설정의 배경. 높이 기준(floor_depth.tiff)은 바꾸지 않는다
            seen = len(self._view().get("objects", []))
            if seen:
                raise Reply(f"물체 {seen}개가 보입니다. 작업대를 비우고 다시 누르세요.")
            self.image_path("table").write_bytes(self.image_path("scene").read_bytes())
        return self.get_job({})

    # ---------- 주문 ----------

    def _reassign(self) -> None:
        """주문이 바뀌면 마지막 사진을 새 주문으로 다시 판단한다. 사진은 다시 찍지 않는다."""
        pick_engine.discard()
        view, depth = self._view(), cv2.imread(str(self.image_path("scene").with_name("scene_depth.tiff")), cv2.IMREAD_UNCHANGED)
        if view.get("objects") and depth is not None:
            view, _ = job.assign(view["objects"], depth, self._floor(), "score", self.root)
            job.view_path(self.root, self.real).write_text(json.dumps(view, ensure_ascii=False), encoding="utf-8")

    def _orders(self, func):
        try:
            return func()
        except orders.OrderError as e:
            raise Reply(str(e)) from None

    def get_orders(self, _body: dict) -> dict:
        """주문 목록, 지금 하는 주문, 칸마다 맞는 물건이 놓였는지(마지막 사진 기준)."""
        work, now = job.load(self.root), job.order_now(self.root)
        held = {s["id"]: s.get("holds") is not None for s in self._view().get("spots", [])}
        filled = [s["name"] for s in work["spots"] if s["id"] in (now.get("want") or {}) and held.get(s["id"])]
        return {"ok": True, "orders": self._orders(lambda: orders.listing(self.root)), "now": now.get("id"), "filled": filled, "fixed": self._fixed(work), "back": {k: now[k] for k in ("id", "lines")} | {"who": "", "back": True, "state": orders.DOING} if now.get("back") else None, "modes": repeat.MODES, "saved": self._saved(work), "spots": [s["name"] for s in work["spots"]], "items": [{"name": i["name"], "color": i["color"], "photo": i.get("photo", "")} for i in work["items"] if i["on"]]}

    def _fixed(self, work: dict) -> dict:
        """고정 주문을 지금 칸 수와 등록한 물건에 맞춰 돌려준다. 정한 적이 없으면 마지막 주문(없으면 등록한 순서)을 넣어 둔다."""
        plan, spots, known = orders.fixed(self.root), [s["name"] for s in work["spots"]], [i["name"] for i in work["items"] if i["on"]]
        if not any(plan["names"]):
            rows = self._orders(lambda: orders.listing(self.root))
            last = {x["spot"]: x["item"] for x in rows[-1]["lines"]} if rows else {}
            plan["names"] = [last.get(s, "") for s in spots] if last else known[:len(spots)]
        names = [n if n in known else "" for n in [*plan["names"], *[""] * len(spots)][:len(spots)]]
        return {"on": plan["on"] and any(names), "names": names, "times": plan["times"], "back": plan["back"]}

    def _saved(self, work: dict) -> bool:
        """지금 고정 주문의 물건을 되돌릴 자리가 모두 저장돼 있는가."""
        ids, places = {i["name"]: i["id"] for i in work["items"]}, repeat.saved(self.root)
        need = [ids[n] for n in self._fixed(work)["names"] if n]
        return bool(need) and all(len(places.get(i, [])) >= need.count(i) for i in need)

    def _fits(self, x: float, y: float) -> bool:
        """로봇이 이 자리에 놓을 수 있는가."""
        try:
            self._check_spots_reach([{"name": "되돌릴 곳", "x_mm": x, "y_mm": y}])
        except Reply:
            return False
        return job.gap_at(self.root, x, y) >= repeat.BODY_MM

    def _scatter(self, work: dict, ids: list[str], seed: int | None = None) -> list[tuple[float, float]]:
        items = {i["id"]: i for i in work["items"]}
        plan = self._fixed(work)["names"]
        names = {i["name"]: i for i in work["items"]}
        used = [(s, job.spot_radius(names.get(n))) for s, n in zip(work["spots"], plan)]
        places = repeat.scatter(self.root, self._floor(), [job.spot_radius(items[i]) for i in ids], [s for s, _ in used], [r for _, r in used], self._fits, seed)
        if places is None:
            raise Reply("물건을 겹치지 않게 놓을 자리를 찾지 못했습니다. 고정 주문의 물건 수를 줄이거나 「처음 자리로」를 고르세요.")
        return places

    def save_back(self, body: dict) -> dict:
        """되돌릴 자리를 저장한다. how가 now면 지금 사진에서 물건이 있는 자리, auto면 겹치지 않게 나눈 자리."""
        work = job.load(self.root)
        ids, places = {i["name"]: i["id"] for i in work["items"]}, {}
        need = [ids[n] for n in self._fixed(work)["names"] if n]
        if not need:
            raise Reply("먼저 고정 주문에 물건을 고르세요.")
        if body.get("how") == "auto":
            for item, at in zip(need, self._scatter(work, need)):
                places.setdefault(item, []).append(list(at))
        else:
            eye = job.Eye(self.root)
            for o in self._view().get("objects", []):
                if o.get("item") in need and o.get("inside") and o.get("state") != "placed" and len(places.get(o["item"], [])) < need.count(o["item"]):
                    places.setdefault(o["item"], []).append([round(a, 1) for a in eye.unseen(o["x_mm"], o["y_mm"])])
            if any(len(places.get(i, [])) < need.count(i) for i in need):
                raise Reply("사진에서 고정 주문의 물건을 모두 찾지 못했습니다. 물건을 왼쪽에 놓고 사진을 찍은 뒤 다시 누르세요.")
        repeat.save_places(self.root, places)
        return self.get_orders({})

    def start_back(self, body: dict) -> dict:
        """칸에 담긴 물건을 되돌려 놓는 일을 건다. 로봇은 「시작」할 때 움직인다."""
        now, work = job.order_now(self.root), job.load(self.root)
        if body.get("stop") and now.get("back"):  # 하다 만 되돌리기를 그만둔다
            orders.set_now(self.root, None, {})
            self._reassign()
            return self.get_orders({})
        if now.get("id"):
            raise Reply("하던 일이 남아 있습니다. 「이어서」나 「새로 시작」을 누르세요.")
        plan, ids = self._fixed(work), {i["name"]: i["id"] for i in work["items"]}
        want = [(s["id"], ids[n]) for s, n in zip(work["spots"], plan["names"]) if n]
        mode = body.get("mode") or plan["back"]
        if mode == "random":
            places = self._scatter(work, [i for _, i in want])
        else:
            left = {k: [tuple(p) for p in v] for k, v in (repeat.saved(self.root) if mode == "saved" else repeat.first(self.root)).items()}
            if any(len(left.get(i, [])) < sum(x == i for _, x in want) for _, i in want):
                raise Reply("저장한 자리가 없습니다. 「자동으로 정하기」나 「지금 자리 저장」을 누르세요." if mode == "saved" else "처음에 물건이 어디 있었는지 기록이 없습니다. 고정 주문을 한 번 한 뒤에 쓰거나 「매번 무작위」를 고르세요.")
            places = [left[i].pop(0) for _, i in want]
        (self.root / "app" / "order_now.json").write_text(json.dumps(repeat.back_order(want, places, {i["id"]: i["name"] for i in work["items"]}), ensure_ascii=False), encoding="utf-8")
        self._reassign()
        return self.get_orders({})

    # ---------- 시험 결과 ----------

    def _trial_info(self) -> dict:
        cfg = pick_engine.read_settings(self.root)
        now = job.order_now(self.root)
        return {"방법": repeat.MODES.get(orders.fixed(self.root)["back"], ""), "물건 수": len(now.get("want") or {}), "속도(mm/s)": f"{cfg.get('TRAVEL_MM_S', 0):g}", "처음 자리": json.dumps(repeat.first(self.root), separators=(",", ":"))}

    def _is_fixed(self, number: str | None) -> bool:
        return any(o["id"] == number and o["who"] == FIXED_WHO for o in self._orders(lambda: orders.listing(self.root)))

    def trial_stop(self, body: dict) -> dict:
        """고정 주문을 하다 멈췄다. 맞게 담은 수는 마지막 사진에서 확인한 것만 센다."""
        now = job.order_now(self.root)
        if self._is_fixed(now.get("id")):
            held = sum(s["id"] in now["want"] and s.get("holds") is not None for s in self._view().get("spots", []))
            repeat.stopped(self.root, now["id"], str(body.get("reason") or ""), body.get("human") is True, **{**self._trial_info(), "맞게 담은 수": held})
        return {"ok": True}

    def trials(self, _body: dict) -> dict:
        found = repeat.rows(self.root)
        today = f"{datetime.now():%Y-%m-%d}"
        pack = lambda rows: {"rows": rows, "sum": repeat.summary(rows)}  # noqa: E731
        some = lambda rows: {"all": pack(rows), "random": pack([r for r in rows if r["방법"] == repeat.MODES["random"]])}  # noqa: E731
        return {"ok": True, "today": some([r for r in found if r["시각"].startswith(today)]), "every": some(found), "cols": repeat.COLS}

    def set_fixed(self, body: dict) -> dict:
        """고정 주문을 켜고 끄거나 칸마다 담을 물건을 바꾼다. 로봇은 움직이지 않는다."""
        work = job.load(self.root)
        now = self._fixed(work)
        names = [str(n or "") for n in body["names"]] if isinstance(body.get("names"), list) else now["names"]
        times, back = body.get("times", now["times"]), body.get("back", now["back"])
        if not isinstance(times, int) or not 1 <= times <= 50 or back not in repeat.MODES:
            raise Reply("반복은 1~50번으로 정하세요.")
        self._orders(lambda: orders.set_fixed(self.root, body.get("on", now["on"]) is True, names[:len(work["spots"])], [i["name"] for i in work["items"] if i["on"]], times, back))
        if job.order_now(self.root).get("back") and "on" in body:  # 탭을 바꾸면 되돌리던 일은 그만둔다
            orders.set_now(self.root, None, {})
        if not job.order_now(self.root):
            self._reassign()
        return self.get_orders({})

    def add_order(self, body: dict) -> dict:
        work = job.load(self.root)
        made = self._orders(lambda: orders.add(self.root, str(body.get("who") or ""), list(body.get("names") or []), [s["name"] for s in work["spots"]], [i["name"] for i in work["items"] if i["on"]]))
        return {**self.get_orders({}), "made": made}

    def import_orders(self, body: dict) -> dict:
        work = job.load(self.root)
        count = self._orders(lambda: orders.take_in(self.root, str(body.get("text") or "")[:200000], [s["name"] for s in work["spots"]], [i["name"] for i in work["items"] if i["on"]]))
        return {**self.get_orders({}), "count": count}

    def start_order(self, body: dict) -> dict:
        """주문 하나를 로봇이 할 일로 건다. 번호가 없으면 가장 오래된 대기 주문. 로봇은 움직이지 않는다."""
        if body.get("fixed") and not job.order_now(self.root):  # 고정 주문: 「시작」을 누를 때마다 같은 주문을 새로 적는다
            work = job.load(self.root)
            pairs = [(s["name"], n) for s, n in zip(work["spots"], self._fixed(work)["names"]) if n]
            made = self._orders(lambda: orders.add(self.root, FIXED_WHO, [n for _, n in pairs], [s for s, _ in pairs], [i["name"] for i in work["items"] if i["on"]]))
            body = {"id": made["id"]}
        rows = self._orders(lambda: orders.listing(self.root))
        number = body.get("id") or next((o["id"] for o in rows if o["state"] == orders.DOING), None) or next((o["id"] for o in rows if o["state"] == orders.WAIT), None)
        order = next((o for o in rows if o["id"] == number), None)
        if order is None:
            raise Reply("기다리는 주문이 없습니다.")
        now = job.order_now(self.root)
        self._orders(lambda: orders.set_now(self.root, order, job.load(self.root), now.get("fresh", True) if now.get("id") == number else True))
        if now.get("id") not in (None, number) and any(o["id"] == now["id"] and o["state"] == orders.DOING for o in rows):
            self._orders(lambda: orders.mark(self.root, now["id"], orders.WAIT))
        self._orders(lambda: orders.mark(self.root, number, orders.DOING))
        if now.get("id") != number:
            job.keep_placed(self.root, None, None, None)
        self._reassign()
        return self.get_orders({})

    def _left_over(self) -> list[str]:
        """새 주문의 첫 사진이면, 앞 주문 물건이 남아 있는 칸 이름. 다 비었으면 표시를 지우고 주문을 시작한다."""
        path, now = self.root / "app" / "order_now.json", job.order_now(self.root)
        if not now.get("fresh"):
            return []
        left = [s["name"] for s in self._view().get("spots", []) if s["id"] in now["want"] and s["full"]]
        if not left:
            repeat.keep_first(self.root, self._view(), now["want"])
            path.write_text(json.dumps({**now, "fresh": False}, ensure_ascii=False), encoding="utf-8")
        return left

    def orders_file(self, _body: dict) -> dict:
        return {"ok": True, "text": orders.dump(self._orders(lambda: orders.read(self.root)))}

    def finish_order(self, body: dict) -> dict:
        """마지막 사진에서 주문한 칸이 모두 맞게 찼으면 「완료」로 적는다. 모자라면 무엇이 없는지 알려 준다."""
        now, work = job.order_now(self.root), job.load(self.root)
        want = now.get("want")
        if not want or now.get("fresh"):
            raise Reply("지금 하는 주문이 없습니다.")
        held = {s["id"]: s.get("holds") is not None for s in self._view().get("spots", [])}
        names = {i["id"]: i["name"] for i in work["items"]}
        short = [names.get(item, "물건") for spot, item in want.items() if not held.get(spot)]
        if short:
            return {**self.get_orders({}), "done": False, "short": short}
        if now.get("back"):
            self._orders(lambda: orders.set_now(self.root, None, work))
            self._reassign()
            return {**self.get_orders({}), "done": True, "finished": now["id"]}
        seconds = body.get("seconds")
        if self._is_fixed(now["id"]):
            off, whole = repeat.off_by(self.root, self._view(), want), float(seconds) if isinstance(seconds, (int, float)) else None
            check = time.monotonic() - self.placed_at if self.placed_at else 0.0
            repeat.finished(self.root, now["id"], **{**self._trial_info(), "맞게 담은 수": len(want), "담은 시간(초)": f"{max(0.0, whole - check):.0f}" if whole else "", "확인까지(초)": f"{whole:.0f}" if whole else "", "가장 큰 차이(mm)": max(off, default=""), "평균 차이(mm)": f"{sum(off) / len(off):.1f}" if off else ""})
        self._orders(lambda: orders.mark(self.root, now["id"], orders.DONE, float(seconds) if isinstance(seconds, (int, float)) else None))
        self._orders(lambda: orders.set_now(self.root, None, work))
        pick_engine.discard()  # 화면은 다 담은 모습 그대로 둔다. 다시 판단하면 칸 배정이 지워져 담은 물건이 「칸을 안 정함」으로 바뀐다
        return {**self.get_orders({}), "done": True, "finished": now["id"]}

    def cancel_order(self, body: dict) -> dict:
        number = str(body.get("id") or "")
        self._orders(lambda: orders.mark(self.root, number, orders.CANCEL))
        if job.order_now(self.root).get("id") == number:
            orders.set_now(self.root, None, {})
            self._reassign()
        return self.get_orders({})

    def delete_orders(self, body: dict) -> dict:
        """주문을 목록에서 지운다. id 하나, 또는 ended면 완료·취소한 주문 모두."""
        rows = self._orders(lambda: orders.listing(self.root))
        numbers = [o["id"] for o in rows if o["state"] in (orders.DONE, orders.CANCEL)] if body.get("ended") else [str(body.get("id") or "")]
        count = self._orders(lambda: orders.remove(self.root, numbers))
        return {**self.get_orders({}), "count": count}

    def order_again(self, body: dict) -> dict:
        """같은 물건으로 새 주문을 넣는다."""
        old = next((o for o in self._orders(lambda: orders.listing(self.root)) if o["id"] == body.get("id")), None)
        if old is None:
            raise Reply("그 주문을 찾지 못했습니다.")
        return self.add_order({"who": old["who"], "names": [x["item"] for x in old["lines"]]})

    # ---------- 촬영 자세 옮기기 ----------

    def _spots_off_plate(self) -> list[dict]:
        """타공판 밖으로 걸친 칸과 옮길 쪽. 그 칸에 놓을 물건의 테두리 자리가 구멍 무늬 없이 매끈하면 그쪽은 판 밖이다.

        사진 밖으로 나간 쪽은 알 수 없으므로 말하지 않는다. 칸 가운데에도 무늬가 없으면(연습 그림 등) 타공판이 아닌 것으로 보고 넘어간다."""
        path = self.image_path("table")
        gray = cv2.imread(str(path if path.exists() else self.image_path("scene")), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return []
        floor, eye = self._floor(), job.Eye(self.root)
        px, (h, w), out = eye.px_per_mm(), gray.shape, []

        def rough(u0: float, u1: float, v0: float, v1: float) -> float:
            """구멍 무늬의 세기. 넓게 밝아지는 조명은 빼고 잔무늬만 본다."""
            part = gray[max(0, round(v0)):round(v1), max(0, round(u0)):round(u1)].astype(np.float32)
            return float((part - cv2.GaussianBlur(part, (0, 0), 12)).std())

        c, work = 15 * px, job.load(self.root)
        for s in work["spots"]:
            size = max([2 * job.TAPE_R_MM, *(max(i["size"][:2]) for i in work["items"] if i.get("on") and s["id"] in i["spots"] and i.get("size"))])  # 이 칸에 놓을 물건의 지름
            at = eye.spot_pixel(s, floor)
            if at is None:
                continue
            u, v = at[:2]
            band, near = EDGE_MM * px, 8 * px
            if rough(u - 2 * band, u + 2 * band, v - 2 * band, v + 2 * band) < SMOOTH:
                continue
            for side, to, room in (("오른쪽", "왼쪽", w - u), ("왼쪽", "오른쪽", u), ("아래", "위", h - v), ("위", "아래", v)):
                b = min((size / 2 + 0.5) * px, room - 1)  # 테두리가 사진 밖이면 사진에 보이는 데까지만 본다
                a = b - band
                if a < near:
                    continue
                box = {"오른쪽": (u + a, u + b, v - c, v + c), "왼쪽": (u - b, u - a, v - c, v + c), "아래": (u - c, u + c, v + a, v + b), "위": (u - c, u + c, v - b, v - a)}[side]
                if rough(*box) < SMOOTH:
                    out.append({"name": s["name"], "side": side, "to": to})
        return out

    def _plate_tilt(self) -> float | None:
        """지금 찍어 둔 사진에서 타공판 구멍 줄이 기운 각도(°). 구멍이 적게 보이면 None. 로봇 좌표축은 받침 사각형과 7~8° 어긋나 있어, 눈에 똑바로 보이게 하려면 사진으로 재야 한다."""
        gray = cv2.imread(str(self.image_path("scene")), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return None
        dark = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, np.ones((21, 21), np.uint8))
        _, _, stats, at = cv2.connectedComponentsWithStats((dark > 35).astype(np.uint8))
        h, w = gray.shape
        p = at[1:][(stats[1:, 4] > 40) & (stats[1:, 4] < 260)]
        p = p[(abs(p[:, 0] - w / 2) < w / 4) & (abs(p[:, 1] - h / 2) < h / 4)]  # 가운데만 본다. 가장자리는 원근으로 벌어진다
        if len(p) < 60:
            return None
        d = p[None] - p[:, None]
        r = np.hypot(d[..., 0], d[..., 1])
        a = np.degrees(np.arctan2(d[..., 1], d[..., 0]))[(r > 20) & (r < 40)]
        row, col = a[abs(a) < 25], a[abs(a - 90) < 25] - 90
        return round(float(np.median(np.concatenate([row, col]))), 1) if len(row) > 40 and len(col) > 40 else None

    def _aim(self, view, dh, home, old, on_link, shift, j1: float | None):
        """사진 가운데가 shift(mm)만큼 옮겨 간 곳을 보는 플랜지 자세를 역기구학으로 찾는다. (자세, 지금 보는 곳, 새로 보는 곳).

        사진 각도는 1번 관절 각도가 정한다. j1을 주면 그 각도를 먼저 맞추고, 남는 자유도로 보고 싶은 곳에 가장 가깝게 간다."""
        kind, flange = type(old), np.linalg.inv(view.pose_matrix(view.pose6(old))) @ view.link_frames(dh, home)[6]
        turn = (*old.rotation_deg[:2], HOME_RZ_DEG if j1 is not None else old.rotation_deg[2])

        def see(xy):
            q = view.solve(dh, home, view.pose_matrix(view.pose6(kind(float(xy[0]), float(xy[1]), old.z_mm, turn))) @ flange)
            if q is None:
                raise Reply("그 자리에는 팔이 닿지 않습니다. 로봇은 움직이지 않았습니다.")
            eye = view.link_frames(dh, q)[5] @ on_link
            return q[0], eye[:2, 3] + eye[:2, 2] * (eye[2, 3] - TABLE_Z_MM) / abs(eye[2, 2])

        def miss(xy):
            a, at = see(xy)
            return np.array([0.0 if j1 is None else (a - j1) * 50, *(at - goal)])

        xy = np.array([old.x_mm, old.y_mm])
        look = see(xy)[1]
        goal = look + np.array(shift)
        for _ in range(12):  # 가우스-뉴턴
            r = miss(xy)
            jac = np.column_stack([miss(xy + d) - r for d in np.eye(2)])
            step = np.linalg.lstsq(jac, -r, rcond=None)[0]
            xy = xy + step
            if np.abs(step).max() < 0.01:
                break
        return kind(float(xy[0]), float(xy[1]), old.z_mm, turn), look, see(xy)[1]

    def nudge_home(self, body: dict) -> dict:
        """촬영 대기 자세를 베이스 X, Y로 조금 옮기고, 그 자세에 묶인 값(관절값, 카메라 위치, 빈 작업대 높이)을 한꺼번에 새로 만든다."""
        _confirmed(body)
        dx, dy = float(body.get("dx") or 0), float(body.get("dy") or 0)
        if not self.real:
            raise Reply("촬영 자세는 실제 장비 모드에서만 옮깁니다.")
        straight = bool(body.get("straight"))
        if math.hypot(dx, dy) > 30 or not (straight or dx or dy):
            raise Reply("한 번에 30 mm까지만 옮길 수 있습니다.")
        if straight and dy:  # 카메라가 팔에 붙어 있어 사진 각도와 좌우 자리는 1번 관절 하나로 같이 정해진다
            raise Reply("「똑바로 맞추기」와 좌우 옮기기는 같이 할 수 없습니다. 로봇은 움직이지 않았습니다. 사진은 똑바로 두고, 「물건·칸 설정」에서 칸을 옮기세요.")
        problem = self._wait_pose_problem()
        if problem:
            raise Reply(problem)
        robot_io, limits = self._robot()
        res = self._worker_cmd("capture floor", [], "촬영")
        if res is None or res[0]:
            raise Reply(f"옮기기 전 사진을 찍지 못했습니다. 로봇은 움직이지 않았습니다: {res[1] if res else App._worker_error}")
        self._worker_cmd("flush", [], "")
        before = self._plate_tilt()
        self.image_path("table_before").write_bytes(self.image_path("scene").read_bytes())
        if straight and before is None:
            raise Reply("사진에서 타공판 구멍 줄을 찾지 못해 각도를 맞출 수 없습니다. 작업대를 비우고 다시 하세요. 로봇은 움직이지 않았습니다.")
        old, cal = limits.home_pose, self.root / "calibration"
        view, camera = pick_engine._load_robot_view(self.root), _read_json(cal / "T_base_cam.json")
        eye = np.array(camera["T_base_cam"], dtype=float)
        if straight and abs(before) < 0.5 and not (dx or dy):
            raise Reply(f"이미 똑바릅니다(기울기 {abs(before):.1f}°). 로봇은 움직이지 않았습니다.")
        if straight and abs(before) > 15:
            raise Reply(f"사진이 {abs(before):.0f}° 돌아가 있어 자동으로 바로잡지 않습니다. 펜던트로 먼저 맞추세요.")
        dh, home = view.load_dh(), np.array(limits.home_joints_deg, dtype=float)
        on_link = np.linalg.inv(view.link_frames(dh, home)[5]) @ eye  # 카메라는 6번 관절 앞마디에 붙어 있어 손목(6번)을 돌려도 따라 돌지 않는다
        want, look, seen = self._aim(view, dh, home, old, on_link, (dx, dy), home[0] - before if straight else None)
        if math.dist((want.x_mm, want.y_mm), (old.x_mm, old.y_mm)) > 60:
            raise Reply("똑바로 맞추려면 팔을 60 mm 넘게 옮겨야 합니다. 타공판이 비스듬히 놓였는지 보세요. 로봇은 움직이지 않았습니다.")
        goal = robot_io.to_tip(limits, want)
        goal = robot_io.Pose(goal.x_mm, goal.y_mm, min(goal.z_mm, limits.workspace_mm[2][1]), goal.rotation_deg)  # 저장한 높이가 상한보다 0.03 mm 높다
        gap, _ = pick_engine.clearance_checker(self.root, limits).along([goal], limits.home_joints_deg)
        if gap < clearance.LIMIT_MM:
            raise Reply(f"그 자세는 로봇 몸에서 {gap:.0f} mm밖에 떨어지지 않아 갈 수 없습니다. 로봇은 움직이지 않았습니다.")
        pick_engine._check_around(self.root, limits)
        self._clear_stop()
        pick_engine.discard()
        robot = pick_engine.borrow(robot_io, limits)
        try:
            robot_io.move_to(robot, limits, goal, min(20.0, limits.speed_max_mm_s))
            time.sleep(0.5)  # 다 선 뒤의 값을 읽는다
            now, joints = robot.tool_pose(), robot.joints_deg()
        except robot_io.SafetyError as e:
            raise Reply(f"촬영 자세로 옮기지 못했습니다: {e}") from None
        finally:
            robot.close()
        if math.dist((now.x_mm, now.y_mm, now.z_mm), (want.x_mm, want.y_mm, want.z_mm)) > 1.5 or abs((now.rotation_deg[2] - want.rotation_deg[2] + 180) % 360 - 180) > 0.5:
            raise Reply("로봇이 말한 자리와 다른 곳에 섰습니다. 값은 바꾸지 않았습니다. 「촬영 대기 자세로 보내기」로 돌아가세요.")
        moved = view.link_frames(dh, np.array(joints, dtype=float))[5] @ on_link
        data = _read_json(cal / "robot.json")
        data["home_joints_deg"] = [round(float(q), 3) for q in joints]
        data["home_tool_pose"] = [round(v, 2) for v in (now.x_mm, now.y_mm, now.z_mm, *now.rotation_deg)]
        if straight:  # 집고 놓는 손목 방향도 촬영 자세와 같게 둔다
            data["tool_rotation_deg"] = [*data["tool_rotation_deg"][:2], round(want.rotation_deg[2], 2)]
        camera.update(T_base_cam=moved.round(6).tolist(), date=f"{datetime.now():%Y-%m-%d}")
        stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
        for name, new in (("robot", data), ("T_base_cam", camera)):
            path = cal / f"{name}.json"
            path.with_name(f"{name}_{stamp}.json").write_bytes(path.read_bytes())  # 앞 값은 날짜를 붙여 남긴다
            path.write_text(json.dumps(new, ensure_ascii=False, indent=2), encoding="utf-8")
        (cal / "base_target.json").unlink(missing_ok=True)
        threading.Thread(target=self.make_clear_map, daemon=True).start()
        try:
            data = self.new_floor({})
        except Reply as e:
            return {"ok": False, "moved": True, "reason": f"촬영 자세는 옮겼습니다. {e.reason}"}
        return {**data, "moved": True, "tilt_before": before, "mm": [round(float(v)) for v in seen - look], "turn": round(float(joints[0] - home[0]), 1)}

    def _level_camera(self) -> dict:
        """빈 작업대가 평평하게 읽히도록 카메라 위치 파일의 기울기를 바로잡는다. 브래킷이 처져 카메라가 기울면 같은 작업대도 사진 위아래 높이가 다르게 나온다.

        카메라 자리는 그대로 두고 방향만 돌린 뒤 작업대 높이를 TABLE_Z_MM에 맞춘다. 0.3°보다 작으면 두고, 4°보다 크면 고정이 풀린 것으로 보고 멈춘다."""
        cal = self.root / "calibration"
        data, k = _read_json(cal / "T_base_cam.json"), _read_json(cal / "intrinsics.json")
        depth = cv2.imread(str(self.root / "vision" / "captures" / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED)[::4, ::4].astype(float)
        t = np.array(data["T_base_cam"], dtype=float)
        v, u = np.mgrid[0 : depth.shape[0], 0 : depth.shape[1]] * 4
        ok = np.isfinite(depth) & (depth > 200)
        z = depth[ok]
        p = np.c_[(u[ok] - k["cx"]) / k["fx"] * z, (v[ok] - k["cy"]) / k["fy"] * z, z] @ t[:3, :3].T + t[:3, 3]
        p = p[abs(p[:, 2] - np.median(p[:, 2])) < 25]
        for _ in range(5):  # 판 밖과 튀는 점을 빼며 평면을 맞춘다
            mid = p.mean(axis=0)
            n = np.linalg.eigh(np.cov((p - mid).T))[1][:, 0]
            n = n if n[2] > 0 else -n
            far = abs((p - mid) @ n)
            p = p[far < max(1.0, 2.5 * far.std())]
        if len(p) < 5000:
            raise Reply("빈 작업대 높이를 충분히 읽지 못했습니다. 작업대를 비우고 다시 찍으세요.")
        lean = math.degrees(math.acos(min(1.0, float(n[2]))))
        if lean > 4:
            raise Reply(f"카메라가 {lean:.1f}° 기울었습니다. 브래킷이 풀렸을 수 있습니다. 볼트를 조이고 다시 찍으세요.")
        axis = np.cross(n, [0.0, 0.0, 1.0])
        turn = cv2.Rodrigues(axis / (np.linalg.norm(axis) or 1.0) * math.radians(lean))[0]
        look = t[:3, 3] + turn @ (mid - t[:3, 3])
        lift = TABLE_Z_MM - float(look[2])
        if abs(lift) > 8:
            raise Reply(f"작업대 높이가 {float(look[2]):.1f} mm로 읽힙니다(원래 {TABLE_Z_MM} mm). 카메라 고정이나 작업대가 바뀌었는지 확인하세요.")
        if lean < 0.3 and abs(lift) < 1:
            return {"lean": round(lean, 1), "fixed": False}
        t[:3, :3], t[2, 3] = turn @ t[:3, :3], t[2, 3] + lift
        path = cal / "T_base_cam.json"
        path.with_name(f"T_base_cam_{datetime.now():%Y%m%d_%H%M%S}_level.json").write_bytes(path.read_bytes())
        data.update(T_base_cam=t.round(6).tolist(), date=f"{datetime.now():%Y-%m-%d}")
        path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        return {"lean": round(lean, 1), "fixed": True}

    def new_floor(self, _body: dict) -> dict:
        """빈 작업대의 높이와 사진을 다시 찍는다. 물체가 보이면 쓰지 않고, 다시 찍을 때까지 촬영을 막는다."""
        if not self.real:
            raise Reply("연습 모드는 준비된 빈 작업대를 씁니다.")
        problem = self._wait_pose_problem()
        if problem:
            raise Reply(problem)
        folder = self.root / "vision" / "captures"
        floor, scene = folder / "floor_depth.tiff", folder / "scene_depth.tiff"
        if floor.exists():  # 앞 높이 사진은 이 자세와 맞지 않으므로 이름을 바꿔 치운다
            floor.rename(folder / f"floor_depth_{datetime.now():%Y%m%d_%H%M%S}.tiff")
        res = self._worker_cmd("capture floor", [], "촬영")
        if res is None or res[0]:
            raise Reply(f"빈 작업대를 찍지 못했습니다: {res[1] if res else App._worker_error}")
        self._worker_cmd("flush", [], "")
        floor.write_bytes(scene.read_bytes())
        if self.image_path("table").exists():
            self.image_path("table").replace(folder / "table_prev.png")  # 앞 자세에서 찍은 빈 작업대 사진과 색을 비교하지 않게 한다
        self._stage_fast("검출", ["pick_target.py", "job"], [self.root / "vision" / "target.json"])
        seen = len(self._view().get("objects", []))
        if seen:
            floor.unlink()
            raise Reply(f"물체 {seen}개가 보입니다. 작업대를 비우고 「빈 작업대 다시 찍기」를 누르세요. 그 전에는 촬영할 수 없습니다.")
        self.image_path("table").write_bytes(self.image_path("scene").read_bytes())
        self.cal = {}
        level = self._level_camera()
        return {**self.get_job({}), "level": level, "home": _read_json(self.root / "calibration" / "robot.json")["home_tool_pose"], "tilt": self._plate_tilt(), "off": self._spots_off_plate()}

    # ---------- 위치 보정 ----------

    def calib_state(self, _body: dict) -> dict:
        now = _read_json(self.root / "calibration" / "offset.json") or {}
        return {"ok": True, "now": now, **{k: self.cal.get(k) for k in ("points", "pairs", "result", "before", "saved", "check")}}

    def calib_measure(self, body: dict) -> dict:
        """사진을 찍고, 앞에서 로봇이 놓은 테이프가 어디에 보이는지 잰다. 로봇은 움직이지 않는다."""
        first = bool(body.get("first"))
        if first:
            self._clear_stop()
            if not (self.root / "app" / "captures" / "clear_map.json").exists():
                raise Reply("충돌 지도를 만드는 중입니다. 20초쯤 뒤에 다시 누르세요.")
            new, before = self.cal.get("result"), self.cal.get("before") or [0]
            old = _read_json(self.root / "calibration" / "offset.json") or {}
            if body.get("check") and new and not self.cal.get("check") and not self.cal.get("saved") and self.real and (old.get("center") != "top" or np.mean(new["error_mm"]) < np.mean(before)):
                raise Reply("방금 잰 보정을 아직 저장하지 않았습니다. 확인을 시작하면 지워지니 3번에서 먼저 저장하세요.")
            self.cal = {"points": job.calib_points(self._floor(), self.root, 3 if body.get("check") else 9), "check": bool(body.get("check")), "pairs": [], "at": None, "next": 0}
        cal = self.cal
        if not cal.get("points"):
            raise Reply("위치 보정을 처음부터 시작하세요.")
        failed = self._failed_checks()
        if failed:
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}")
        problem = self._wait_pose_problem()
        if problem:
            raise Reply(problem)
        os.environ["AUTO_ENTER"] = "1"
        for name, folder, args, outs in self.run_all_stages(skip_capture=not self.real and not first):
            self.stage = name
            if name == "검출":
                self.target_path = outs[0]
            reason = self._stage_fast(name, args, outs)
            if reason is None:
                reason = self.run_all.run_stage(folder, args, outs)
            if reason:
                raise Reply(reason)
        raw = _read_json(self.root / "calibration" / "base_target.json")
        old = _read_json(self.root / "calibration" / "offset.json") or {}
        was, cal["from"] = cal.get("from"), [raw["x_mm"], raw["y_mm"]]
        if first:
            self._calib_choose((raw["x_mm"], raw["y_mm"]), old)
        else:
            robot = [cal["at"]["x_mm"], cal["at"]["y_mm"]]
            gap = math.dist(robot, (raw["x_mm"], raw["y_mm"]))
            if gap > 45:
                cal["points"] = None
                if was and math.dist(was, (raw["x_mm"], raw["y_mm"])) < job.HERE_MM:
                    raise Reply("테이프를 집지 못했습니다. 집기 전 자리에 그대로 있습니다. 집는 높이나 파지위치를 확인하고 처음부터 다시 하세요.")
                raise Reply(f"테이프가 놓을 자리에서 {gap:.0f} mm 떨어진 곳에 있습니다. 옮기다 떨어졌거나 놓은 뒤 굴러간 것으로 보입니다. 그리퍼가 단단히 잡는지 보고 처음부터 다시 하세요.")
            pair = {"seen": [raw["x_mm"], raw["y_mm"]], "robot": robot}
            dx, dy = job.shift(old, *pair["seen"])
            pair["error"] = round(math.dist((pair["seen"][0] + dx, pair["seen"][1] + dy), robot), 1)  # 지금 보정으로 집었다면 빗나갔을 거리
            cal["pairs"].append(pair)
            cal["points"][cal["next"] - 1]["error"] = pair["error"]
        done = cal["next"] >= len(cal["points"])
        if len(cal["pairs"]) >= 5:
            cal["result"], cal["before"] = job.fit_offset(cal["pairs"]), [p["error"] for p in cal["pairs"]]
        return {**self.calib_state({}), "done": done}

    def _calib_choose(self, tape: tuple[float, float], old: dict) -> None:
        """팔이 닿고 로봇 몸에서 충분히 먼 자리만 남기고, 테이프와 겹치지 않는 자리부터 시작한다."""
        good = []
        for p in self.cal["points"]:
            try:
                self._check_spots_reach([{**job.calib_target(p, [], old), "name": "보정"}])
                x, y = job.Eye(self.root).unseen(*p["seen"])  # 보정이 틀려 있어도 안전하도록 두 가지 어림 자리를 모두 본다
                self._check_spots_reach([{"name": "보정", "x_mm": x, "y_mm": y}])
                good.append(p)
            except Reply:
                continue
        order = job.order_points(good, tape)
        if len(order) < (3 if self.cal["check"] else 6):
            raise Reply(f"이어서 갈 수 있는 보정 자리가 {len(order)}곳뿐입니다. 테이프를 사진 가운데로 옮기고 다시 시작하세요.")
        self.cal["points"] = order

    def calib_move(self, body: dict) -> dict:
        """테이프를 다음 자리로 옮긴다. 경로마다 도달·충돌 거리 검사를 통과해야 움직인다."""
        _confirmed(body)
        cal, raw = self.cal, _read_json(self.root / "calibration" / "base_target.json")
        if not cal.get("points") or cal["next"] >= len(cal["points"]):
            raise Reply("위치 보정을 처음부터 시작하세요.")
        to = job.calib_target(cal["points"][cal["next"]], cal["pairs"], _read_json(self.root / "calibration" / "offset.json") or {})
        self._check_spots_reach([{**to, "name": f"보정 {cal['next'] + 1}번"}])
        dest = {"id": f"c{cal['next']}", "name": f"보정 {cal['next'] + 1}", **to, "gap_mm": 2.0}
        if cal["at"]:
            dest["from_xy"] = [cal["at"]["x_mm"], cal["at"]["y_mm"]]
        p = pick_engine.plan(self.real, root=self.root, nooffset=self.nooffset, dest=dest)
        if not p["ok"]:
            raise Reply(p["reason"])
        if (self.root / "app" / "STOP_REQUEST").exists():
            self._clear_stop()
            raise Reply("「정지」를 눌러 멈췄습니다. 로봇은 움직이지 않았습니다.")
        out = pick_engine.execute(p["token"], self.real, self.root)
        if not out["ok"]:
            cal["points"] = None  # 테이프 자리를 더는 정확히 모른다
            raise Reply(out["reason"])
        if not self.real:
            job.move_in_scene(self.target_path.parent, cv2.imread(str(self.image_path("mask")), cv2.IMREAD_GRAYSCALE), dest, self.root)
        cal["at"], cal["next"] = to, cal["next"] + 1
        return self.calib_state({})

    def run_all_stages(self, skip_capture: bool) -> list[tuple]:
        """위치 보정에 쓰는 촬영·검출·좌표변환. 검출은 사진에 하나뿐인 물체를 고른다. 연습은 테이프 하나짜리 장면을 쓴다."""
        if not self.real:
            self.scene, self.reuse_scene = -1, False
        stages = [(n, f, [*(a for a in args if a != "job"), "only"] if n == "검출" else args, o) for n, f, args, o in self._stages()]
        return [s for s in stages if not (skip_capture and s[0] == "촬영")]

    def calib_save(self, body: dict) -> dict:
        """잰 보정을 쓴다. 앞 보정은 offset_날짜.json으로 남긴다."""
        result = self.cal.get("result")
        if not result:
            raise Reply("먼저 위치 보정을 끝까지 하세요.")
        if not self.real:
            raise Reply("연습 모드에서 잰 값은 저장하지 않습니다.")
        path = self.root / "calibration" / "offset.json"
        if path.exists():
            path.rename(path.with_name(f"offset_{datetime.now():%Y%m%d_%H%M%S}.json"))
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        pick_engine.discard()
        self.cal["saved"] = True
        return self.calib_state({})

    # ---------- 디지털 트윈 ----------

    def twin(self, _body: dict) -> dict:
        """작업 범위, 로봇(촬영 대기 자세)과 그리퍼, 카메라와 찍은 사진, 물체, 경로, 놓을 곳을 베이스 좌표(mm)로. 파일만 읽고 로봇에 접속하지 않는다."""
        to_base = _load(self.root / "calibration" / "to_base.py", "to_base_twin")
        _, limits = self._robot()
        notes, camera, objects, box = [], None, [], None
        d5 = self.root / "vision" if self.real else self.root / "vision" / "captures" / "sample"
        target = _read_json(self.target_path or d5 / "target.json")
        try:
            t, _ = to_base.load_extrinsic(self.root / "calibration" / "T_base_cam.json")
            k = to_base.load_intrinsics(self.root / "calibration" / "intrinsics.json")
            camera = {
                "position": [round(float(a), 1) + 0.0 for a in t[:3, 3]], "look": [round(float(a), 4) + 0.0 for a in t[:3, 2]],
                "up": [round(float(-a), 4) + 0.0 for a in t[:3, 1]], "fov_deg": round(math.degrees(2 * math.atan(k["cy"] / k["fy"])), 1),
                "aspect": round(k["cx"] / k["cy"], 3),
                "on_wrist": (_read_json(self.root / "calibration" / "T_base_cam.json") or {}).get("setup") == "eye_in_hand",  # 손목 카메라는 로봇과 함께 움직인다
            }
            objects = twin_objects(d5 / "objects.csv", k, t, (target["u"], target["v"]) if target else None)
            box = self._target_box(objects, target, k, t)
            view = self._view()
            names = readiness._class_names(self.root) or {}  # objects.csv의 class는 번호다. torch가 없으면 번호 그대로
            for o in objects:
                o["class"] = names.get(int(o["class"]), o["class"]) if o["class"].isdigit() else o["class"]
                seen = next((x for x in view.get("objects", []) if math.hypot(x["u"] - o["u"], x["v"] - o["v"]) < 5), None)
                if seen:  # AI가 부르는 종류(테이프)가 아니라 등록한 이름(타이어)을 보여 주고, 둥근 물건은 둥글게 그린다
                    o["name"] = seen["name"]
                    if not o["target"] and seen["size"][0] > 0.8 * seen["size"][1]:
                        o.update(long_mm=seen["size"][1], short_mm=seen["size"][0], round=True)
        except SystemExit as e:
            notes.append(f"카메라·물체를 그리지 못했습니다: {e}")
        if not objects:
            notes.append("검출한 물체가 없습니다. 「촬영」을 먼저 누르세요.")
        poses = pick_engine._latest.get("path", [])
        path = [{"name": name, "x_mm": p.x_mm, "y_mm": p.y_mm, "z_mm": p.z_mm} for name, p, _ in poses]
        h = limits.home_pose
        home_joints, path_joints = self._twin_joints(limits, [p for _, p, _ in poses], notes)
        try:
            gripper, why = pick_engine.gripper_shape(self.root, self.real, limits)
        except SystemExit as e:
            gripper, why = None, f"그리퍼를 그리지 못했습니다: {e}"
        if why:
            notes.append(why)
        grasp = self._twin_grasp(box, gripper)
        notes += grasp_view.warnings(grasp) if grasp else []
        photo = next((name for name in ("target", "scene") if self.image_path(name).exists()), None)  # 검출 결과 사진이 없으면 찍은 사진 그대로
        return {
            "ok": True, "real": self.real, "box": [list(axis) for axis in limits.workspace_mm],
            "home": None if h is None else [h.x_mm, h.y_mm, h.z_mm, *h.rotation_deg], "home_joints": home_joints, "path_joints": path_joints,
            "camera": camera, "photo": photo, "gripper": gripper, "objects": objects, "base_target": _read_json(self.root / "calibration" / "base_target.json"),
            "photo_fill": photo_fill(self.image_path(photo), self.image_path("mask")) if photo else None,
            "path": path, "obstacles": self._twin_boxes(notes), "grasp": grasp, "slot": pick_engine._latest.get("slot"), "places": self.places({})["classes"], "notes": notes,
            "grip_at": pick_engine.GRIP_AT, "release_at": pick_engine.RELEASE_AT,  # 경로 재생 때 집고 놓는 경유점 번호
        }

    def _target_box(self, objects: list[dict], target: dict | None, k: dict, t: np.ndarray) -> dict | None:
        """목표 물체의 bbox(베이스 좌표). 목표 상자도 이 크기로 그리게 objects에 넣는다. 마스크가 없으면 넓이로 어림한 상자다."""
        found = next((o for o in objects if o["target"]), None)
        if found is None or target is None:
            return None
        base = _read_json(self.root / "calibration" / "base_target.json") or {}
        is_round = "yaw_base_deg" in base and base["yaw_base_deg"] is None  # calibration가 둥근 물체로 봤다
        view = self._view()
        size = next((o.get("size") for o in view.get("objects", []) if o["n"] == view.get("chosen")), None)
        is_round = is_round or bool(size and size[0] > 0.8 * size[1])  # 타이어처럼 굵기로 알아본 물건도 둥글게 그린다
        box = grasp_view.target_box(self.image_path("mask"), k, t, target.get("z_top_mm") or target["z_mm"], is_round) or {
            "x_mm": found["x_mm"], "y_mm": found["y_mm"], "long_mm": found["size_mm"] * 1.4, "short_mm": found["size_mm"] * 0.7, "yaw_deg": found["yaw_deg"], "round": is_round,
        }
        found.update({key: box[key] for key in ("x_mm", "y_mm", "yaw_deg", "long_mm", "short_mm", "round")})
        return box

    def _twin_grasp(self, box: dict | None, gripper: dict | None) -> dict | None:
        """마지막 경로의 2번과 5번에서 세 턱이 내려갈 곳과 닿을 곳. 경로나 물체, 그리퍼가 없으면 None."""
        p = pick_engine._latest
        if not p or box is None or gripper is None:
            return None
        others = [(c["x_mm"], c["y_mm"]) for c in self.places({})["classes"] if c["used"] and c["key"] != p["slot"]["key"]]
        poses = [pose for _, pose, _ in p["path"]]
        return grasp_view.grasp(poses[pick_engine.GRIP_AT - 1], poses[pick_engine.RELEASE_AT - 1], p["raw"], p["target"], box, gripper, others)

    def _twin_joints(self, limits, poses: list, notes: list[str]) -> tuple[list | None, list]:
        """화면 속 HCR-3A(robot_sim robot_view.py)의 관절값: 촬영 대기 자세, 경유점마다. 그릴 수 없으면 None·[]와 이유 한 줄."""
        home, joints, why = pick_engine.reach(self.root, self.real, limits, poses)
        if home is None:
            notes.append(why or "화면 속 로봇을 촬영 대기 자세로 놓지 못했습니다(자세가 없거나 팔이 닿지 않음).")
            return None, []
        if why:
            notes.append(f"화면 속 {why}. 움직임은 경유점 {len(joints)}까지만 보여 줍니다.")
        return home, joints

    # ---------- 벽·상자 ----------

    def _twin_boxes(self, notes: list[str]) -> list[dict]:
        try:
            return clearance.load_boxes(self.root)
        except SystemExit as e:
            notes.append(str(e))
            return []

    def around(self, _body: dict) -> dict:
        """화면에 그릴 둘레: 벽·상자, 로봇 받침, 작업 범위. 모두 작업대 높이에서 본 사진 좌표다."""
        eye, (_, limits) = job.Eye(self.root), self._robot()
        px = lambda x, y: [round(v, 1) for v in eye.to_pixel(x, y, TABLE_Z_MM)]  # noqa: E731
        (x0, x1), (y0, y1) = limits.workspace_mm[:2]
        return {"ok": True, "boxes": [{"name": b["name"], "top": round(b["top_mm"] - TABLE_Z_MM), "px": [px(*c) for c in b["corners"]]} for b in clearance.load_boxes(self.root)],
                "base": px(0, 0), "work": [px(x, y) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))], "mm": round(eye.px_per_mm(), 3), "size": [1280, 1024], "photo": self.image_path("scene").exists()}

    def set_around(self, body: dict) -> dict:
        """그린 벽·상자를 저장한다. 촬영 자세에서 이미 닿는 자리면 저장하지 않는다."""
        eye, (_, limits), boxes = job.Eye(self.root), self._robot(), []
        for b in (body.get("boxes") or [])[:20]:
            name, top, at = str(b.get("name") or "").strip()[:16] or "상자", b.get("top"), b.get("px") or []
            if not job._num(top) or not 10 <= top <= 2000:
                raise Reply(f"「{name}」의 높이는 작업대에서 10~2000 mm로 적으세요.")
            if len(at) != 4 or not all(len(p) == 2 and all(job._num(v) and abs(v) < 20000 for v in p) for p in at):
                raise Reply(f"「{name}」의 자리가 맞지 않습니다. 다시 그리세요.")
            boxes.append({"name": name, "corners": [[round(v, 1) for v in eye.on_plane(*p, TABLE_Z_MM)] for p in at], "top_mm": round(top + TABLE_Z_MM, 1)})
        if limits.home_joints_deg is not None and boxes:
            checker = pick_engine.clearance_checker(self.root, limits)
            checker.trace = [(np.array(limits.home_joints_deg, dtype=float), 0)]
            hit = checker.around(boxes, np.empty((0, 3)), TABLE_Z_MM)
            if hit and hit["who"]:
                raise Reply(f"「{hit['who']}」이 촬영 자세의 {hit['part']}에서 {hit['gap']:.0f} mm밖에 떨어지지 않았습니다. 자리나 높이가 실제와 맞는지 보세요. 맞다면 그 상자를 치워야 합니다.")
        (self.root / "calibration" / "obstacles.json").write_text(json.dumps({"boxes": boxes}, ensure_ascii=False, indent=1), encoding="utf-8")
        pick_engine.discard()
        return self.around({})

    def twin_robot(self, _body: dict) -> dict:
        """화면 속 HCR-3A 모양(robot_sim robot_model/hcr3a.npz): DH 표와 링크 7개의 꼭짓점·삼각형(링크 좌표, mm). 화면이 처음 한 번 받는다."""
        path = self.root / "robot_sim" / "robot_model" / "hcr3a.npz"
        if not path.exists():
            raise Reply("robot_sim/robot_model/hcr3a.npz가 없습니다. 담당자에게 robot_sim 폴더를 다시 받으세요.")
        data = np.load(path)
        links = [{"v": data[f"v{i}"].round(1).ravel().tolist(), "f": data[f"f{i}"].ravel().tolist()} for i in range(7)]
        return {"ok": True, "dh": data["dh"].tolist(), "links": links}

    # ---------- 기록 파일 ----------

    def get_files(self, _body: dict) -> dict:
        return {"ok": True, "groups": files.listing(self.root.parent)}

    def open_folder(self, body: dict) -> dict:
        """이 컴퓨터의 탐색기에서 그 파일이 있는 폴더를 연다(Windows)."""
        found = files.find(self.root.parent, str(body.get("path", "")))
        if found is None or os.name != "nt":
            raise Reply("폴더를 열 수 없습니다. 「내려받기」를 쓰세요.")
        subprocess.Popen(f'explorer /select,"{found}"')
        return {"ok": True}

    # ---------- 그림 ----------

    def image_path(self, name: str) -> Path | None:
        sample = "" if self.real else "sample"
        folder = self.root / "vision" / "captures" / sample
        files = {"target": folder / "target.png", "scene": folder / "scene_color.png", "table": folder / "table.png", "table_before": folder / "table_before.png", "mask": folder / "target_mask.png"}
        return files.get(name)


GET_ROUTES = {
    "/api/files": App.get_files, "/api/state": App.state, "/api/readiness": App.check, "/api/places": App.places,
    "/api/twin": App.twin, "/api/twin/robot": App.twin_robot, "/api/target": App.get_target, "/api/timing": App.timing, "/api/camera": App.camera, "/api/lights": App.lights, "/api/carry": App.get_carry, "/api/trials": App.trials, "/api/runs": App.get_runs, "/api/job": App.get_job, "/api/orders": App.get_orders, "/api/orders/file": App.orders_file, "/api/calib": App.calib_state, "/api/learn": App.learn_state, "/api/auto": App.auto_state, "/api/hold": App.hold_state, "/api/grip/table": App.grip_table, "/api/around": App.around, "/api/photos": App.photos, "/api/errors": App.errors,
}
POST_ROUTES = {
    "/api/files/folder": App.open_folder, "/api/errors/fix": App.fix_error, "/api/orders/fixed": App.set_fixed, "/api/orders/back": App.start_back, "/api/orders/back/save": App.save_back, "/api/trials/stop": App.trial_stop,
    "/api/prepare": App.prepare, "/api/execute": App.execute, "/api/home/go": App.go_home, "/api/job/restart": App.start_over,
    "/api/restart": App.restart, "/api/slots/reset": App.reset_slots, "/api/test/robot": App.test_robot, "/api/test/camera": App.test_camera,
    "/api/test/gripper": App.test_gripper, "/api/target/set": App.set_target, "/api/pick/set": App.set_pick, "/api/timing/reset": App.timing_reset, "/api/camera/set": App.camera_set,
    "/api/job/save": App.save_job, "/api/job/reset": App.reset_job, "/api/job/spot": App.new_spot, "/api/job/look": App.look,
    "/api/calib/measure": App.calib_measure, "/api/calib/move": App.calib_move, "/api/calib/save": App.calib_save, "/api/home/nudge": App.nudge_home, "/api/floor/new": App.new_floor, "/api/speed": App.set_speed, "/api/carry/save": App.set_carry, "/api/job/column": App.column, "/api/job/add": App.add_items, "/api/hold/start": App.hold_start, "/api/hold/look": App.hold_look, "/api/grip/set": App.set_grip_table, "/api/around/set": App.set_around, "/api/grip/auto": App.grip_auto, "/api/grip/jaw": App.move_jaw, "/api/grip/empty": App.grip_empty, "/api/hold/do": App.hold_do, "/api/hold/save": App.hold_save, "/api/auto/shoot": App.auto_shoot, "/api/auto/move": App.auto_move, "/api/photos/upload": App.upload, "/api/learn/start": App.learn_start, "/api/learn/stop": App.learn_stop, "/api/orders/add": App.add_order, "/api/orders/import": App.import_orders, "/api/orders/start": App.start_order, "/api/orders/finish": App.finish_order, "/api/orders/cancel": App.cancel_order, "/api/orders/delete": App.delete_orders, "/api/orders/again": App.order_again,
}

FROM_HOME = (App.prepare, App.execute, App.look, App.calib_measure, App.calib_move, App.nudge_home, App.new_floor, App.hold_start, App.hold_look, App.auto_shoot, App.auto_move, App.test_gripper)  # 촬영 대기 자세에서 시작하는 일


class Handler(SimpleHTTPRequestHandler):
    """정적 파일(app/)과 /api/. 다른 사이트에서 보낸 요청(로봇을 움직일 수 있다)은 Host·Origin·Content-Type으로 막는다."""

    app: App
    extensions_map: ClassVar[dict[str, str]] = {**SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript"}  # Windows 레지스트리가 .js를 text/plain으로 주면 모듈 스크립트가 안 열린다

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, directory=str(APP_DIR), **kwargs)

    def log_message(self, format: str, *args) -> None:  # 요청마다 찍는 줄은 터미널을 덮는다
        return

    def end_headers(self) -> None:
        if not getattr(self, "path", "/").startswith("/api/"):  # 저장소를 새로 받은 뒤 브라우저가 기억한 옛 app.js를 쓰지 않게 매번 바뀌었는지 묻게 한다
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def _send(self, status: int, data: dict) -> None:
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _local_host(self) -> bool:
        port = self.server.server_address[1]
        return self.headers.get("Host", "") in (f"{HOST}:{port}", f"localhost:{port}")

    def _same_origin(self) -> bool:
        origin = self.headers.get("Origin")
        return origin is None or origin == f"http://{self.headers.get('Host', '')}"

    def _call(self, func, body: dict, locked: bool) -> None:
        if locked and not self.app.lock.acquire(timeout=0.3):
            self._send(409, {"ok": False, "reason": "AI가 새 물건을 배우는 중입니다. 끝난 뒤 다시 누르세요." if self.app.learning.get("on") else BUSY})
            return
        reply = None
        try:
            if locked and func is not App.prepare:
                self.app.settle_ahead()
            if locked and pick_engine.holding():  # 로봇을 물건 앞에 세워 둔 채 창을 닫을 수 있다. 저장·설정·그리퍼 여닫기는 그대로 되고, 새로 찍거나 움직이는 일만 막는다
                if func in FROM_HOME:
                    raise Reply("로봇이 물건 앞에 그대로 서 있습니다. 「촬영 대기 자세로 보내기」를 먼저 누르세요.")
                if func is App.go_home:
                    pick_engine.hold_leave()
            reply = (200, func(self.app, body))
        except Reply as e:
            reply = (e.status, {"ok": False, "reason": e.reason})
        except SystemExit as e:  # 각 단계 함수는 사용자에게 보일 안내를 SystemExit으로 낸다
            reply = (200, {"ok": False, "reason": str(e)})
        finally:
            if locked:
                self.app.lock.release()
            if reply is None:  # 예상 못 한 오류: 화면이 멈추지 않게 원문을 「자세히」로 답하고, 오류는 터미널에도 그대로 찍힌다
                error = sys.exc_info()[1]
                reply = (500, {"ok": False, "reason": f"앱 오류가 났습니다. 담당자에게 알려 주세요: {error}", "detail": traceback.format_exc()})
            try:
                self.app.note_reply(func.__name__, reply[1])
            except Exception:  # 기록을 못 남겨도 하던 일의 답은 그대로 준다
                traceback.print_exc()
            self._send(*reply)

    def do_GET(self) -> None:
        if not self._local_host():
            self._send(403, {"ok": False, "reason": "이 컴퓨터의 주소(127.0.0.1)로만 열 수 있습니다."})
            return
        path = urlparse(self.path).path
        if path in GET_ROUTES:
            self._call(GET_ROUTES[path], {}, locked=False)
        elif path == "/api/pack":
            self._file(self.app.pack(), "application/zip", f"robot_items_{datetime.now():%Y%m%d_%H%M}.zip")
        elif path == "/api/errors/file":
            self._file(self.app.errors_file(), "text/csv", f"errors_{datetime.now():%Y%m%d_%H%M}.csv")
        elif path in ("/api/files/read", "/api/files/raw"):
            query = parse_qs(urlparse(self.path).query)
            found = files.find(self.app.root.parent, query.get("path", [""])[0])
            if found is None:
                self._send(404, {"ok": False, "reason": "그 파일이 없습니다. 「새로고침」을 누르세요."})
            elif path.endswith("read"):
                self._call(lambda _app, _body: {"ok": True, **files.read(found)}, {}, locked=False)
            else:
                kind = {".jpg": "image/jpeg", ".png": "image/png"}.get(found.suffix, "text/plain; charset=utf-8")
                self._file(found.read_bytes(), kind, found.name if "save" in query else "")
        elif path.startswith("/api/error/") and ERROR_KEY.fullmatch(path[11:]):
            shot = self.app.root / "app" / "errors" / f"{path[11:]}.jpg"
            self._file(shot.read_bytes(), "image/jpeg") if shot.exists() else self._send(404, {"ok": False, "reason": "사진이 없습니다."})
        elif re.fullmatch(r"/api/photo/\d{8}/\d{6}", path):
            shot = self.app.root / "app" / "photos" / f"{path[11:]}.jpg"
            self._file(shot.read_bytes(), "image/jpeg") if shot.exists() else self._send(404, {"ok": False, "reason": "사진이 없습니다."})
        elif path.startswith("/api/image/"):
            self._image(path.rsplit("/", 1)[-1])
        elif path.startswith("/api/"):
            self._send(404, {"ok": False, "reason": "없는 주소입니다."})
        else:
            name = "index.html" if path == "/" else path.lstrip("/")
            data = frozen.web_file(name)  # 켜 둔 동안 파일이 바뀌어도 켤 때의 화면을 준다
            if data is None:
                super().do_GET()
            else:
                self._file(data, self.guess_type(name))

    def _file(self, data: bytes, kind: str, name: str = "") -> None:
        self.send_response(200)
        self.send_header("Content-Type", kind)
        if name:
            self.send_header("Content-Disposition", f'attachment; filename="{name}"')
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _image(self, name: str) -> None:
        path = self.app.image_path(name)
        if path is None or not path.exists():
            self._send(404, {"ok": False, "reason": "그림이 아직 없습니다."})
            return
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", "image/png")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _body(self) -> dict | None:
        length = int(self.headers.get("Content-Length") or 0)
        if length > BODY_MAX:
            return None
        try:
            data = json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            return None
        return data if isinstance(data, dict) else None

    def do_POST(self) -> None:
        kind = self.headers.get("Content-Type", "").split(";")[0].strip()
        json_type, path = kind == "application/json", urlparse(self.path).path
        if path == "/api/unpack" and kind == "application/zip" and self._local_host() and self._same_origin():
            length = int(self.headers.get("Content-Length") or 0)
            if not 0 < length <= PACK_MAX:
                self._send(400, {"ok": False, "reason": "파일이 비었거나 너무 큽니다."})
                return
            data = self.rfile.read(length)
            self._call(lambda app, _body: app.unpack(data), {}, locked=True)
            return
        if not (self._local_host() and self._same_origin() and json_type):
            self._send(403, {"ok": False, "reason": "이 앱 화면에서 보낸 요청만 받습니다."})
            return
        if urlparse(self.path).path == "/api/stop":  # 동작 중에도 받도록 잠금 없이
            self._call(App.stop, {}, locked=False)
            return
        func = POST_ROUTES.get(urlparse(self.path).path)
        if func is None:
            self._send(404, {"ok": False, "reason": "없는 주소입니다."})
            return
        body = self._body()
        if body is None:
            self._send(400, {"ok": False, "reason": "요청 내용이 JSON 객체가 아닙니다."})
            return
        self._call(func, body, locked=func not in (App.add_order, App.import_orders, App.learn_stop, App.open_folder))  # 주문은 로봇이 움직이는 동안에도 받는다


def make_server(app: App, port: int = PORT) -> ThreadingHTTPServer:
    handler = type("BoundHandler", (Handler,), {"app": app})
    return ThreadingHTTPServer((HOST, port), handler)


def main() -> None:
    args = sys.argv[1:]
    real, nooffset = "real" in args, "nooffset" in args
    port = int(args[args.index("--port") + 1]) if "--port" in args else PORT
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    app = App(ROOT, real, nooffset)
    if real:
        app.set_aside_old()
    pick_engine.reset_slots(ROOT)  # 앱을 켤 때 놓을 곳 기록을 비운다(놓을 곳은 비워 두고 시작)
    threading.Thread(target=app.make_clear_map, daemon=True).start()
    threading.Thread(target=app._get_worker, daemon=True).start()  # 앱을 켜는 동안 검출 모델을 미리 읽어 둔다
    threading.Thread(target=app.keep_linked, daemon=True).start()
    if not real and not app.image_path("table").exists():  # 연습: 빈 작업대 그림과 첫 장면을 만들어 둔다
        print("연습 사진을 만드는 중입니다. 처음 한 번만 합니다.", flush=True)
        _, folder, stage, outs = app._stages()[0]
        why = app.run_all.run_stage(folder, stage, outs)
        if why:
            print(f"연습 사진을 만들지 못했습니다: {why}", flush=True)
    App.server = server = make_server(app, port)
    url = f"http://{HOST}:{server.server_address[1]}/"
    print(f"픽앤플레이스 앱 — {'실제 장비' if real else '연습'} 모드{', calibration 보정 없음(nooffset)' if nooffset else ''}: {url}  (끝내려면 이 창에서 Ctrl+C)")
    if "--no-browser" not in args:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("앱을 끝냈습니다.")
    finally:
        server.server_close()
    if App.again:
        app.close()
        os._exit(AGAIN)


AGAIN = 75  # 이 코드로 끝나면 다시 켜라는 뜻이다


def _keep_stdin() -> int:
    """부모와 이어진 통로를 따로 옮기고 표준 입력은 빈 것으로 바꾼다.

    Windows에서는 우리가 기다리며 읽는 통로를 물려받은 프로그램이 켜지다가 멈춘다(연습 사진 만들기에서 앱이 안 켜졌음)."""
    line, empty = os.dup(0), os.open(os.devnull, os.O_RDONLY)
    os.dup2(empty, 0)
    os.close(empty)
    return line


def _watch_parent(line: int) -> None:
    """앱을 켠 프로그램이 사라지면 같이 끝난다. 남으면 카메라와 포트를 계속 잡고 있다."""
    while os.read(line, 1024):  # sys.stdin으로 기다리면 앱을 끌 때 잠금이 걸려 오류가 난다
        pass
    os._exit(0)


def run_again() -> int:
    """앱을 자식 프로그램으로 켜고, 다시 켜 달라고 하면 다시 켠다."""
    args = sys.argv[1:]
    while True:
        child = subprocess.Popen([sys.executable, str(HERE / "app.py"), *args], env={**os.environ, "ROBOT_APP_CHILD": "1"}, stdin=subprocess.PIPE)
        code, stop_at = None, None
        while code is None:
            try:
                code = child.wait(0.5)  # 끝까지 기다리면 Windows에서는 Ctrl+C가 안 먹는다
            except subprocess.TimeoutExpired:
                if stop_at and time.monotonic() > stop_at:
                    child.kill()
            except KeyboardInterrupt:  # 자식도 함께 받는다. 5초 안에 안 끝나거나 한 번 더 누르면 끈다
                if stop_at:
                    child.kill()
                stop_at = stop_at or time.monotonic() + 5
        if code != AGAIN:
            return code
        print("새 버전으로 다시 켭니다.", flush=True)
        args = [*[a for a in args if a != "--no-browser"], "--no-browser"]  # 열려 있는 화면을 그대로 쓴다


if __name__ == "__main__":
    if "ROBOT_APP_CHILD" in os.environ:
        threading.Thread(target=_watch_parent, args=(_keep_stdin(),), daemon=True).start()
        main()
    else:
        sys.exit(run_again())
