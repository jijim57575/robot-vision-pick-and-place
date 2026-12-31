"""픽앤플레이스 앱 — 집어서 놓기 엔진. gripper pick_place.py의 main()을 계획(plan)과 동작(execute)으로 나눠 다시 쓴다.

  plan(real, cls_name)   경로를 만들고 검사한다. 로봇에 접속하지 않는다. 성공하면 일회용 확인 번호(token)를 돌려준다
  execute(token, real)   확인 번호가 마지막 plan의 것이고 아직 안 썼을 때만 로봇을 움직인다. 번호는 한 번 쓰면 버린다
  reset_slots()          물체를 놓은 자리 기록을 모두 지운다
  erase_object(...)      연습 장면에서 옮긴 물체를 바닥 depth와 바닥 색으로 지운다
- 경로·검사·이동은 motion move_path.py, calibration robot_io.py, gripper gripper_io.py를 파일 그대로 불러 쓴다(고치지 않는다)
- 놓을 곳: 클래스마다 motion place.json의 자리 하나다. 물체를 놓은 자리는 captures/slots.json에 적고, 지우기 전에는 그 자리에 또 놓지 않는다
- pick_settings.json이 있으면 SAFE_Z_MM, DOWN_MM, JAW_OFFSET_FROM_TOOL_X_DEG, WRIST_RZ_RANGE_DEG를 move_path 모듈 값 대신 쓴다(plan 동안만)
  그리퍼를 달면 플랜지가 그리퍼 길이만큼 높아져 motion의 SAFE_Z_MM 200에 팔이 닿지 않을 수 있다. 그때 SAFE_Z_MM을 낮춘다
- 도달 검사: plan은 경유점마다 robot_sim robot_view.py의 HCR-3A 모델 역기구학으로 플랜지 자세(손가락 끝 − tool_offset_mm)를 풀어 본다.
  하나라도 풀리지 않으면 경로를 만들지 않는다. 모델 기준이라 실물과 다를 수 있다
  실제 장비 plan은 6번 뒤 홈으로 가기 전에 곧게 올라가는 자리(6번 X, Y, 작업 범위 Z 위쪽 끝. robot_io.move_home)도 풀어 본다. 연습 robot.json은 위쪽 끝이 팔이 닿는 높이가 아니라 연습 plan은 건너뛴다
  jaw_symmetry_deg: 2지 그리퍼 180(motion 그대로), 3지 120. motion fold_jaw_turn은 180° 고정이라, plan 동안 모듈의 fold_jaw_turn을 같은 식에 N°를 넣은 함수로 바꿔 끼운다
  GRIP_DEPTH_MM: 있으면 2번(집는 높이)·5번(놓는 높이)을 윗면 + DOWN_MM 대신 윗면 − GRIP_DEPTH_MM(손가락 끝)으로 바꾼다. 
    깊이 검사(작업대, 턱 받침)와 내리는 식은 gripper grasp_check.py의 checked_depth, lower_to_depth다. 실제 장비 plan은 gripper gripper_io.py의 JAW_LENGTH_MM이 비어 있으면 멈춘다
- 집기 전 검사: 실제 장비 plan은 gripper grasp_check.py로 세 턱이 내려갈 자리가 비었는지 vision 장면 depth에서 본다. 걸리면 경로를 만들지 않는다. 연습 plan은 건너뛴다
실행: 앱(app.py)이 부른다. 단독 실행 없음
읽는 파일: ../calibration/base_target.json, ../calibration/robot.json, ../calibration/offset.json(없으면 보정 없이 간다), ../motion/place.json, ../motion/move_path.py, ../gripper/gripper_io.py, ../robot_sim/robot_view.py, ../robot_sim/robot_model/hcr3a.npz, pick_settings.json, captures/slots.json
          실제 장비 plan은 ../gripper/grasp_check.py와 그 파일이 읽는 ../vision/target.json(장면 depth·마스크), ../calibration/intrinsics.json, ../calibration/T_base_cam.json도 읽는다
쓰는 파일: captures/slots.json, app_log.csv
"""

import contextlib
import csv
import importlib
import importlib.util
import dataclasses
import json
import math
import secrets
import select
import socket
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from types import ModuleType

import numpy as np


_T0, _T0_AHEAD = [0.0, 0.0], [0.0, 0.0]  # 노드별 시간 출력 (시작, 직전). 뒤의 것은 로봇이 움직이는 동안 미리 계산할 때 쓴다
AHEAD_NAME = "ahead"  # 다음 물건을 미리 계산하는 스레드 이름


def thinking_ahead() -> bool:
    """지금 이 줄을 미리 계산하는 스레드가 부르는가."""
    return threading.current_thread().name == AHEAD_NAME


def _lap(label: str, reset: bool = False) -> None:
    now, t0 = time.monotonic(), _T0_AHEAD if thinking_ahead() else _T0
    if reset or not t0[0]:
        t0[0] = t0[1] = now
    print(f"[시간] {label}: {now - t0[1]:.2f} s (누적 {now - t0[0]:.2f} s)", flush=True)
    timing_log(label, now - t0[1])
    t0[1] = now


RUN_ID = [""]  # 「촬영」 한 번마다 새 번호. 앱이 정한다
TIMING_LOG = Path(__file__).resolve().parent / "timing_log.csv"


def timing_log(label: str, seconds: float) -> None:
    """[시간] 한 줄을 app/timing_log.csv에 남긴다(compare_timing.py가 읽는다). 실패해도 무시."""
    label = f"미리 {label}" if thinking_ahead() else label
    try:
        new = not TIMING_LOG.exists()
        with TIMING_LOG.open("a", encoding="utf-8-sig" if new else "utf-8", newline="") as f:
            if new:
                f.write("시각,회,항목,초\n")
            f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S},{RUN_ID[0]},{label.replace(',', ' ')},{seconds:.3f}\n")
    except OSError:
        pass

ROOT = Path(__file__).resolve().parent.parent  # src/ 폴더. calibration, motion, gripper, app가 이 아래에 있다. 시험에서는 root 인자로 바꾼다
GRIP_AT = 2  # 이 경유점에 도착하면 그리퍼를 닫는다 (집는 높이). gripper pick_place.py와 같다
RELEASE_AT = 5  # 이 경유점에 도착하면 그리퍼를 연다 (놓는 높이)
GRIPPER_TEXT = {GRIP_AT: "닫기(집기)", RELEASE_AT: "열기(놓기)"}
LOG_HEADER = [
    "time", "mode", "class", "slot", "object_x_mm", "object_y_mm", "raw_x_mm", "raw_y_mm", "offset_dx_mm", "offset_dy_mm",
    "grip_z_mm", "place_x_mm", "place_y_mm", "expected_total_s", "actual_total_s", "do_on_waypoint", "do_off_waypoint",
    "completed", "result", "wait_ok", "overrides",
]
CARRY_UP_MM = 45.0  # 위치 보정에서 테이프를 옮길 때 손가락 끝을 테이프 윗면보다 이만큼 위에 둔다
SLOW_MM_S, SLOW_LAST_MM = 20.0, 20.0  # 집거나 놓기 직전 마지막 구간의 속도와 길이. 이동 속도를 올려도 닿는 순간은 늘 같은 속도다
CARRY_SPARE_MM, CARRY_LEAST_MM = 20.0, 10.0  # 낮게 옮길 때 가장 높은 물건 위로 띄우는 거리: 처음 값, 이보다 줄일 수 없는 값
SETTING_KEYS = ("SAFE_Z_MM", "DOWN_MM", "TRAVEL_MM_S", "NEAR_MM_S", "JAW_OFFSET_FROM_TOOL_X_DEG", "WRIST_RZ_RANGE_DEG")
JAW_DRAW_LENGTH_MM = 28.0  # gripper gripper_io.py의 JAW_LENGTH_MM이 비어 있을 때 디지털 트윈이 그리는 턱 길이(도면의 턱 막대 길이. motion path_sim.py와 같은 값)
MISMATCH = "확인 번호가 맞지 않습니다. 경로를 다시 만든 뒤 새 확인 번호로 동작하세요. 로봇은 움직이지 않았습니다."
STALE = "경로를 만든 뒤 ../calibration/base_target.json이나 ../calibration/offset.json이 바뀌었습니다. 경로를 다시 만드세요."

_modules: dict[Path, ModuleType] = {}  # shortcut: 한 번 불러온 각 단계 모듈은 앱을 다시 켜기 전까지 다시 읽지 않는다
_latest: dict = {}  # 마지막 plan 결과. 한 번에 한 실행만 돈다(스펙 5절)


def _dirs(root: Path | None) -> tuple[Path, Path, Path, Path, Path]:
    base = ROOT if root is None else root
    return base, base / "calibration", base / "motion", base / "gripper", base / "app"


def _load_file(name: str, path: Path, cwd: Path) -> ModuleType:
    """숫자로 시작하는 파일 이름도 불러온다. motion 파일이 ../calibration을 cwd 기준으로 찾으므로 cwd를 app로 옮겨 불러온다."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    with contextlib.chdir(cwd):
        spec.loader.exec_module(module)
    return module


def _load_move_path(root: Path | None) -> ModuleType:
    base, d6, d7, _, d9 = _dirs(root)
    key = (base / "motion").resolve()
    if key in _modules:
        return _modules[key]
    path = d7 / "move_path.py"
    if not path.exists():
        raise SystemExit("motion/move_path.py가 없습니다. motion 폴더를 app 옆에 두세요.")
    if any("_" * 4 in line.split("#")[0] for line in path.read_text(encoding="utf-8").splitlines()):
        raise SystemExit("motion/move_path.py에 빈칸(밑줄 4개)이 남아 있습니다. motion 빈칸을 먼저 채우세요.")
    if not (d6 / "robot_io.py").exists():
        raise SystemExit("calibration/robot_io.py가 없습니다. calibration 폴더를 app 옆에 두세요.")
    sys.path.insert(0, str(d6.resolve()))  # motion 파일이 import하는 robot_io를 찾게 한다
    _modules[key] = _load_file(f"_app_move_path_{len(_modules)}", path, d9)
    return _modules[key]


def _load_gripper_io(root: Path | None) -> ModuleType:
    base, _, _, d8, d9 = _dirs(root)
    key = (base / "gripper").resolve()
    if key not in _modules:
        if not (d8 / "gripper_io.py").exists():
            raise SystemExit("gripper/gripper_io.py가 없습니다. gripper 폴더를 app 옆에 두세요.")
        _modules[key] = _load_file(f"_app_gripper_io_{len(_modules)}", d8 / "gripper_io.py", d9)
    return _modules[key]


def _load_robot_view(root: Path | None) -> ModuleType | None:
    """robot_sim robot_view.py(HCR-3A 모델·역기구학). robot_view.py나 robot_model/hcr3a.npz가 없으면 None."""
    d3 = _dirs(root)[0] / "robot_sim"
    if not ((d3 / "robot_view.py").exists() and (d3 / "robot_model" / "hcr3a.npz").exists()):
        return None
    key = d3.resolve()
    if key not in _modules:
        _modules[key] = _load_file(f"_app_robot_view_{len(_modules)}", d3 / "robot_view.py", d3)
    return _modules[key]


def _flange_from_tip(view: ModuleType, dh, real: bool, limits) -> tuple[np.ndarray, np.ndarray | None]:
    """(손가락 끝 자세 → HCR-3A 모델 플랜지 4×4, 촬영 대기 관절값 또는 None).

    플랜지 = 손가락 끝에서 tool_offset_mm만큼 도구 Z축으로 뺀 자리. 실제 장비는 저장한 촬영 대기 관절값·플랜지 자세 한 쌍으로
    로봇이 보고한 플랜지 좌표계와 모델 플랜지 좌표계의 차이를 맞춘다. 연습 로봇은 관절값이 없어 촬영 대기 자세 자리에서 구한다."""
    to_flange = np.eye(4)
    to_flange[2, 3] = -limits.tool_offset_mm
    if real and limits.home_joints_deg is not None:
        home = np.array(limits.home_joints_deg, dtype=float)
        if limits.home_pose is not None:
            to_flange = to_flange @ np.linalg.inv(view.pose_matrix(view.pose6(limits.home_pose))) @ view.link_frames(dh, home)[6]
        return to_flange, home
    return to_flange, None if limits.home_pose is None else view.practice_joints(dh, limits.home_pose)


def gripper_shape(root: Path | None, real: bool, limits) -> tuple[dict | None, str]:
    """디지털 트윈이 그릴 그리퍼와 못 그리는 이유 한 줄. 그리퍼가 6번 축 플랜지에 달린 모양은 값 둘로 정한다:
    길이(robot.json의 tool_offset_mm)와 첫 턱이 도구 X축에서 돌아간 각도(JAW_OFFSET_FROM_TOOL_X_DEG, pick_settings.json이 있으면 그 값).

    tip은 모델 플랜지에서 본 손가락 끝 좌표계(4×4)다. 턱 치수는 gripper gripper_io.py에서 읽는다."""
    view = _load_robot_view(root)
    if view is None:
        return None, ""  # 로봇을 못 그리는 이유는 reach가 알린다
    if limits.tool_offset_mm <= 0:
        return None, "calibration/robot.json의 tool_offset_mm(그리퍼 길이)이 0이라 그리퍼를 그리지 않았습니다. 연습 파일은 0입니다."
    jaw = _load_gripper_io(root)
    sizes = (jaw.JAW_OPEN_DIAMETER_MM, jaw.JAW_CLOSED_DIAMETER_MM, jaw.JAW_THICK_MM, jaw.JAW_WIDTH_MM)
    if any(size is None for size in sizes):
        return None, "gripper gripper_io.py의 턱 치수(JAW_…)가 비어 있어 그리퍼를 그리지 않았습니다."
    offset = read_settings(root).get("JAW_OFFSET_FROM_TOOL_X_DEG")
    if offset is None:
        offset = _load_move_path(root).JAW_OFFSET_FROM_TOOL_X_DEG
    to_flange, _ = _flange_from_tip(view, view.load_dh(), real, limits)
    return {
        "tip": np.linalg.inv(to_flange).round(3).tolist(), "length_mm": limits.tool_offset_mm, "jaw_offset_deg": float(offset),
        "open_mm": sizes[0], "closed_mm": sizes[1], "thick_mm": sizes[2], "width_mm": sizes[3],
        "jaw_length_mm": min(jaw.JAW_LENGTH_MM or JAW_DRAW_LENGTH_MM, limits.tool_offset_mm),
    }, ""


def reach(root: Path | None, real: bool, limits, poses: list) -> tuple[list | None, list, str]:
    """robot_sim HCR-3A 모델 관절값: (촬영 대기 자세, 경유점마다, 못 푼 이유 한 줄). poses는 손가락 끝 자세.

    손가락 끝 자세를 플랜지로 바꾸는 식은 _flange_from_tip이다.
    촬영 대기 자세를 풀지 못해도 경유점은 시작 자세 여러 개로 풀어 본다. 경유점 n을 못 풀면 그 앞까지만 돌려준다."""
    view = _load_robot_view(root)
    if view is None:
        return None, [], "robot_sim robot_view.py·robot_model/hcr3a.npz가 없어 HCR-3A 모델로 팔이 닿는지 보지 못합니다. robot_sim 폴더를 app 옆에 두세요."
    dh = view.load_dh()
    to_flange, home = _flange_from_tip(view, dh, real, limits)
    joints, near = [], home
    for n, pose in enumerate(poses, 1):
        flange = view.pose_matrix(view.pose6(pose)) @ to_flange
        seeds = view.PRACTICE_SEEDS if near is None else [near, *view.PRACTICE_SEEDS]
        near = next((j for s in seeds if (j := view.solve(dh, s, flange)) is not None), None)
        if near is None:
            return (None if home is None else home.round(2).tolist()), joints, f"경유점 {n}(손가락 끝 Z {pose.z_mm:.1f} mm)에 HCR-3A 모델 팔이 닿지 않습니다"
        joints.append(near.round(2).tolist())
    return (None if home is None else home.round(2).tolist()), joints, ""


def clearance_checker(root: Path | None, limits):
    """충돌 거리 계산기. 로봇 모델이나 홈 자세가 없으면 SystemExit(검사하지 못하면 실제 로봇을 움직이지 않는다)."""
    import clearance
    key = Path(str(_dirs(root)[0].resolve()) + "#clearance")
    if key not in _modules:
        view, jaw = _load_robot_view(root), _load_gripper_io(root)
        if view is None or limits.home_joints_deg is None or limits.home_pose is None:
            raise SystemExit("로봇 모양이나 촬영 대기 자세가 없어 충돌 거리를 계산하지 못합니다.")
        to_flange, _ = _flange_from_tip(view, view.load_dh(), True, limits)
        offset = read_settings(root).get("JAW_OFFSET_FROM_TOOL_X_DEG") or _load_move_path(root).JAW_OFFSET_FROM_TOOL_X_DEG
        _modules[key] = clearance.Checker(_dirs(root)[0], view, limits, to_flange, float(offset), jaw)
    return _modules[key]


_AWAY: dict = {}  # 「한 번 찍고 연달아 옮기기」에서 홈으로 돌아가지 않고 서 있는 자세. 비어 있으면 홈에서 시작한다
AWAY_TOL_MM, AWAY_WAIT_S = 5.0, 2.0  # 앞 물건을 놓고 선 자리에서 이보다 벗어나 있으면 출발하지 않는다. 위치 값이 늦게 올 수 있어 이만큼(s) 다시 읽는다


def away() -> bool:
    return "pose" in _AWAY


_FROM: dict = {}  # 미리 계산할 때: 로봇이 지금 하는 일을 마치고 서 있을 자세


def _start_pose():
    """다음 길이 시작하는 자세. 촬영 자세에서 시작하면 None."""
    return _FROM.get("pose") or _AWAY.get("pose")


def keep_plan() -> dict:
    """방금 만든 경로를 꺼내 따로 둔다. put_plan으로 되돌리기 전에는 로봇이 이 경로로 움직이지 않는다."""
    kept = dict(_latest)
    _latest.clear()
    return kept


def put_plan(kept: dict) -> None:
    _latest.clear()
    _latest.update(kept)


TUCK_PRESET = 1  # 사진을 찍기 전에 그리퍼를 다물 때 쓰는 파지 위치 번호. 벌린 손가락이 사진 아래쪽에 찍혀 물건으로 보이지 않게 한다. None이면 다물지 않는다
TUCK_SPARE_S = 0.5  # 다물었던 그리퍼가 다 벌어진 뒤 물건으로 내려가게 더 기다리는 시간(s)


def _tuck(gripper, root: Path | None) -> None:
    """빈 그리퍼를 다문다. 물건을 놓고 올라온 뒤에만 부른다."""
    if TUCK_PRESET is not None:
        use_preset(gripper, TUCK_PRESET, root)
        gripper.grip()


def return_home(root: Path | None, real: bool) -> str:
    """연달아 옮기던 로봇을 촬영 대기 자세로 돌려보낸다. 못 가면 이유를 돌려준다."""
    robot_io = load_robot_io(root)
    limits = robot_io.load_limits((root or ROOT) / "calibration" / "robot.json")
    robot = (_take() if real else None) or robot_io.connect(real, limits)
    empty = bool(_AWAY)  # 물건을 놓고 올라온 자리에서 돌아가는 길이면 그리퍼가 비어 있다
    _AWAY.clear()
    try:
        if real and empty:
            _tuck(connect_gripper(real, limits, robot, root), root)
        robot_io.move_home(robot, limits, xy_free=True)
    except (robot_io.SafetyError, SystemExit) as e:
        robot.close()
        return str(e)
    if real:
        _ROBOT["r"] = robot
    else:
        robot.close()
    return ""


JAW_SAID = [""]  # 장비 시험에서 마지막으로 여닫은 뒤 그리퍼가 보낸 신호를 글로


def gripper_io_wait(root: Path | None) -> int:
    return _load_gripper_io(root).WAIT_PRESET


def say_grip(robot) -> str:
    got = grip_signals(robot)
    if got is None:
        return "그리퍼가 보내는 신호를 읽지 못했습니다."
    on = [name for name, v in zip(GRIP_DI, got) if v]
    return f"그리퍼가 보낸 신호: {', '.join(on) if on else '없음'}"


def jaw(root: Path | None, real: bool, preset: int | None = None, wait: int | None = None, off: bool = False) -> str:
    """그리퍼만 움직인 뒤 신호를 모두 끈다. preset이 있으면 그 파지 위치로 닫고, 없으면 대기 위치 wait번으로 벌린다. off면 여닫지 않고 신호만 끈다. 로봇은 움직이지 않는다. 못 하면 이유를 돌려준다.

    JEGK는 스스로 잠기는 구조라 신호만 꺼서는 물건을 놓지 않는다. 모터 힘만 빼는 신호는 없어서 벌리는 것으로 푼다."""
    robot_io = _load_move_path(root).robot_io
    limits = robot_io.load_limits((root or ROOT) / "calibration" / "robot.json")
    robot = (_take() if real else None) or robot_io.connect(real, limits)
    try:
        gripper = connect_gripper(real, limits, robot, root, preset=preset)
        if not off:
            if preset is None:
                open_for(gripper, wait, root)
            else:
                gripper.grip()
            time.sleep(gripper_wait_s(root))
            if real:
                JAW_SAID[0] = check_grip(root, robot, f"장비 시험 {f'파지 {preset}번' if preset else f'대기 {wait or gripper_io_wait(root)}번'}", not preset, lambda: open_for(gripper, wait, root)) or say_grip(robot)
        if hasattr(gripper, "_send"):
            gripper._send((0, 0, 0, 0))  # 켜 둔 신호가 있으면 JRT 프로그램의 조작이 먹지 않는다
    except (robot_io.SafetyError, SystemExit) as e:
        robot.close()
        return str(e)
    if real:
        _ROBOT["r"] = robot
    else:
        robot.close()
    return ""


GRIP_SPARE_MM = 4.0  # 물건 폭보다 이만큼은 더 닫히는 번호를 고른다. 덜 닫히면 물건이 빠진다


def auto_preset(width_mm: float, table: dict, closed_mm: float) -> int | None:
    """물건 폭에 맞는 파지 위치 번호. table은 번호마다 JRT에 저장한 위치(mm), closed_mm은 다 닫았을 때 턱 안쪽 지름이다.

    물건보다 GRIP_SPARE_MM 넘게 더 닫히는 번호 가운데 가장 덜 조이는 것을 고른다. 그런 번호가 없으면 가장 많이 닫히는 번호."""
    if len(table) < 2:  # 고를 것이 없다
        return None
    ok = [n for n in table if closed_mm + table[n] <= width_mm - GRIP_SPARE_MM]
    return max(ok, key=lambda n: table[n]) if ok else min(table, key=lambda n: table[n])


def _require_start(robot_io: ModuleType, robot, limits, real: bool) -> None:
    """첫 이동 전에 로봇이 있어야 할 곳에 있는지 본다. 보통은 홈, 연달아 옮길 때는 앞 물건을 놓고 올라온 자리다."""
    pose = _AWAY.pop("pose", None)
    if pose is None:
        robot_io.require_home(robot, limits)
        return
    if not real:  # 연습 로봇은 접속할 때마다 홈에서 시작한다
        return
    began, first = time.monotonic(), None
    while True:  # 놓고 올라오자마자 출발하면 로봇이 보내는 위치가 아직 이동 중일 때의 값이다(12/30 17:42 다 와서 「5 mm 벗어남」으로 멈춤). 새 값이 올 때까지 다시 읽는다
        now = robot_io.to_tip(limits, robot.tool_pose())
        off = math.dist((now.x_mm, now.y_mm, now.z_mm), (pose.x_mm, pose.y_mm, pose.z_mm))
        first = off if first is None else first
        if off <= AWAY_TOL_MM or time.monotonic() - began > AWAY_WAIT_S:
            break
        time.sleep(0.1)
    if first > AWAY_TOL_MM:
        timing_log(f"위치 값 기다림: 처음 {first:.1f} mm → {off:.1f} mm", time.monotonic() - began)
    if off > AWAY_TOL_MM:
        raise robot_io.SafetyError(f"로봇이 앞 물건을 놓고 멈춘 자리에서 {off:.0f} mm 벗어나 있습니다. 「촬영 대기 자세로 보내기」를 누르세요.")


def _check_clearance(root: Path | None, move_path: ModuleType, limits, path: list[tuple]) -> float:
    """경유점 여섯 개와 홈 복귀까지, 그리퍼·카메라가 로봇 몸에 가까워지지 않는지 본다. 가까우면 SystemExit."""
    import clearance
    poses = [pose for _, pose, _ in path]
    last, z_top = poses[-1], limits.workspace_mm[2][1]
    if last.z_mm < z_top:
        poses.append(move_path.robot_io.Pose(last.x_mm, last.y_mm, z_top, last.rotation_deg))
    if _start_pose():  # 앞 물건을 놓은 자리에서 바로 다음 물건으로 가는 길도 본다
        poses.insert(0, _start_pose())
    gap, n = clearance_checker(root, limits).along(poses, limits.home_joints_deg, limits.home_joints_deg)
    if gap < clearance.LIMIT_MM:
        what = "집을 물체" if n <= 3 else "놓을 자리"
        raise SystemExit(f"충돌 검사: {what} 쪽에서 그리퍼가 로봇 몸에 {gap:.0f} mm까지 가까워집니다(허용 {clearance.LIMIT_MM:.0f} mm). {what}를 로봇에서 더 먼 곳으로 옮기세요. 로봇은 움직이지 않았습니다.")
    return gap


def load_robot_io(root: Path | None = None) -> ModuleType:
    """motion move_path.py가 쓰는 calibration robot_io 모듈. 앱의 촬영 대기 자세 확인·장비 테스트가 같은 모듈을 쓴다."""
    return _load_move_path(root).robot_io


def connect_gripper(real: bool, limits, robot, root: Path | None = None, name: str | None = None, preset: int | None = None, wait: int | None = None):
    """그리퍼에 접속하는 단 하나의 자리. wait는 이 물건을 집고 놓을 때 벌리는 대기 위치 번호로, 없으면 WAIT_PRESET이다. 지금은 gripper gripper_io. 전동 그리퍼(JEGK) 어댑터는 여기만 바꾼다. name은 집을 물체 이름이다(파지 위치 번호를 고른다). preset은 물건마다 맞춰 저장한 번호로, 있으면 name보다 앞선다."""
    gripper = _load_gripper_io(root).connect_gripper(real, limits, robot, name)
    use_preset(gripper, preset, root)
    if wait and hasattr(gripper, "_wait"):
        gripper._wait = _load_gripper_io(root).WAIT_SIGNALS[wait]
    return gripper


def preset_dos(preset: int, root: Path | None = None) -> str:
    """파지 위치 번호를 부를 때 켜는 DO. 예: 3번은 「DO 0, 2」. 펜던트 I/O 화면과 견줄 때 쓴다."""
    g = _load_gripper_io(root)
    return "DO " + ", ".join(str(d) for d, on in zip(g.GRIPPER_DOS or (), g.GRIP_SIGNALS[preset]) if on)


def use_preset(gripper, preset: int | None, root: Path | None = None) -> None:
    signals = _load_gripper_io(root).GRIP_SIGNALS
    if preset in signals and hasattr(gripper, "_grip"):
        gripper._grip = signals[preset]
        print(f"물건에 맞춘 파지 위치 {preset}번으로 잡습니다.")


def open_for(gripper, wait: int | None, root: Path | None) -> None:
    """대기 위치 wait번으로 벌린다. None이면 늘 쓰는 번호(gripper_io의 WAIT_PRESET). 닫는 신호는 보내지 않는다."""
    if not hasattr(gripper, "_wait"):  # 연습 그리퍼
        gripper.release()
        return
    usual = gripper._wait
    gripper._wait = _load_gripper_io(root).WAIT_SIGNALS[wait] if wait else usual
    try:
        gripper.release()  # 신호를 놓칠 때에 대비해 한 번 더 보낸다
    finally:
        gripper._wait = usual


# ---------- 그리퍼 맞추기: 벌린 채 잡기 직전 자리에서 멈춘다 ----------

_HOLD: dict = {}
HOLD_MM_S = 10.0  # 멈춰 서서 높이를 바꿀 때의 속도


def holding() -> bool:
    return bool(_HOLD)


def hold_view() -> dict:
    """화면에 보일 지금 상태. 멈춰 있지 않으면 on이 False."""
    if not _HOLD:
        return {"on": False}
    return {"on": True, "closed": _HOLD["closed"], "wait": _HOLD["wait"], "depth": round(_HOLD["top"] - _HOLD["pose"].z_mm, 1), "from_table": round(_HOLD["pose"].z_mm - _HOLD["table"], 1), "low": round(_HOLD["top"] - _HOLD["high"], 1), "deep": round(_HOLD["top"] - _HOLD["low"], 1)}


def hold(token: str, real: bool, root: Path) -> dict:
    """마지막 plan의 길로 그리퍼를 벌린 채 집는 높이까지 가서 닫지 않고 멈춘다. DO를 모두 꺼 두어 JRT 프로그램으로도 조절할 수 있다."""
    p = _latest
    if not p or p["used"] or not token or token != p["token"] or p["real"] != real:
        return {"ok": False, "reason": MISMATCH}
    p["used"] = True
    move_path, gripper_io, checks = _load_move_path(root), _load_gripper_io(root), _load_grasp_check(root)
    changed = _inputs_changed(move_path, p) if real else ""
    if changed:
        return {"ok": False, "reason": f"{changed} 로봇은 움직이지 않았습니다."}
    robot_io, limits = move_path.robot_io, p["limits"]
    robot = None
    try:
        NOW["where"] = "로봇 연결"
        robot = _take() if real else None
        robot = robot or robot_io.connect(real, limits)
        gripper = connect_gripper(real, limits, robot, root, p["cls"], p["grip"], p["wait"])
        _require_start(robot_io, robot, limits, real)
        open_for(gripper, None, root)
        NOW["where"] = "물건 위로 가는 중"
        (_, above, speed), (_, grip, _) = p["path"][0], p["path"][GRIP_AT - 1]
        robot_io.move_to(robot, limits, above, speed)
        time.sleep(gripper_wait_s(root))  # 내려가기 전에 다 벌어지게 한다
        NOW["where"] = "벌린 채 내려가는 중"
        robot_io.move_to(robot, limits, dataclasses.replace(grip, z_mm=grip.z_mm + SLOW_LAST_MM), speed)
        robot_io.move_to(robot, limits, grip, HOLD_MM_S)
    except (robot_io.SafetyError, SystemExit) as e:
        if robot is not None:
            robot.close()
        return {"ok": False, "reason": f"{e} 그리퍼는 닫지 않았습니다. 「촬영 대기 자세로 보내기」로 올리세요."}
    top, table = p["target"]["z_mm"], p["target"]["table_z_mm"]
    low = max(limits.z_min_mm, table + checks.FLOOR_CLEAR_MM + 1, top - (gripper_io.JAW_LENGTH_MM or 38.0) + 1)
    _HOLD.update(robot=robot, gripper=gripper, robot_io=robot_io, limits=limits, pose=grip, top=top, table=table, low=min(low, grip.z_mm), high=max(top - 3, grip.z_mm), closed=False, root=root, wait=p["wait"] or gripper_io.WAIT_PRESET)
    _signals_off()
    return {"ok": True, "reason": ""}


def hold_leave() -> None:
    """로봇을 세워 둔 자리에 그대로 두고 연결만 다음 동작에 넘긴다."""
    if _HOLD:
        _ROBOT["r"] = _HOLD["robot"]
        _HOLD.clear()


def _signals_off() -> None:
    """그리퍼 신호를 모두 끈다. 신호가 켜져 있으면 JRT 프로그램의 조작이 먹지 않는다. 그리퍼는 신호가 켜지는 순간에만 움직이므로 지금 자리에 그대로 있다."""
    if hasattr(_HOLD["gripper"], "_send"):
        _HOLD["gripper"]._send((0, 0, 0, 0))


def hold_do(act: str, value: float = 0) -> str:
    """멈춰 있는 동안의 조작. close는 value번 파지 위치로 닫고, open은 대기 위치 value번(0이면 지금 번호)으로 벌리고, z는 value mm만큼 위아래로 움직이고, up은 벌린 뒤 올라가 촬영 대기 자세로 간다. 못 하면 이유."""
    h = _HOLD
    if not h:
        return "잡기 직전에 멈춰 있지 않습니다."
    wait = gripper_wait_s(h["root"])
    try:
        if act == "close":
            use_preset(h["gripper"], int(value), h["root"])
            h["gripper"].grip()
            h["closed"] = True
            time.sleep(wait)
            _signals_off()
        elif act == "open":
            h["wait"] = int(value) or h["wait"]
            open_for(h["gripper"], h["wait"], h["root"])
            time.sleep(wait)
            h["closed"] = False
            _signals_off()
        elif act == "z":
            if h["closed"]:
                return "그리퍼를 닫은 채로는 높이를 바꾸지 않습니다. 먼저 「벌리기」를 누르세요."
            z = min(max(h["pose"].z_mm + value, h["low"]), h["high"])
            if abs(z - h["pose"].z_mm) < 0.05:
                return "더 움직일 수 없는 높이입니다." + (" 손가락이 작업대에 가깝습니다." if value < 0 else "")
            pose = dataclasses.replace(h["pose"], z_mm=z)
            h["robot_io"].move_to(h["robot"], h["limits"], pose, HOLD_MM_S)
            h["pose"] = pose
        elif act == "up":
            NOW["where"] = "벌리고 올라가는 중"
            open_for(h["gripper"], h["wait"], h["root"])  # JRT 프로그램에서 닫았을 수도 있으므로 늘 벌리고 올라간다
            time.sleep(wait)
            h["robot_io"].move_home(h["robot"], h["limits"])
            robot = h["robot"]
            _HOLD.clear()
            _ROBOT["r"] = robot  # 연결은 다음 동작에 이어 쓴다
    except Exception as e:  # noqa: BLE001  비상정지, 정지 요청, 끊긴 연결 모두 이유만 돌려준다
        try:
            h["robot"].joints_deg()
        except Exception:  # noqa: BLE001  연결이 끊겼으면 더 조작할 수 없으니 놓아주고, 새로 접속해 올릴 수 있게 한다
            _HOLD.clear()
            return f"{e} 로봇 연결이 끊겼습니다. 물건 앞에 서 있으니 「설정」의 「촬영 대기 자세로 보내기」로 올리세요."
        return str(e)
    return ""


def gripper_wait_s(root: Path | None = None) -> float:
    """그리퍼에 여닫기 명령을 준 뒤 반대 명령을 주기까지 기다릴 시간(s). gripper gripper_io.py의 GRIP_WAIT_S와 JEGK_MOVE_S 가운데 긴 쪽이다."""
    gripper_io = _load_gripper_io(root)
    return max(gripper_io.GRIP_WAIT_S, gripper_io.JEGK_MOVE_S)


def discard() -> None:
    """마지막 plan의 경로와 확인 번호를 버린다. 다시 plan하기 전에는 execute가 로봇을 움직이지 않고, 디지털 트윈도 경로를 그리지 않는다."""
    _latest.clear()


def read_settings(root: Path | None = None) -> dict:
    """pick_settings.json. 없으면 빈 dict(move_path 모듈 값 그대로)."""
    path = _dirs(root)[4] / "pick_settings.json"
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except ValueError:
        raise SystemExit("app/pick_settings.json이 깨져 있습니다. 앱의 설정 화면에서 다시 저장하거나 파일을 지우세요.") from None


def _fold(period_deg: float):
    """motion fold_jaw_turn과 같은 식. 180이면 [−90, 90), 120이면 [−60, 60)."""
    half = period_deg / 2.0
    return lambda deg: (deg + half) % period_deg - half


@contextlib.contextmanager
def overrides(move_path: ModuleType, settings: dict):
    """settings 값을 move_path 모듈에 덮어쓰고, 끝나면 되돌린다. 모듈 값과 다르게 쓴 항목을 {이름: 값}으로 내준다."""
    new = {k: settings[k] for k in SETTING_KEYS if settings.get(k) is not None}
    if "WRIST_RZ_RANGE_DEG" in new:
        new["WRIST_RZ_RANGE_DEG"] = tuple(float(a) for a in new["WRIST_RZ_RANGE_DEG"])
    symmetry = settings.get("jaw_symmetry_deg")
    if symmetry is not None:
        if symmetry <= 0:
            raise SystemExit("app/pick_settings.json의 jaw_symmetry_deg는 0보다 커야 합니다(2지 180, 3지 120).")
        new["fold_jaw_turn"] = _fold(float(symmetry))
    old = {k: getattr(move_path, k) for k in new}
    used = {k: v for k, v in new.items() if k != "fold_jaw_turn" and v != old[k]}
    if symmetry is not None and float(symmetry) != 180.0:
        used["jaw_symmetry_deg"] = symmetry
    for k, v in new.items():
        setattr(move_path, k, v)
    try:
        yield used
    finally:
        for k, v in old.items():
            setattr(move_path, k, v)


def _slots_path(root: Path | None) -> Path:
    return _dirs(root)[4] / "captures" / "slots.json"


def read_used(root: Path | None) -> list[str]:
    """물체를 놓은 자리의 클래스 이름들. captures/slots.json이 없으면 빈 목록.
    USE_SLOTS가 False면 늘 빈 목록(놓은 자리 기록을 쓰지 않는다. 놓을 곳은 색으로만 정한다)."""
    if not USE_SLOTS:
        return []
    path = _slots_path(root)
    if not path.exists():
        return []
    return [key for key, used in json.loads(path.read_text(encoding="utf-8")).get("used", {}).items() if used]


USE_SLOTS = False  # 「놓을 곳 비우기」 없이 쓰기 위해 놓은 자리 기록을 끈다
_ROBOT: dict = {}  # 다음 회에 다시 쓸 실제 로봇 연결


def robot_kept() -> bool:
    """앞 회의 브리지 연결을 갖고 있는가(상태등용). 연결을 새로 열거나 명령을 보내지 않는다."""
    return "r" in _ROBOT


_WARM = threading.Lock()  # 미리 연결하는 동안 잡고 있다


def warming() -> bool:
    return _WARM.locked()


def warm(root: Path | None, busy: threading.Lock) -> None:
    """펜던트 스크립트와 미리 연결해 둔다. 스크립트가 접속해 올 때까지 1~13 s 걸려 「동작」 때 기다리지 않게 한다. 로봇에 움직이라는 명령은 보내지 않는다.

    busy(동작 중 자물쇠)를 쥔 채 _WARM을 먼저 잡는다. 그래야 동작이 쓰고 있는 연결을 없는 것으로 보고 하나 더 열지 않는다."""
    if not busy.acquire(blocking=False):
        return
    try:
        drop_dead()
        if "r" in _ROBOT or _HOLD or not _WARM.acquire(blocking=False):
            return
    finally:
        busy.release()
    try:
        robot_io = load_robot_io(root)
        with contextlib.suppress(robot_io.SafetyError, SystemExit, OSError):
            _ROBOT["r"] = robot_io.connect(True, robot_io.load_limits((root or ROOT) / "calibration" / "robot.json"))
    finally:
        _WARM.release()


def borrow(robot_io, limits, real: bool = True):
    """남겨 둔 연결을 빌린다. 없으면 새로 접속한다. 다 쓰면 give_back으로 돌려놓는다."""
    _AWAY.clear()
    return (_take() if real else None) or robot_io.connect(real, limits)


def give_back(robot, real: bool = True) -> None:
    if real:
        _ROBOT["r"] = robot
    else:
        robot.close()


def _alive(robot) -> bool:
    """남겨 둔 연결을 지금도 쓸 수 있는가. 펜던트에서 스크립트를 멈추면 브리지가 끊긴다."""
    try:
        robot.joints_deg()
        link = getattr(robot, "_bridge", None)
        if link is not None and select.select([link], [], [], 0)[0]:
            return bool(link.recv(1, socket.MSG_PEEK))
    except Exception:  # noqa: BLE001  끊겼으면 새로 접속한다
        return False
    return True


def _take():
    """남겨 둔 로봇 연결을 꺼낸다. 미리 연결하는 중이면 끝나기를 기다린다. 없거나 끊겼으면 None."""
    with _WARM:
        robot = _ROBOT.pop("r", None)
    if robot is not None and not _alive(robot):
        with contextlib.suppress(Exception):
            robot.close()
        return None
    return robot


def drop_dead() -> None:
    """쉬는 동안 끊긴 연결을 버린다. 그래야 다시 미리 연결한다."""
    robot = _ROBOT.get("r")
    if robot is not None and not _alive(robot):
        _ROBOT.pop("r", None)
        with contextlib.suppress(Exception):
            robot.close()


def release_robot() -> None:
    """남겨 둔 로봇 연결을 닫는다. 브리지는 한 번에 한 곳만 받으므로 다른 기능이 새로 접속하기 전에 부른다."""
    _AWAY.clear()
    robot = _ROBOT.pop("r", None)
    if robot is not None:
        with contextlib.suppress(Exception):
            robot.close()


PLACED_NEAR_MM = 45.0  # 이미 놓은 자리에서 이보다 가까운 물체는 놓은 물체로 보고 집지 않는다


def reset_slots(root: Path | None = None) -> None:
    """물체를 놓은 자리 기록을 모두 지운다(앱의 「놓을 곳 비우기」). 놓은 물체 제외 목록도 지운다."""
    _write_used(root, [])
    with contextlib.suppress(OSError):
        ((root or Path(__file__).resolve().parent.parent) / "vision" / "exclude_uv.json").unlink()


def _write_used(root: Path | None, keys: list[str]) -> None:
    path = _slots_path(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"used": dict.fromkeys(keys, True)}, ensure_ascii=False, indent=2), encoding="utf-8")


PLACE_LABEL = {"테이프": "주황 테이프 자리", "타이레놀": "보라 테이프 자리"}  # 화면에 보일 놓을 곳 이름


def place_name(key: str) -> str:
    """화면에 쓸 놓을 곳 이름. 클래스별 자리가 없는 물체는 모두 공통 자리로 간다."""
    return "공통" if key == "default" else PLACE_LABEL.get(key, key)


SECOND_SPOT = {"테이프": "타이레놀"}  # 보라 테이프는 타이레놀 자리(X, Y)에 테이프 높이로 놓는다. 주황(그 밖)은 테이프 자리
ORANGE_FRAC = 0.30  # 마스크 안 선명한 주황 픽셀 비율이 이 이상이면 주황 테이프


def _tape_color(root: Path | None, real: bool) -> str | None:
    """vision 목표 마스크 안 색상의 중앙값으로 「보라」/「주황」. 파일이 없으면 None."""
    import cv2
    cap = (root or Path(__file__).resolve().parent.parent) / "vision" / "captures" / ("" if real else "sample")
    color, mask = cv2.imread(str(cap / "scene_color.png")), cv2.imread(str(cap / "target_mask.png"), cv2.IMREAD_GRAYSCALE)
    if color is None or mask is None or color.shape[:2] != mask.shape[:2]:
        return None
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    m = mask > 0
    if m.sum() < 50:
        return None
    # 색상 중앙값은 보라 테이프도 주황으로 나와(로그 모두 「주황」) 쓰지 않는다.
    # 마스크 안에서 선명한 주황 픽셀(색상 0~25, 채도 120 초과, 밝기 100 초과)의 비율로 나눈다. 주황 테이프는 0.58(15:08 사진)
    frac = float((m & (hsv[..., 0] <= 25) & (hsv[..., 1] > 120) & (hsv[..., 2] > 100)).sum() / m.sum())
    print(f"테이프 마스크 안 선명한 주황 비율 {frac:.2f} (기준 {ORANGE_FRAC})")
    return "주황" if frac >= ORANGE_FRAC else "보라"


def free_place(root: Path | None, key: str, point: dict) -> dict:
    """클래스 key의 놓을 곳 {key, name, x_mm, y_mm, z_mm}. point는 place.json의 자리다. 이미 물체를 놓았으면 SystemExit."""
    if key in read_used(root):
        raise SystemExit(f"「{place_name(key)}」 자리에 이미 물체를 놓았습니다. 그 물체를 치운 뒤 「놓을 곳 비우기」를 누르고 다시 촬영하세요.")
    return {"key": key, "name": place_name(key), **{k: point[k] for k in ("x_mm", "y_mm", "z_mm")}}


def _read_offset(move_path: ModuleType, d6: Path, real: bool) -> dict | None:
    path = d6 / "offset.json"
    if not path.exists():  # gripper pick_place.py와 같다. 보정 없이(dx 0, dy 0) 간다. 준비 점검 M7이 경고로 알린다
        return None
    offset = move_path.read_json(path, "calibration에서 오프셋을 다시 만드세요.")
    if real and offset.get("practice") is not False:
        raise SystemExit("../calibration/offset.json이 연습 값입니다. 실제 로봇으로 calibration에서 잰 offset.json으로 바꾸세요.")
    move_path.check_offset(offset)
    return offset


def _check_spots(move_path: ModuleType, target: dict, place: dict) -> None:
    """gripper pick_place.py와 같은 검사: 같은 자리, SAFE_Z."""
    if not place.get("near_ok") and math.dist((target["x_mm"], target["y_mm"]), (place["x_mm"], place["y_mm"])) < move_path.SAME_SPOT_MM:
        raise SystemExit("물체와 놓을 곳이 같은 자리입니다. 물체를 집을 자리에 두고 다시 실행하세요. 연습 장면에서 멈췄으면 다른 장면 번호로 실행합니다(예: python run_all.py 1).")
    for label, spot in (("물체 가장 높은 곳", target), ("놓을 곳 윗면", place)):
        if spot["z_mm"] + move_path.DOWN_MM >= move_path.SAFE_Z_MM:
            raise SystemExit(f"{label} Z {spot['z_mm']:.1f} mm + DOWN_MM이 SAFE_Z_MM {move_path.SAFE_Z_MM:.0f} mm 이상입니다.")


def _load_grasp_check(root: Path | None) -> ModuleType:
    _, _, _, d8, d9 = _dirs(root)
    key = (d8 / "grasp_check.py").resolve()
    if key not in _modules:
        if not key.exists():
            raise SystemExit("gripper/grasp_check.py가 없습니다. gripper 폴더를 app 옆에 두세요.")
        _modules[key] = _load_file(f"_app_grasp_check_{len(_modules)}", key, d9)
    return _modules[key]


def _lower_for_grip(root: Path | None, real: bool, settings: dict, name: str, target: dict, spot: dict, path: list[tuple], own: float | None = None) -> tuple[list[tuple], float | None]:
    """pick_settings.json에 GRIP_DEPTH_MM이 있으면 gripper grasp_check.py로 깊이를 검사하고 2번·5번을 윗면 − 깊이로 내린다. (경로, 쓴 깊이 또는 None).

    gripper gripper_io.py의 GRIP_DEPTH_BY_CLASS에 물체 이름이 있으면 그 깊이가 앞서고, 물건마다 맞춰 저장한 깊이(own)가 있으면 그것이 가장 앞선다.
    놓을 때도 같은 깊이로 내려야 물체 바닥이 작업대에 닿는다. 놓을 곳 높이는 release_top이 정한다."""
    if settings.get("GRIP_DEPTH_MM") is None:
        return path, None
    checks, gripper_io = _load_grasp_check(root), _load_gripper_io(root)
    depth = checks.checked_depth(checks.fit_depth(own or gripper_io.grip_depth(name, settings["GRIP_DEPTH_MM"]), target.get("height_mm")), target.get("height_mm"), gripper_io.JAW_LENGTH_MM, real)
    return checks.lower_to_depth(path, {GRIP_AT: target["z_mm"], RELEASE_AT: checks.release_top(target["z_mm"], spot["z_mm"])}, depth), depth


def _grasp_check(root: Path | None, move_path: ModuleType, raw: dict, path: list[tuple], standing: bool = False) -> None:
    """gripper grasp_check.py로 세 턱이 내려갈 자리를 vision 장면 depth에서 본다. 걸리면 SystemExit. 턱 자리는 보정 전 물체 자리(raw)에서 본다."""
    jaw = _load_gripper_io(root)
    grip = path[GRIP_AT - 1][1]
    jaw0_deg = grip.rotation_deg[2] + move_path.JAW_OFFSET_FROM_TOOL_X_DEG
    _load_grasp_check(root).check(_dirs(root)[0], raw["x_mm"], raw["y_mm"], grip.z_mm, jaw0_deg, jaw.JAW_OPEN_DIAMETER_MM, jaw.JAW_THICK_MM, jaw.JAW_WIDTH_MM, jaw.JAW_CLOSED_DIAMETER_MM, **({"standing": True} if standing else {}))


TOUCH: dict = {}  # 마지막 둘레 검사에서 걸린 곳 {"part", "who", "at"}. 화면이 사진 위에 그린다


def _check_around(root: Path | None, limits, raw: dict | None = None, depth: float | None = None) -> None:
    """_check_clearance가 방금 지나 본 길에서 벽·상자, 사진 속 높은 물건, 케이블을 본다. 닿으면 TOUCH에 남기고 SystemExit. raw가 없으면 벽·상자와 케이블만 본다."""
    import clearance
    TOUCH.clear()
    base, checker = _dirs(root)[0], clearance_checker(root, limits)
    boxes, cells, held, table_z = clearance.load_boxes(base), np.empty((0, 3)), None, 7.6
    if raw is not None:
        table_z = raw.get("table_z_mm") or table_z
        points, mine = _load_grasp_check(root).scene_points(base)
        size = next((o["size"] for o in _view_rows(root, True) if math.hypot(o["x_mm"] - raw["x_mm"], o["y_mm"] - raw["y_mm"]) < 12), None)
        r = max(size[:2]) / 2 if size else 25.0
        mine = mine | (np.hypot(points[0] - raw["x_mm"], points[1] - raw["y_mm"]) < r + 8)
        home = limits.home_pose
        cells = clearance.cells_from(points, mine, table_z, (home.x_mm, home.y_mm), home.z_mm)
        first = 1 if _start_pose() else 0  # 앞 물건을 놓은 자리에서 시작하면 구간 번호가 하나씩 밀린다
        held = {"r": r, "down": max(0.0, (raw.get("height_mm") or 0.0) - (depth or 0.0)), "legs": [first + n for n in (3, 4, 5)], "wide": [first + 4]}
    hit = checker.around(boxes, cells, table_z, held)
    if hit is None:
        return
    if hit["who"] is None:
        raise SystemExit("둘레 검사: 손목이 많이 돌아 그리퍼 케이블이 감길 수 있습니다. 물건을 다른 자리로 옮기세요. 로봇은 움직이지 않았습니다.")
    TOUCH.update(hit)
    who = f"「{hit['who']}」" if hit["who"] else "사진 속 높은 물건"
    raise SystemExit(f"둘레 검사: {hit['part']} 쪽이 {who}에 {hit['gap']:.0f} mm까지 가까워집니다. {who} 위치를 멀리 옮기거나 집을 물건을 떨어뜨려 놓으세요. 로봇은 움직이지 않았습니다.")


def _view_rows(root: Path | None, real: bool) -> list[dict]:
    """마지막 사진에서 찾은 물건들."""
    import job
    try:
        return json.loads(job.view_path(_dirs(root)[0], real).read_text(encoding="utf-8")).get("objects", [])
    except (OSError, ValueError):
        return []


def _dark_points(root: Path | None, real: bool, raw: dict, z_mm: float) -> np.ndarray:
    """카메라가 높이를 못 잰 다른 물건(검은 고무 등)이 차지한 자리를 점으로 채운 것(3×N). 높이가 비어 있어도 손가락이 피해 가게 한다."""
    import cv2
    import job
    eye, out = job.Eye(_dirs(root)[0]), []
    blind = _load_grasp_check(root).blind_area(_dirs(root)[0])  # 원래 높이를 못 재는 가장자리에 걸친 옆 물건도 피한다
    far = float(eye.t[2, 3]) - (raw.get("table_z_mm") or 7.6)
    for o in _view_rows(root, real):
        if math.hypot(o["x_mm"] - raw["x_mm"], o["y_mm"] - raw["y_mm"]) < 15:
            continue
        line, whole = np.array(o["outline"], np.int32), bool(o.get("flat") or o.get("filled"))
        hidden = lambda u, v: blind is not None and (not (0 <= v < blind.shape[0] and 0 <= u < blind.shape[1]) or blind[v, u])  # noqa: E731
        (u0, v0), (u1, v1) = line.min(0), line.max(0)
        out += [[*eye.to_base(float(u), float(v), far)[:2], z_mm + 5] for u in range(u0, u1, 6) for v in range(v0, v1, 6) if (whole or hidden(u, v)) and cv2.pointPolygonTest(line, (float(u), float(v)), False) >= 0]
    return np.array(out, dtype=float).T if out else np.empty((3, 0))


JAWS: dict = {}  # 마지막 집기 전 검사에서 걸린 손가락. 화면이 카메라 사진 위에 그린다
TURNS_DEG = (10, -10, 20, -20, 30, -30, 40, -40, 50, -50, 60)  # 턱 셋이 120°마다 있어 60°까지만 돌려 보면 모든 방향을 본 것이다
ROOM_GOOD_MM, ROOM_LEAST_MM, ROOM_SEEN_MM = 12.0, 5.0, 30.0  # 손가락에서 옆 물건까지: 이만큼이면 넉넉함, 이보다 가까우면 집지 않음, 이보다 먼 것은 재지 않음. 12/30 여유 2 mm로 내려가다 옆 테이프를 눌러 세웠다
FINGERS: dict = {}  # 이번 경로에서 집을 때 손가락 여유. 화면에 보인다


def _turned(path: list[tuple], turn: float) -> list[tuple]:
    """집는 1~3번만 손목을 turn° 돌린 경로. 놓을 때는 원래 방향이다."""
    out = []
    for n, (name, pose, speed) in enumerate(path, 1):
        rx, ry, rz = pose.rotation_deg
        out.append((name, dataclasses.replace(pose, rotation_deg=(rx, ry, rz + turn)) if n <= GRIP_AT + 1 else pose, speed))
    return out


def _avoid(root: Path | None, real: bool, move_path: ModuleType, limits, raw: dict, path: list[tuple], is_round: bool, depth: float | None = None, standing: bool = False) -> tuple[list[tuple], float]:
    """세 손가락이 내려가고 닫힐 자리를 보고, 옆 물건과 여유가 넉넉한 손목 각도를 고른다. (경로, 돌린 각도)를 돌려준다. 어느 방향도 안 되면 걸린 곳을 JAWS에 남기고 SystemExit."""
    JAWS.clear()
    FINGERS.clear()
    checks, jaw = _load_grasp_check(root), _load_gripper_io(root)
    sizes = (jaw.JAW_OPEN_DIAMETER_MM, jaw.JAW_THICK_MM, jaw.JAW_WIDTH_MM, jaw.JAW_CLOSED_DIAMETER_MM)
    why = None
    try:
        _grasp_check(root, move_path, raw, path, standing)
    except SystemExit as e:
        if any(s is None for s in sizes):
            raise
        why = e
    open_d, thick, width, closed = sizes
    measured = checks.scene_points(_dirs(root)[0])
    seen_points = measured[0]
    points, mine = (np.concatenate(pair, axis=-1) for pair in zip(measured, checks.flat_points(_dirs(root)[0])))
    dark = _dark_points(root, real, raw, path[GRIP_AT - 1][1].z_mm)
    points, mine = np.hstack([points, dark]), np.concatenate([mine, np.zeros(dark.shape[1], bool)])
    close = np.hypot(points[0] - raw["x_mm"], points[1] - raw["y_mm"]) < open_d / 2 + thick + ROOM_SEEN_MM + 5  # 손가락이 닿을 수 있는 곳만 본다
    points, mine = points[:, close], mine[close]
    grip = path[GRIP_AT - 1][1]

    def unseen(turn: float, wide: float) -> int:
        """내려갈 자리에 잰 점이 하나도 없는 손가락 수. 사진 밖이거나 그림자다."""
        first = grip.rotation_deg[2] + turn + move_path.JAW_OFFSET_FROM_TOOL_X_DEG
        return sum(not ((along >= wide / 2) & (along <= wide / 2 + thick) & (np.abs(across) <= width / 2)).any() for _, along, across in checks._jaw_views(seen_points, raw["x_mm"], raw["y_mm"], first))

    def look(turn: float, spare: float, wide: float = open_d) -> list[str]:
        first = grip.rotation_deg[2] + turn + move_path.JAW_OFFSET_FROM_TOOL_X_DEG
        at = (points, mine, raw["x_mm"], raw["y_mm"], grip.z_mm, first)
        with contextlib.redirect_stdout(None):  # 방향마다 같은 참고 말이 되풀이되지 않게 한다
            return checks.blocked_jaws(*at, wide - spare, thick + spare, width + spare) + [t for t in checks.blocked_paths(*at, wide, width + spare, closed) if not (standing and checks.NOTHING in t)]

    if why is None and dark.size and look(0.0, 0.0):
        why = SystemExit("집기 전 검사: 손가락 자리에 높이를 못 잰 물건이 있습니다. 그 물건을 치우거나 멀리 옮기세요.")
    dist = np.hypot(points[0] - raw["x_mm"], points[1] - raw["y_mm"])
    edge = float(np.percentile(dist[mine & (points[2] > grip.z_mm)], 98)) if (mine & (points[2] > grip.z_mm)).any() else closed / 2
    other = points[:, ~mine & (points[2] > grip.z_mm) & (dist > edge + checks.EDGE_TOL_MM)]  # 집을 물건의 번진 테두리는 옆 물건이 아니다

    def room(turn: float) -> float:
        """손목을 turn° 돌렸을 때 벌린 손가락에서 가장 가까운 옆 물건까지(mm). ROOM_SEEN_MM보다 멀면 ROOM_SEEN_MM."""
        first = grip.rotation_deg[2] + turn + move_path.JAW_OFFSET_FROM_TOOL_X_DEG
        gaps = [np.hypot(along - np.clip(along, edge, open_d / 2 + thick), across - np.clip(across, -width / 2, width / 2)) for _, along, across in checks._jaw_views(other, raw["x_mm"], raw["y_mm"], first)]
        return min([ROOM_SEEN_MM, *(float(np.partition(g, 4)[4]) for g in gaps if g.size > 4)])  # 튄 점 몇 개는 물건이 아니다

    rooms = {t: room(t) for t in ((0, *TURNS_DEG) if is_round else (0,))}
    if is_round and max(rooms.values()) < ROOM_GOOD_MM:  # 넉넉한 방향이 없으면 가장 나은 두 방향 둘레를 2°씩 더 본다. 10°씩만 보면 빈틈을 지나친다(12/31 11:51 30°에서 4.5 mm)
        for t in sorted(rooms, key=lambda t: -rooms[t])[:2]:
            rooms.update({n: room(n) for n in range(t - 8, t + 9, 2) if n not in rooms})
    # 여유가 ROOM_GOOD_MM 넘는 방향 가운데 세 손가락 자리가 다 보이고 적게 돌리는 것부터. 그런 방향이 없으면 여유가 큰 것부터 본다
    order = sorted(rooms, key=lambda t: (0, unseen(t, open_d), abs(t)) if rooms[t] >= ROOM_GOOD_MM else (1, -rooms[t], abs(t)))
    for turn in order:
        if look(turn, 0.0) or rooms[turn] < ROOM_LEAST_MM:
            continue
        made = _turned(path, turn) if turn else path
        try:
            if turn:
                move_path.check_path(made, limits)
                _check_reach(root, real, move_path, limits, made)
                _check_clearance(root, move_path, limits, made)
                _check_around(root, limits, raw, depth)
        except (SystemExit, move_path.robot_io.SafetyError):
            continue
        print(f"손목을 {turn:+d}° 돌려 집습니다. 손가락에서 옆 물건까지 {rooms[turn]:.0f} mm{' 넘게' if rooms[turn] >= ROOM_SEEN_MM else ''}입니다.")
        FINGERS.update(room_mm=round(rooms[turn], 1), far=rooms[turn] >= ROOM_SEEN_MM, turn=turn)
        return made, float(turn)
    if why is None:
        why = SystemExit(f"집기 전 검사: 손가락이 옆 물건에 너무 가깝습니다(가장 넓은 방향도 {max(rooms.values()):.0f} mm). 물건 사이를 더 띄우세요.")
    best = min((0, *TURNS_DEG), key=lambda t: len(look(t, 0.0))) if is_round else 0  # 가장 덜 걸리는 방향을 그려 준다
    if any(checks.OUTSIDE in line for line in look(best, 0.0)):  # 다른 물건에 닿는 것이 아니라 사진 밖이라 모르는 것이다
        raise SystemExit("사진 밖 검사: 손가락이 내려갈 자리가 사진 밖입니다. 둘레가 평지면 「작업자 설정 → 방식」에서 「사진 밖은 평지」를 켜세요. 로봇은 움직이지 않았습니다.")
    first = grip.rotation_deg[2] + best + move_path.JAW_OFFSET_FROM_TOOL_X_DEG
    high, rows = points[2] > grip.z_mm, []
    for n, (deg, (_, along, across)) in enumerate(zip(checks.jaw_directions(first), checks._jaw_views(points, raw["x_mm"], raw["y_mm"], first)), 1):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        corner = [[round(raw["x_mm"] + a * c - b * s, 1), round(raw["y_mm"] + a * s + b * c, 1)] for a, b in ((open_d / 2, -width / 2), (open_d / 2 + thick, -width / 2), (open_d / 2 + thick, width / 2), (open_d / 2, width / 2))]
        hit = np.flatnonzero(high & ~mine & (np.abs(across) <= width / 2) & (along >= closed / 2) & (along <= open_d / 2 + thick))
        bad = any(line.startswith(f"턱 {n}(") for line in look(best, 0.0))
        spot = [round(float(v), 1) for v in np.median(points[:, hit], axis=1)] if bad and hit.size else None
        rows.append({"no": n, "corner": corner, "bad": bad, "hit": spot})
    JAWS.update(x_mm=raw["x_mm"], y_mm=raw["y_mm"], z_mm=grip.z_mm, reach_mm=open_d / 2 + thick, jaws=rows)
    raise why


def _rows(move_path: ModuleType, path: list[tuple]) -> list[dict]:
    seconds = move_path.segment_seconds(path)
    return [
        {
            "n": n, "name": name, "x_mm": pose.x_mm, "y_mm": pose.y_mm, "z_mm": pose.z_mm, "speed_mm_s": speed,
            "expected_s": None if seconds[n - 1] is None else round(seconds[n - 1], 1), "gripper": GRIPPER_TEXT.get(n, ""),
        }
        for n, (name, pose, speed) in enumerate(path, 1)
    ]


def _carry_low(root: Path | None, real: bool, move_path: ModuleType, limits, path: list[tuple], z_mm: float) -> list[tuple]:
    """들고 옮기는 3번·4번을 z_mm까지만 든 경로. 낮은 길이 도달·충돌 검사에 걸리면 원래 높은 길을 그대로 돌려준다."""
    low = [(name, dataclasses.replace(p, z_mm=min(p.z_mm, z_mm)), speed) if n in (3, 4) else (name, p, speed) for n, (name, p, speed) in enumerate(path, 1)]
    try:
        _check_reach(root, real, move_path, limits, low)
        _check_clearance(root, move_path, limits, low)
    except SystemExit:
        return path
    return low


def carry_z(settings: dict, normal_z: float, table_z: float, top_mm: float | None, hang_mm: float) -> float:
    """옮길 때 손가락 끝의 높이(베이스 기준 Z). 설정이 없거나 사진에서 가장 높은 곳(top_mm)을 모르면 원래 높이(normal_z).

    잡은 물건은 손가락 끝보다 hang_mm 아래까지 내려오므로 그만큼 더 든다. 손으로 정한 높이가 이보다 낮으면 올린다."""
    auto, hand = settings.get("CARRY_AUTO"), settings.get("CARRY_MM")
    if top_mm is None or not (auto or hand):
        return normal_z
    spare = max(float(settings.get("CARRY_SPARE_MM") or CARRY_SPARE_MM), CARRY_LEAST_MM) if auto else CARRY_LEAST_MM
    need = table_z + top_mm + max(hang_mm, 0.0) + spare
    return min(normal_z, need if auto else max(need, table_z + float(hand)))


def _at_height(path: list[tuple], z_mm: float) -> list[tuple]:
    """집고 놓는 두 자리만 빼고 모두 z_mm 높이로 지나는 경로."""
    return [(name, p if n in (GRIP_AT, RELEASE_AT) else dataclasses.replace(p, z_mm=z_mm), speed) for n, (name, p, speed) in enumerate(path, 1)]


def _check_reach(root: Path | None, real: bool, move_path: ModuleType, limits, path: list[tuple]) -> None:
    """경유점마다, 실제 장비면 홈으로 가기 전에 올라가는 자리까지 모델 팔이 닿는지 본다. 닿지 않으면 SystemExit."""
    poses = [pose for _, pose, _ in path]
    last, z_top = poses[-1], limits.workspace_mm[2][1]
    if real and last.z_mm < z_top:  # move_home이 6번 자리에서 이 높이까지 곧게 올린다
        poses.append(move_path.robot_io.Pose(last.x_mm, last.y_mm, z_top, last.rotation_deg))
    _, joints, why = reach(root, real, limits, poses)
    if not why:
        return
    if len(joints) == len(path):  # 경유점은 모두 닿고 올라가는 자리만 닿지 않는다
        raise SystemExit(
            f"도달 검사: 물체를 놓은 뒤 홈으로 가기 전에 놓을 곳 위(X {last.x_mm:.0f}, Y {last.y_mm:.0f})에서 손가락 끝 Z {z_top:.1f} mm까지 곧게 올라가는데, "
            f"HCR-3A 모델 팔이 그 높이에 닿지 않습니다. 놓을 곳을 로봇 가까이 옮깁니다. SAFE_Z_MM을 낮춰도 이 높이는 바뀌지 않고, robot.json의 작업 범위 Z는 낮추지 않습니다. "
            "아무 경유점으로도 움직이지 않았습니다."
        )
    raise SystemExit(
        f"도달 검사: {why}. 그리퍼 길이 {limits.tool_offset_mm:g} mm. pick_settings.json의 SAFE_Z_MM(지금 {move_path.SAFE_Z_MM:g} mm)을 낮추거나 "
        "놓을 곳·물체를 로봇 가까이 둡니다. 아무 경유점으로도 움직이지 않았습니다."
    )


def _plan_inner(real: bool, cls_name: str | None, root: Path | None, nooffset: bool, dest: dict | None = None) -> dict:
    move_path = _load_move_path(root)
    robot_io = move_path.robot_io
    _, d6, d7, _, _ = _dirs(root)
    settings = read_settings(root)
    target_path, place_path, robot_path = d6 / "base_target.json", d7 / "place.json", d6 / "robot.json"
    target = move_path.read_json(target_path, "calibration to_base.py를 먼저 실행하세요.")
    place = move_path.read_json(place_path, "motion 폴더에서 make_sample.py(연습)나 save_place.py(실제 장비)를 먼저 실행하세요.")
    if not robot_path.exists():
        raise SystemExit("../calibration/robot.json이 없습니다. calibration 폴더에서 make_sample.py를 실행하거나 담당자의 파일을 받으세요.")
    limits = robot_io.load_limits(robot_path)
    if real:
        for path, data in ((target_path, target), (place_path, place)):
            if data.get("practice") is not False:
                raise SystemExit(f"{path.as_posix()}이 연습 파일입니다. 실제 장비로 다시 만드세요.")
    raw = target
    offset = None if nooffset else _read_offset(move_path, d6, real)
    with overrides(move_path, settings) as used:
        if dest and dest.get("from_xy"):  # 위치 보정: 바로 앞에 로봇이 놓은 자리에서 집는다. 보정 값이 필요 없다
            target = {**raw, "x_mm": dest["from_xy"][0], "y_mm": dest["from_xy"][1]}
        else:
            target = move_path.apply_offset(raw, offset)
        _lap("오프셋 적용")
        name = cls_name or target["name"]
        add = getattr(_load_gripper_io(root), "OFFSET_ADD_BY_CLASS", {}).get(name)
        if add and any(add):  # 물체별 추가 보정
            target = {**target, "x_mm": target["x_mm"] + add[0], "y_mm": target["y_mm"] + add[1]}
            used["OFFSET_ADD_MM"] = list(add)
        by_class = place.get("by_class") or {}
        for k in list(by_class) or ["default"]:  # 놓을 곳 근처 물체는 놓은 물체로 보고 다시 집지 않는다(앱이 빼고 다시 검출)
            pt = by_class.get(k) or (place if k == "default" else None)
            if dest is None and pt and math.dist((raw["x_mm"], raw["y_mm"]), (pt["x_mm"], pt["y_mm"])) < PLACED_NEAR_MM:
                raise SystemExit(f"@@PLACED 「{place_name(k)}」에 놓은 물체를 다시 집으려 해서 뺍니다.")
        key = name if name in by_class else "default"  # 클래스별 놓을 곳이 없으면 앱 놓을 곳 화면·M11과 같은 이름
        point = move_path.choose_place(place, name)
        if dest is not None:  # 앱의 작업 설정이 고른 자리. 높이는 그 자리 작업대 + 물체 높이 + 조금 띄움
            place = {**place, "near_ok": bool(dest.get("from_xy") or dest.get("standing"))}  # 위치 보정은 방금 놓은 테이프를 가까이 옮겨도 된다. 앞에 서 보기만 할 때는 물건이 칸에 놓여 있어도 된다
            key, point = dest["id"], {**place, "x_mm": dest["x_mm"], "y_mm": dest["y_mm"], "z_mm": round(dest["z_mm"] + raw["height_mm"] + dest["gap_mm"], 1)}
        color = _tape_color(root, real) if dest is None and key in SECOND_SPOT else None
        if color == "보라" and SECOND_SPOT[key] in by_class:  # 모델은 테이프 색을 구분하지 않으므로 마스크 안 색으로 나눈다. 보라는 두 번째 자리
            other = SECOND_SPOT[key]
            key, point = other, {**place, **by_class[other], "z_mm": point["z_mm"]}  # 높이는 테이프 값
        if key in SECOND_SPOT and key in read_used(root) and SECOND_SPOT[key] in by_class and SECOND_SPOT[key] not in read_used(root):
            # 색 판정이 틀려도 연속으로 옮길 수 있게, 테이프 자리가 차 있으면 남은 자리에 놓는다
            other = SECOND_SPOT[key]
            key, point = other, {**place, **by_class[other], "z_mm": point["z_mm"]}
            print("테이프 자리가 차 있어 남은 자리에 놓습니다")
        elif key == SECOND_SPOT.get("테이프") and color and key in read_used(root) and "테이프" not in read_used(root):
            key, point = "테이프", move_path.choose_place(place, "테이프")  # 보라 자리가 차 있으면 테이프 자리로
            print("두 번째 자리가 차 있어 테이프 자리에 놓습니다")
        if color:
            used["TAPE_COLOR"] = color
            print(f"테이프 색: {color} → 놓을 곳 「{key}」 자리")
        slot = free_place(root, key, point) if dest is None else {"key": key, "name": dest["name"], **{k: point[k] for k in ("x_mm", "y_mm", "z_mm")}}
        spot = {**place, **{k: slot[k] for k in ("x_mm", "y_mm", "z_mm")}}
        _check_spots(move_path, target, spot)
        path = move_path.grip_path(target, spot, limits)  # gripper과 같은 손목 자세. 덮어쓴 JAW·손목 범위·턱 대칭이 여기 반영된다
        check_raw = raw
        shift = getattr(_load_gripper_io(root), "GRIP_SHIFT_BY_CLASS", {}).get(name) if settings.get("GRIP_DEPTH_MM") is not None else None
        if shift and target.get("yaw_base_deg") is not None:
            # 긴 물체는 턱 하나가 한쪽 긴 면, 턱 둘이 반대쪽 긴 면을 물게 한다. 그리퍼 가운데를 턱 둘 쪽으로 shift mm 옮겨
            # 세 턱이 같은 반지름에서 닿게 한다(가운데로 물면 턱 둘이 비스듬히 닿아 물체를 한쪽으로 민다). 짧은 변 폭 W면 W/6
            jaw0 = path[GRIP_AT - 1][1].rotation_deg[2] + move_path.JAW_OFFSET_FROM_TOOL_X_DEG
            single = min((jaw0 + n * 120.0 for n in range(3)), key=lambda d: abs(math.cos(math.radians(d - target["yaw_base_deg"]))))
            ux, uy = -math.cos(math.radians(single)), -math.sin(math.radians(single))
            target = {**target, "x_mm": target["x_mm"] + shift * ux, "y_mm": target["y_mm"] + shift * uy}
            check_raw = {**raw, "x_mm": raw["x_mm"] + shift * ux, "y_mm": raw["y_mm"] + shift * uy}
            path = move_path.grip_path(target, spot, limits)
            used["GRIP_SHIFT_MM"] = shift
            print(f"집는 가운데 옮김({name}): 턱 하나 방향 {single:.0f}°의 반대로 {shift:g} mm")
        if dest is not None and dest.get("turn_deg"):  # 자동 촬영: 놓을 때 손목을 돌려 물건 방향을 바꾼다
            rx, ry, rz = path[RELEASE_AT - 1][1].rotation_deg
            path = [(name_, dataclasses.replace(pose, rotation_deg=(rx, ry, rz + dest["turn_deg"])) if n > GRIP_AT + 1 else pose, speed) for n, (name_, pose, speed) in enumerate(path, 1)]
        _lap("색 판정·놓을 곳·경로 계산")
        path, depth = _lower_for_grip(root, real, settings, name, target, spot, path, (dest or {}).get("depth"))
        _lap("집는 깊이 검사")
        if depth is not None:
            used["GRIP_DEPTH_MM"] = depth
        if dest is not None and dest.get("from_xy"):  # 위치 보정: 작업대에 테이프 하나뿐이라 끝까지 들지 않고 낮게 옮긴다
            path = _carry_low(root, real, move_path, limits, path, target["z_mm"] + CARRY_UP_MM)
        if dest is not None and not dest.get("standing") and not dest.get("from_xy"):
            grip_z = path[GRIP_AT - 1][1].z_mm
            z = max(carry_z(settings, move_path.SAFE_Z_MM, raw["table_z_mm"], dest.get("top_mm"), grip_z - raw["table_z_mm"]), grip_z + SLOW_LAST_MM + 5)
            if z < move_path.SAFE_Z_MM - 1:
                low = _at_height(path, z)
                try:  # 낮은 길이 검사에 걸리면 원래 높은 길로 간다
                    move_path.check_path(low, limits)
                    _check_reach(root, real, move_path, limits, low)
                    if limits.home_joints_deg is not None:
                        _check_clearance(root, move_path, limits, low)
                    path, used["CARRY_Z_MM"] = low, round(z, 1)
                except (robot_io.SafetyError, SystemExit) as e:
                    print(f"낮은 길이 검사에 걸려 원래 높이로 옮깁니다: {str(e)[:120]}", flush=True)
        try:
            move_path.check_path(path, limits)
        except robot_io.SafetyError as e:
            raise SystemExit(f"안전 검사: {e} 아무 경유점으로도 움직이지 않았습니다.") from None
        _lap("경로 안전 검사")
        _check_reach(root, real, move_path, limits, path)
        _lap("팔 도달 검사")
        if limits.home_joints_deg is not None:
            used["CLEARANCE_MM"] = round(_check_clearance(root, move_path, limits, path))
            _lap("충돌 거리 검사")
        elif real:
            raise SystemExit("촬영 대기 자세가 없어 충돌 거리를 계산하지 못합니다.")
        if real:
            _check_around(root, limits, check_raw, depth)  # 바로 앞 _check_clearance가 지나 본 길을 쓴다
            path, turn = _avoid(root, real, move_path, limits, check_raw, path, target.get("yaw_base_deg") is None, depth, bool((dest or {}).get("standing") or (dest or {}).get("known")))  # known: 로봇이 놓은 자리를 알고 집는다. 사진 끝이라 물건 일부가 안 보여도 된다. 손가락이 내려갈 자리는 똑같이 본다
            if turn:
                used["TURN_DEG"] = turn
            _lap("집기 전 검사(턱 자리)")
        rows = _rows(move_path, path)
        grip = {"grip_rz_deg": round(path[0][1].rotation_deg[2], 1)}
    token = secrets.token_hex(4)
    _latest.clear()
    _latest.update(
        token=token, used=False, real=real, root=root, path=path, limits=limits, target=target, raw=raw, offset=offset, nooffset=nooffset, slot=slot, spot=spot,
        cls=name, grip=(dest or {}).get("grip"), wait=(dest or {}).get("wait"), settings=settings, overrides=used, expected_s=round(sum(r["expected_s"] or 0.0 for r in rows), 1),
    )
    return {"token": token, "path": rows, "slot": slot, "overrides_used": used, "ok": True, "reason": "", **grip, "fingers": _fingers(root, move_path, path, raw, spot) if real else None}


def _fingers(root: Path | None, move_path: ModuleType, path: list[tuple], raw: dict, spot: dict) -> dict:
    """집을 때와 놓을 때 벌린 세 손가락이 설 자리(베이스 mm 네 귀퉁이). 화면이 카메라 사진 위에 그린다."""
    jaw = _load_gripper_io(root)
    a, b, w = jaw.JAW_OPEN_DIAMETER_MM / 2, jaw.JAW_OPEN_DIAMETER_MM / 2 + jaw.JAW_THICK_MM, jaw.JAW_WIDTH_MM / 2
    out = {"z_mm": path[GRIP_AT - 1][1].z_mm, **FINGERS}
    for key, n, at in (("pick", GRIP_AT, raw), ("place", RELEASE_AT, spot)):
        first = path[n - 1][1].rotation_deg[2] + move_path.JAW_OFFSET_FROM_TOOL_X_DEG
        rows = []
        for k in range(3):
            c, s = math.cos(math.radians(first + 120 * k)), math.sin(math.radians(first + 120 * k))
            rows.append([[round(at["x_mm"] + p * c - q * s, 1), round(at["y_mm"] + p * s + q * c, 1)] for p, q in ((a, -w), (b, -w), (b, w), (a, w))])
        out[key] = {"at": [at["x_mm"], at["y_mm"]], "jaws": rows}
    return out


def plan(real: bool, cls_name: str | None = None, root: Path | None = None, nooffset: bool = False, dest: dict | None = None) -> dict:
    """경로를 만들고 검사한다. 로봇에 접속하지 않는다. 실패는 raise하지 않고 ok False와 이유로 돌려준다.

    cls_name이 None이면 base_target.json의 name으로 놓을 곳을 고른다. 다시 부르면 이전 확인 번호는 무효다.
    nooffset이면 calibration offset.json을 읽지 않고 보정 없이 간다(motion move_path.py nooffset과 같다).
    """
    _latest.clear()
    _lap("경로 만들기 시작", reset=True)
    try:
        return _plan_inner(real, cls_name, root, nooffset, dest)
    except SystemExit as e:
        return {"token": None, "path": [], "slot": None, "overrides_used": {}, "ok": False, "reason": str(e)}


NOW = {"where": ""}  # 지금 하는 일. 화면이 진행 단계를 그릴 때 읽는다


class _Run:
    """execute 한 번의 진행 상태. 로그와 멈춤 문구가 읽는다."""

    def __setattr__(self, name: str, value) -> None:
        object.__setattr__(self, name, value)
        if name == "where":
            NOW["where"] = value

    def __init__(self) -> None:
        self.started = False  # 첫 이동을 시작했는가
        self.where = "로봇 연결"  # 바꾸면 NOW에도 적힌다
        self.do_on = False
        self.on_n = self.off_n = 0
        self.wait_ok = True
        self.done = False
        self.legs: list[float] = []
        self.home_s = 0.0  # 다 놓은 뒤 촬영 자세로 돌아오는 데 걸린 시간. 물건을 옮긴 시간과 따로 센다
        self.error: str | None = None


def _is_open(robot, gripper) -> bool:
    """그리퍼가 이 물건에 맞는 대기 위치로 이미 벌어져 있는가. 켜진 신호와 「대기 완료」가 모두 맞을 때만 그렇다고 본다."""
    try:
        now = robot.status("monitor/io/digital")
        want = dict(zip(gripper._dos, gripper._wait))
        return now["input"][0] == 1 and all(int(now["output"][n]) == v for n, v in want.items())
    except Exception:  # noqa: BLE001  모르면 다시 벌린다
        return False


def _drive(mods: tuple[ModuleType, ModuleType], p: dict, real: bool, run: _Run, stay: bool = False, gripped=None) -> None:
    """gripper pick_place.py와 같은 순서: 접속, 그리퍼 접속, 홈 확인, 그리퍼 열기, 경유점 6개, 홈 복귀. Enter 확인은 화면에서 이미 받았다."""
    move_path, gripper_io = mods
    robot_io, path, limits = move_path.robot_io, p["path"], p["limits"]
    robot = gripper = None
    try:
        _lap("동작 시작", reset=True)
        robot = _take() if real else None  # 앞 회나 미리 해 둔 브리지 연결을 그대로 쓴다(새로 접속하면 1~13 s)
        if robot is None:
            robot = robot_io.connect(real, limits)
        _lap("로봇 연결")
        run.where = "그리퍼 연결"
        gripper = connect_gripper(real, limits, robot, p["root"], p["cls"], p["grip"], p["wait"])
        _lap("그리퍼 연결")
        steps = {GRIP_AT: (gripper.grip, True), RELEASE_AT: (gripper.release, False)}
        run.where = "홈 포즈 확인"
        chained = away()
        _require_start(robot_io, robot, limits, real)
        _lap("홈 포즈 확인")
        if real and chained and _is_open(robot, gripper):  # 앞 물건을 놓으며 벌린 그대로다. 같은 신호를 또 보내느라 1.6초를 쓰지 않는다. 내려가기 전에 check_grip이 한 번 더 본다
            gripper._now, opened = list(gripper._wait), 0.0
            _lap("그리퍼가 이미 벌어져 있음")
        else:
            open_for(gripper, None, p["root"])
            _lap("그리퍼 열기 신호")
            opened = time.monotonic()
        run.started = True
        for n, (name, pose, speed) in enumerate(path, 1):
            run.where = f"경유점 {n}({name})로 가는 중"
            start = time.monotonic()
            free = n >= move_path.PLACE_FROM
            if n == 2 and real:  # 사진을 찍느라 다물었던 그리퍼가 다 벌어진 다음에 내려간다
                time.sleep(max(0.0, gripper_io.JEGK_MOVE_S + TUCK_SPARE_S - (time.monotonic() - opened)))
                bad = check_grip(p["root"], robot, "내려가기 전 벌린 뒤", True, lambda: open_for(gripper, None, p["root"]))
                if bad:
                    raise robot_io.SafetyError(bad)
            if n in steps and speed > SLOW_MM_S:  # 집기와 놓기 직전 SLOW_LAST_MM는 천천히 내려간다
                robot_io.move_to(robot, limits, dataclasses.replace(pose, z_mm=pose.z_mm + SLOW_LAST_MM), speed, xy_free=free)
                speed = SLOW_MM_S
            robot_io.move_to(robot, limits, pose, speed, xy_free=free)
            run.legs.append(time.monotonic() - start)
            _lap(f"경유점 {n}({name}) 이동")
            if n in steps:
                switch, after = steps[n]
                if n == RELEASE_AT:  # 여기서부터 자리에 물체가 있다. 여는 도중이나 돌아오다 멈춰도 그 자리에 또 놓지 않게 먼저 적는다
                    _write_used(p["root"], [*read_used(p["root"]), p["slot"]["key"]])
                shut = real and not after and p["settings"].get("OPEN_GO") and (grip_signals(robot) or [1])[0] == 0  # 놓기 전에 「대기 완료」가 꺼져 있어야, 켜졌을 때 지금 벌어진 것이라고 믿는다
                switch()
                _lap(f"그리퍼 {'닫기' if after else '열기'} 신호")
                run.do_on = after
                run.on_n, run.off_n = (n, run.off_n) if after else (run.on_n, n)
                if not shut:  # 벌어졌다는 신호를 보고 바로 가는 설정이면 정해진 시간을 기다리지 않고 아래 check_grip에서 신호를 기다린다
                    time.sleep(gripper_io.GRIP_WAIT_S)
                run.wait_ok = gripper.settled(gripper_io.GRIP_WAIT_S) and run.wait_ok
                if real:
                    bad = check_grip(p["root"], robot, "닫은 뒤" if after else "놓은 뒤", not after, gripper.release)
                    if bad:
                        raise robot_io.SafetyError(bad)
                _lap(f"그리퍼 기다림 GRIP_WAIT_S={gripper_io.GRIP_WAIT_S}")
                if after and gripped:
                    gripped(path[-1][1])
        _lap("경유점 끝")
        if stay:  # 같은 사진에 옮길 물건이 더 있다. 홈으로 가지 않고 놓은 자리 위에서 기다린다
            _AWAY["pose"] = path[-1][1]
        else:
            run.where, began = "홈 포즈로 돌아오는 중", time.monotonic()
            if real:
                _tuck(gripper, p["root"])
            robot_io.move_home(robot, limits, xy_free=True)  # 6번(놓을 곳 위)은 작업 범위 X, Y 밖일 수 있다
            _lap("홈 복귀")
            run.home_s = time.monotonic() - began
        run.done = True
        if real:
            _ROBOT["r"], robot = robot, None  # 잘 끝나면 연결을 닫지 않고 다음 회에 쓴다
    except (robot_io.SafetyError, SystemExit) as e:
        run.error = _stop_message(run, str(e))
    finally:
        if gripper is not None:
            gripper.disconnect()
        if robot is not None:
            robot.close()


GRIP_DI = ("대기 완료", "파지 완료", "오류")  # 그리퍼가 DI 0~2로 보내는 신호. 선 이름 IN-1~3과 그리퍼 앞면 불의 순서로 짝지었다. 실제 로봇에서 12/30 14:06 못 놓았을 때 DI 2가, 14:18~14:19 제대로 벌어졌을 때 DI 0이 켜졌다. DI 1은 14:31 타이어를 잡았을 때 켜졌고, 테이프를 잡았을 때는 세 번 모두 꺼져 있었다. 그래서 DI 1이 꺼졌다고 못 잡은 것으로 보지 않는다


def grip_signals(robot) -> list[int] | None:
    """그리퍼가 지금 보내는 신호 세 개(GRIP_DI 순서). 로봇 상태 포트에서 받기만 하므로 펜던트 스크립트를 고치지 않아도 된다. 못 읽으면 None."""
    try:
        return [int(v) for v in robot.status("monitor/io/digital")["input"][:3]]
    except Exception:  # noqa: BLE001  상태 포트가 없거나 연습 로봇이면 모른다
        return None


GRIP_DONE_S = 2.0  # 닫은 뒤 「파지 완료」가 안 오면 이만큼 더 기다린다(s). JRT 속도 30%면 GRIP_WAIT_S 안에 다 못 닫힐 수 있다. 끝까지 안 와도 멈추지는 않는다
OPEN_DONE_S = 2.0  # 벌린 뒤 「대기 완료」가 안 오면 이만큼 더 기다린다(s)


def check_grip(root: Path | None, robot, when: str, opened: bool = False, again=None) -> str:
    """여닫은 뒤 그리퍼 신호를 status_log.jsonl에 적고, 오류거나 벌린 뒤(opened) 「대기 완료」가 안 오면 이유를 돌려준다.

    벌렸는데 「대기 완료」가 안 오면 벌리는 신호를 한 번 더 보낸다(again). JRT 설명서는 오류가 나면 대기 위치로 먼저 가라고 한다.
    끝까지 벌려 둔 그리퍼에 대기 신호를 보내자 오류가 왔다(12/30 15:36)."""
    def read(want: int | None, most_s: float) -> list[int] | None:
        began = time.monotonic()
        got = grip_signals(robot)
        while want is not None and got and not got[want] and (opened or not got[2]) and time.monotonic() - began < most_s:  # 벌릴 때는 앞에서 켜진 오류가 다 벌어진 뒤에 꺼질 수 있어 끝까지 기다린다
            time.sleep(0.1)
            got = grip_signals(robot)
        with contextlib.suppress(Exception):
            now = {"time": datetime.now().strftime("%m-%d %H:%M:%S"), "when": when, "DI": got, "DO": robot.status("monitor/io/digital")["output"][:4], "더 기다린 초": round(time.monotonic() - began, 1)}
            with (_dirs(root)[4] / "status_log.jsonl").open("a", encoding="utf-8") as f:
                f.write(json.dumps(now, ensure_ascii=False) + "\n")
        return got

    got = read(0 if opened else 1 if when == "닫은 뒤" else None, OPEN_DONE_S if opened else GRIP_DONE_S)
    if opened and again and got and not got[0]:
        again()
        when += ", 한 번 더 보냄"
        got = read(0, OPEN_DONE_S)
    if when == "닫은 뒤":  # 제대로 물었어도 JRT에 저장한 위치까지 눌리면 「잡기 실패」가 온다(12/30 15:48 타이어). 못 집었으면 놓은 뒤 사진에서 가려 한 번 더 집으므로 여기서 멈추지 않는다
        if got and got[2]:
            print("그리퍼가 「잡기 실패」 신호를 보냈지만 계속합니다. 잘 물었는데도 이러면 JRT 파지위치 값을 더 작게 저장하세요.", flush=True)
        return ""
    if got and got[2] and not got[0]:
        return f"그리퍼가 오류를 보냈습니다({when}). 제대로 여닫히지 않았습니다."
    if opened and got and not got[0]:
        return f"그리퍼가 벌어졌다는 신호를 보내지 않았습니다({when})."
    return ""


def _stop_message(run: _Run, why: str) -> str:
    """gripper pick_place.py와 같은 멈춤 문구. 첫 이동 전이면 그리퍼를 안 바꿨고, 이동 중이면 그리퍼를 그대로 둔다."""
    if not run.started:
        again = "위 안내대로 한 뒤 촬영부터 다시 실행합니다" if run.where == "홈 포즈 확인" else "원인을 해결한 뒤 다시 실행합니다"
        return f"안전 검사: {why}\n{run.where}에서 멈췄습니다. 첫 이동 전이라 DO는 바뀌지 않았습니다. {again}."
    state = "DO가 켜진 채" if run.do_on else "DO가 꺼진 채"
    # 켜진 채면 물체를 잡고 있다. 그대로 다시 실행하면 시작할 때 촬영 대기 자세에서 그리퍼를 열어 물체가 떨어진다
    todo = "끝단을 놓을 곳이나 작업대 위 낮은 곳으로 옮기고, I/O 화면에서 그리퍼 DO 네 개를 모두 끈 다음 열기 DO를 켜서 그리퍼를 엽니다(닫기 DO만 끄는 것으로는 열리지 않습니다). 물체를 치우고 끝단을 SAFE_Z_MM 높이로 올린 뒤" if run.do_on else "끝단을 SAFE_Z_MM 높이로 올린 뒤"
    return (
        f"안전 검사: {why}\n담당자가 펜던트로 {todo} 처음부터 다시 실행합니다.\n"
        f"{run.where}에 {state} 멈췄습니다. 다음 동작으로 가지 않고 DO도 바꾸지 않습니다."
    )


def _write_log(p: dict, real: bool, run: _Run) -> None:
    """실행마다 app_log.csv에 한 줄. 첫 이동 전에 멈춘 실행은 남기지 않는다(gripper과 같다)."""
    path = _dirs(p["root"])[4] / "app_log.csv"
    target, raw, spot = p["target"], p["raw"], p["spot"]
    row = {
        "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "mode": "real" if real else "practice", "class": p["cls"],
        "slot": p["slot"]["name"], "object_x_mm": round(target["x_mm"], 3), "object_y_mm": round(target["y_mm"], 3),
        "raw_x_mm": raw["x_mm"], "raw_y_mm": raw["y_mm"], "offset_dx_mm": round(target["x_mm"] - raw["x_mm"], 3),
        "offset_dy_mm": round(target["y_mm"] - raw["y_mm"], 3), "grip_z_mm": p["path"][GRIP_AT - 1][1].z_mm,
        "place_x_mm": spot["x_mm"], "place_y_mm": spot["y_mm"], "expected_total_s": p["expected_s"],
        "actual_total_s": round(sum(run.legs[1:]), 1) if real else "", "do_on_waypoint": run.on_n, "do_off_waypoint": run.off_n,
        "completed": str(run.done).lower(), "result": "완주" if run.done else f"중단: {run.where}", "wait_ok": str(run.wait_ok).lower(),
        "overrides": ";".join(f"{k}={v}" for k, v in p["overrides"].items()),
    }
    new = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, LOG_HEADER)
        if new:
            writer.writeheader()
        writer.writerow(row)


def _inputs_changed(move_path: ModuleType, p: dict) -> str:
    """plan이 읽은 base_target.json, offset.json이 없어졌거나 값이 바뀌었으면 그 이유, 그대로면 빈 문자열.

    plan 뒤에 calibration save_home.py real을 실행하면 두 파일을 지운다. 그 전에 만든 경로로 실제 로봇이 움직이지 않게 execute가 다시 읽는다.
    """
    _, d6, _, _, _ = _dirs(p["root"])
    try:
        if move_path.robot_io.load_limits(d6 / "robot.json") != p["limits"]:
            return "경로를 만든 뒤 calibration/robot.json의 로봇 설정이 바뀌었습니다. 경로를 다시 만드세요."
        if read_settings(p["root"]) != p["settings"]:
            return "경로를 만든 뒤 pick_settings.json이 바뀌었습니다. 경로를 다시 만드세요."
        same = move_path.read_json(d6 / "base_target.json", "calibration to_base.py를 먼저 실행하세요.") == p["raw"] and (p["nooffset"] or _read_offset(move_path, d6, True) == p["offset"])
    except SystemExit as e:
        return str(e)
    return "" if same else STALE

def execute(token: str, real: bool, root: Path | None = None, stay: bool = False, gripped=None) -> dict:
    """마지막 plan의 확인 번호와 같고 아직 안 쓴 번호일 때만 로봇을 움직인다. 아니면 로봇 함수를 하나도 부르지 않는다.

    gripped가 있으면 물건을 집은 뒤, 놓고 나서 서 있을 자세를 넣어 한 번 부른다.
    번호는 이 호출에서 바로 버린다(실패해도 다시 plan해야 한다). 5번에서 그리퍼를 열 때 그 자리에 물체를 놓았다고 적는다(뒤에 멈춰도 남는다).
    """
    p = _latest
    if not p or p["used"] or not token or token != p["token"] or p["real"] != real:
        return {"ok": False, "reason": MISMATCH, "completed": False, "slot": None}
    p["used"] = True
    if root is None:
        root = p["root"]
    p = {**p, "root": root}
    try:
        mods = (_load_move_path(root), _load_gripper_io(root))
    except SystemExit as e:
        return {"ok": False, "reason": str(e), "completed": False, "slot": p["slot"]}
    changed = _inputs_changed(mods[0], p) if real else ""
    if changed:
        return {"ok": False, "reason": f"{changed} 로봇은 움직이지 않았습니다.", "completed": False, "slot": p["slot"]}
    run = _Run()
    _drive(mods, p, real, run, stay, gripped)
    if run.started:
        _write_log(p, real, run)
    obj = {"name": p["cls"], "x_mm": p["target"]["x_mm"], "y_mm": p["target"]["y_mm"]}  # 로봇이 가려던 물체 자리(오프셋을 더한 값)
    return {"ok": run.done, "reason": run.error or "", "completed": run.done, "slot": p["slot"], "legs_s": [round(s, 2) for s in run.legs], "home_s": round(run.home_s, 1), "object": obj}


def erase_object(color: np.ndarray, depth: np.ndarray, floor_depth, mask: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """연습 장면에서 mask 영역을 바닥으로 지운다. depth는 floor_depth(장면과 같은 크기 배열이나 숫자 하나)로, color는 mask 밖 색의 중앙값으로 채운다.

    입력은 바꾸지 않고 새 배열을 돌려준다. 가정: mask 밖 대부분이 바닥이다(다른 물체가 많으면 중앙값이 어긋난다).
    """
    inside = np.asarray(mask).astype(bool)
    if inside.all():
        raise ValueError("마스크가 화면 전체라 바닥 색을 알 수 없습니다.")
    new_color = color.copy()
    new_color[inside] = np.median(color[~inside], axis=0).astype(color.dtype)
    return new_color, np.where(inside, floor_depth, depth).astype(depth.dtype)


# ---- src/settings.json의 「pick_engine」 값으로 덮어쓴다. 파일이 없으면 이 파일 값 그대로 ----
def _apply_settings() -> None:
    import json as _json
    from pathlib import Path as _Path
    p = _Path(__file__).resolve().parent.parent / "settings.json"
    try:
        cfg = _json.loads(p.read_text(encoding="utf-8")).get("pick_engine", {})
    except (OSError, ValueError):
        return
    for k, v in cfg.items():
        if k in globals():
            globals()[k] = tuple(v) if isinstance(globals()[k], tuple) and isinstance(v, list) else v


_apply_settings()
