"""calibration~gripper 공용 — 로봇 이동 앞의 안전 검사와 로봇 연결. motion, gripper도 이 파일을 그대로 쓴다.

직선 이동은 move_to()에서 1~4번을 먼저 검사한다. 이동 중에는 비상정지와 도착 제한 시간을 확인한다.
  1. 비상정지가 풀려 있는가 (이동 중에도 계속 본다)
  2. 목표 Z가 최저 허용 높이(z_min_mm) 이상인가
  3. 목표 X, Y, Z가 작업 범위(workspace_mm) 안인가
  4. 속도가 0보다 크고 상한(speed_max_mm_s) 이하인가
  5. 제한 시간(timeout_s) 안에 도착하는가. 넘으면 정지를 요청하고 SafetyError로 대기를 끝낸다
     (실제 로봇은 이동 중에 정지 명령을 받지 못한다. 이동 중 정지는 펜던트 비상정지로 한다)
안전값은 robot.json에서 읽는다. 값이 하나라도 비어 있으면 움직이지 않는다.
홈 포즈: 카메라는 로봇 손목에 달려 있다. 사진은 로봇이 늘 같은 자세(홈 포즈)에 있을 때 찍는다(고정 카메라를 설치한 뒤에는 팔이 화면에 들어오지 않게 비켜 선 자세). 관절값과 끝단 자세를
robot.json의 home_joints_deg, home_tool_pose에 둔다(calibration save_home.py가 쓴다). move_home()은 저장한 관절값으로
관절 이동한다. 직선 이동이 아니라서 작업 범위 검사 대신 관절값 비교로 도착을 확인한다.
그리퍼 길이: 펜던트의 TCP(끝단 위치 설정)는 0으로 두어 로봇이 보고·받는 자세는 플랜지 자세다. robot.json의
tool_offset_mm(플랜지 → 손가락 끝, 도구 Z축 방향 mm, 없으면 0)를 move_to()가 더하고 빼므로, 경로와 안전 검사 2·3은 손가락 끝 기준이다.
robot.tool_pose()와 home_tool_pose는 플랜지 자세 그대로다(보정 보드도 플랜지에 단다).
- FakeRobot: 연습 로봇. 이동 명령을 화면에 출력만 하고 바로 도착한 것으로 본다
- RealRobot: 실제 HCR-3A. 실제 로봇 API를 부르는 곳은 이 클래스 하나뿐이다
연습 robot.json(make_sample.py가 만든 것, "practice": true)으로는 RealRobot에 연결하지 않는다.
"""

import json
import math
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

ROBOT_PATH = Path("robot.json")
POLL_S = 0.05  # 도착·비상정지를 확인하는 간격
BRIDGE_PORT = 12345  # 펜던트의 브리지 스크립트(RODI)가 이 PC의 이 포트로 접속한다
BRIDGE_WAIT_S = 60.0  # 브리지 스크립트 접속을 기다리는 시간
BRIDGE_REPLY_S = 3.0  # get_state 응답을 기다리는 시간
ACCEL_MM_S2 = 200.0  # moveLinear 최대 가속도 (RODI 기본값 1000 mm/s²보다 낮게)
STATUS_PORT = 8001  # HCR 컨트롤러가 상태를 JSON으로 계속 보내는 포트. 이 파일은 받기만 하고 아무것도 보내지 않는다
STATUS_SEP = b"\x0c"  # 메시지 사이 구분 문자
STATUS_STALE_S = 1.0  # 이 시간 동안 새 상태가 없으면 연결이 끊긴 것으로 본다 (정상일 때 초당 약 11번 온다)
STATUS_WAIT_S = 1.0  # 새 상태가 늦으면 이만큼 더 기다린 뒤 멈춘다 (실제 장비에서 1 s 넘게 비는 일이 가끔 있었다)
HOME_SPEED_DEG_S = 5.0  # 홈 포즈로 가는 관절 속도(°/s). 관절이 60° 돌면 약 13 s
HOME_TOP_DEG_S, HOME_ARM_MM = 10.0, 450.0  # 이동 속도를 올리면 홈으로 가는 속도도 같이 올리되 여기까지만. 팔을 뻗은 거리(mm)로 관절 속도를 바꿔, 끝단이 이동 속도보다 빨라지지 않게 한다
HOME_ACCEL_DEG_S2 = 10.0  # 홈 포즈로 가는 관절 가속도(°/s²)
HOME_TOL_DEG = 3.0  # 관절 6개가 모두 저장한 홈 관절값과 이 안이면 홈 포즈로 본다
JOINT_NAMES = ("base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3")
# 아래 값일 때만 움직여도 된다고 본다. 서보 OFF·대기 상태에서 본 값이다. 그 밖의 값은 모두 멈춤으로 본다
SAFE_OPERATION = {
    "emergencyButtonStatus": "EMER_BUTTON_RELEASED",
    "emergencySWStatus": "EMER_BUTTON_RELEASED",
    "isCollision": False,
    "safeguardEvent": "RESUME",
    "malfunctionEvent": "NORMAL",
}


APP_STOP_FILE = Path(__file__).resolve().parent.parent / "app" / "STOP_REQUEST"  # 앱 「정지」 버튼이 만드는 파일


def _check_app_stop() -> None:
    """앱에서 「정지」를 눌렀으면 다음 이동을 보내지 않는다. 브리지는 이동 중 명령을 못 들으니 지금 이동은 끝까지 간다."""
    if APP_STOP_FILE.exists():
        APP_STOP_FILE.unlink(missing_ok=True)  # 한 번 막으면 지운다(다음 명령·홈 보내기는 된다)
        raise SafetyError("앱에서 「정지」를 눌러 다음 이동을 보내지 않았습니다. 로봇은 지금 자리에 있습니다.")


class SafetyError(Exception):
    """안전 검사에 걸려 움직이지 않았거나, 이동 중 멈췄다."""


@dataclass(frozen=True)
class Limits:
    practice: bool
    ip: str | None
    z_min_mm: float
    workspace_mm: tuple[tuple[float, float], tuple[float, float], tuple[float, float]]  # X, Y, Z (최소, 최대)
    speed_max_mm_s: float
    timeout_s: float
    tool_rotation_deg: tuple[float, float, float]  # 끝단이 아래를 보는 자세. 뜻은 RealRobot이 정한다
    home_joints_deg: tuple[float, ...] | None = None  # 홈 포즈 관절값 6개(°). 아직 저장 전이면 None
    home_pose: "Pose | None" = None  # 홈 포즈의 플랜지 위치·자세(펜던트 TCP 0). 아직 저장 전이면 None
    tool_offset_mm: float = 0.0  # 플랜지 → 손가락 끝 거리(도구 Z축 방향). 그리퍼가 없으면 0


@dataclass(frozen=True)
class Pose:
    x_mm: float
    y_mm: float
    z_mm: float
    rotation_deg: tuple[float, float, float]


class Robot(Protocol):
    def estop_released(self) -> bool: ...
    def tool_pose(self) -> Pose: ...
    def joints_deg(self) -> tuple[float, ...]: ...
    def start_move(self, pose: Pose, speed_mm_s: float) -> None: ...
    def start_joint_move(self, joints_deg: tuple[float, ...], speed_deg_s: float) -> None: ...
    def arrived(self) -> bool: ...
    def set_do(self, pin: int, value: int) -> None: ...
    def stop(self) -> None: ...
    def close(self) -> None: ...


# 연습 로봇이 처음 서 있는 자세
PRACTICE_HOME_POSE = Pose(450.0, 60.0, 285.0, (180.0, 0.0, 0.0))
PRACTICE_HOME_JOINTS = (0.0, -90.0, 90.0, -90.0, -90.0, 0.0)


def _number(data: dict, key: str) -> float:
    value = data.get(key)
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise SystemExit(f"robot.json의 {key}가 비어 있거나 숫자가 아닙니다. 값을 추측해 넣지 말고 src/calibration 폴더에서 python save_home.py real을 다시 실행하세요(연습이면 python make_sample.py).")
    return float(value)


def load_limits(path: Path = ROBOT_PATH) -> Limits:
    """robot.json을 읽는다. 없거나 값이 비어 있으면 멈춘다."""
    if not path.exists():
        raise SystemExit("robot.json이 없습니다. 연습이면 make_sample.py를 실행하고, 실제 로봇이면 담당자의 파일을 받으세요.")
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        raise SystemExit(f"{path.as_posix()}이 깨져 있습니다. 파일을 지운 뒤 연습이면 python make_sample.py를 다시 실행하고, 실제 장비면 python save_home.py real을 다시 실행하세요.") from None
    box = data.get("workspace_mm") or {}
    workspace = []
    for axis in ("x", "y", "z"):
        pair = box.get(axis)
        if not (isinstance(pair, list) and len(pair) == 2 and all(isinstance(a, (int, float)) for a in pair)):
            raise SystemExit(f"robot.json의 workspace_mm.{axis}가 비어 있습니다. 값을 추측해 넣지 말고 src/calibration 폴더에서 python save_home.py real을 다시 실행하세요(연습이면 python make_sample.py).")
        if pair[0] >= pair[1]:
            raise SystemExit(f"robot.json의 workspace_mm.{axis}는 [최소, 최대] 순서여야 합니다: {pair}")
        workspace.append((float(pair[0]), float(pair[1])))
    rotation = data.get("tool_rotation_deg")
    if not (isinstance(rotation, list) and len(rotation) == 3 and all(isinstance(a, (int, float)) for a in rotation)):
        raise SystemExit("robot.json의 tool_rotation_deg가 비어 있습니다. 값을 추측해 넣지 말고 src/calibration 폴더에서 python save_home.py real을 다시 실행하세요(연습이면 python make_sample.py).")
    home_joints, home_pose = _read_home(data)
    offset = data.get("tool_offset_mm", 0.0)
    if not (isinstance(offset, (int, float)) and not isinstance(offset, bool) and offset >= 0):
        raise SystemExit("robot.json의 tool_offset_mm(플랜지에서 손가락 끝까지 mm)는 0 이상의 숫자여야 합니다. 연습 파일은 0, 실제 장비 파일은 robot_template.json의 값입니다.")
    limits = Limits(
        practice=data.get("practice") is True,
        ip=data.get("ip"),
        z_min_mm=_number(data, "z_min_mm"),
        workspace_mm=(workspace[0], workspace[1], workspace[2]),
        speed_max_mm_s=_number(data, "speed_max_mm_s"),
        timeout_s=_number(data, "timeout_s"),
        tool_rotation_deg=(float(rotation[0]), float(rotation[1]), float(rotation[2])),
        home_joints_deg=home_joints,
        home_pose=home_pose,
        tool_offset_mm=float(offset),
    )
    if limits.speed_max_mm_s <= 0 or limits.timeout_s <= 0:
        raise SystemExit("robot.json의 speed_max_mm_s와 timeout_s는 0보다 커야 합니다.")
    return limits


def _numbers(value, count: int) -> bool:
    return isinstance(value, list) and len(value) == count and all(isinstance(a, (int, float)) and not isinstance(a, bool) for a in value)


def _read_home(data: dict) -> tuple[tuple[float, ...] | None, Pose | None]:
    """home_joints_deg(6개)와 home_tool_pose(x, y, z, rx, ry, rz)를 읽는다. 둘 다 비어 있으면 (None, None)."""
    joints, tool = data.get("home_joints_deg"), data.get("home_tool_pose")
    if joints is None and tool is None:
        return None, None
    if not (_numbers(joints, 6) and _numbers(tool, 6)):
        raise SystemExit("robot.json의 home_joints_deg(숫자 6개)와 home_tool_pose(x, y, z, rx, ry, rz)는 함께 채우거나 함께 비워야 합니다. calibration save_home.py로 다시 저장하세요.")
    return tuple(float(a) for a in joints), Pose(float(tool[0]), float(tool[1]), float(tool[2]), (float(tool[3]), float(tool[4]), float(tool[5])))


def _tool_axis(pose: Pose) -> tuple[float, float, float]:
    """도구 Z축(플랜지 → 손가락 끝 방향)의 베이스 성분. 자세는 R = Rz @ Ry @ Rx (calibration save_home.py pose_matrix와 같다)의 셋째 열."""
    rx, ry, rz = (math.radians(a) for a in pose.rotation_deg)
    return (
        math.cos(rz) * math.sin(ry) * math.cos(rx) + math.sin(rz) * math.sin(rx),
        math.sin(rz) * math.sin(ry) * math.cos(rx) - math.cos(rz) * math.sin(rx),
        math.cos(ry) * math.cos(rx),
    )


def _along_tool(pose: Pose, mm: float) -> Pose:
    ax, ay, az = _tool_axis(pose)
    return Pose(pose.x_mm + mm * ax, pose.y_mm + mm * ay, pose.z_mm + mm * az, pose.rotation_deg)


def to_flange(limits: Limits, tip: Pose) -> Pose:
    """손가락 끝 자세 → 로봇에 보낼 플랜지 자세. 손가락 끝은 플랜지 중심축 위에 있다고 본다(옆으로 치우친 그리퍼는 따로 잰다)."""
    return _along_tool(tip, -limits.tool_offset_mm)


def to_tip(limits: Limits, flange: Pose) -> Pose:
    """로봇이 보고한 플랜지 자세 → 손가락 끝 자세."""
    return _along_tool(flange, limits.tool_offset_mm)


def check_pose(limits: Limits, pose: Pose, speed_mm_s: float, xy_free: bool = False) -> None:
    """검사 2~4. pose는 손가락 끝 자세. 걸리면 SafetyError. 숫자가 아닌 값(nan)도 작업 범위 검사에서 걸린다.

    xy_free면 X, Y가 작업 범위 밖이어도 통과한다(놓을 곳 쪽 경유점, 제자리에서 곧게 올리기). 최저 허용 높이와 Z 범위는 그대로 본다."""
    if pose.z_mm < limits.z_min_mm:
        raise SafetyError(f"Z {pose.z_mm:.1f} mm가 최저 허용 높이 {limits.z_min_mm:.0f} mm보다 낮습니다.")
    for axis, value, (low, high) in zip("XYZ", (pose.x_mm, pose.y_mm, pose.z_mm), limits.workspace_mm):
        free = xy_free and axis != "Z" and math.isfinite(value)
        if not (free or low <= value <= high):
            raise SafetyError(f"{axis} {value:.1f} mm가 작업 범위 {low:.0f}~{high:.0f} mm 밖입니다.")
    if not 0 < speed_mm_s <= limits.speed_max_mm_s:
        raise SafetyError(f"속도 {round(speed_mm_s, 3):g} mm/s가 0보다 크고 상한 {round(limits.speed_max_mm_s, 3):g} mm/s 이하여야 합니다.")


def move_to(robot: Robot, limits: Limits, pose: Pose, speed_mm_s: float, xy_free: bool = False) -> None:
    """안전 검사 5가지를 통과하면 손가락 끝이 pose에 오도록 직선 이동하고 도착을 기다린다. 로봇에는 플랜지 자세를 보낸다."""
    if not robot.estop_released():
        raise SafetyError("비상정지가 눌려 있습니다. 주변을 확인하고 해제한 뒤 다시 실행하세요.")
    _check_app_stop()
    check_pose(limits, pose, speed_mm_s, xy_free)
    robot.start_move(to_flange(limits, pose), speed_mm_s)
    _wait_arrived(robot, limits)


def _wait_arrived(robot: Robot, limits: Limits) -> None:
    deadline = time.monotonic() + limits.timeout_s
    while not robot.arrived():
        if not robot.estop_released():
            raise SafetyError("이동 중 비상정지가 눌렸습니다.")
        if time.monotonic() > deadline:
            robot.stop()
            raise SafetyError(f"{limits.timeout_s:.0f} s 내 도착 미확인. 정지를 요청했지만 정지 여부는 확인하지 못했습니다. 위험하면 즉시 펜던트 비상정지를 누르세요.")
        time.sleep(POLL_S)


def move_joints(robot: Robot, limits: Limits, joints_deg: tuple[float, ...], speed_deg_s: float) -> None:
    """관절 이동으로 joints_deg(°)까지 가고 도착을 기다린다. 직선이 아니라서 작업 범위 검사를 하지 않는다.

    부르는 쪽이 가까운 자리(이미 지나온 자리)로 돌아갈 때만 쓴다. 도착한 관절값이 HOME_TOL_DEG보다 다르면 SafetyError."""
    if not robot.estop_released():
        raise SafetyError("비상정지가 눌려 있습니다. 주변을 확인하고 해제한 뒤 다시 실행하세요.")
    _check_app_stop()
    if not 0 < speed_deg_s <= HOME_SPEED_DEG_S:
        raise SafetyError(f"관절 속도 {round(speed_deg_s, 3):g} °/s가 0보다 크고 상한 {HOME_SPEED_DEG_S:g} °/s 이하여야 합니다.")
    robot.start_joint_move(tuple(joints_deg), speed_deg_s)
    _wait_arrived(robot, limits)
    diff = max(abs(a - b) for a, b in zip(robot.joints_deg(), joints_deg))
    if diff > HOME_TOL_DEG:
        raise SafetyError(f"관절 이동이 끝났지만 관절값이 목표와 {diff:.2f}° 다릅니다(허용 {HOME_TOL_DEG}°).")


def at_home(robot: Robot, limits: Limits) -> bool:
    """관절 6개가 모두 저장한 홈 관절값과 HOME_TOL_DEG 안이면 True. 홈 포즈를 저장하지 않았으면 SafetyError."""
    if limits.home_joints_deg is None:
        raise SafetyError("robot.json에 홈 포즈가 없습니다. calibration 폴더에서 python save_home.py(실제 장비면 real)로 먼저 저장하세요.")
    return all(abs(a - b) <= HOME_TOL_DEG for a, b in zip(robot.joints_deg(), limits.home_joints_deg))


def home_speed(speed_mm_s: float) -> float:
    """이동 속도(mm/s)에 맞춘 홈 복귀 관절 속도(°/s). 5~10."""
    return min(HOME_TOP_DEG_S, max(HOME_SPEED_DEG_S, math.degrees(speed_mm_s / HOME_ARM_MM)))


def move_home(robot: Robot, limits: Limits, xy_free: bool = False) -> None:
    """작업 범위 맨 위까지 곧게 올린 뒤 저장한 홈 관절값으로 관절 이동한다. 이미 홈 포즈면 움직이지 않는다.

    관절 이동은 직선이 아니라 작업 범위 검사를 하지 않는다. 작업대 가까이에서 관절 이동하면 끝단·카메라가 물체 쪽으로 쓸릴 수 있어,
    먼저 지금 X, Y 그대로 작업 범위 Z 최대까지 직선으로 올린다(속도는 speed_max_mm_s).
    지금 Z가 최저 허용 높이보다 낮거나 X, Y가 작업 범위 밖이면 출발하지 않는다(X, Y는 이미 Z 최대 이상이라 올리지 않을 때도 검사한다).
    이동 중 멈춘 뒤라면 담당자가 펜던트로 끝단을 작업 범위 안에서 먼저 올린다.
    xy_free는 경로의 6번(놓을 곳 위)에 막 도착한 뒤 돌아올 때만 True로 준다. 놓을 곳은 작업 범위 X, Y 밖일 수 있고, 그 자리는 방금 경로 검사를 통과해 온 자리다."""
    if at_home(robot, limits):
        return
    if not robot.estop_released():
        raise SafetyError("비상정지가 눌려 있습니다. 주변을 확인하고 해제한 뒤 다시 실행하세요.")
    _check_app_stop()
    now = to_tip(limits, robot.tool_pose())
    if now.z_mm < limits.z_min_mm:
        raise SafetyError(f"끝단 Z {now.z_mm:.1f} mm가 최저 허용 높이 {limits.z_min_mm:.0f} mm보다 낮아 홈으로 가지 않습니다. 담당자가 펜던트로 끝단을 올리세요.")
    z_top = limits.workspace_mm[2][1]
    lift = Pose(now.x_mm, now.y_mm, z_top, now.rotation_deg)
    try:
        check_pose(limits, lift, limits.speed_max_mm_s, xy_free)  # 이미 Z 최대 이상이라 올리지 않을 때도 X, Y는 검사한다
        if now.z_mm < z_top:
            move_to(robot, limits, lift, limits.speed_max_mm_s, xy_free=xy_free)
    except SafetyError as e:
        raise SafetyError(f"홈으로 가기 전에 끝단을 곧게 올리지 못했습니다: {e} 담당자가 펜던트로 끝단을 작업 범위 안에서 위로 올리세요.") from e
    robot.start_joint_move(limits.home_joints_deg, home_speed(limits.speed_max_mm_s))
    _wait_arrived(robot, limits)
    if not at_home(robot, limits):
        diff = max(abs(a - b) for a, b in zip(robot.joints_deg(), limits.home_joints_deg))
        raise SafetyError(f"홈 포즈로 갔지만 관절값이 저장한 값과 {diff:.2f}° 다릅니다(허용 {HOME_TOL_DEG}°).")


def require_home(robot: Robot, limits: Limits) -> None:
    """사진은 로봇이 홈 포즈에 있을 때 찍는다. 로봇이 홈 포즈가 아니면 홈으로 돌려놓고 멈춘다(그 사이 찍은 사진은 다른 카메라 위치에서 찍혔거나 팔이 찍혔을 수 있다)."""
    if at_home(robot, limits):
        return
    move_home(robot, limits)
    raise SafetyError("로봇이 홈 포즈가 아니었습니다. 홈 포즈로 돌려놓았으니 vision 촬영부터 다시 하세요. 홈 포즈가 아닐 때 찍은 사진은 쓰지 못합니다.")


class FakeRobot:
    """연습 로봇. 로봇 없이 끝까지 돌려 보는 용도다. 아무것도 움직이지 않는다.

    처음에는 홈 포즈(robot.json에 없으면 PRACTICE_HOME_POSE)에 서 있다. 직선 이동하면 관절값을 모르는 상태(nan)가 되고,
    홈으로 관절 이동하면 다시 홈 포즈가 된다."""

    def __init__(self, limits: Limits | None = None) -> None:
        home_joints = limits.home_joints_deg if limits and limits.home_joints_deg else PRACTICE_HOME_JOINTS
        self._home_pose = limits.home_pose if limits and limits.home_pose else PRACTICE_HOME_POSE
        self._home_joints = home_joints
        self._joints = home_joints
        self._pose = self._home_pose

    def estop_released(self) -> bool:
        return True

    def sees_safety(self) -> bool:
        """비상정지·충돌 상태를 이 PC에서 읽을 수 있으면 True(상태 포트가 열린 로봇)."""
        return self._sock is not None

    def tool_pose(self) -> Pose:
        return self._pose

    def joints_deg(self) -> tuple[float, ...]:
        return self._joints

    def start_move(self, pose: Pose, speed_mm_s: float) -> None:
        r = ", ".join(f"{a:.0f}" for a in pose.rotation_deg)
        print(f"연습 로봇: 직선 이동 X {pose.x_mm:.1f}  Y {pose.y_mm:.1f}  Z {pose.z_mm:.1f} mm  자세 ({r})°  속도 {speed_mm_s:.0f} mm/s")
        self._pose, self._joints = pose, (float("nan"),) * 6

    def start_joint_move(self, joints_deg: tuple[float, ...], speed_deg_s: float) -> None:
        print(f"연습 로봇: 홈 포즈로 관절 이동 ({', '.join(f'{a:.1f}' for a in joints_deg)})°  속도 {speed_deg_s:.0f} °/s")
        self._joints = tuple(joints_deg)
        if self._joints == tuple(self._home_joints):
            self._pose = self._home_pose

    def arrived(self) -> bool:
        return True

    def set_do(self, pin: int, value: int) -> None:
        print(f"연습 로봇: DO {pin} {'켬' if value else '끔'}")

    def stop(self) -> None:
        print("연습 로봇: 정지")

    def close(self) -> None:
        pass


class RealRobot:
    """실제 HCR-3A. 실제 로봇 API를 부르는 곳은 이 클래스뿐이다. 좌표 단위는 mm, 각도는 °다.

    상태 읽기(비상정지·충돌·현재 위치)는 컨트롤러 STATUS_PORT에서 받기만 한다.
    STATUS_PORT가 닫혀 있는 로봇은 현재 위치와 관절값을 브리지 스크립트(get_state)에서 읽는다. 이때는 비상정지·충돌 상태를
    이 PC에서 미리 볼 수 없다. 움직이기 전에 펜던트 화면으로 확인한다.
    이동 명령은 펜던트에서 실행 중인 브리지 스크립트(담당자 저장소 robot/hcr_bridge.script)로 보낸다.
    이 PC가 BRIDGE_PORT에서 기다리고, 스크립트가 접속해 JSON 한 줄씩 주고받는다.
    이 컨트롤러의 moveLinear는 끝날 때까지 돌아오지 않는다(opts.async_mode는 「this option is not
    supported」로 거부됨). 그래서 브리지는 이동 중 다음 명령을 읽지 못하고, stop()도 이동 중에는 듣지 않는다.
    이동 중 정지는 펜던트 비상정지로 한다.
    """

    def __init__(self, ip: str, bridge: bool = True) -> None:
        """bridge가 False면 상태만 읽는다. 이동·DO 명령은 보낼 수 없다. 상태 포트가 열린 로봇은 펜던트 스크립트 없이 읽고, 닫힌 로봇은 브리지 스크립트에서 읽는다."""
        self._sock = None
        try:
            self._sock = socket.create_connection((ip, STATUS_PORT), timeout=3)
        except ConnectionRefusedError:
            print(f"로봇({ip})의 상태 포트({STATUS_PORT})가 닫혀 있어 현재 위치를 브리지 스크립트에서 읽습니다. 비상정지·충돌 상태는 이 PC에서 미리 볼 수 없으니 펜던트 화면으로 확인하세요.")
        except OSError as e:
            raise SafetyError(_connect_failure(ip, e)) from None
        if self._sock is not None:
            self._sock.settimeout(STATUS_STALE_S)
        self._latest = {}  # 주제 이름 -> (받은 시각, data)
        self._lock = threading.Lock()
        self._closed = False
        self._error = ""
        if self._sock is not None:
            self._thread = threading.Thread(target=self._read_loop, daemon=True)
            self._thread.start()
        self._bridge = None
        self._bridge_buffer = b""
        self._next_id = 1
        self._moving_id = None
        self._read_only = not bridge
        if not bridge and self._sock is not None:
            return
        try:
            self._connect_bridge(ip)
        except BaseException:
            self.close()
            raise

    def _connect_bridge(self, ip: str) -> None:
        """브리지 스크립트가 접속할 때까지 기다린다. 로봇 IP가 아닌 곳의 접속은 끊는다."""
        try:
            server = socket.create_server(("0.0.0.0", BRIDGE_PORT))
        except OSError:
            raise SafetyError(f"이 PC의 포트 {BRIDGE_PORT}를 쓸 수 없습니다. 앞서 실행한 python 창(move_above.py 등)이 아직 떠 있으면 닫고 다시 실행하세요.") from None
        deadline = time.monotonic() + BRIDGE_WAIT_S
        print(f"펜던트에서 브리지 스크립트를 실행하세요. 포트 {BRIDGE_PORT}에서 {BRIDGE_WAIT_S:.0f} s 기다립니다.")
        try:
            while self._bridge is None:
                server.settimeout(max(0.1, deadline - time.monotonic()))
                try:
                    conn, (peer, _) = server.accept()
                except TimeoutError:
                    raise SafetyError(f"펜던트의 브리지 스크립트가 {BRIDGE_WAIT_S:.0f} s 안에 접속하지 않았습니다. 담당자가 펜던트에서 robot/hcr_bridge.script를 실행했는지, 스크립트의 PC_IP가 이 PC의 IP인지 확인하세요.") from None
                if peer != ip:
                    print(f"로봇이 아닌 곳({peer})의 접속을 끊었습니다.")
                    conn.close()
                    continue
                self._bridge = conn
        finally:
            server.close()
        # hello는 스크립트를 처음 실행할 때만 온다. 이미 돌던 스크립트가 다시 접속하면 오지 않으므로 get_state로 확인한다.
        request_id = self._bridge_send({"type": "get_state"})
        self._bridge_read(BRIDGE_REPLY_S, lambda m: m.get("type") == "state" and m.get("reply_to") == request_id)
        print("브리지 연결됨")

    def _bridge_send(self, message: dict) -> int:
        message_id = self._next_id
        self._next_id += 1
        self._bridge.sendall((json.dumps({"id": message_id, **message}) + "\n").encode())
        return message_id

    def _bridge_read(self, timeout_s: float, want) -> dict | None:
        """want(message)가 참인 메시지를 timeout_s 안에 받으면 돌려준다. 0이면 소켓을 한 번만 읽고 본다.
        브리지가 error를 보내면 SafetyError. timeout_s > 0인데 못 받으면 SafetyError."""
        deadline = time.monotonic() + timeout_s
        polled = False
        while True:
            while b"\n" in self._bridge_buffer:
                line, self._bridge_buffer = self._bridge_buffer.split(b"\n", 1)
                if not line.strip():
                    continue
                message = json.loads(line)
                if message.get("type") == "error":
                    raise SafetyError(f"브리지가 명령을 거부했습니다: {message.get('message')}")
                if want(message):
                    return message
            left = deadline - time.monotonic()
            if polled and left <= 0:
                if timeout_s > 0:
                    raise SafetyError(f"브리지 응답이 {timeout_s:.0f} s 안에 오지 않았습니다.")
                return None
            polled = True
            self._bridge.settimeout(min(max(left, 0.001), POLL_S))
            try:
                chunk = self._bridge.recv(65536)
            except TimeoutError:
                continue
            if not chunk:
                raise SafetyError("브리지 스크립트가 연결을 끊었습니다.")
            self._bridge_buffer += chunk

    def _read_loop(self) -> None:
        buffer = b""
        while not self._closed:
            try:
                chunk = self._sock.recv(65536)
            except socket.timeout:
                continue  # 받은 시각으로 끊김을 판정한다
            except OSError as e:
                self._error = str(e)
                return
            if not chunk:
                self._error = "컨트롤러가 연결을 끊었습니다"
                return
            buffer += chunk
            *messages, buffer = buffer.split(STATUS_SEP)  # 마지막 조각은 아직 덜 온 메시지일 수 있다
            for raw in messages:
                self._store(raw)

    def _store(self, raw: bytes) -> None:
        try:
            message = json.loads(raw)
            topic = message["type"]
            data = message["data"]["data"].get("data")
        except (ValueError, KeyError, TypeError, AttributeError):
            return  # 모르는 모양의 메시지는 버린다
        with self._lock:
            self._latest[topic] = (time.monotonic(), data)

    def status(self, topic: str):
        """topic의 가장 최근 data. 새 상태가 늦으면 STATUS_WAIT_S 더 기다리고, 그래도 없으면 SafetyError."""
        deadline = time.monotonic() + STATUS_WAIT_S
        while True:
            with self._lock:
                item = self._latest.get(topic)
            if item is not None and time.monotonic() - item[0] <= STATUS_STALE_S:
                return item[1]
            if self._error or time.monotonic() > deadline:
                reason = self._error or f"{STATUS_STALE_S + STATUS_WAIT_S:.0f} s 넘게 새 상태가 오지 않았습니다"
                raise SafetyError(f"로봇 상태({topic})를 읽지 못했습니다: {reason}")
            time.sleep(POLL_S)

    def wait_ready(self, timeout_s: float = 3.0) -> None:
        """연결 직후 첫 상태가 들어올 때까지 기다린다. 상태 포트가 닫힌 로봇은 브리지 연결에서 이미 get_state를 확인했다."""
        if self._sock is None:
            return
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                self.status("status/operation")
                return
            except SafetyError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(POLL_S)

    def estop_released(self) -> bool:
        """비상정지 버튼·스위치가 풀려 있고 충돌·안전 정지·고장이 없을 때만 True. 상태 포트가 닫힌 로봇은 알 수 없어 True."""
        if self._sock is None:
            return True
        operation = self.status("status/operation")
        return all(operation.get(key) == value for key, value in SAFE_OPERATION.items())

    def sees_safety(self) -> bool:
        """비상정지·충돌 상태를 이 PC에서 읽을 수 있으면 True(상태 포트가 열린 로봇)."""
        return self._sock is not None

    def tool_pose(self) -> Pose:
        """현재 공구 끝 위치(mm)와 자세(rx, ry, rz °)."""
        if self._sock is None:
            return _bridge_pose(self.bridge_state().get("pose"))
        p = self.status("motion/tool/position")
        return Pose(p["x"], p["y"], p["z"], (p["rx"], p["ry"], p["rz"]))

    def flange_pose(self) -> Pose:
        """현재 플랜지(공구를 다는 면) 위치(mm)와 자세(rx, ry, rz °). 브리지 스크립트에서만 읽는다."""
        if self._bridge is None:
            raise SafetyError("플랜지 자세는 브리지 스크립트가 연결돼 있어야 읽습니다.")
        return _bridge_pose(self.bridge_state().get("flange_pose"))

    def joints_deg(self) -> tuple[float, ...]:
        """현재 관절 각도(°). JOINT_NAMES 순서(base, shoulder, elbow, wrist1, wrist2, wrist3)."""
        if self._sock is None:
            return _bridge_numbers(self.bridge_state().get("joints"), JOINT_NAMES, "관절값")
        joints = self.status("motion/joint/position")
        return tuple(float(joints[name]) for name in JOINT_NAMES)

    def _require_bridge(self) -> None:
        if self._bridge is None or self._read_only:
            raise SafetyError("상태만 읽도록 연결했습니다. 이동과 DO는 robot_io.connect(True, limits)로 연결해야 합니다.")

    def bridge_state(self) -> dict:
        """브리지 스크립트가 RODI로 읽은 상태(pose, flange_pose, joints). 이동 중에는 응답하지 않는다."""
        if self._moving_id is not None:
            raise SafetyError("이동 중에는 브리지 상태를 읽을 수 없습니다.")
        request_id = self._bridge_send({"type": "get_state"})
        return self._bridge_read(BRIDGE_REPLY_S, lambda m: m.get("type") == "state" and m.get("reply_to") == request_id)

    def start_move(self, pose: Pose, speed_mm_s: float) -> None:
        self._require_bridge()
        if self._moving_id is not None:
            raise SafetyError("앞 이동이 끝나지 않았습니다.")
        rx, ry, rz = pose.rotation_deg
        target = {"x": pose.x_mm, "y": pose.y_mm, "z": pose.z_mm, "rx": rx, "ry": ry, "rz": rz}
        self._moving_id = self._bridge_send(
            {"type": "move_linear", "pose_type": "tcp", "pose": target, "speed": speed_mm_s, "acceleration": ACCEL_MM_S2}
        )

    def start_joint_move(self, joints_deg: tuple[float, ...], speed_deg_s: float) -> None:
        """관절 이동(브리지 move_joint). speed는 °/s, acceleration은 °/s²로 실제 장비에서 확인했다."""
        self._require_bridge()
        if self._moving_id is not None:
            raise SafetyError("앞 이동이 끝나지 않았습니다.")
        self._moving_id = self._bridge_send(
            {"type": "move_joint", "joint": [float(a) for a in joints_deg], "speed": speed_deg_s, "acceleration": HOME_ACCEL_DEG_S2}
        )

    def arrived(self) -> bool:
        if self._moving_id is None:
            return True
        moving_id = self._moving_id
        done = self._bridge_read(0, lambda m: m.get("type") == "completed" and m.get("reply_to") == moving_id)
        if done is None:
            return False
        self._moving_id = None
        return True

    def set_do(self, pin: int, value: int) -> None:
        """일반 DO(general) pin을 value(0 또는 1)로 바꾸고 브리지가 끝났다고 답할 때까지 기다린다."""
        self._require_bridge()
        if self._moving_id is not None:
            raise SafetyError("이동 중에는 DO를 바꿀 수 없습니다.")
        request_id = self._bridge_send({"type": "set_do", "port": "general", "pin": int(pin), "value": int(value)})
        self._bridge_read(BRIDGE_REPLY_S, lambda m: m.get("type") == "completed" and m.get("reply_to") == request_id)

    def stop(self) -> None:
        """정지 명령을 보낸다. 브리지는 지금 이동이 끝난 뒤에야 읽으므로 이동 중에는 듣지 않는다."""
        if self._bridge is not None:
            self._bridge_send({"type": "stop", "deceleration": 0.3})

    def close(self) -> None:
        self._closed = True
        if self._bridge is not None:
            self._bridge.close()
        if self._sock is not None:
            self._sock.close()


def _check_real(limits: Limits) -> None:
    if limits.practice:
        raise SystemExit("robot.json이 연습 파일입니다. src/calibration 폴더에서 python save_home.py real을 실행해 실제 장비 파일로 바꾸세요.")
    if not limits.ip:
        raise SystemExit("robot.json의 ip가 비어 있습니다. 펜던트 SW Configuration → Network에 나오는 로봇 IP를 넣으세요.")


def _bridge_numbers(value, names: tuple[str, ...], what: str) -> tuple[float, ...]:
    """브리지가 보낸 값(이름이 붙은 묶음이나 숫자 목록)을 names 순서의 숫자로 바꾼다. 모양이 다르면 SafetyError."""
    if isinstance(value, dict):
        value = [value.get(name) for name in names]
    ok = isinstance(value, list) and len(value) == len(names) and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in value)
    if not ok:
        raise SafetyError(f"브리지가 보낸 {what}을 읽지 못했습니다: {value!r}")
    return tuple(float(v) for v in value)


def _bridge_pose(value) -> Pose:
    """브리지가 보낸 공구 끝 자세를 Pose로 바꾼다. 위치가 원점에서 10 mm도 안 되면 단위가 mm가 아닌 것으로 보고 멈춘다."""
    x, y, z, rx, ry, rz = _bridge_numbers(value, ("x", "y", "z", "rx", "ry", "rz"), "공구 끝 자세")
    if (x * x + y * y + z * z) ** 0.5 < 10:
        raise SafetyError(f"브리지가 보낸 공구 끝 위치({x:g}, {y:g}, {z:g})가 mm 단위로 보이지 않아 멈춥니다.")
    return Pose(x, y, z, (rx, ry, rz))


def _connect_failure(ip: str, error: OSError) -> str:
    """로봇 상태 포트에 연결하지 못했을 때 사용자에게 보여 줄 안내."""
    where = f"로봇({ip})의 상태 포트({STATUS_PORT})"
    if isinstance(error, TimeoutError):
        return f"{where}가 응답하지 않습니다. robot.json의 ip가 맞는지, 이 PC가 로봇과 같은 네트워크에 연결돼 있는지 담당자에게 확인하세요."
    if isinstance(error, ConnectionRefusedError):
        return f"{where}가 연결을 거부했습니다. 로봇 컨트롤러가 켜져 있는지, robot.json의 ip가 맞는지 담당자에게 확인하세요."
    return f"{where}에 연결하지 못했습니다({error}). robot.json의 ip와 네트워크 연결을 담당자에게 확인하세요."


def _open_real(limits: Limits, bridge: bool) -> "RealRobot":
    """실제 로봇에 연결하고 첫 상태가 올 때까지 기다린다. 못 하면 안내를 SystemExit으로 낸다(호출한 스크립트가 따로 잡지 않아도 한국어 안내만 나온다)."""
    try:
        robot = RealRobot(limits.ip, bridge)
        try:
            robot.wait_ready()
        except BaseException:
            robot.close()
            raise
    except SafetyError as e:
        raise SystemExit(f"로봇 연결 실패: {e}") from None
    return robot


def connect(real: bool, limits: Limits) -> Robot:
    """real이 아니면 연습 로봇. 연습 robot.json으로는 실제 로봇에 연결하지 않는다."""
    if not real:
        print("연습 로봇으로 실행합니다. 실제 로봇은 움직이지 않습니다.")
        return FakeRobot(limits)
    _check_real(limits)
    return _open_real(limits, True)


def read_now(real: bool, limits: Limits) -> tuple[Pose, tuple[float, ...]]:
    """지금 끝단 자세와 관절값을 읽는다. 실제 로봇은 상태 포트만 읽으므로 펜던트 스크립트가 필요 없고 움직이지 않는다."""
    if not real:
        robot = FakeRobot(limits)
        return robot.tool_pose(), robot.joints_deg()
    _check_real(limits)
    robot = _open_real(limits, False)
    try:
        return robot.tool_pose(), robot.joints_deg()
    finally:
        robot.close()


if __name__ == "__main__":
    # 연결 확인: python robot_io.py <로봇 IP>  (로봇은 움직이지 않는다)
    # 상태 포트를 받고, 브리지 스크립트가 접속하면 get_state만 보낸다. 이동 명령은 보내지 않는다
    import sys

    robot = RealRobot(sys.argv[1])
    try:
        robot.wait_ready()
        if robot._sock is not None:
            operation = robot.status("status/operation")
            print("상태:", operation.get("operationStatus"), operation.get("robotState"))
            print("움직여도 되는 상태:", robot.estop_released())
            for key in SAFE_OPERATION:
                print(f"  {key}: {operation.get(key)}")
        pose = robot.tool_pose()
        print(f"공구 끝: X {pose.x_mm:.1f}  Y {pose.y_mm:.1f}  Z {pose.z_mm:.1f} mm  자세 {tuple(round(a, 1) for a in pose.rotation_deg)}°")
        print("관절:", dict(zip(JOINT_NAMES, (round(v, 1) for v in robot.joints_deg()))))
        state = robot.bridge_state()
        print("공구 끝(브리지):", state.get("pose"))
        print("관절(브리지):", state.get("joints"))
    finally:
        robot.close()


# ---- src/settings.json의 「robot_io」 값으로 덮어쓴다. 파일이 없으면 이 파일 값 그대로 ----
def _apply_settings() -> None:
    import json as _json
    from pathlib import Path as _Path
    p = _Path(__file__).resolve().parent.parent / "settings.json"
    try:
        cfg = _json.loads(p.read_text(encoding="utf-8")).get("robot_io", {})
    except (OSError, ValueError):
        return
    for k, v in cfg.items():
        if k in globals():
            globals()[k] = tuple(v) if isinstance(globals()[k], tuple) and isinstance(v, list) else v


_apply_settings()
