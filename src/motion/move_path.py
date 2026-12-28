"""— 경유점 6개를 차례로 지나 물체 위에서 놓을 곳까지 간다. 그리퍼는 쓰지 않는다.

  홈 포즈 → 1 물체 위 → 2 집는 높이 → 3 다시 물체 위 → 4 놓을 곳 위 → 5 놓는 높이 → 6 다시 놓을 곳 위 → 홈 포즈
실행: python move_path.py         연습 로봇 (화면 출력만. 아무것도 움직이지 않는다). sim을 붙이면 움직이기 전 시뮬레이션 창(path_sim.py)을 본다
      python move_path.py real    실제 로봇 HCR-3A (조가 스스로 실행, 비상정지 버튼 옆에 한 사람). Enter 전에 시뮬레이션 창이 경로를 구간마다 보여 준다(Space나 →로 다음 구간, 창을 닫으면 Enter를 묻는다)
      python move_path.py nooffset      calibration 보정(offset.json)을 빼고 간다. 보정 전후 비교용. real과 함께 쓸 수 있다
      python move_path.py real measure  2번(집는 높이)에 도착하면 멈추고 Enter를 기다린다. 그 사이 끝단 바로 아래와 물체 중심 표시의 어긋남을 자로 잰다
      python move_path.py as 원통       연습 전용. 물체 이름을 원통으로 보고 놓을 곳을 고른다(분류 연습). real에는 쓰지 못한다
- calibration offset.json(dx_mm, dy_mm)이 있으면 물체 X, Y에 더해 경로를 만든다(apply_offset). 보정 전후 값을 출력한다
- place.json에 by_class가 있으면 물체 이름의 놓을 곳으로 간다. 이름이 없으면 공통 놓을 곳(place.json의 x_mm, y_mm, z_mm)으로 간다(choose_place)
- 움직이기 전에 경유점 6개를 모두 검사한다. 하나라도 검사에 실패하면 1번으로도 움직이지 않는다
- 사진은 로봇이 홈 포즈에 있을 때 찍으므로(카메라가 손목에 달려 있다) 홈 포즈에서 출발한다. 로봇이 홈이 아니면 홈으로 돌려놓고 멈춘다(robot_io.require_home)
- 이동은 calibration robot_io.move_to 한 곳을 거친다. 한 구간에서 멈추면 다음 경유점으로 가지 않는다. 홈에서 1번까지는 직선 이동이다
- 6번 뒤에는 관절 이동으로 홈 포즈에 돌아온다(robot_io.move_home). 홈 복귀 시간은 path_log.csv에 넣지 않고, 복귀했는지만 home_ok(1/0)로 남긴다
- 경로 표 끝 열 「그리퍼가 있으면 TCP rz」는 평행 그리퍼가 물체의 짧은 변을 물도록 끝단을 돌릴 때의 rz다. 계산해서 출력만 한다.
  실제 이동은 홈 포즈 자세 그대로다(그리퍼는 달려 있지만 motion은 여닫지 않고 손목도 돌리지 않는다. gripper pick_place.py가 이 rz로 돌린다). 식은 gripper_rz_deg() 설명을 본다
필요: ../calibration/robot_io.py, ../calibration/robot.json, ../calibration/base_target.json, ../calibration/offset.json(없으면 연습만 보정 없이), place.json (make_sample.py 또는 save_place.py)
결과: 검사를 통과해 이동을 시작한 실행마다 captures/path_log.csv에 한 줄 덧붙는다(놓을 곳 이름, 보정 사용 여부와 값 포함). 제출 파일이다
"""

import importlib
import itertools
import json
import math
import sys
import time
from collections.abc import Callable
from pathlib import Path

CALIBRATION_DIR = Path("../calibration")
if not (CALIBRATION_DIR / "robot_io.py").exists():
    raise SystemExit("../calibration/robot_io.py가 없습니다. src/motion을 src/calibration 옆에 두세요.")
sys.path.insert(0, str(CALIBRATION_DIR))  # calibration robot_io.py를 고치지 않고 그대로 쓴다
robot_io = importlib.import_module("robot_io")

BASE_PATH = CALIBRATION_DIR / "base_target.json"
ROBOT_PATH = CALIBRATION_DIR / "robot.json"
OFFSET_PATH = CALIBRATION_DIR / "offset.json"
PLACE_PATH = Path("place.json")
SAFE_Z_MM = 200.0  # 옮길 때 높이(끝단 Z, 베이스 기준). 작업대 위 가장 높은 물건 윗면 Z + DOWN_MM보다 높게.
DOWN_MM = 50.0  # 내려갔을 때 물체 윗면에서 끝단까지. 오늘은 집지 않으므로 물체에 닿지 않게 둔다
TRAVEL_MM_S = 20.0  # 옮길 때 높이에서 움직이는 속도. 조 설정 속도는 robot.json의 speed_max_mm_s 이하로
NEAR_MM_S = 20.0  # 물체 가까이에서 내려가고 올라오는 속도
SAME_SPOT_MM = 50.0  # 물체와 놓을 곳이 이보다 가까우면 같은 자리로 본다
PLACE_FROM = 4  # 4~6번 경유점은 놓을 곳 쪽이다. 놓을 곳은 작업 범위 X, Y 밖이어도 된다(최저 허용 높이와 Z 범위는 그대로 검사한다)
OFFSET_LIMIT_MM = 30.0  # calibration 보정의 크기(√(dx²+dy²))가 이보다 크면 단위나 부호를 잘못 넣은 것으로 보고 멈춘다
LOG_PATH = Path("captures") / "path_log.csv"
LOG_HEADER = "mode,object_x_mm,object_y_mm,reached,home_ok,expected_total_s,actual_total_s,t1_s,t2_s,t3_s,t4_s,t5_s,t6_s,place,offset_used,offset_dx_mm,offset_dy_mm,measure"
JAW_OFFSET_FROM_TOOL_X_DEG = 70.0  # 가정: 그리퍼 턱이 벌어지는 방향이 홈 포즈에서 도구 X축과 같다(0°). 실제 턱 방향으로 고친다
WRIST_RZ_RANGE_DEG = (-170.0, 170.0)  # 가정: 손목이 돌 수 있는 rz 범위. 실제 장비 값은 담당자에게 확인한다. 밖이면 경고만 하고 멈추지 않는다


def read_json(path: Path, hint: str) -> dict:
    if not path.exists():
        raise SystemExit(f"{path.as_posix()}이 없습니다. {hint}")
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except ValueError:
        raise SystemExit(f"{path.as_posix()}이 깨져 있습니다. {hint}") from None


def make_path(target: dict, place: dict, rotation: tuple[float, float, float]) -> list[tuple]:
    """경유점 6개를 (이름, 자세, 속도)로 돌려준다."""

    def at(spot: dict, z_mm: float):
        return robot_io.Pose(spot["x_mm"], spot["y_mm"], z_mm, rotation)

    return [
        ("물체 위", at(target, SAFE_Z_MM), TRAVEL_MM_S),
        ("집는 높이", at(target, target["z_mm"] + DOWN_MM), NEAR_MM_S),
        ("다시 물체 위", at(target, SAFE_Z_MM), NEAR_MM_S),
        ("놓을 곳 위", at(place, SAFE_Z_MM), TRAVEL_MM_S),
        ("놓는 높이", at(place, place["z_mm"] + DOWN_MM), NEAR_MM_S),
        ("다시 놓을 곳 위", at(place, SAFE_Z_MM), NEAR_MM_S),
    ]


POS_OFFSET_LIMIT_MM = 30.0  # 자리별 보정(1차식)의 한도. 화면 왼쪽(Y -80 근처)에서 21 mm가 나와 20에서 30으로


def apply_offset(target: dict, offset: dict | None) -> dict:
    """calibration 보정(offset.json의 dx_mm, dy_mm)을 물체 X, Y에 더한 새 target을 돌려준다. offset이 None이면 그대로다. 원래 target은 바꾸지 않는다."""
    corrected = dict(target)
    if offset is None:
        return corrected
    dx, dy = offset["dx_mm"], offset["dy_mm"]
    if "y0_mm" in offset:  # 물체 Y에 따라 보정이 달라지는 1차식(노란 테이프 3자리 실측으로 맞춤)
        t = target["y_mm"] - offset["y0_mm"]
        s = target["x_mm"] - offset.get("x0_mm", target["x_mm"])  # 앱의 「위치 보정」은 X에 따른 차이도 함께 잰다
        dx = dx + offset.get("dx_per_y", 0.0) * t + offset.get("dx_per_x", 0.0) * s
        dy = dy + offset.get("dy_per_y", 0.0) * t + offset.get("dy_per_x", 0.0) * s
        if math.hypot(dx, dy) > POS_OFFSET_LIMIT_MM:
            raise SystemExit(f"이 자리(Y {target['y_mm']:.1f} mm)의 보정 크기 {math.hypot(dx, dy):.1f} mm가 한도 {POS_OFFSET_LIMIT_MM:.0f} mm보다 큽니다. 물체를 작업공간 가운데 쪽에 두세요. 아무 경유점으로도 움직이지 않았습니다.")
        print(f"자리별 보정: Y {target['y_mm']:.1f} mm → dx {dx:+.1f}, dy {dy:+.1f} mm")
    corrected["x_mm"] = target["x_mm"] + dx
    corrected["y_mm"] = target["y_mm"] + dy
    return corrected


def choose_place(place: dict, name: str) -> dict:
    """물체 이름(클래스)의 놓을 곳을 돌려준다. place["by_class"]에 name이 있으면 그 자리의 x_mm, y_mm, z_mm, 없으면 place 자신(공통 놓을 곳)이다."""
    by_class = place.get("by_class") or {}
    if name in by_class:
        return {**place, **by_class[name]}
    return place


def check_offset(offset: dict) -> None:
    """보정 값이 숫자이고 크기가 OFFSET_LIMIT_MM 이하인지 본다. mm를 다른 단위로 넣거나 자리를 잘못 쓴 파일을 움직이기 전에 거른다."""
    values = [offset.get("dx_mm"), offset.get("dy_mm")]
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in values):
        raise SystemExit(f"{OFFSET_PATH.as_posix()}의 dx_mm, dy_mm가 숫자가 아닙니다. calibration make_offset.py를 다시 실행하세요.")
    size = math.hypot(*values)
    if size > OFFSET_LIMIT_MM:
        raise SystemExit(f"보정 크기 {size:.1f} mm가 한도 {OFFSET_LIMIT_MM:.0f} mm보다 큽니다. dx_mm, dy_mm의 단위(mm)와 값을 확인하세요. 아무 경유점으로도 움직이지 않았습니다.")


def load_offset(real: bool, skip: bool) -> dict | None:
    """calibration offset.json을 읽는다. skip(nooffset)이면 None. 파일이 없으면 경고를 내고 보정 없이(dx 0, dy 0) 간다."""
    if skip:
        return None
    if not OFFSET_PATH.exists():
        hint = "보정하려면 calibration에서 5회 측정 뒤 python make_offset.py를 실행하세요." if real else "연습 파일은 python make_sample.py가 만듭니다."
        print(f"경고: {OFFSET_PATH.as_posix()}이 없어 보정 없이(dx 0, dy 0) 갑니다. {hint}")
        return None
    offset = read_json(OFFSET_PATH, "calibration에서 python make_offset.py를 실행하세요.")
    check_offset(offset)
    return offset


def fold_jaw_turn(deg: float) -> float:
    """물체의 긴 변 방향은 180° 돌려도 같은 방향이다. 가장 적게 도는 각도가 되도록 [−90, 90) 안으로 접는다."""
    return (deg + 90.0) % 180.0 - 90.0


def gripper_rz_deg(yaw_base_deg: float, home_rotation: tuple[float, float, float]) -> float:
    """그리퍼가 짧은 변을 물 때의 TCP rz(°).

    짧은 변을 무는 방향(턱이 벌어지는 방향) = 긴 변 각도 + 90°.
    홈 포즈 턱 방향 = 홈 rz + JAW_OFFSET_FROM_TOOL_X_DEG (끝단이 아래를 보고 ry가 0이면 도구 X축은 베이스 XY에서 rz 방향).
    돌려야 할 각도 delta = 접기(턱 목표 방향 − 홈 턱 방향). 목표 rz = 홈 rz + delta. rz는 베이스 Z축 둘레 회전이라 delta가 그대로 더해진다.
    """
    home_rz = home_rotation[2]
    jaw_now = home_rz + JAW_OFFSET_FROM_TOOL_X_DEG
    return home_rz + fold_jaw_turn(yaw_base_deg + 90.0 - jaw_now)


def grip_rotation(target: dict, limits) -> tuple[float, float, float]:
    """경로에 쓸 TCP 자세 (rx, ry, rz). rx, ry는 robot.json의 tool_rotation_deg 그대로, rz는 그리퍼가 짧은 변을 무는 각도(gripper_rz_deg).

    gripper pick_place.py와 픽앤플레이스 앱이 쓴다. move_path.py는 출력만 하고 이 자세로 움직이지 않는다.
    물체 각도가 없으면(yaw_base_deg가 None) tool_rotation_deg 그대로. rz가 손목 범위 밖이면 움직이기 전에 멈춘다.
    """
    rx, ry, rz = limits.tool_rotation_deg
    yaw = target.get("yaw_base_deg")
    if yaw is None:
        return (rx, ry, rz)
    home_rotation = limits.home_pose.rotation_deg if limits.home_pose else limits.tool_rotation_deg
    grip_rz = gripper_rz_deg(yaw, home_rotation)
    low, high = WRIST_RZ_RANGE_DEG
    if not low <= grip_rz <= high:
        raise SystemExit(f"손목 각도 rz {grip_rz:.1f}°가 손목 범위 {low:.0f}~{high:.0f}° 밖입니다. 물체를 조금 돌려 놓고 다시 찍으세요.")
    return (rx, ry, grip_rz)


def grip_path(target: dict, place: dict, limits) -> list[tuple]:
    """그리퍼로 집는 경로. 1~3번(집기)은 grip_rotation 자세, 4~6번(놓기)은 tool_rotation_deg로 되돌린다.

    집을 때 돌린 만큼 되돌려 놓으므로 상자는 놓을 곳에 늘 같은 방향으로 놓인다. 1번(SAFE_Z_MM 높이)에서 다 돌고 내려가므로 내려가는 동안에는 돌지 않는다.
    """
    pick = make_path(target, place, grip_rotation(target, limits))
    return pick[:3] + make_path(target, place, limits.tool_rotation_deg)[3:]


def segment_seconds(path: list[tuple]) -> list[float | None]:
    """앞 경유점에서 오는 데 걸릴 예상 시간 = 거리 ÷ 속도. 1번은 시작 자세에 따라 달라 None."""
    seconds: list[float | None] = [None]
    for (_, before, _), (_, pose, speed) in itertools.pairwise(path):
        distance = math.dist((before.x_mm, before.y_mm, before.z_mm), (pose.x_mm, pose.y_mm, pose.z_mm))
        seconds.append(distance / speed)
    return seconds


def check_path(path: list[tuple], limits) -> None:
    """움직이기 전에 경유점을 모두 검사한다. 하나라도 검사에 실패하면 SafetyError."""
    for n, ((name, pose, speed), seconds) in enumerate(zip(path, segment_seconds(path)), 1):
        try:
            robot_io.check_pose(limits, pose, speed, xy_free=n >= PLACE_FROM)
        except robot_io.SafetyError as e:
            raise robot_io.SafetyError(f"경유점 {n} {name}: {e}") from None
        if seconds is not None and seconds > limits.timeout_s:
            raise robot_io.SafetyError(
                f"경유점 {n} {name}: 예상 {seconds:.1f} s가 제한 시간 {limits.timeout_s:.0f} s보다 깁니다."
            )


def print_path(path: list[tuple], grip_rz_text: str | None = None) -> None:
    """grip_rz_text가 있으면 줄마다 「그리퍼가 있으면 TCP rz」 열을 붙인다. 물체를 들고 가도 방향은 그대로라 1~6번이 같은 값이다."""
    seconds = segment_seconds(path)
    for n, ((name, pose, speed), s) in enumerate(zip(path, seconds), 1):
        time_text = "   —" if s is None else f"{s:4.1f} s"
        grip = "" if grip_rz_text is None else f"  그리퍼가 있으면 TCP rz {grip_rz_text}"
        print(f"{n}  X {pose.x_mm:6.1f}  Y {pose.y_mm:7.1f}  Z {pose.z_mm:6.1f} mm  {speed:3g} mm/s  예상 {time_text}  {name}{grip}")
    print(f"예상 합계 2~6번: {sum(s for s in seconds if s is not None):.1f} s (거리 ÷ 속도. 빨라지고 느려지는 시간은 뺐다)")


def prepare_log() -> None:
    """path_log.csv가 없으면 머리글과 함께 만든다. 열이 모자란 옛 파일이면 빈 칸을 채워 머리글을 새로 맞춘다."""
    LOG_PATH.parent.mkdir(exist_ok=True)
    if not LOG_PATH.exists():
        LOG_PATH.write_text(LOG_HEADER + "\n", encoding="utf-8")
        return
    lines = LOG_PATH.read_text(encoding="utf-8").splitlines()
    missing = len(LOG_HEADER.split(",")) - len(lines[0].split(",")) if lines else 0
    if missing > 0:
        LOG_PATH.write_text("\n".join([LOG_HEADER] + [line + "," * missing for line in lines[1:]]) + "\n", encoding="utf-8")


def append_log(real: bool, target: dict, path: list[tuple], times: list[float], home_ok: bool, info: dict | None = None) -> None:
    """이번 실행을 path_log.csv 끝에 한 줄 덧붙인다. 경유점마다 실제로 걸린 시간(s)과 홈 포즈 복귀 성공 여부(home_ok)도 남긴다.

    info: 놓을 곳 이름 place(공통이면 「공통」), 보정 사용 여부 offset_used(1/0)와 보정값 offset_dx_mm, offset_dy_mm, measure를 붙였는지 measure(1/0).
    """
    info = info or {}
    prepare_log()
    expected = sum(s for s in segment_seconds(path) if s is not None)
    cells = [f"{t:.2f}" for t in times] + [""] * (len(path) - len(times))
    row = ["real" if real else "practice", f"{target['x_mm']:.1f}", f"{target['y_mm']:.1f}", str(len(times)), "1" if home_ok else "0", f"{expected:.1f}", f"{sum(times[1:]):.1f}", *cells]
    row += [str(info.get("place", "공통")), str(info.get("offset_used", 0)), f"{info.get('offset_dx_mm', 0.0):.2f}", f"{info.get('offset_dy_mm', 0.0):.2f}", str(info.get("measure", 0))]
    with LOG_PATH.open("a", encoding="utf-8", newline="") as f:
        f.write(",".join(row) + "\n")


def parse_args(argv: list[str]) -> tuple[bool, bool, str | None, bool, bool]:
    """인자를 (real, nooffset, as_name, measure, sim)으로 푼다. real, nooffset, measure, sim은 순서 없이, as는 뒤에 물체 이름이 온다."""
    real = nooffset = measure = sim = False
    as_name = None
    rest = list(argv)
    while rest:
        word = rest.pop(0)
        if word == "real":
            real = True
        elif word == "nooffset":
            nooffset = True
        elif word == "measure":
            measure = True
        elif word == "sim":
            sim = True
        elif word == "as" and rest:
            as_name = rest.pop(0)
        else:
            raise SystemExit(f"'{' '.join(argv)}'는 쓸 수 없다. 연습은 인자 없이 python move_path.py, 실제 장비는 real, 보정 없이는 nooffset, 2번에서 멈춰 자로 재려면 real measure, 연습에서 물체 이름을 바꾸려면 as 원통 처럼, 연습에서 시뮬레이션 창을 보려면 sim을 쓴다(소문자 real, nooffset, measure, sim, as만)")
    if real and as_name is not None:
        raise SystemExit("as는 연습 로봇에서만 쓴다. real은 vision가 본 물체 이름(base_target.json의 name)으로만 놓을 곳을 고른다.")
    if measure and not real:
        raise SystemExit("measure는 real과 함께만 쓴다. 연습 로봇은 자로 잴 끝단이 없다.")
    return real, nooffset, as_name, measure, sim


def check_spots(real: bool, target: dict, place: dict, files: tuple) -> None:
    """real이면 값 파일이 모두 실제 장비 값인지, 물체와 놓을 곳이 떨어져 있는지, 끝단 Z가 SAFE_Z_MM 아래인지 본다."""
    if real:
        for path, data in files:
            if data is not None and data.get("practice") is not False:
                raise SystemExit(f"{path.as_posix()}이 연습 파일입니다. 실제 장비로 다시 만드세요.")
    if math.dist((target["x_mm"], target["y_mm"]), (place["x_mm"], place["y_mm"])) < SAME_SPOT_MM:
        raise SystemExit("물체와 놓을 곳이 같은 자리입니다. 물체를 집을 자리에 두고 vision, calibration을 다시 실행하세요. 연습이면 vision에서 python make_sample.py 1처럼 다른 장면 번호로 다시 만든 뒤 vision python pick_target.py sample, calibration python to_base.py sample을 다시 실행합니다.")
    for label, spot in (("물체", target), ("놓을 곳", place)):
        if spot["z_mm"] + DOWN_MM >= SAFE_Z_MM:
            raise SystemExit(f"{label} 윗면 Z {spot['z_mm']:.1f} mm + DOWN_MM이 SAFE_Z_MM {SAFE_Z_MM:.0f} mm 이상입니다.")


def show_plan(raw: dict, target: dict, offset: dict | None, place: dict, name: str, label: str) -> None:
    """보정 전후 물체 자리와 고른 놓을 곳을 출력한다."""
    if offset is None:
        print("calibration 보정 없음: base_target.json 자리 그대로 간다")
    else:
        mark = " (연습 값)" if offset.get("practice") is not False else ""
        print(f"calibration 보정{mark}: dx {offset['dx_mm']:+.2f} mm, dy {offset['dy_mm']:+.2f} mm (n={offset.get('n', '?')})")
        print(f"  물체 X {raw['x_mm']:.1f} → {target['x_mm']:.1f}   Y {raw['y_mm']:.1f} → {target['y_mm']:.1f} mm")
    by_class = place.get("by_class") or {}
    if label == "공통" and by_class:
        print(f"경고: 물체 이름 「{name}」이 by_class({', '.join(by_class)})에 없어 공통 놓을 곳으로 갑니다. 이름이 틀렸는지 확인하세요.")
    print(f"놓을 곳: {label}  X {place['x_mm']:.1f}  Y {place['y_mm']:.1f}  윗면 Z {place['z_mm']:.1f} mm")


def print_grip(target: dict, limits) -> str:
    """그리퍼가 있으면의 rz를 계산해 출력하고, 경로 표 끝 열에 넣을 글을 돌려준다."""
    if "yaw_base_deg" not in target:
        raise SystemExit("base_target.json에 yaw_base_deg가 없습니다. calibration to_base.py를 다시 실행하세요.")
    yaw = target["yaw_base_deg"]
    home_rotation = limits.home_pose.rotation_deg if limits.home_pose else limits.tool_rotation_deg  # 홈 포즈 저장 전이면 robot.json의 tool_rotation_deg
    if yaw is None:
        return "각도 없음(돌리지 않아도 됨)"
    grip_rz = gripper_rz_deg(yaw, home_rotation)
    print(f"긴 변 베이스 각도 {yaw:.1f}° → 짧은 변을 무는 방향 {yaw + 90.0:.1f}° → 홈 rz {home_rotation[2]:.1f}°에서 {grip_rz - home_rotation[2]:+.1f}° 돌린 rz {grip_rz:.1f}° (이번 과정은 출력만, 실제 이동은 홈 자세 그대로)")
    if not WRIST_RZ_RANGE_DEG[0] <= grip_rz <= WRIST_RZ_RANGE_DEG[1]:
        print(f"경고: rz {grip_rz:.1f}°가 손목 범위 {WRIST_RZ_RANGE_DEG[0]:.0f}~{WRIST_RZ_RANGE_DEG[1]:.0f}° 밖입니다. 그리퍼를 달면 이 자세로는 못 갑니다.")
    return f"{grip_rz:.1f}°"


def check_unchanged(raw: dict, offset: dict | None, nooffset: bool) -> None:
    """처음에 읽은 base_target.json과 offset.json을 다시 읽어, 없어졌거나 값이 바뀌었으면 멈춘다.

    로봇 연결과 Enter를 기다리는 사이에 calibration save_home.py real을 실행하면 두 파일을 지운다. 그 전에 만든 경로로 움직이지 않게 한다.
    """
    stopped = "아무 경유점으로도 움직이지 않았습니다."
    try:
        same = read_json(BASE_PATH, "calibration to_base.py를 먼저 실행하세요.") == raw and load_offset(True, nooffset) == offset
    except SystemExit as e:
        raise SystemExit(f"{e}\n실행을 시작한 뒤 파일이 없어졌거나 바뀌었습니다. {stopped}") from None
    if not same:
        raise SystemExit(f"실행을 시작한 뒤 ../calibration/base_target.json이나 ../calibration/offset.json이 바뀌었습니다. {stopped} vision 촬영부터 다시 실행하세요.")


def check_blanks() -> None:
    """이 파일에 빈칸(밑줄 4개)이 남아 있으면 멈춘다."""
    for no, line in enumerate(Path(__file__).read_text(encoding="utf-8").splitlines(), 1):
        if "_" * 4 in line and not line.lstrip().startswith("#"):
            raise SystemExit(f"move_path.py {no}번째 줄에 빈칸이 남아 있습니다. 빈칸(make_path, apply_offset, choose_place)을 채우고 다시 실행하세요.")


def load_inputs(real: bool, nooffset: bool, as_name: str | None) -> tuple[dict, dict | None, dict, dict, str, str, robot_io.Limits]:
    """값 파일을 읽고 검사해 (보정 전 물체 자리, 오프셋, 보정한 물체 자리, 놓을 곳, 물체 이름, 놓을 곳 이름, 로봇 한계)를 돌려준다."""
    raw = read_json(BASE_PATH, "calibration to_base.py를 먼저 실행하세요.")
    place_all = read_json(PLACE_PATH, "연습이면 make_sample.py, 실제 장비면 save_place.py를 먼저 실행하세요.")
    if not ROBOT_PATH.exists():
        raise SystemExit("../calibration/robot.json이 없습니다. calibration 폴더에서 make_sample.py를 실행하거나 담당자의 파일을 받으세요.")
    limits = robot_io.load_limits(ROBOT_PATH)
    offset = load_offset(real, nooffset)
    name = as_name or raw["name"]
    place = choose_place(place_all, name)
    label = name if name in (place_all.get("by_class") or {}) else "공통"
    check_spots(real, raw, place, ((BASE_PATH, raw), (PLACE_PATH, place_all), (OFFSET_PATH, offset)))
    return raw, offset, apply_offset(raw, offset), place, name, label, limits


def print_passed(path: list[tuple], limits) -> None:
    """경로 검사를 통과했다고 알린다. 놓을 곳이 작업 범위 X, Y 밖이면 경고 한 줄을 더 낸다(gripper도 부른다)."""
    print("경로 검사 통과: 경유점 6개 모두 최저 허용 높이, 작업 범위, 속도, 제한 시간 안")
    spot = path[PLACE_FROM - 1][1]
    if not all(low <= value <= high for value, (low, high) in zip((spot.x_mm, spot.y_mm), limits.workspace_mm)):
        print(f"경고: 놓을 곳 X {spot.x_mm:.1f}, Y {spot.y_mm:.1f} mm가 작업 범위 X, Y 밖입니다. {PLACE_FROM}~6번은 X, Y 범위를 검사하지 않았습니다. 그 자리의 높이와 주변이 비었는지 눈으로 확인하세요.")


def checked_path(raw: dict, target: dict, offset: dict | None, place: dict, name: str, label: str, limits: robot_io.Limits) -> list[tuple]:
    """경로를 만들어 화면에 내고 검사한다. 로봇에 연결하지 않는다."""
    path = make_path(target, place, limits.tool_rotation_deg)
    print(f"경로: {name} → 놓을 곳 {label}  (옮길 때 높이 Z {SAFE_Z_MM:.0f} mm, 윗면 위 {DOWN_MM:.0f} mm까지 내려간다)")
    show_plan(raw, target, offset, place, name, label)
    print_path(path, print_grip(raw, limits))
    try:
        check_path(path, limits)
    except robot_io.SafetyError as e:
        raise SystemExit(f"안전 검사: {e} 아무 경유점으로도 움직이지 않았습니다.") from None
    print_passed(path, limits)
    return path


def show_simulation(robot, real: bool, limits: robot_io.Limits, path: list[tuple], tops: list[tuple] | None = None) -> None:
    """움직이기 전에 화면 속 로봇으로 경로를 구간마다 보여 준다(path_sim.py). 그릴 수 없으면 이유만 출력하고 넘어간다.

    tops는 회색 공으로 그릴 물체 윗면과 놓을 곳 윗면이다. 비우면 2번·5번에서 DOWN_MM을 뺀 자리를 쓴다(gripper은 집는 깊이가 있어 직접 준다)."""
    if not Path(__file__).with_name("path_sim.py").exists():  # gripper에서 불러도 이 파일 옆에서 찾는다
        print("시뮬레이션: path_sim.py가 없어 창을 띄우지 않습니다. git pull로 code 폴더를 다시 받으세요.")
        return
    if tops is None:
        tops = [(pose.x_mm, pose.y_mm, pose.z_mm - DOWN_MM) for _, pose, _ in (path[1], path[4])]
    importlib.import_module("path_sim").show(robot_io, robot, real, limits, path, tops, JAW_OFFSET_FROM_TOOL_X_DEG)


def run_path(real: bool, measure: bool, limits: robot_io.Limits, path: list[tuple], raw: dict, info: dict, recheck: Callable[[], None], sim: bool = False) -> list[float]:
    """로봇에 연결해 경로를 한 번 돌고 홈 포즈로 돌아온다. 경유점마다 걸린 시간(s)을 돌려준다. 멈춰도 연결은 닫고, 이동을 시작했으면 로그를 남긴다.

    recheck는 실제 장비에서 Enter를 받은 뒤 부른다(값 파일이 그대로인지 다시 본다). 실제 장비이거나 sim이면 움직이기 전에 시뮬레이션 창을 먼저 보여 준다.
    """
    robot = None
    where = "로봇 연결"  # 멈춘 곳을 알려 주는 말
    times: list[float] = []
    home_ok = False  # 6번 뒤 홈 포즈 복귀까지 끝났는가. 완주는 홈 복귀까지다
    started = False  # 첫 이동을 시작했는가. 시작 전에 멈춘 실행(Enter를 받지 못함 등)은 로그에 남기지 않는다
    try:
        robot = robot_io.connect(real, limits)  # 실제 장비면 펜던트 브리지 스크립트가 접속할 때까지 기다린다
        if real or sim:
            where = "움직이기 전 시뮬레이션"
            show_simulation(robot, real, limits, path)
        where = "홈 포즈 확인"
        if real:
            input("위 경로를 확인했고, 비상정지 버튼 옆에 한 사람이 서 있고 로봇 주변이 비었으면 Enter > ")
            recheck()
        robot_io.require_home(robot, limits)  # 사진을 찍은 홈 포즈에서 출발한다. 아니면 홈으로 돌려놓고 멈춘다
        started = True
        for n, (step, pose, speed) in enumerate(path, 1):
            where = f"경유점 {n}({step})로 가는 중"
            start = time.monotonic()
            robot_io.move_to(robot, limits, pose, speed, xy_free=n >= PLACE_FROM)
            times.append(time.monotonic() - start)
            if real:
                print(f"  {n} {step} 도착 {times[-1]:.1f} s")
            if measure and n == 2:
                input("  2번 집는 높이에 멈췄다. 끝단 바로 아래와 물체 중심 표시의 어긋남(X, Y mm)을 자로 재고 Enter > ")
        where = "홈 포즈로 돌아오는 중"
        robot_io.move_home(robot, limits, xy_free=True)  # 6번 뒤 관절 이동으로 홈 포즈에 돌아온다. 6번(놓을 곳 위)은 작업 범위 X, Y 밖일 수 있다
        home_ok = True
    except robot_io.SafetyError as e:
        raise SystemExit(f"안전 검사: {e}\n{where}에 멈췄습니다. 다음 동작으로 가지 않습니다.") from None
    finally:
        if robot is not None:
            robot.close()
        if started:
            append_log(real, raw, path, times, home_ok, info)
    return times


def main() -> None:
    real, nooffset, as_name, measure, sim = parse_args(sys.argv[1:])
    check_blanks()
    raw, offset, target, place, name, label, limits = load_inputs(real, nooffset, as_name)
    path = checked_path(raw, target, offset, place, name, label, limits)
    dx, dy = (0.0, 0.0) if offset is None else (offset["dx_mm"], offset["dy_mm"])
    info = {"place": label, "offset_used": int(offset is not None), "offset_dx_mm": dx, "offset_dy_mm": dy, "measure": int(measure)}
    times = run_path(real, measure, limits, path, raw, info, lambda: check_unchanged(raw, offset, nooffset), sim)
    print("완주: 경유점 6개를 모두 지나 홈 포즈로 돌아왔습니다.")
    if real:
        expected = sum(s for s in segment_seconds(path) if s is not None)
        print(f"2~6번 합계: 예상 {expected:.1f} s, 실제 {sum(times[1:]):.1f} s")


if __name__ == "__main__":
    main()


# ---- src/settings.json의 「move_path」 값으로 덮어쓴다. 파일이 없으면 이 파일 값 그대로 ----
def _apply_settings() -> None:
    import json as _json
    from pathlib import Path as _Path
    p = _Path(__file__).resolve().parent.parent / "settings.json"
    try:
        cfg = _json.loads(p.read_text(encoding="utf-8")).get("move_path", {})
    except (OSError, ValueError):
        return
    for k, v in cfg.items():
        if k in globals():
            globals()[k] = tuple(v) if isinstance(globals()[k], tuple) and isinstance(v, list) else v


_apply_settings()
