"""— 지금 로봇 자세를 홈 포즈로 robot.json에 저장한다.

홈 포즈 = 사진을 찍는 로봇 자세. 카메라는 로봇 손목에 달려 있어(eye-in-hand) 로봇이 움직이면 카메라도 움직인다.
그래서 사진과 T_base_cam은 같은 로봇 자세(홈 포즈)에서 찍고 계산한 것이어야 한다. 이동은 늘 이 자세에서 시작하고 끝난다.
담당자가 펜던트로 끝단이 수직으로 아래를 보고 작업 범위가 화면에 다 들어오는 자세를 잡아 두었다.
손-눈 보정 결과 eye_in_hand.json(python handeye.py real이 만든다)을 src/calibration에 두고 real로 실행하면
T_base_cam = T_base_tool(홈 포즈) @ T_flange_cam을 계산해 T_base_cam.json도 만든다("setup": "eye_in_hand").
T_flange_cam은 카메라 → 플랜지 행렬(mm)이다. 펜던트의 TCP 설정이 0이라 로봇이 보고하는 끝단 자세가 플랜지 자세이므로 T_tcp_cam이 아니라 이 값을 쓴다.
카메라는 6번 축 앞 링크에 달려 있어 6번 축을 돌려도 따라 돌지 않는다. 그래서 홈 포즈의 6번 축 각도가 보정 때(joint6_deg)와 다르면
그 차이만큼 T_flange_cam을 플랜지 Z축으로 되돌려 쓴다(joint6_sign). 홈 포즈의 6번 축 각도는 보정 때 찍은 범위(joint6_range_deg) 안이어야 한다.

실행: python save_home.py         연습 로봇이 서 있는 자세로 저장
      python save_home.py real    실제 로봇 (상태만 읽는다. 로봇은 움직이지 않고 펜던트 스크립트도 필요 없다)
필요: robot.json (연습이면 make_sample.py가 만든다. real이면 robot_template.json으로 이 코드가 만든다)
결과: robot.json의 home_joints_deg, home_tool_pose. eye_in_hand.json이 있고 real이면 T_base_cam.json도
      T_base_cam.json을 새로 저장하기 전에 옛 base_target.json과 offset.json을 지운다. 옛 T_base_cam으로 계산한 자리와 보정값으로 로봇이 가지 않게 to_base.py부터 다시 하게 한다
      그때 intrinsics.json과 vision 빈 작업대 depth(../vision/captures/floor_depth.tiff)가 있으면 robot.json의 z_min_mm, workspace_mm도 채운다
연습 실행(인자 없음)은 실제 장비 값 파일(practice가 false인 robot.json)을 덮어쓰지 않는다. 화면에 읽은 값만 보여 준다.
"""

import json
import math
import sys
from datetime import date, datetime
from pathlib import Path

import cv2
import numpy as np

import robot_io

HAND_EYE_PATH = Path("eye_in_hand.json")  # 있으면 카메라가 손목에 달린 것으로 보고 real 실행에서 T_base_cam.json도 만든다
EXTRINSIC_PATH = Path("T_base_cam.json")
BASE_PATH = Path("base_target.json")  # to_base.py가 T_base_cam.json으로 계산한 물체 자리. T_base_cam.json을 새로 저장하면 지운다
OFFSET_PATH = Path("offset.json")  # make_offset.py가 그 자리로 간 5회의 오차로 만든 보정값. base_target.json과 함께 지운다
MOVE_LOG = Path("captures") / "move_log.csv"  # move_above.py의 이동 기록. make_offset.py가 여기서 5회를 읽으므로 T_base_cam.json을 새로 저장하면 이름을 바꿔 둔다
TEMPLATE_PATH = Path("robot_template.json")  # 실제 장비 robot.json 양식. real 실행에서 robot.json이 없거나 연습 파일이면 이것으로 만든다
INTRINSICS_PATH = Path("intrinsics.json")
FLOOR_PATH = Path("../vision/captures/floor_depth.tiff")  # vision capture_scene.py가 홈 포즈에서 찍은 빈 작업대 depth
TABLE_MARGIN_MM = 40.0  # 손가락 끝은 작업대 면에서 이만큼 위까지만 내려간다. 담당자 장비 값(z_min 38 mm, 작업대 면 −2 mm)의 차이
VERTICAL_TOL_DEG = 2.0  # 끝단 Z축이 바로 아래(−Z)에서 이 각도 안이면 수직으로 본다
TOOL_CAM_MIN_MM = 10.0  # 카메라는 끝단에서 이보다 멀리 달려 있다. 이동 성분이 모두 이보다 작으면 m 단위로 적힌 것으로 본다


def pose_matrix(pose: robot_io.Pose) -> np.ndarray:
    """끝단 위치·자세 → 4×4 T_base_tool. 자세는 베이스 X, Y, Z축 차례로 rx, ry, rz만큼 돈다(R = Rz @ Ry @ Rx). app calib.py가 보정 계산에 쓴다."""
    rx, ry, rz = (math.radians(a) for a in pose.rotation_deg)
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    r_x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    r_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    r_z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    t = np.eye(4)
    t[:3, :3] = r_z @ r_y @ r_x
    t[:3, 3] = (pose.x_mm, pose.y_mm, pose.z_mm)
    return t


def load_flange_cam(joints) -> np.ndarray:
    """eye_in_hand.json의 T_flange_cam을 지금 6번 축 각도(joints[5])에 맞춰 낸다. 6번 축 값이 없는 옛 파일은 그대로 낸다."""
    try:
        data = json.loads(HAND_EYE_PATH.read_text(encoding="utf-8"))
    except ValueError:
        raise SystemExit("eye_in_hand.json이 깨져 있습니다. 받은 파일을 다시 복사하세요. 저장하지 않았습니다.") from None
    t = np.array(data.get("T_flange_cam"), dtype=float)
    if t.shape != (4, 4) or not np.allclose(t[3], [0, 0, 0, 1]):
        raise SystemExit("eye_in_hand.json의 T_flange_cam은 4×4 행렬이고 마지막 줄이 [0, 0, 0, 1]이어야 합니다. 저장하지 않았습니다.")
    if not np.allclose(t[:3, :3] @ t[:3, :3].T, np.eye(3), atol=1e-3) or not np.isclose(np.linalg.det(t[:3, :3]), 1.0, atol=1e-3):
        raise SystemExit("eye_in_hand.json의 T_flange_cam 방향 R(왼쪽 위 3×3)이 회전 행렬이 아닙니다. 저장하지 않았습니다.")
    if np.abs(t[:3, 3]).max() < TOOL_CAM_MIN_MM:
        raise SystemExit(f"eye_in_hand.json의 T_flange_cam 이동 성분이 모두 {TOOL_CAM_MIN_MM:.0f}보다 작습니다. m 단위로 보입니다. 이동 성분이 mm인 파일이 필요합니다. 저장하지 않았습니다.")
    sign, ref, span = data.get("joint6_sign"), data.get("joint6_deg"), data.get("joint6_range_deg")
    if sign is None:
        print("eye_in_hand.json에 6번 축 값(joint6_sign)이 없습니다. 카메라가 플랜지와 함께 도는 것으로 계산합니다. 카메라가 6번 축 앞 링크에 달려 있으면 python handeye.py real로 다시 보정하세요.")
        return t
    if sign not in (1, -1, 0) or not isinstance(ref, (int, float)) or not isinstance(span, list) or len(span) != 2:
        raise SystemExit("eye_in_hand.json의 joint6_sign, joint6_deg, joint6_range_deg를 읽지 못했습니다. python handeye.py solve로 파일을 다시 만드세요. 저장하지 않았습니다.")
    if sign == 0:
        return t
    joint6 = joints[5]
    if not span[0] - robot_io.HOME_TOL_DEG <= joint6 <= span[1] + robot_io.HOME_TOL_DEG:
        raise SystemExit(f"지금 6번 축 각도 {joint6:.1f}°가 보정 때 찍은 범위 {span[0]:.1f}~{span[1]:.1f}° 밖입니다. 이 각도에서는 카메라 위치를 확인하지 못했습니다. 6번 축을 범위 안으로 돌리거나, 이 각도에서 쌍을 더 찍어 python handeye.py real로 다시 보정하세요. 저장하지 않았습니다.")
    turn = math.radians(-sign * (joint6 - ref))  # 6번 축이 보정 때보다 더 돈 만큼 플랜지만 돌았다. 카메라는 그대로다
    back = np.eye(4)
    back[:2, :2] = [[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]]
    print(f"6번 축: 보정 때 {ref:.1f}°, 지금 {joint6:.1f}°. 그 차이만큼 T_flange_cam을 플랜지 Z축으로 돌려 씁니다(카메라는 6번 축을 따라 돌지 않는다).")
    return back @ t


def wrist_extrinsic(pose: robot_io.Pose, joints) -> np.ndarray:
    """손목 카메라의 T_base_cam = T_base_tool(홈 포즈) @ T_flange_cam. 고정 카메라 보정 파일이 함께 있으면 어느 쪽이 맞는지 알 수 없어 멈춘다."""
    old = json.loads(EXTRINSIC_PATH.read_text(encoding="utf-8")) if EXTRINSIC_PATH.exists() else {}
    if old.get("practice") is False and old.get("setup") == "eye_to_hand":
        raise SystemExit("eye_in_hand.json(손목 카메라)과 고정 카메라로 만든 T_base_cam.json이 함께 있습니다. 카메라가 손목에 달려 있으면 T_base_cam.json을, 고정돼 있으면 eye_in_hand.json을 지운 뒤 다시 실행하세요. 저장하지 않았습니다.")
    t_base_tool = pose_matrix(pose)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -t_base_tool[2, 2]))))  # 끝단 Z축과 바로 아래(−Z) 사이 각도
    if tilt > VERTICAL_TOL_DEG:
        raise SystemExit(f"끝단이 수직에서 {tilt:.1f}° 기울어 있습니다(허용 {VERTICAL_TOL_DEG:.0f}°). 담당자가 펜던트로 rx 180, ry 0에 맞춘 뒤 다시 실행하세요. 저장하지 않았습니다.")
    t_base_cam = np.round(t_base_tool @ load_flange_cam(joints), 6) + 0.0  # + 0.0은 -0.0을 0.0으로 바꾼다
    print(f"손목 카메라: T_base_cam = T_base_tool(홈) @ T_flange_cam. 카메라 위치(베이스) X {t_base_cam[0, 3]:.1f}  Y {t_base_cam[1, 3]:.1f}  Z {t_base_cam[2, 3]:.1f} mm")
    return t_base_cam


def lab_robot_json() -> tuple[dict, bool]:
    """real 실행에서 쓸 robot.json 내용과, 실제 장비 양식에서 새로 만든 것인지. 없거나 연습 파일이면 양식을 쓰고 실제 장비 파일(practice가 true가 아닌 것)은 그대로 쓴다."""
    path = robot_io.ROBOT_PATH
    try:
        data = json.loads(path.read_text(encoding="utf-8")) if path.exists() else None
    except ValueError:
        raise SystemExit("robot.json이 깨져 있습니다. 파일을 지운 뒤 python save_home.py real을 다시 실행하세요.") from None
    fresh = data is None or data.get("practice") is True
    if fresh:
        data = json.loads(TEMPLATE_PATH.read_text(encoding="utf-8"))
    if not data.get("ip"):
        raise SystemExit("robot.json의 ip가 비어 있습니다. 펜던트 SW Configuration → Network에 나오는 로봇 IP를 넣으세요.")
    return data, fresh


def read_real(ip: str) -> tuple[robot_io.Pose, tuple[float, ...]]:
    """실제 로봇의 끝단 자세와 관절값을 읽는다. 로봇은 움직이지 않으므로 robot.json의 안전값이 아직 비어 있어도 읽는다."""
    try:
        robot = robot_io.RealRobot(ip, False)
        try:
            robot.wait_ready()
            return robot.tool_pose(), robot.joints_deg()
        finally:
            robot.close()
    except robot_io.SafetyError as e:
        raise SystemExit(f"로봇 연결 실패: {e} robot.json의 ip({ip})가 펜던트 SW Configuration → Network의 로봇 IP와 같은지 보세요.") from None


def detect_limits(t_base_cam: np.ndarray, pose: robot_io.Pose, tool_offset_mm: float) -> dict | None:
    """손목 카메라가 홈 포즈에서 찍은 빈 작업대로 손가락 끝의 최저 높이와 작업 범위를 정한다. 재료가 없거나 값이 맞지 않으면 None.

    X, Y = 사진 네 귀퉁이가 작업대에 닿는 점을 감싸는 범위. Z = 작업대 면 + TABLE_MARGIN_MM부터 홈 포즈의 손가락 끝 높이까지.
    빈 작업대 depth를 지금 홈 포즈가 아닌 자세에서 찍었으면 값이 틀린다. 코드는 이 차이를 잡지 못한다.
    """
    k = json.loads(INTRINSICS_PATH.read_text(encoding="utf-8")) if INTRINSICS_PATH.exists() else {}
    floor = cv2.imread(str(FLOOR_PATH), cv2.IMREAD_UNCHANGED) if FLOOR_PATH.exists() else None
    if k.get("practice") is not False or floor is None or floor.ndim != 2:
        print(f"작업 범위를 정하지 못했습니다: 실제 카메라의 intrinsics.json(python save_intrinsics.py)과 빈 작업대 depth({FLOOR_PATH.as_posix()}, src/vision에서 python capture_scene.py)가 필요합니다.")
        return None
    v, u = np.mgrid[0 : floor.shape[0] : 8, 0 : floor.shape[1] : 8]
    z = floor[v, u].astype(float)
    keep = np.isfinite(z) & (z > 0)
    if not keep.any():
        print(f"작업 범위를 정하지 못했습니다: {FLOOR_PATH.as_posix()}에 잰 depth가 없습니다. 빈 작업대를 다시 찍으세요.")
        return None

    def to_base(u, v, z) -> np.ndarray:  # 픽셀과 depth(mm) → 베이스 좌표 (3×N)
        cam = np.stack([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z, np.ones_like(z)])
        return (t_base_cam @ cam)[:3]

    table_z = float(np.median(to_base(u[keep], v[keep], z[keep])[2]))
    h, w = floor.shape
    corners = to_base(np.array([0.0, w - 1, 0, w - 1]), np.array([0.0, 0, h - 1, h - 1]), np.full(4, float(np.median(z[keep]))))
    z_min, z_max = table_z + TABLE_MARGIN_MM, pose.z_mm - tool_offset_mm
    if z_max <= z_min:
        print(f"작업 범위를 정하지 못했습니다: 홈 포즈의 손가락 끝 높이 Z {z_max:.1f} mm가 최저 높이 Z {z_min:.1f} mm(작업대 면 Z {table_z:.1f} + {TABLE_MARGIN_MM:.0f}) 이하입니다. robot.json의 tool_offset_mm({tool_offset_mm:.0f})과 빈 작업대 depth를 찍은 자세를 확인하세요.")
        return None
    box = {"x": [round(float(corners[0].min()), 1), round(float(corners[0].max()), 1)], "y": [round(float(corners[1].min()), 1), round(float(corners[1].max()), 1)], "z": [round(z_min, 1), round(z_max, 1)]}
    print(f"작업대 면 Z {table_z:.1f} mm → 최저 높이 {box['z'][0]} mm, 작업 범위 X {box['x'][0]}~{box['x'][1]}  Y {box['y'][0]}~{box['y'][1]}  Z {box['z'][0]}~{box['z'][1]} mm (손가락 끝 기준, tool_offset_mm {tool_offset_mm:.0f})")
    return {"z_min_mm": box["z"][0], "workspace_mm": box}


def save_home(real: bool, joints: tuple[float, ...], pose: robot_io.Pose, vertical: bool, found: dict | None = None) -> None:
    """robot.json에 홈 포즈를 저장한다. 연습 실행은 실제 장비 값 파일(practice가 true가 아닌 것)을 덮지 않는다.

    vertical(끝단이 수직인 것을 확인했다)이면 tool_rotation_deg를 지금 자세로 바꾼다(홈 포즈를 다시 저장하면 경로 자세도 새 홈 포즈를 따른다). found(detect_limits 결과)가 있으면 함께 적는다.
    """
    robot_path = robot_io.ROBOT_PATH
    data = json.loads(robot_path.read_text(encoding="utf-8"))
    if not real and data.get("practice") is not True:
        print(f"저장하지 않음: {robot_path.as_posix()} (실제 장비 값 파일입니다. 연습 자세의 값으로 덮지 않습니다. 실제 로봇에서 저장하려면 python save_home.py real)")
        return
    old_home = data.get("home_joints_deg")
    if old_home and max(abs(a - b) for a, b in zip(joints, old_home)) > robot_io.HOME_TOL_DEG:
        print("홈 포즈가 바뀌었습니다. 손목 카메라면 vision 바닥 depth와 촬영부터 다시 하고, 고정 카메라면 새 자세에서 로봇 팔이 사진에 찍히지 않는지 확인하세요.")
    data["home_joints_deg"] = [round(a, 3) for a in joints]
    data["home_tool_pose"] = [round(a, 2) for a in (pose.x_mm, pose.y_mm, pose.z_mm, *pose.rotation_deg)]
    if vertical:
        data["tool_rotation_deg"] = [round(a, 2) for a in pose.rotation_deg]
    data.update(found or {})
    robot_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"저장: {robot_path.as_posix()} (home_joints_deg, home_tool_pose)")
    if real and (data.get("z_min_mm") is None or None in (data.get("workspace_mm") or {}).get("x", [None])):
        print("robot.json의 z_min_mm, workspace_mm이 아직 비어 있습니다. 이 값을 채우기 전에는 실제 로봇이 움직이지 않습니다. 위 안내대로 준비한 뒤 python save_home.py real을 다시 실행하세요.")


def remove_stale() -> None:
    """옛 T_base_cam.json으로 만든 base_target.json과 offset.json을 지우고, 옛 이동 기록 move_log.csv는 이름을 바꿔 둔다. 못 하면 멈춘다.

    이동 기록을 그대로 두면 make_offset.py가 옛 5회로 offset.json을 다시 만든다.
    """
    if MOVE_LOG.exists():  # 먼저 한다. 여기서 멈추면 아무 파일도 지우지 않은 상태다
        kept = MOVE_LOG.with_name(f"move_log_old_{datetime.now():%m%d_%H%M%S}.csv")
        try:
            MOVE_LOG.rename(kept)
        except OSError:
            raise SystemExit(f"{MOVE_LOG.as_posix()}의 이름을 바꾸지 못했습니다. 이 파일을 연 프로그램(엑셀 등)을 닫고 다시 실행하세요. 저장하지 않았습니다.") from None
        print(f"옮김: {MOVE_LOG.as_posix()} → {kept.name} (옛 T_base_cam.json으로 한 이동 기록입니다. 저장이 끝나면 5회를 다시 하고 submit.py의 ERROR_DX_MM, ERROR_DY_MM도 새로 잰 값으로 바꾸세요.)")
    for path, redo in ((BASE_PATH, "python to_base.py를 다시 실행하세요"), (OFFSET_PATH, "5회 측정과 python make_offset.py를 다시 하세요")):
        if not path.exists():
            continue
        try:
            path.unlink()
        except OSError:
            raise SystemExit(f"{path.name}을 지우지 못했습니다. 이 파일을 연 프로그램을 닫고 다시 실행하세요. 저장하지 않았습니다.") from None
        print(f"지움: {path.name} (옛 T_base_cam.json으로 만든 값입니다. 저장이 끝나면 {redo}.)")

def main() -> None:
    if sys.argv[1:] not in ([], ["real"]):
        raise SystemExit(f"모드는 소문자 real만 쓴다. '{' '.join(sys.argv[1:])}'는 쓸 수 없다. 연습은 python save_home.py, 실제 장비는 python save_home.py real")
    real = sys.argv[1:] == ["real"]
    if not Path("save_home.py").exists():
        raise SystemExit("터미널이 src/calibration 폴더가 아닙니다. cd src/calibration로 옮긴 뒤 다시 실행하세요.")
    if real:
        data, fresh = lab_robot_json()
        pose, joints = read_real(data["ip"])
    else:
        pose, joints = robot_io.read_now(False, robot_io.load_limits())
    print(f"지금 끝단: X {pose.x_mm:.1f}  Y {pose.y_mm:.1f}  Z {pose.z_mm:.1f} mm  자세 ({', '.join(f'{a:.1f}' for a in pose.rotation_deg)})°")
    print(f"지금 관절: ({', '.join(f'{a:.1f}' for a in joints)})°")
    old = json.loads(EXTRINSIC_PATH.read_text(encoding="utf-8")) if EXTRINSIC_PATH.exists() else {}
    if real and not HAND_EYE_PATH.exists() and old.get("setup") == "eye_in_hand":  # 홈 포즈만 바꾸고 옛 행렬을 남기지 않게 막는다
        raise SystemExit("T_base_cam.json은 손목 카메라로 만든 파일인데 src/calibration에 eye_in_hand.json이 없습니다. 홈 포즈를 다시 저장하면 이 행렬도 다시 만들어야 합니다. eye_in_hand.json을 src/calibration에 두고 다시 실행하세요. 저장하지 않았습니다.")
    t_base_cam = wrist_extrinsic(pose, joints) if real and HAND_EYE_PATH.exists() else None
    if t_base_cam is not None:  # 새 값을 저장하기 전에 지운다. 지우지 못하면 여기서 멈춰 새 행렬과 옛 자리, 옛 보정값이 함께 남지 않는다
        remove_stale()
    if real and fresh:  # 로봇에 연결되고 검사를 통과한 뒤에만 연습 파일을 실제 장비 파일로 바꾼다
        robot_io.ROBOT_PATH.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"robot.json을 실제 장비 양식(robot_template.json)으로 만들었습니다. 로봇 IP {data['ip']}")
    found = detect_limits(t_base_cam, pose, float(data.get("tool_offset_mm") or 0.0)) if t_base_cam is not None else None
    save_home(real, joints, pose, t_base_cam is not None, found)
    if t_base_cam is not None:
        EXTRINSIC_PATH.write_text(json.dumps({"practice": False, "setup": "eye_in_hand", "date": date.today().isoformat(), "T_base_cam": t_base_cam.tolist()}, indent=2), encoding="utf-8")
        print("저장: T_base_cam.json (손목 카메라, setup eye_in_hand)")


if __name__ == "__main__":
    main()
