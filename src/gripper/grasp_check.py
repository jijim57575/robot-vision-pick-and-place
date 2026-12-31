"""gripper — 집기 전 검사. 그리퍼(JEGK, 턱 3개)가 내려가기 전에 세 턱이 내려갈 자리가 비었는지, 닫히면서 물체에 먼저 닿는지 vision 장면 depth로 본다.

  check(...)           걸리면 SystemExit으로 멈추고, 통과하면 화면에 낼 한 줄을 돌려준다
  checked_depth(...)   집는 깊이(GRIP_DEPTH_MM)가 작업대나 턱 받침에 닿는 값이면 SystemExit으로 멈춘다
  lower_to_depth(...)  경로의 집는 높이·놓는 높이를 윗면 − 깊이로 바꾼다
- 턱 자리: 물체 가운데에서 턱 방향으로 (다 벌린 안쪽 지름 ÷ 2)부터 턱 두께만큼, 턱 방향에 직각으로 턱 폭만큼인 네모
- 턱 자리에 집는 높이(턱 끝 Z)보다 높은 점이 있으면 걸린다. 그 점이 목표 물체 마스크 안이면 물체가 벌어지는 폭보다 넓은 것이고, 밖이면 옆에 다른 것이 있는 것이다
- 턱 자리에 잰 depth가 하나도 없으면(그림자, 사진 밖) 비었는지 모르므로 멈춘다
- 닫히는 길: 턱 자리 안쪽 끝에서 다 닫은 자리(다 닫은 안쪽 지름 ÷ 2)까지, 폭은 턱 폭. 턱은 바깥에서 가운데로 오므라들므로 이 길에서 집는 높이보다 높은 점 중 가장 바깥 점에 먼저 닿는다.
  그 점이 목표 물체 마스크 밖이면 다른 것에 먼저 닿는 것이고, 높은 점이 하나도 없으면 다 닫아도 닿지 않는 것이다. 둘 다 멈춘다. 물체는 움직이지 않는다고 보고 판정한다.
  GRIP_DEPTH_MM이 비어 턱이 물체 위에서 닫힐 때는 닿지 않는 것이 맞으므로 다른 것에 먼저 닿는지만 본다
- 물체 가운데는 calibration base_target.json의 x_mm, y_mm(offset.json 보정 전)을 쓴다. 사진 속 점들과 같은 좌표라야 하기 때문이다
- 픽셀 → 카메라 좌표 → 베이스 좌표 식은 calibration to_base.py와 같다. 그 파일은 불러올 때 명령줄 인자를 읽어서 여기에 식을 따로 둔다
- 보지 않는 것: 위치 오차, 팔과 손목이 닿는 곳, 카메라에 보이지 않는 면(가려진 옆면, 튀어나온 부분의 아래, 물체에 가려 depth가 빈 곳에 있는 옆 물체)
- 통과 줄에 세 턱의 방향을 적는다. JAW_OFFSET_FROM_TOOL_X_DEG가 실물과 다르면 엉뚱한 자리를 본 것이므로 실물 턱과 눈으로 견준다
- 검사할 때마다 위에서 본 그림(XY 평면)을 gripper/captures/grasp_check.png에 남긴다. 턱 자리 네모가 초록이면 비었고 빨강이면 걸렸다. 닫히는 길 선이 빨강이면 그 턱은 물체에 먼저 닿지 않는다
실행: 단독 실행 없음. pick_place.py real과 픽앤플레이스 앱(pick_engine.py)이 부른다
읽는 파일(code_dir 기준): vision/target.json과 그 안의 depth·mask 경로, calibration/intrinsics.json, calibration/T_base_cam.json
쓰는 파일(code_dir 기준): gripper/captures/grasp_check.png
"""

import dataclasses
import json
import math
from pathlib import Path

import cv2
import numpy as np

JAW_COUNT = 3  # JEGK의 턱 수. 턱 사이 각도는 360° ÷ JAW_COUNT
FLOOR_CLEAR_MM = 5.0  # 집을 때 손가락 끝을 작업대에서 이만큼은 띄운다
VIEW_PX_PER_MM = 3.0  # 위에서 본 그림의 배율
VIEW_MARGIN_MM = 30.0  # 턱 자리 바깥으로 더 그리는 폭
MASK_GROW_PX = 25  # 3D 카메라가 물체 가장자리 한쪽에 높이를 몇 mm 번지게 재서 물체 자신의 테두리를 「다른 것」으로 보던 문제 때문에 마스크를 이만큼(약 4.5 mm) 넓힌다. 0이면 원래대로
EDGE_TOL_MM = 5.0  # 닫히는 길에서 물체 가장자리보다 이만큼 안쪽까지 바깥에 있는 점은 물체 테두리로 본다
CLOSE_MARGIN_MM = 6.0  # 닫히는 길 검사에서 가장자리 번짐 허용
VIEW_BLOCKED, VIEW_CLEAR = (0, 0, 255), (0, 160, 0)  # 턱 자리 네모 색(BGR): 걸림 빨강, 빔 초록. 닫히는 길 선도 걸리면 같은 빨강이다


def _is_num(value) -> bool:
    """유한한 숫자인가. NaN은 크기 비교를 모두 빠져나가 검사를 통과하므로 여기서 거른다."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def checked_depth(depth, height_mm, jaw_length_mm: float | None, real: bool) -> float | None:
    """집는 깊이(손가락 끝이 물체 윗면 아래로 내려가는 mm)를 검사해 돌려준다. None이면 None(윗면 위에서 닫는다). 닿는 값이면 SystemExit.

    height_mm은 base_target.json의 물체 높이, jaw_length_mm은 gripper_io.py의 JAW_LENGTH_MM이다. 턱 길이를 재지 않았으면 실제 장비(real)에서는 멈추고 연습은 그 검사만 건너뛴다."""
    if depth is None:
        return None
    if not _is_num(depth) or depth <= 0:
        raise SystemExit("GRIP_DEPTH_MM은 0보다 큰 숫자여야 합니다. gripper은 gripper_io.py, 앱은 pick_settings.json에서 고칩니다. 물체별 값은 gripper_io.py의 GRIP_DEPTH_BY_CLASS에 있습니다.")
    if not _is_num(height_mm):
        raise SystemExit("base_target.json에 height_mm(물체 높이)가 없습니다. calibration to_base.py를 다시 실행하세요.")
    if depth > height_mm - FLOOR_CLEAR_MM:
        raise SystemExit(f"GRIP_DEPTH_MM {depth:g} mm가 물체 높이 {height_mm:.1f} mm − {FLOOR_CLEAR_MM:g} mm보다 깊어 손가락이 작업대에 닿습니다.")
    if jaw_length_mm is None:
        if real:
            raise SystemExit("gripper gripper_io.py의 JAW_LENGTH_MM이 비어 있습니다. 벌린 턱 끝에서 그 위로 가장 먼저 걸리는 곳(턱 받침이나 그리퍼 몸체 밑면)까지 자로 재서 넣으세요. 넣기 전에는 실제 장비에서 윗면 아래로 내려가지 않습니다.")
    elif not _is_num(jaw_length_mm) or jaw_length_mm <= 0:
        raise SystemExit("gripper gripper_io.py의 JAW_LENGTH_MM은 0보다 큰 숫자여야 합니다.")
    elif depth >= jaw_length_mm:
        raise SystemExit(f"GRIP_DEPTH_MM {depth:g} mm가 턱 길이 JAW_LENGTH_MM {jaw_length_mm:g} mm 이상이라 턱 받침이 물체 윗면에 닿습니다.")
    return float(depth)


def fit_depth(depth, height_mm):
    """물체가 낮으면 손가락이 작업대에 닿지 않는 만큼만 내려간다. 정한 깊이보다 깊어지지는 않는다. 5 mm도 못 물면 원래 값을 돌려줘 checked_depth가 멈추게 한다."""
    if not _is_num(depth) or not _is_num(height_mm):
        return depth
    fit = min(depth, height_mm - FLOOR_CLEAR_MM - 1)
    return fit if fit >= 5 else depth


def release_top(target_top_mm: float, place_top_mm: float) -> float:
    """놓을 때 물체 윗면이 갈 Z. 놓을 곳 높이(place.json z_mm)는 저장할 때 둔 물체의 윗면이라, 지금 물체가 더 크면 그 높이로는 물체를 작업대에 누른다.

    그래서 집은 자리의 윗면보다 낮게는 놓지 않는다. 놓을 곳이 더 높으면(받침 위 등) 저장한 높이를 그대로 쓴다."""
    return max(target_top_mm, place_top_mm)


def lower_to_depth(path: list[tuple], tops: dict[int, float], depth: float) -> list[tuple]:
    """tops에 있는 경유점 번호(1부터)의 Z를 그 자리 윗면 Z − depth로 바꾼 경로를 돌려준다. 나머지 경유점은 그대로다."""
    return [
        (name, dataclasses.replace(pose, z_mm=tops[n] - depth), speed) if n in tops else (name, pose, speed)
        for n, (name, pose, speed) in enumerate(path, 1)
    ]


def jaw_directions(jaw0_deg: float) -> list[float]:
    """세 턱이 베이스 XY에서 향하는 각도(−180~180°). jaw0_deg는 첫 턱의 각도다."""
    return [(jaw0_deg + n * 360.0 / JAW_COUNT + 180.0) % 360.0 - 180.0 for n in range(JAW_COUNT)]


def _read_json(path: Path, how: str) -> dict:
    if not path.exists():
        raise SystemExit(f"집기 전 검사: {path.as_posix()}이 없습니다. {how}")
    return json.loads(path.read_text(encoding="utf-8"))


def _read_image(path: Path) -> np.ndarray:
    if not path.exists():
        raise SystemExit(f"집기 전 검사: {path.as_posix()}이 없습니다. src/vision에서 python capture_scene.py와 python pick_target.py를 다시 실행하세요.")
    return cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_UNCHANGED)  # cv2.imread는 한글이 든 경로를 못 읽는다


def scene_points(code_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """vision 장면 depth에서 잰 픽셀을 모두 베이스 좌표 점(3×N, mm)으로 바꾼다. 둘째 값은 점마다 목표 물체 마스크 안인가(N개)."""
    d5, d6 = code_dir / "vision", code_dir / "calibration"
    target = _read_json(d5 / "target.json", "src/vision에서 python pick_target.py를 다시 실행하세요.")
    k = _read_json(d6 / "intrinsics.json", "src/calibration에서 python save_intrinsics.py를 실행하세요.")
    t = np.array(_read_json(d6 / "T_base_cam.json", "src/calibration에서 python save_home.py real을 실행하세요.").get("T_base_cam"), dtype=float)
    if "depth" not in target or "mask" not in target or t.shape != (4, 4) or any(key not in k for key in ("fx", "fy", "cx", "cy")):
        raise SystemExit("집기 전 검사: vision target.json의 depth·mask 경로, calibration intrinsics.json의 fx·fy·cx·cy, calibration T_base_cam.json의 4×4 행렬 중 빠진 것이 있습니다. vision pick_target.py와 calibration save_home.py real을 다시 실행하세요.")
    depth = _read_image(d5 / target["depth"])
    mask = _read_image(d5 / target["mask"]) > 0
    if MASK_GROW_PX > 0:
        size = 2 * MASK_GROW_PX + 1
        mask = cv2.dilate(mask.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))) > 0
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0))  # 빈 픽셀(NaN, 0)은 뺀다
    z = depth[v, u].astype(float)
    cam = np.stack([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z, np.ones_like(z)])
    return (t @ cam)[:3], mask[v, u]


BLIND_OPEN_PX, BLIND_PAD_PX, BLIND_STEP_PX = 41, 260, 4  # 타공판 구멍(약 25 px)보다 넓게 비어 있어야 못 재는 구역으로 본다. 사진 밖은 이만큼(약 50 mm)까지 채운다


def blind_area(code_dir: Path) -> np.ndarray | None:
    """카메라가 원래 높이를 못 재는 곳(빈 작업대를 찍어도 비는 사진 가장자리). 물체 그림자는 들어가지 않는다. 빈 작업대 사진이 없으면 None."""
    path = code_dir / "vision" / "captures" / "floor_depth.tiff"
    if not path.exists():
        return None
    floor = _read_image(path)
    blank = (~(np.isfinite(floor) & (floor > 0))).astype(np.uint8)
    pad = BLIND_OPEN_PX
    blank = cv2.copyMakeBorder(blank, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=1)
    return cv2.morphologyEx(blank, cv2.MORPH_OPEN, np.ones((pad, pad), np.uint8))[pad:-pad, pad:-pad] > 0


OUTSIDE_Z = 999.0  # 「사진 밖은 평지」를 끄면 사진 밖을 이 높이로 채운다. 무엇이 있는지 모르므로 손가락이 못 내려간다
OUTSIDE = "사진 밖이라 무엇이 있는지 모릅니다"


def outside_flat(code_dir: Path) -> bool:
    """작업자가 「사진 밖은 평지」를 켰는가. 켤 때 화면이 둘레에 물건이 없는지 확인받는다. 켠 적이 없으면 False."""
    try:
        return json.loads((code_dir / "app" / "pick_settings.json").read_text(encoding="utf-8")).get("OUTSIDE_FLAT") is True
    except (OSError, ValueError):
        return False


def flat_points(code_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """원래 높이를 못 재는 가장자리와 사진 밖을 채우는 점(3×N)과, 목표 물체인가(N개). 작업대는 평지이므로 작업대 높이로, 목표 물체가 보이는 곳은 물체 높이로 채운다.

    12/31 11:22: 사진 위쪽 가장자리의 테이프를 「물체 그림자」로 잘못 보고 집지 않았다."""
    blind = blind_area(code_dir)
    if blind is None:
        return np.empty((3, 0)), np.zeros(0, bool)
    floor = _read_image(code_dir / "vision" / "captures" / "floor_depth.tiff")
    target = _read_json(code_dir / "vision" / "target.json", "src/vision에서 python pick_target.py를 다시 실행하세요.")
    k = _read_json(code_dir / "calibration" / "intrinsics.json", "")
    t = np.array(_read_json(code_dir / "calibration" / "T_base_cam.json", "")["T_base_cam"], dtype=float)
    mask = _read_image(code_dir / "vision" / target["mask"]) > 0
    p = BLIND_PAD_PX
    wide = cv2.copyMakeBorder(blind.astype(np.uint8), p, p, p, p, cv2.BORDER_CONSTANT, value=1)[::BLIND_STEP_PX, ::BLIND_STEP_PX] > 0
    mine = cv2.copyMakeBorder(mask.astype(np.uint8), p, p, p, p, cv2.BORDER_CONSTANT, value=0)[::BLIND_STEP_PX, ::BLIND_STEP_PX] > 0
    v, u = np.nonzero(wide)
    own = mine[v, u]
    lift = lambda u, v, z: (t @ np.stack([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z, np.ones_like(z)]))[:3]  # noqa: E731
    fv, fu = np.nonzero(np.isfinite(floor[::16, ::16]) & (floor[::16, ::16] > 0))
    x, y, z = lift(fu * 16, fv * 16, floor[::16, ::16][fv, fu].astype(float))
    plane = np.linalg.lstsq(np.column_stack([x, y, np.ones_like(x)]), z, rcond=None)[0]  # 잰 작업대에 맞춘 평면. 카메라가 기울어 있어 거리 하나로는 채울 수 없다
    u, v = u * BLIND_STEP_PX - p, v * BLIND_STEP_PX - p
    ray, eye = lift(u, v, np.ones(len(u))) - t[:3, 3:4], t[:3, 3]
    down = lambda up: (plane[0] * eye[0] + plane[1] * eye[1] + plane[2] + up - eye[2]) / (ray[2] - plane[0] * ray[0] - plane[1] * ray[1])  # noqa: E731
    top = lift(np.array([target["u"]]), np.array([target["v"]]), np.array([float(target["z_top_mm"])]))[:, 0]
    tall = max(0.0, float(top[2] - plane @ [top[0], top[1], 1.0]))
    points = eye[:, None] + ray * np.where(own, down(tall), down(0.0))
    if not outside_flat(code_dir):  # 사진 안의 가장자리는 색 사진으로 보이므로 그대로 평지다
        points[2][(u < 0) | (v < 0) | (u >= mask.shape[1]) | (v >= mask.shape[0])] = OUTSIDE_Z
    return points, own


def _jaw_views(points: np.ndarray, x_mm: float, y_mm: float, jaw0_deg: float):
    """턱마다 (이름, 점마다 물체 가운데에서 턱 방향으로 잰 거리, 턱 방향에 직각으로 잰 거리)."""
    dx, dy = points[0] - x_mm, points[1] - y_mm
    for n, deg in enumerate(jaw_directions(jaw0_deg)):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        yield f"턱 {n + 1}({deg:.0f}° 방향)", dx * c + dy * s, dy * c - dx * s


def blocked_jaws(points: np.ndarray, in_target: np.ndarray, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float, open_d: float, thick: float, width: float) -> list[str]:
    """턱마다 턱 자리를 보고, 걸리거나 확인하지 못한 턱의 설명을 모아 돌려준다(모두 비었으면 빈 목록). jaw0_deg는 첫 턱이 베이스 XY에서 향하는 각도다."""
    found = []
    for name, along, across in _jaw_views(points, x_mm, y_mm, jaw0_deg):
        spot = (along >= open_d / 2) & (along <= open_d / 2 + thick) & (np.abs(across) <= width / 2)
        near = (along >= open_d / 2 - 10.0) & (along <= open_d / 2 + thick + 10.0) & (np.abs(across) <= width / 2 + 10.0) & in_target
        if not spot.any() and near.any():  # 목표 물체 바로 옆의 빈 곳은 물체 그림자일 수 있어 통과시키지 않는다
            found.append(f"{name} 자리가 목표 물체 바로 옆인데 잰 depth가 없어 확인하지 못했습니다(물체 그림자). 그리퍼를 더 벌리세요")
            continue
        if not spot.any():
            # 사진 밖·그림자처럼 잰 점이 하나도 없으면 빈 작업대로 보고 통과한다. 표시만 한다
            print(f"참고: {name} 자리에 잰 depth가 없어 빈 작업대로 보고 통과합니다(사진 밖이거나 그림자). 작업대 위에 다른 물건이 없는지 눈으로 보세요.")
            continue
        high = spot & (points[2] > grip_z_mm)
        if high.any() and points[2][high].max() >= OUTSIDE_Z:
            found.append(f"{name} 자리가 {OUTSIDE}")
            continue
        if high.any():
            wide = in_target[high].mean() > 0.5  # 걸린 점의 반 넘게가 목표 물체 마스크 안이면 물체 자신이 걸린 것
            what = f"물체가 그리퍼가 벌어지는 폭 {open_d:g} mm보다 넓습니다" if wide else "옆에 다른 것이 있습니다"
            found.append(f"{name} 자리에 Z {points[2][high].max():.1f} mm인 점이 있습니다. {what}")
    return found


NOTHING = "닿는 것이 없습니다"  # blocked_paths가 닫히는 길에 물체가 안 보일 때 쓰는 말


def blocked_paths(points: np.ndarray, in_target: np.ndarray, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float, open_d: float, width: float, closed_d: float) -> list[str]:
    """턱마다 닫히는 길(가운데에서 closed_d ÷ 2부터 open_d ÷ 2까지, 폭은 턱 폭)을 보고, 목표 물체에 먼저 닿지 않는 턱의 설명을 모아 돌려준다.

    턱은 바깥에서 가운데로 오므라들므로 길 위에서 집는 높이보다 높은 점 중 가장 바깥 점에 먼저 닿는다. 물체는 움직이지 않는다고 본다.
    목표 물체에 집는 높이보다 높은 점이 하나도 없으면(GRIP_DEPTH_MM이 비어 턱이 물체 위에서 닫힌다) 물체에 닿지 않는 것이 맞으므로 다른 것에 먼저 닿는지만 본다."""
    high = points[2] > grip_z_mm
    below_top = bool((high & in_target).any())
    found = []
    for name, along, across in _jaw_views(points, x_mm, y_mm, jaw0_deg):
        # 3D 카메라가 물체 가장자리를 몇 mm 덜 재므로, 다 닫은 자리보다 CLOSE_MARGIN_MM 안쪽까지 본다
        lane = np.flatnonzero(high & (along >= closed_d / 2 - CLOSE_MARGIN_MM) & (along < open_d / 2) & (np.abs(across) <= width / 2))
        if not lane.size:
            if below_top:
                found.append(f"{name}은 다 닫아도(가운데에서 {closed_d / 2:g} mm) 닿는 것이 없습니다. 물체가 지름 {closed_d:g} mm보다 가늘거나, 가운데에서 벗어났거나, 그 길의 depth가 비었습니다")
            continue
        first = lane[np.argmax(along[lane])]
        if points[2][first] >= OUTSIDE_Z:
            found.append(f"{name}이 닫히는 길이 {OUTSIDE}")
            continue
        if not in_target[first]:
            own = lane[in_target[lane]]
            if own.size and along[first] - along[own].max() <= EDGE_TOL_MM:  # 물체 가장자리 바로 바깥(번진 테두리)은 물체로 본다
                continue
            edge = f"물체 가장자리는 {along[own].max():.1f} mm" if own.size else "이 길에 집는 높이보다 높은 물체 부분은 없습니다"
            found.append(f"{name}이 닫히는 길에서 물체보다 먼저 닿는 다른 것이 가운데에서 {along[first]:.1f} mm에 있습니다({edge})")
    return found


def draw_view(points: np.ndarray, in_target: np.ndarray, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float, open_d: float, thick: float, width: float, found: list[str], closed_d: float, paths: list[str]) -> np.ndarray:
    """위에서 본 그림(XY 평면, 위쪽이 +X, 왼쪽이 +Y. motion place_map.png와 같다). 물체 가운데 둘레의 잰 점과 세 턱 자리를 그린다.

    집는 높이보다 높은 점은 목표 물체면 파랑, 다른 것이면 주황이고, 낮은 점은 회색, 잰 depth가 없는 곳은 흰색이다. 턱 자리 네모는 비었으면 초록, 걸렸거나 확인하지 못했으면(found에 있으면) 빨강이다.
    회색 원은 다 벌린 턱의 안쪽이고, 턱 자리에서 가운데 쪽으로 그은 선은 턱이 다 닫힐 때까지 가는 길이다. 그 턱이 목표 물체에 먼저 닿지 않으면(paths에 있으면) 선이 빨강이다.
    그림 위 띠에 색의 뜻을 영어로 적는다(cv2는 한글을 못 그린다)."""
    half = open_d / 2 + thick + VIEW_MARGIN_MM
    size = int(2 * half * VIEW_PX_PER_MM) + 1

    def px(x, y):  # (열, 행)
        return np.rint((half - (y - y_mm)) * VIEW_PX_PER_MM).astype(int), np.rint((half - (x - x_mm)) * VIEW_PX_PER_MM).astype(int)

    img = np.full((size, size, 3), 255, np.uint8)
    col, row = px(points[0], points[1])
    seen = (col >= 0) & (col < size) & (row >= 0) & (row < size)
    high = points[2] > grip_z_mm
    for keep, color in ((~high, (225, 225, 225)), (high & ~in_target, (0, 140, 255)), (high & in_target, (200, 120, 40))):
        layer = np.zeros((size, size), np.uint8)
        layer[row[seen & keep], col[seen & keep]] = 1
        img[cv2.dilate(layer, np.ones((3, 3), np.uint8)) > 0] = color  # 잰 점 사이가 1 mm쯤 떨어져 있어도 면으로 보이게 한다
    cv2.circle(img, (size // 2, size // 2), round(open_d / 2 * VIEW_PX_PER_MM), (150, 150, 150), 1)  # 다 벌린 턱의 안쪽 원
    cv2.drawMarker(img, (size // 2, size // 2), (0, 0, 0), cv2.MARKER_CROSS, 12, 1)
    near, far = open_d / 2, open_d / 2 + thick
    for n, deg in enumerate(jaw_directions(jaw0_deg)):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        corners = [px(x_mm + a * c - b * s, y_mm + a * s + b * c) for a, b in ((near, -width / 2), (far, -width / 2), (far, width / 2), (near, width / 2))]
        closed = closed_d / 2
        missed = any(line.startswith(f"턱 {n + 1}(") for line in paths)
        cv2.line(img, tuple(map(int, px(x_mm + near * c, y_mm + near * s))), tuple(map(int, px(x_mm + closed * c, y_mm + closed * s))), VIEW_BLOCKED if missed else (60, 60, 60), 2 if missed else 1)
        bad = any(line.startswith(f"턱 {n + 1}(") for line in found)
        cv2.polylines(img, [np.array(corners, np.int32)], True, VIEW_BLOCKED if bad else VIEW_CLEAR, 2)
        label = px(x_mm + (far + 12) * c, y_mm + (far + 12) * s)
        cv2.putText(img, str(n + 1), (int(label[0]) - 5, int(label[1]) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    notes = (
        "top view (XY): up +X, left +Y",
        f"grip Z {grip_z_mm:.1f} mm.  blue: object above it   orange: other above it",
        "gray: below grip Z   white: no depth",
        "box 1-3: where the open jaw goes down.  green: clear   red: blocked or unknown",
        "line: closing path.  red: touches another thing first, or touches nothing",
    )
    head = np.full((8 + 16 * len(notes), size, 3), 255, np.uint8)
    for n, text in enumerate(notes):
        cv2.putText(head, text, (6, 16 + 16 * n), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (60, 60, 60), 1)
    return np.vstack([head, img])


def check(code_dir: Path, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float, open_d: float | None, thick: float | None, width: float | None, closed_d: float | None, standing: bool = False) -> str:
    """세 턱 자리가 비었고 세 턱 모두 닫히면서 목표 물체에 먼저 닿으면 화면에 낼 한 줄을 돌려주고, 아니면 SystemExit.

    standing이면 집지 않고 앞에 서 보기만 한다. 사진 밖이라 닫히는 길에 물체가 안 보이는 것은 막지 않는다. 턱이 내려갈 자리는 그대로 본다.
    open_d, thick, width, closed_d는 gripper_io.py의 JAW_OPEN_DIAMETER_MM, JAW_THICK_MM, JAW_WIDTH_MM, JAW_CLOSED_DIAMETER_MM이다.

    어느 쪽이든 위에서 본 그림을 code_dir/gripper/captures/grasp_check.png에 남긴다."""
    if open_d is None or thick is None or width is None or closed_d is None:
        raise SystemExit("집기 전 검사: gripper_io.py의 JAW_OPEN_DIAMETER_MM, JAW_THICK_MM, JAW_WIDTH_MM, JAW_CLOSED_DIAMETER_MM 중 빈 값이 있습니다. 그리퍼 턱을 재서 넣으세요.")
    points, in_target = (np.concatenate(pair, axis=-1) for pair in zip(scene_points(code_dir), flat_points(code_dir)))
    found = blocked_jaws(points, in_target, x_mm, y_mm, grip_z_mm, jaw0_deg, open_d, thick, width)
    paths = blocked_paths(points, in_target, x_mm, y_mm, grip_z_mm, jaw0_deg, open_d, width, closed_d)
    if standing:
        paths = [p for p in paths if NOTHING not in p]
    view = code_dir / "gripper" / "captures" / "grasp_check.png"
    view.parent.mkdir(parents=True, exist_ok=True)
    cv2.imencode(".png", draw_view(points, in_target, x_mm, y_mm, grip_z_mm, jaw0_deg, open_d, thick, width, found, closed_d, paths))[1].tofile(view)  # cv2.imwrite는 한글이 든 경로에 못 쓴다
    where = "위에서 본 그림: gripper/captures/grasp_check.png"
    if found or paths:
        raise SystemExit(
            "집기 전 검사: " + " / ".join(found + paths) + ". 아무 경유점으로도 움직이지 않았습니다. "
            f"벌어지는 폭보다 넓거나 다 닫은 폭보다 가는 물체는 이 그리퍼로 집지 못합니다. 옆 물체는 치우고 vision 촬영부터 다시 하세요. {where}"
        )
    directions = ", ".join(f"{deg:.0f}°" for deg in jaw_directions(jaw0_deg))
    return (
        f"집기 전 검사 통과: 세 턱이 내려갈 자리(가운데에서 {open_d / 2:.1f}~{open_d / 2 + thick:.1f} mm, 베이스 기준 {directions} 방향)에 집는 높이 Z {grip_z_mm:.1f} mm보다 높은 것이 없습니다. "
        f"닫히는 길(가운데에서 {closed_d / 2:.1f} mm까지)에서 다른 것에 먼저 닿는 턱이 없습니다. "
        f"실물 그리퍼의 턱이 이 방향을 향하는지 눈으로 확인하세요. {where}"
    )


# ---- src/settings.json의 「grasp_check」 값으로 덮어쓴다. 파일이 없으면 이 파일 값 그대로 ----
def _apply_settings() -> None:
    import json as _json
    from pathlib import Path as _Path
    p = _Path(__file__).resolve().parent.parent / "settings.json"
    try:
        cfg = _json.loads(p.read_text(encoding="utf-8")).get("grasp_check", {})
    except (OSError, ValueError):
        return
    for k, v in cfg.items():
        if k in globals():
            globals()[k] = tuple(v) if isinstance(globals()[k], tuple) and isinstance(v, list) else v


_apply_settings()
