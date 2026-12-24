"""디지털 트윈 — 집는 자리와 놓는 자리에서 세 턱이 내려갈 곳, 닿을 곳을 물체 bbox로 계산한다. 그림용이고 로봇을 움직이거나 막지 않는다.

  target_box(...)   목표 물체 마스크를 감싼 가장 작은 회전 사각형을 베이스 좌표(mm)로 바꾼 것
  jaw_spots(...)    세 턱의 방향, 안쪽 면이 물체에 닿는 거리, 상태
  grasp(...)        경로 2번(집는 높이)과 5번(놓는 높이)의 물체 bbox와 세 턱
- 상태: ok 닿는다 / wide 벌린 턱보다 물체가 넓어 턱이 물체 위로 내려간다 / miss 다 닫아도 닿지 않는다 / near 놓은 뒤 여는 턱이 다른 자리에 놓은 물체에 닿을 수 있다
- 턱마다 따로 본다. 물체는 움직이지 않는다고 본다(gripper grasp_check.py와 같다). 실제 그리퍼는 세 턱이 함께 닫혀 먼저 닿은 턱이 물체를 밀 수 있다
- 실제 장비에서 경로를 막는 검사는 gripper grasp_check.py다. 그쪽은 장면 depth의 점으로 보고, 여기는 bbox로 본다
실행: 단독 실행 없음. app.py가 부른다
"""

import math
from pathlib import Path

import cv2
import numpy as np


def target_box(mask_path: Path, k: dict, t: np.ndarray, z_mm: float, is_round: bool) -> dict | None:
    """마스크의 bbox {x_mm, y_mm, long_mm, short_mm, yaw_deg, round}. 물체 윗면(카메라에서 z_mm)에서 잰다. 마스크가 없거나 비었으면 None."""
    mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
    if mask is None or not mask.any():
        return None
    px = cv2.boxPoints(cv2.minAreaRect(cv2.findNonZero(mask)))
    cam = np.stack([(px[:, 0] - k["cx"]) * z_mm / k["fx"], (px[:, 1] - k["cy"]) * z_mm / k["fy"], np.full(4, z_mm)])
    xy = ((t[:3, :3] @ cam).T + t[:3, 3])[:, :2]
    sides = sorted((xy[1] - xy[0], xy[2] - xy[1]), key=lambda s: -float(np.hypot(*s)))
    long_mm, short_mm = (float(np.hypot(*s)) for s in sides)
    center = xy.mean(axis=0)
    return {
        "x_mm": round(float(center[0]), 1), "y_mm": round(float(center[1]), 1), "long_mm": round(long_mm, 1), "short_mm": round(short_mm, 1),
        "yaw_deg": round(math.degrees(math.atan2(sides[0][1], sides[0][0])), 1), "round": is_round,
    }


def _in_jaw_frame(x: float, y: float, deg: float) -> tuple[float, float]:
    """(턱 방향으로 간 거리, 턱 방향에 직각인 거리)."""
    a = math.radians(deg)
    return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)


def touch_mm(box: dict, x_mm: float, y_mm: float, deg: float, width: float) -> float | None:
    """(x, y)에서 deg 방향의 턱이 바깥에서 오므라들 때 안쪽 면이 bbox에 처음 닿는 거리(mm). 턱 폭 안에 물체가 없으면 None."""
    u0, v0 = _in_jaw_frame(box["x_mm"] - x_mm, box["y_mm"] - y_mm, deg)
    half = width / 2
    if box["round"]:
        r = (box["long_mm"] + box["short_mm"]) / 4
        side = max(0.0, abs(v0) - half)
        return None if side > r else u0 + math.sqrt(r * r - side * side)
    turn = box["yaw_deg"] - deg
    corners = []
    for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        du, dv = _in_jaw_frame(a * box["long_mm"] / 2, b * box["short_mm"] / 2, -turn)
        corners.append((u0 + du, v0 + dv))
    reach = [u for u, v in corners if abs(v) <= half]
    for (u1, v1), (u2, v2) in zip(corners, corners[1:] + corners[:1]):
        reach += [u1 + (u2 - u1) * (edge - v1) / (v2 - v1) for edge in (-half, half) if (v1 - edge) * (v2 - edge) < 0]
    return max(reach) if reach else None


def _sweeps_into(x_mm: float, y_mm: float, deg: float, start: float, end: float, width: float, others: list[tuple[float, float]], radius: float) -> bool:
    """start에서 end까지 벌어지는 턱(폭 width)이 다른 물체(반지름 radius인 원)에 닿는가."""
    for ox, oy in others:
        u, v = _in_jaw_frame(ox - x_mm, oy - y_mm, deg)
        if math.hypot(u - min(max(u, start), end), v - min(max(v, -width / 2), width / 2)) < radius:
            return True
    return False


def jaw_spots(box: dict, x_mm: float, y_mm: float, jaw0_deg: float, gripper: dict, others: list[tuple[float, float]] = ()) -> list[dict]:
    """세 턱 [{no, deg, touch_mm, state}]. touch_mm은 가운데에서 안쪽 면까지. others는 놓을 곳에 이미 놓은 물체의 가운데다."""
    lo, hi = gripper["closed_mm"] / 2, gripper["open_mm"] / 2
    out = []
    for n in range(3):
        deg = (jaw0_deg + 120.0 * n + 180.0) % 360.0 - 180.0
        touch = touch_mm(box, x_mm, y_mm, deg, gripper["width_mm"])
        state = "miss" if touch is None or touch < lo else "wide" if touch > hi else "ok"
        stop = lo if state == "miss" else min(touch, hi)
        if state == "ok" and _sweeps_into(x_mm, y_mm, deg, stop, hi + gripper["thick_mm"], gripper["width_mm"], others, box["short_mm"] / 2):
            state = "near"
        out.append({"no": n + 1, "deg": round(deg, 1), "touch_mm": round(stop, 1), "state": state})
    return out


def grasp(pick, place, raw: dict, target: dict, box: dict, gripper: dict, others: list[tuple[float, float]]) -> dict:
    """집는 자리와 놓는 자리 {x_mm, y_mm, z_mm, box, jaws}. pick, place는 경로 2번과 5번의 손가락 끝 자세다.

    물체는 카메라로 잰 자리에 calibration 보정(target − raw)을 더한 곳에 있다고 보고, 놓을 때는 손목이 돌아간 만큼 함께 돌려 옮긴다."""
    dx, dy = target["x_mm"] - raw["x_mm"], target["y_mm"] - raw["y_mm"]
    top, height = raw["z_mm"], raw.get("height_mm") or 0.0
    here = {**box, "x_mm": box["x_mm"] + dx, "y_mm": box["y_mm"] + dy}
    turn = place.rotation_deg[2] - pick.rotation_deg[2]
    a = math.radians(turn)
    rx, ry = here["x_mm"] - pick.x_mm, here["y_mm"] - pick.y_mm
    there = {**box, "x_mm": place.x_mm + rx * math.cos(a) - ry * math.sin(a), "y_mm": place.y_mm + rx * math.sin(a) + ry * math.cos(a), "yaw_deg": box["yaw_deg"] + turn}

    def spot(pose, at: dict, near: list[tuple[float, float]]) -> dict:
        z_top = pose.z_mm + top - pick.z_mm
        return {
            "x_mm": pose.x_mm, "y_mm": pose.y_mm, "z_mm": pose.z_mm,
            "box": {**at, "x_mm": round(at["x_mm"], 1), "y_mm": round(at["y_mm"], 1), "yaw_deg": round(at["yaw_deg"], 1), "z_top_mm": round(z_top, 1), "height_mm": height},
            "jaws": jaw_spots(at, pose.x_mm, pose.y_mm, pose.rotation_deg[2] + gripper["jaw_offset_deg"], gripper, near),
        }

    return {"pick": spot(pick, here, []), "place": spot(place, there, others), "shift_mm": [round(dx, 1), round(dy, 1)]}


def warnings(view: dict) -> list[str]:
    """화면 알림에 낼 문장. 문제없으면 빈 목록."""
    text = {
        "wide": "벌린 폭보다 물체가 넓어 물체 위로 내려갑니다",
        "miss": "다 닫아도 물체에 닿지 않습니다",
        "near": "열릴 때 다른 자리에 놓은 물체에 닿을 수 있습니다. 놓을 곳 사이를 더 띄웁니다",
    }
    out = []
    for key, where in (("pick", "집는 자리"), ("place", "놓는 자리")):
        for state, what in text.items():
            jaws = [str(j["no"]) for j in view[key]["jaws"] if j["state"] == state]
            if jaws and not (key == "place" and state != "near"):  # 놓는 자리의 닿는 모양은 집는 자리와 같다
                out.append(f"{where}: 턱 {', '.join(jaws)}이(가) {what}.")
    return out
