"""섞어 놓은 장면에서 모델로 물체를 찾고, 목표 물체 하나의 (u, v, Z, 각도)를 target.json에 저장한다.

픽앤플레이스 1단계(vision 검출). calibration 좌표변환이 target.json을 읽는다.
실행: python pick_target.py   (capture_scene.py를 먼저 실행한다)
연습: python pick_target.py sample   (카메라 없이. python make_sample.py 번호로 만든 captures/sample의 연습 장면을 쓰고, 결과 파일도 모두 captures/sample 폴더에 쓴다. calibration는 python to_base.py sample로 그 target.json을 읽는다)
준비: model.pt를 src/vision 폴더에 복사한다. TARGET을 목표 물체의 클래스 번호로 고친다.
결과: 화면에 물체 표(점수 높은 순), captures/target.png, captures/target_mask.png(목표 물체 마스크, calibration가 읽는다), target.json
      objects.csv(물체 표, 실행할 때마다 덮어쓴다), runs.csv(실행마다 한 줄씩 덧붙인다. 제출 파일)
- u, v: 마스크를 감싼 가장 작은 회전 사각형(minAreaRect)의 중심 (px)
- Z: 마스크 안에서 depth 값이 있는 픽셀의 depth 중앙값 (mm, 카메라에서 물체 표면까지 거리). 빈칸(%)은 마스크 안에서 depth가 빈 픽셀의 비율이다
- 위Z: 같은 픽셀 depth의 TOP_NEAR_PCT 백분위 (mm). 카메라에서 가장 가까운 쪽, 곧 물체의 가장 높은 곳 근처다. 윗면이 평평하지 않은 물체는 Z와 위Z가 크게 다르다
  카메라가 비스듬하면 가까운 쪽 가장자리로 치우치므로, 로봇이 쓸 가장 높은 곳은 calibration가 이 마스크의 점 전체를 베이스 좌표로 바꿔 다시 구한다(captures/target_mask.png)
- 각도: 사각형 긴 변 방향, −90°~90° (화면에서 +는 시계 방향). 
target.png: 물체마다 마스크 외곽선(검정)과 사각형·중심(회색), 목표 물체는 주황. 글자는 '#번호 클래스 각도'
목표 물체를 못 찾으면 target.json을 만들지 않는다. 지난번 target.json도 지운다(옛 결과로 로봇이 움직이지 않게).
ROI_PX를 정하면 외곽선이 ROI 사각형 안에 다 들어온 물체(1d_roi.py의 「안」)만 목표 후보로 남긴다. target.png에 흰 사각형으로 그린다.
"""

import time  # 노드별 시간
_START = time.monotonic()
import csv
import importlib
import json
import sys
import threading
from pathlib import Path

import cv2
import numpy as np

from detector import SCORE_MIN, detect, device, load_model

ROBOT_SIM_DIR = Path("../robot_sim")
sys.path.insert(0, str(ROBOT_SIM_DIR))  # robot_sim 폴더의 파일을 가져온다
long_side_angle = importlib.import_module("find_objects").long_side_angle  # 각도 기준

TARGET = 2  # 목표 물체의 클래스 번호. 실행하면 model.pt의 클래스 번호와 이름이 화면에 나온다
ROI_PX: tuple[int, int, int, int] | None = (10, 10, 1270, 1014)  # 작업대 사각형 (u0, v0, u1, v1) px. None이면 사진 전체에서 고른다. 1d_roi.py도 이 값을 쓴다
PRACTICE = len(sys.argv) > 1 and sys.argv[1] == "sample"  # 카메라 없이 연습: 실제 captures 파일과 target.json, objects.csv, runs.csv는 건드리지 않는다
CAP = Path("captures/sample") if PRACTICE else Path("captures")
OUT_DIR = CAP if PRACTICE else Path(".")  # target.json, objects.csv, runs.csv를 쓰는 폴더
COLOR_PATH = CAP / "scene_color.png"
DEPTH_PATH = CAP / "scene_depth.tiff"
RESULT_PATH = CAP / "target.png"
MASK_PATH = CAP / "target_mask.png"  # 목표 물체 마스크(가장 큰 조각을 채운 것). calibration가 마스크 안 점 전체를 베이스 좌표로 바꾼다
TARGET_PATH = OUT_DIR / "target.json"
OBJECTS_PATH = OUT_DIR / "objects.csv"
RUNS_PATH = OUT_DIR / "runs.csv"
JOB = "job" in sys.argv  # 앱이 부를 때: app/job.json의 물체와 자리로 고른다. 없으면 아래 TARGET 하나로 고른다
ONLY = "only" in sys.argv  # 위치 보정: 사진에 하나뿐인 물체를 그대로 고른다
TEACH = next((a[6:].split(",") for a in sys.argv if a.startswith("teach=")), None)  # 자동 촬영: [물건 id] 또는 [물건 id, u, v]. 로봇이 (u, v)에 놓은 물건이라 색이 달라 보여도 그 물건으로 본다
GRAY, ORANGE = (90, 90, 90), (0, 120, 255)  # BGR
TOP_NEAR_PCT = 5  # 위Z: 마스크 안 depth의 이 백분위. 최솟값 대신 5%를 써서 튀는 픽셀 하나에 끌려가지 않는다


TOP_BAND_MM = 5.0  # 위Z에서 이 안에 있는 픽셀을 윗면으로 본다
CIRCLE_TOL_PX, CIRCLE_MIN = 2.0, 0.45  # 윗면 테두리의 이 비율 이상이 한 원에서 이만큼 안에 있으면 둥근 물체로 본다


def fit_circle(edge: np.ndarray, size_px: float) -> tuple[float, float] | None:
    """테두리 점에 가장 많이 맞는 원의 중심. 테이프 끝이 튀어나왔거나 depth가 조금 비어도 끌려가지 않는다. 둥글지 않으면 None."""
    rng = np.random.default_rng(0)  # 같은 사진이면 늘 같은 답이 나온다
    trio = edge[rng.integers(0, len(edge), (400, 3))]
    a, b, c = trio[:, 0], trio[:, 1], trio[:, 2]
    d = 2 * ((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]))
    good = np.abs(d) > size_px  # 세 점이 거의 한 줄이면 원을 정할 수 없다
    a, b, c, d = a[good], b[good], c[good], d[good]
    if not len(d):
        return None
    p, q = ((b - a) ** 2).sum(1), ((c - a) ** 2).sum(1)
    x = a[:, 0] + ((c[:, 1] - a[:, 1]) * p - (b[:, 1] - a[:, 1]) * q) / d
    y = a[:, 1] + ((b[:, 0] - a[:, 0]) * q - (c[:, 0] - a[:, 0]) * p) / d
    r = np.hypot(a[:, 0] - x, a[:, 1] - y)
    fit = np.abs(np.hypot(edge[:, 0, None] - x, edge[:, 1, None] - y) - r) < CIRCLE_TOL_PX
    count = np.where((r > 0.3 * size_px) & (r < 0.7 * size_px), fit.sum(0), 0)
    if count.max() < CIRCLE_MIN * len(edge):
        return None
    on = edge[fit[:, count.argmax()]]
    s = np.linalg.lstsq(np.column_stack([2 * on, np.ones(len(on))]), (on ** 2).sum(1), rcond=None)[0]
    return float(s[0]), float(s[1])


def top_center(region: np.ndarray, depth: np.ndarray, z_top: float, size_px: float) -> tuple[float, float] | None:
    """윗면의 중심(px). 카메라가 비스듬히 보면 마스크에 옆면이 섞여 마스크 중심은 카메라 쪽으로 밀리므로, 높이가 윗면인 곳만 본다. 못 구하면 None."""
    near = cv2.dilate(region, np.ones((15, 15), np.uint8)) > 0  # 마스크가 조금 작게 나와도 윗면 끝까지 본다
    with np.errstate(invalid="ignore"):
        top = (near & (depth > 0) & (np.abs(depth - z_top) < TOP_BAND_MM)).astype(np.uint8)
    top = cv2.morphologyEx(top, cv2.MORPH_CLOSE, np.ones((13, 13), np.uint8))
    outlines, _ = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not outlines:
        return None
    edge = max(outlines, key=cv2.contourArea)
    if cv2.contourArea(edge) < 0.12 * region.sum():
        return None
    hull = cv2.convexHull(edge)
    line = np.array([p for p in edge.reshape(-1, 2).astype(float) if cv2.pointPolygonTest(hull, p.tolist(), True) < 4])  # 사진 끝에 걸려 반달로 보일 때 가운데 구멍 쪽 테두리는 뺀다
    seen = np.isfinite(depth) & (depth > 0)
    us, vs = np.flatnonzero(seen.mean(0) > 0.05), np.flatnonzero(seen.mean(1) > 0.05)  # depth는 사진보다 좁게 나온다
    line = line[(line[:, 0] > us[0] + 8) & (line[:, 0] < us[-1] - 8) & (line[:, 1] > vs[0] + 8) & (line[:, 1] < vs[-1] - 8)]  # depth가 끊긴 곳은 테두리가 아니다
    circle = fit_circle(line, size_px) if len(line) > 50 else None
    if circle is not None:
        return circle
    return cv2.minAreaRect(edge)[0] if cv2.contourArea(edge) > 0.7 * region.sum() else None


def measure(mask: np.ndarray, depth: np.ndarray) -> dict | None:
    """모델 마스크 하나에서 (u, v, Z, 각도, 면적)을 구한다. 마스크 안에 depth 값이 하나도 없으면 None."""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)  # 마스크가 여러 조각이면 가장 큰 조각만 쓴다
    rect = cv2.minAreaRect(contour)
    (u, v), (w, h), angle = rect
    region = np.zeros(mask.shape, np.uint8)
    cv2.drawContours(region, [contour], -1, 1, cv2.FILLED)
    valid = np.isfinite(depth) & (depth > 0)  # 빈 픽셀(NaN, 0)은 False
    # 사용법: `&`는 bool 배열 두 개를 칸마다 AND 한다. 예: (a > 3) & (b < 5). region은 0/1 숫자 배열이므로 먼저 `region > 0`처럼 bool로 바꾼다.
    inside = (region > 0) & valid
    if not inside.any():
        return None
    z_top = float(np.percentile(depth[inside], TOP_NEAR_PCT))
    u, v = top_center(region, depth, z_top, (w + h) / 2) or (u, v)
    return {
        "u": u,
        "v": v,
        "z": float(np.median(depth[inside])),  # 중심 한 점 대신 마스크 안 중앙값
        "z_top": z_top,  # 카메라에서 가장 가까운 쪽 = 가장 높은 곳 근처
        "angle": long_side_angle(w, h, angle),
        "area": cv2.contourArea(contour),
        "nan_pct": 100 * (1 - float(inside.sum()) / float(region.sum())),  # 조각 안에서 depth가 빈 픽셀 비율(%). 옆면·번들거리는 면이 크면 커진다
        "contour": contour,
        "rect": rect,
        "region": region,
    }


NEW_LABEL, NEW_NAME = 9, "물건"  # 모델이 배우지 않은 물건. 빈 작업대보다 솟은 곳으로 찾는다
LEFT_PX = 90  # 떠난 자리에서 이 안에 잡힌 것은 흔적으로 본다
NEW_RAISED_MM = 8.0  # 이보다 낮으면 타공판 구멍이나 잡음으로 본다
NEW_SIZE_PX = (75, 700)  # 짧은 변의 최소, 긴 변의 최대(px). 1 mm는 약 5 px


NEW_COLOR_GAP = 15.0  # 빈 작업대 사진과 색이 이만큼(Lab) 다르면 무언가 놓인 곳으로 본다. 물건이 없는 곳의 차이는 90%가 4 아래다
NEW_COLOR_MAX = 0.35  # 사진의 이 비율보다 많이 달라졌으면 조명이나 로봇 자세가 바뀐 것이라 색 비교를 쓰지 않는다
FLAT_MM = 3.0  # 높이가 빈 작업대와 이 안에서 같으면 색이 달라도 그림자나 반사로 본다
SHAPE_FIT, SHAPE_SHOWN = 0.25, 0.4  # 등록한 모양과 맞춰 볼 때: 안쪽이 바깥보다 이만큼은 달라야 하고, 이 비율은 보여야 한다
NO_HEIGHT = 0.05  # 마스크에서 솟은 것으로 재어진 비율이 이보다 작으면 높이를 못 잰 물건으로 본다


ALIGN_TILE_PX, ALIGN_REACH_PX = 48, 17  # 빈 작업대 사진을 지금 사진에 맞출 때 보는 조각의 반 크기와 찾는 범위. 타공판 구멍 간격이 약 30 px라 그 반을 조금 넘게만 본다
SHIFT: dict = {"mm": 0.0}  # 빈 작업대 사진이 지금 사진과 어긋난 거리(mm). 화면에 알린다


def _pattern(image: np.ndarray) -> np.ndarray:
    """타공판 무늬만 남긴 흑백 사진. 밝기 차이는 지운다."""
    g = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (0, 0), 2).astype(np.float32)
    mid = cv2.GaussianBlur(g, (0, 0), 18)
    return (g - mid) / (np.sqrt(cv2.GaussianBlur((g - mid) ** 2, (0, 0), 18)) + 3)


def aligned_table(color: np.ndarray, table: np.ndarray | None) -> np.ndarray | None:
    """빈 작업대 사진(table)을 지금 사진(color)의 구멍 무늬에 겹치게 옮긴 것. 카메라나 작업대가 몇 mm만 밀려도 구멍마다 색이 달라진 것으로 보이기 때문이다. 맞추지 못하면 그대로 돌려준다."""
    SHIFT["mm"] = 0.0
    if table is None or table.shape != color.shape:
        return table
    a, b, half, reach = _pattern(color), _pattern(table), ALIGN_TILE_PX, ALIGN_REACH_PX
    h, w = a.shape
    here, there = [], []
    for y in range(half + reach, h - half - reach, 90):
        for x in range(half + reach + 16, w - half - reach, 100):
            score = cv2.matchTemplate(b[y - half - reach:y + half + reach, x - half - reach:x + half + reach], a[y - half:y + half, x - half:x + half], cv2.TM_CCOEFF_NORMED)
            _, best, _, (mx, my) = cv2.minMaxLoc(score)
            if best > 0.9 and 0 < mx < 2 * reach and 0 < my < 2 * reach:  # 물건이 놓인 곳은 무늬가 달라 점수가 낮다
                here.append((x, y))
                there.append((x + mx - reach, y + my - reach))
    if len(here) < 12:
        return table
    here, there = np.array(here, np.float32), np.array(there, np.float32)
    move, ok = cv2.findHomography(here, there, cv2.RANSAC, 2.0)
    if move is None or ok.sum() < 0.7 * len(here):
        return table
    SHIFT["mm"] = round(float(np.median(np.linalg.norm(there - here, axis=1))) / PX_PER_MM, 1)
    if SHIFT["mm"] > 1:
        print(f"빈 작업대 사진이 지금과 {SHIFT['mm']} mm 어긋나 있어 맞춰서 비교합니다. 빈 작업대를 다시 찍고 위치를 확인하세요.")
    return cv2.warpPerspective(table, move, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)


PX_PER_MM = 5.4  # 어긋난 거리를 mm로 알릴 때만 쓰는 어림값
CUT_PX = 8  # 윤곽이 사진 끝에 이만큼 가까우면 잘린 것으로 본다
BIG_ROUND_MM = 53.0  # 바깥 지름이 이보다 클 때만 넓힌다. 테이프는 43 mm다
ROUND_EVIDENCE = 0.6  # 물건 테두리를 찾을 때, 빈 작업대와 이만큼 다르면 물건으로 본다


def arc_deg(on: np.ndarray, middle: np.ndarray) -> float:
    """테두리 점들이 가운데를 둘러싼 각도(°). 가장 크게 빈 틈을 뺀 값이다."""
    a = np.sort(np.degrees(np.arctan2(on[:, 1] - middle[1], on[:, 0] - middle[0])))
    return float(360 - np.diff(np.append(a, a[0] + 360)).max())


def known_circle(edge: np.ndarray, sizes_px: list[float]) -> tuple[np.ndarray, float] | None:
    """등록한 물건의 지름(sizes_px) 가운데 보이는 테두리에 맞는 원 (가운데, 반지름). 굵기를 알므로 반 바퀴가 안 보여도 가운데를 구할 수 있다. 맞는 것이 없으면 None."""
    rng, best = np.random.default_rng(0), (KNOWN_FIT, None, 0.0)
    for r in (d / 2 for d in sizes_px):
        for _ in range(300):
            p, q = edge[rng.integers(0, len(edge), 2)]
            half = np.linalg.norm(q - p) / 2
            if not 0.35 * r < half < r:  # 너무 가까운 두 점으로는 가운데가 흔들린다
                continue
            side = np.array([p[1] - q[1], q[0] - p[0]]) / (2 * half) * np.sqrt(r * r - half * half)
            for c in ((p + q) / 2 + side, (p + q) / 2 - side):
                good = np.abs(np.hypot(*(edge - c).T) - r) < 0.04 * r
                if good.mean() > best[0] and arc_deg(edge[good], c) > KNOWN_ARC_DEG:
                    best = (float(good.mean()), c, r)
    if best[1] is None:
        return None
    c, r = best[1], best[2]
    for _ in range(10):  # 맞은 점으로 가운데를 다듬는다. 굵기는 그대로 둔다
        on = edge[np.abs(np.hypot(*(edge - c).T) - r) < 0.04 * r]
        c = (on - r * (on - c) / np.hypot(*(on - c).T)[:, None]).mean(0)
    return c, r


HOLE_PX = 15  # 타공판 구멍 하나를 메울 크기. 구멍 간격(약 30 px)보다 작아야 옆 물건과 붙지 않는다
TAPE_LABEL, TAPE_ROUND_MM, TAPE_ROUND_TOL_MM, TAPE_ROUND_TOP_MM = 2, 43.0, 4.0, 60.0  # AI가 테이프로 본 것이 사진 끝에서 잘렸거나 넓힌 원이 60 mm보다 작으면, 굵기가 테이프나 등록한 물건과 4 mm 안에서 맞아야 믿는다(12/30 칸에 담긴 회색을 54 mm로 봄)
KNOWN_FIT, KNOWN_ARC_DEG = 0.6, 100.0  # 등록한 굵기의 원으로 볼 조건: 보이는 테두리의 이 비율이 맞고, 이 각도보다 넓게 보인다


def whole_round(o: dict, ev: np.ndarray, fx: float, least: float = 1.06, sizes: list[float] = ()) -> bool:
    """모델이 둥근 물건의 안쪽만 잡았으면(바퀴의 검은 고무처럼) 빈 작업대와 달라진 곳까지 넓혀 원 하나로 다시 잡는다. 고쳤으면 True. least = 지금 반지름의 이 배보다 커야 고친다.

    달라진 곳의 바깥 테두리가 원 하나에 잘 맞을 때만 고친다. 사진 끝에서 많이 잘렸으면 등록한 물건의 지름(sizes, mm)으로 채운다."""
    short, long = sorted(o["rect"][1])
    h, w = ev.shape
    x0, y0, bw, bh = cv2.boundingRect(o["contour"])
    cut = min(x0, y0, w - x0 - bw, h - y0 - bh) < CUT_PX  # 사진 끝에서 잘린 물건. 보이는 테두리만으로 원을 채운다
    if short < (0.45 if cut else 0.75) * long:
        return False
    r0 = float(long) / 2 if cut else float(short + long) / 4
    least = 0.9 if cut else least
    ring = lambda n: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (n, n))  # noqa: E731
    solid = cv2.morphologyEx((ev > ROUND_EVIDENCE).astype(np.uint8), cv2.MORPH_CLOSE, ring(HOLE_PX))  # 검은 고무 옆의 검은 구멍은 안 달라진 것으로 보여 테두리를 파먹는다. 먼저 메운다(12/30 타이어를 휠만 재서 55 mm로 봄)
    solid = cv2.morphologyEx(solid, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25)))  # 구멍 하나하나의 점은 지운다
    _, marks = cv2.connectedComponents(solid | o["region"].astype(np.uint8))
    whole = (marks == np.bincount(marks[o["region"] > 0]).argmax()).astype(np.uint8)
    edge = max(cv2.findContours(whole, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea).reshape(-1, 2).astype(float)
    edge = edge[(edge[:, 0] > 3) & (edge[:, 0] < w - 4) & (edge[:, 1] > 3) & (edge[:, 1] < h - 4)]  # 사진 끝에서 잘린 곳은 테두리가 아니다
    if len(edge) < 60:
        return False
    rng, best, circle = np.random.default_rng(0), 0.0, None
    for _ in range(300):
        q = edge[rng.integers(0, len(edge), 3)]
        m = np.column_stack([2 * q, np.ones(3)])
        if abs(np.linalg.det(m)) < r0 * r0:  # 세 점이 거의 한 줄
            continue
        c = np.linalg.solve(m, (q ** 2).sum(1))
        r = float(np.sqrt(max(c[2] + c[0] ** 2 + c[1] ** 2, 0)))
        good = np.abs(np.hypot(edge[:, 0] - c[0], edge[:, 1] - c[1]) - r) < 0.04 * r
        if least * r0 < r < 1.6 * r0 and good.mean() > best:
            best, circle = float(good.mean()), good
    middle = None
    if best >= 0.65:
        on = edge[circle]
        c = np.linalg.lstsq(np.column_stack([2 * on, np.ones(len(on))]), (on ** 2).sum(1), rcond=None)[0]
        if not cut or arc_deg(on, c[:2]) >= 180:  # 반 바퀴도 안 보이면 굵기를 믿을 수 없다
            middle, r = (float(c[0]), float(c[1])), float(np.sqrt(c[2] + c[0] ** 2 + c[1] ** 2))
    if middle and o.get("label") == TAPE_LABEL and (cut or 2 * r * o["z_top"] / fx < TAPE_ROUND_TOP_MM) and min(abs(2 * r * o["z_top"] / fx - d) for d in (TAPE_ROUND_MM, *sizes)) > TAPE_ROUND_TOL_MM:  # 그림자까지 넓혀 잰 테이프. 아는 굵기로 다시 맞춘다
        middle = None
    if middle is None and cut:
        known = known_circle(edge, [d * fx / o["z_top"] for d in sizes])
        if known:
            middle, r = (float(known[0][0]), float(known[0][1])), float(known[1])
            r0 = r / 1.1  # 굵기를 알고 맞춘 것이라 AI가 잡은 크기와 견주지 않는다
    if middle is None:
        return False
    if o.get("label") == 1 and 2 * r * o["z_top"] / fx < BIG_ROUND_MM:  # 캐릭터로 본 것은 타이어처럼 클 때만 원으로 본다
        return False
    if not least * r0 < r < 1.6 * r0 or not cut and 2 * r * o["z_top"] / fx < BIG_ROUND_MM:  # 테이프는 AI가 잡은 중심이 더 정확하다. 옆면까지 넓히지 않는다
        return False
    turn = np.radians(np.arange(0, 360, 5))
    outline = np.column_stack([middle[0] + r * np.cos(turn), middle[1] + r * np.sin(turn)])
    contour = np.round(outline).astype(np.int32).reshape(-1, 1, 2)
    region = cv2.fillPoly(np.zeros(ev.shape, np.uint8), [contour], 1)
    print(f"둥근 물건의 바깥까지 넓혔습니다: 지름 {2 * r0:.0f} → {2 * r:.0f} px")
    top = o["z_top"]
    o.update(contour=contour, region=region, u=middle[0], v=middle[1], z_top=top, rect=((middle[0], middle[1]), (2 * r, 2 * r), 0.0), area=float(region.sum()), grown=True)
    return True


def half_depth(o: dict, floor: np.ndarray) -> float:
    """바깥 원으로 맞춘 물건의 가운데를 잴 거리(카메라에서 mm). 비스듬히 보면 바깥 원에는 윗면과 옆면이 함께 들어가, 원의 가운데는 물건 높이의 절반에 해당한다."""
    under = floor[(o["region"] > 0) & (floor > 0)]
    return (float(o["z_top"]) + float(np.median(under))) / 2 if under.size else float(o["z_top"])


def big_sizes() -> list[float]:
    """등록한 물건 가운데 테이프보다 굵은 것들의 지름(mm)."""
    sys.path.insert(0, str(Path("../app").resolve()))
    items = importlib.import_module("job").load()["items"]
    return sorted({round(float(max(i["size"][:2])), 1) for i in items if i.get("size") and max(i["size"][:2]) >= BIG_ROUND_MM and min(i["size"][:2]) > 0.9 * max(i["size"][:2])})


def changed_color(color: np.ndarray, table: np.ndarray | None) -> np.ndarray | None:
    """빈 작업대 사진(table)과 색이 달라진 곳. 검고 번들거리는 물건은 depth가 비어 높이로는 못 찾으므로 색도 본다. 비교할 수 없으면 None."""
    if table is None or table.shape != color.shape:
        return None
    a, b = (cv2.GaussianBlur(x, (9, 9), 0).astype(np.float32) for x in (color, table))
    a *= np.clip(np.median((b + 1) / (a + 1)), 0.6, 1.6)  # 조명이 전체로 밝아지거나 어두워진 만큼은 맞춘다
    lab_a, lab_b = (cv2.cvtColor(np.clip(x, 0, 255) / 255, cv2.COLOR_BGR2LAB) for x in (a, b))
    diff = np.linalg.norm(lab_a - lab_b, axis=2) > NEW_COLOR_GAP
    if diff.mean() > NEW_COLOR_MAX:
        print("빈 작업대 사진과 너무 달라 색 비교를 건너뜁니다. 조명이나 로봇 자세가 바뀌었으면 빈 작업대를 다시 찍으세요.")
        return None
    return diff


def evidence(color: np.ndarray, depth: np.ndarray, floor: np.ndarray, refs: list[np.ndarray]) -> np.ndarray:
    """픽셀마다 물건이 있을 만한 정도(0~1). 높이가 솟은 곳, 높이가 새로 비어 버린 곳, 비교 사진(refs) 모두와 색이나 밝기 비율이 다른 곳이 높다. 어두운 곳에서는 색 차이가 작아 비율을 같이 본다."""
    soft = lambda x: cv2.GaussianBlur(x, (0, 0), 5).astype(np.float32)  # noqa: E731
    seen, had = np.isfinite(depth) & (depth > 0), np.isfinite(floor) & (floor > 0)
    diffs = []
    for ref in refs:
        a, b = soft(color), soft(ref)
        a *= np.clip(np.median((b + 1) / (a + 1)), 0.6, 1.6)
        lab = np.linalg.norm(cv2.cvtColor(np.clip(a, 0, 255) / 255, cv2.COLOR_BGR2LAB) - cv2.cvtColor(b / 255, cv2.COLOR_BGR2LAB), axis=2)
        rate = np.abs(np.log((a.mean(2) + 3) / (b.mean(2) + 3)))
        diffs.append(np.maximum(lab / NEW_COLOR_GAP, rate / 0.35))
    out = np.clip(np.min(diffs, axis=0), 0, 1) if diffs else np.zeros(depth.shape, np.float32)
    with np.errstate(invalid="ignore"):
        out[seen & had & (np.abs(floor - depth) < FLAT_MM)] *= 0.3  # 높이가 바닥과 같으면 그림자일 때가 많다
        out[seen & had & (floor - depth > NEW_RAISED_MM)] = 1
    blank = cv2.GaussianBlur((had & ~seen).astype(np.float32), (0, 0), 4)
    return np.maximum(out, np.clip(blank * 1.2, 0, 1)).astype(np.float32)


def find_shape(ev: np.ndarray, shapes: list[np.ndarray], u: float, v: float, reach: int) -> tuple[np.ndarray, float, float] | None:
    """(u, v) 둘레 reach px 안에서, 등록한 모양(shapes: 가운데가 0,0인 외곽선)을 돌리고 옮겨 가며 ev와 가장 잘 맞는 자리를 찾는다.

    테두리가 끊기거나 일부가 가려져도 모양 전체로 맞춘다. (외곽선, 맞은 정도, 보이는 비율). 맞는 자리가 없으면 None."""
    k = 4  # 빨리 찾게 1/4 크기로 본다
    size = int(max(np.abs(s).max() for s in shapes)) + 24
    pad = reach + size
    big = cv2.copyMakeBorder(ev, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
    x0, y0 = round(u), round(v)
    part = cv2.resize(big[y0:y0 + 2 * pad, x0:x0 + 2 * pad], None, fx=1 / k, fy=1 / k, interpolation=cv2.INTER_AREA)
    n, best = 2 * size // k, None
    for shape in shapes:
        for turn in range(0, 360, 15):
            c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))
            pts = shape @ np.array([[c, s], [-s, c]])
            inside = cv2.fillPoly(np.zeros((n, n), np.uint8), [np.round(pts / k + n / 2).astype(np.int32)], 1)
            ring = cv2.dilate(inside, np.ones((9, 9), np.uint8)) - inside  # 바로 바깥은 비어 있어야 한다
            t = inside / inside.sum() - ring / ring.sum()
            _, score, _, at = cv2.minMaxLoc(cv2.matchTemplate(part, t.astype(np.float32), cv2.TM_CCORR))
            if best is None or score > best[0]:
                best = (score, at, pts, inside)
    score, at, pts, inside = best
    under = part[at[1]:at[1] + n, at[0]:at[0] + n]
    shown = float((under[inside > 0] > 0.4).mean())
    if score < SHAPE_FIT or shown < SHAPE_SHOWN:
        return None
    return pts + [(at[0] + n / 2) * k + x0 - pad, (at[1] + n / 2) * k + y0 - pad], float(score), shown


def flat_measure(mask: np.ndarray, depth: np.ndarray, floor: np.ndarray) -> dict | None:
    """measure와 같다. 높이가 거의 안 재어진 물건은 작업대 높이로 채워 재고 no_height를 True로 둔다."""
    seen = np.isfinite(depth) & (depth > 0)
    with np.errstate(invalid="ignore"):
        up = seen & (floor - depth > NEW_RAISED_MM)
    if up[mask > 0].mean() >= NO_HEIGHT:
        o = measure(mask, depth)
    else:
        under = floor[(mask > 0) & (floor > 0)]
        if not under.size:
            return None
        o = measure(mask, np.where(mask > 0, float(np.median(under)), depth))
    if o:
        o["no_height"] = bool(up[mask > 0].mean() < NO_HEIGHT)
    return o


def is_mark(o: dict, depth: np.ndarray, floor: np.ndarray) -> bool:
    """작업대에 붙인 테두리 테이프, 종이, 그림자처럼 납작한 것인가. 높이로 판단하고, 높이가 비었으면 길쭉한 모양으로 판단한다. 검은 바퀴는 높이가 비어도 둥글어서 물건으로 남는다."""
    inside, seen = o["region"] > 0, np.isfinite(depth) & (depth > 0) & (floor > 0)
    with np.errstate(invalid="ignore"):
        flat, up = seen & (np.abs(floor - depth) < FLAT_MM), seen & (floor - depth > NEW_RAISED_MM)
    if up[inside].mean() >= NO_HEIGHT:
        return False
    if flat[inside].mean() > 0.5:
        return True
    short, long = sorted(o["rect"][1])
    return bool(long > MARK_LONG * short or o["area"] < MARK_FILL * short * long)


MARK_LONG, MARK_FILL = 2.2, 0.5  # 높이가 안 재어진 것이 이보다 길쭉하거나, 감싼 네모를 이만큼도 못 채우면(ㄱ자, 테두리) 물건이 아니라 표시로 본다
EDGE_PX = 12  # 높이가 안 재어진 덩어리가 사진 끝에 이만큼 가까우면 물건으로 세지 않는다


def raised_objects(depth: np.ndarray, floor: np.ndarray, known: list[dict], changed: np.ndarray | None = None) -> list[dict]:
    """모델이 찾지 못한 물건. 학습 없이, 빈 작업대보다 NEW_RAISED_MM 넘게 솟았거나 색이 달라진(changed) 덩어리를 물건 하나로 본다."""
    with np.errstate(invalid="ignore"):
        up = (depth > 0) & (floor - depth > NEW_RAISED_MM)
        if changed is not None:
            up = up | (changed & ~((depth > 0) & (np.abs(floor - depth) < FLAT_MM)))
    up = up.astype(np.uint8)
    up = cv2.morphologyEx(up, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    for o in known:  # 이미 찾은 물체와 그 옆면
        cv2.drawContours(up, [cv2.convexHull(o["contour"])], -1, 0, cv2.FILLED)
        cv2.drawContours(up, [cv2.convexHull(o["contour"])], -1, 0, 50)
    up = cv2.morphologyEx(up, cv2.MORPH_OPEN, np.ones((25, 25), np.uint8))
    found = []
    for blob in cv2.findContours(up, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        short, long = sorted(cv2.minAreaRect(blob)[1])
        if short < NEW_SIZE_PX[0] or long > NEW_SIZE_PX[1]:
            continue
        mask = np.zeros(depth.shape, np.uint8)
        cv2.drawContours(mask, [blob], -1, 1, cv2.FILLED)
        o = flat_measure(mask, depth, floor)
        x, y, w, h = cv2.boundingRect(blob)
        if o and o["no_height"] and (x < EDGE_PX or y < EDGE_PX or x + w > depth.shape[1] - EDGE_PX or y + h > depth.shape[0] - EDGE_PX):  # 사진 끝에 걸린 그리퍼 손가락이나 작업대 구석의 그림자. 물건이라도 잘려 있어 집을 수 없다
            continue
        if o:
            o["label"], o["score"] = NEW_LABEL, 1.0
            found.append(o)
    return found


def choose(objects: list[dict]) -> dict | None:
    """클래스가 TARGET인 물체 중 점수가 가장 높은 것. 없으면 None."""
    candidates = [o for o in objects if o["label"] == TARGET]
    kept = [o for o in candidates if in_roi(o["contour"])]
    if len(kept) < len(candidates):
        print(f"ROI 밖이라 목표 후보에서 뺀 물체: {len(candidates) - len(kept)}개 (ROI_PX {ROI_PX})")
    if not kept:
        return None
    # 앱이 「이미 놓은 물체」로 표시한 자리(exclude_uv.json의 [u, v])는 후보에서 뺀다
    try:
        ex = json.loads(Path("exclude_uv.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        ex = []
    if ex:
        n0 = len(kept)
        kept = [o for o in kept if all(cv2.pointPolygonTest(o["contour"], (float(u), float(v)), False) < 0 and np.hypot(o["u"] - u, o["v"] - v) > 40 for u, v in ex)]
        if len(kept) < n0:
            print(f"이미 놓은 물체라 후보에서 뺀 물체: {n0 - len(kept)}개")
        if not kept:
            return None
    # 앱에서 고른 방법(pick_choice.json). score=점수 높은 것, left/right=사진 왼쪽/오른쪽, top/bottom=사진 위/아래
    try:
        how = json.loads(Path("pick_choice.json").read_text(encoding="utf-8")).get("pick", "score")
    except (OSError, ValueError):
        how = "score"
    if len(kept) > 1:
        print(f"목표 클래스 후보 {len(kept)}개, 고르는 방법: {how}")
    if how == "left":
        return min(kept, key=lambda o: o["u"])
    if how == "right":
        return max(kept, key=lambda o: o["u"])
    if how == "top":
        return min(kept, key=lambda o: o["v"])
    if how == "bottom":
        return max(kept, key=lambda o: o["v"])
    return max(kept, key=lambda o: o["score"])


def choose_by_job(objects: list[dict], color: np.ndarray, depth: np.ndarray, classes: dict) -> tuple[dict | None, dict | None]:
    """app/job.json대로 이번에 집을 물체와 놓을 자리를 정하고, 화면이 그릴 판단 전체를 job_view.json에 쓴다."""
    sys.path.insert(0, str(Path("../app").resolve()))
    job = importlib.import_module("job")
    floor = cv2.imread(str(CAP / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED)
    if floor is None:
        raise SystemExit("captures/floor_depth.tiff(빈 작업대)가 없습니다. 빈 작업대를 먼저 찍으세요.")
    try:
        how = json.loads(Path("pick_choice.json").read_text(encoding="utf-8")).get("pick", "score")
    except (OSError, ValueError):
        how = "score"
    raw = depth.copy()
    view, target, dest = job.judge(objects, color, depth, floor, classes, in_roi, how)
    if target is not None:
        cv2.imwrite(str(DEPTH_PATH), depth)  # 손으로 적은 높이로 채운 곳이 있으면 다음 단계(좌표변환)도 그 높이를 쓴다
    (CAP / "job_view.json").write_text(json.dumps(view, ensure_ascii=False), encoding="utf-8")
    if not PRACTICE and not TEACH and not (CAP / "left_uv.json").exists():  # 새로 찍은 사진일 때만. 이어서 옮길 때의 사진은 앱이 고쳐 그린 것이다
        items = {i["id"]: i for i in job.load()["items"] if i.get("learn")}
        for o in view["objects"]:
            if o["item"] in items and o["inside"]:
                job.keep_lesson(color, o, items[o["item"]])
        threading.Thread(target=job.keep_photo, args=(color.copy(), raw, view)).start()
    print("판단:", ", ".join(f"{o['name']} {view['states'][o['state']]}" for o in view["objects"]) or "물체 없음")
    return target, dest


def place_name(u: float, v: float, w: int, h: int) -> str:
    """사진에서 이 자리를 부르는 말. 예: 오른쪽 아래"""
    side = "왼쪽" if u < w / 3 else "오른쪽" if u > w * 2 / 3 else "가운데"
    return side + (" 위" if v < h / 3 else " 아래" if v > h * 2 / 3 else "")


def why_lost(objects: list[dict], color: np.ndarray, ev: np.ndarray | None, table: np.ndarray | None, u: float, v: float, want: list[float], px: float) -> str:
    """자동 촬영에서 놓은 자리(u, v)의 물건을 알아보지 못한 이유. 사진으로 알 수 있는 것과 사람이 확인할 것을 나눠 적는다."""
    h, w = color.shape[:2]
    where = f"사진 {place_name(u, v, w, h)}의 놓은 자리"
    disk = cv2.circle(np.zeros((h, w), np.uint8), (round(u), round(v)), max(round(want[0] * px / 2), 5), 1, -1) > 0
    near = [o for o in objects if np.hypot(o["u"] - u, o["v"] - v) < 45 * px]
    shown = float((ev[disk] > 0.4).mean()) if ev is not None and disk.any() else 0.0
    light = float(cv2.cvtColor(table if table is not None else color, cv2.COLOR_BGR2GRAY)[disk].mean()) if disk.any() else 255.0
    dark = f" 이 자리는 어두워서(밝기 {light:.0f}/255) 검은 물건은 잘 안 보입니다." if light < 60 else ""
    r = want[1] * px / 2
    if min(u, v, w - u, h - v) < r:
        return f"{where}가 사진 끝에 걸려 물건이 잘려 보입니다. 물건을 사진 가운데로 옮기고 이어서 하세요."
    if near:
        a, b = sorted(near[0]["rect"][1])
        return f"{where}에 물건이 있지만 크기가 다르게 잡혔습니다(등록 {want[0]:.0f} × {want[1]:.0f} mm, 지금 {a / px:.0f} × {b / px:.0f} mm). 일부만 보이거나 넘어졌을 수 있습니다.{dark}"
    if shown > 0.15:
        return f"{where}에 물건의 일부(약 {100 * shown:.0f}%)만 보여 윤곽을 찾지 못했습니다.{dark}"
    if objects:
        o = min(objects, key=lambda o: np.hypot(o["u"] - u, o["v"] - v))
        a, b = sorted(o["rect"][1])
        return f"{where}는 비어 있고, {np.hypot(o['u'] - u, o['v'] - v) / px:.0f} mm 떨어진 곳에 {a / px:.0f} × {b / px:.0f} mm 물건이 보입니다. 굴러가거나 넘어진 것인지 확인하세요."
    return f"{where}가 빈 작업대와 똑같이 보입니다. 물건이 그 자리에 있으면 작업대와 색이 비슷해 못 본 것이고, 없으면 그리퍼에 남았거나 사진 밖으로 떨어진 것입니다.{dark}"


def choose_taught(objects: list[dict], color: np.ndarray, depth: np.ndarray, floor: np.ndarray) -> dict:
    """자동 촬영: 가르치는 물건 하나를 고르고, 높이를 못 쟀으면 등록할 때 적은 높이로 채운다.

    로봇이 놓은 자리를 알고 있으므로, 윤곽이 끊겨 못 찾았거나 크기가 다르게 잡혔으면 빈 작업대·앞 사진과 비교하며 등록한 모양을 그 둘레에서 맞춰 본다."""
    sys.path.insert(0, str(Path("../app").resolve()))
    job = importlib.import_module("job")
    item = next((i for i in job.load()["items"] if i["id"] == TEACH[0]), None)
    if item is None:
        raise SystemExit("가르칠 물건이 등록되어 있지 않습니다.")
    if len(TEACH) == 3:
        u, v = float(TEACH[1]), float(TEACH[2])
        px = job.Eye().px_per_mm()
        want, near = sorted(item["size"][:2]), [o for o in objects if np.hypot(o["u"] - u, o["v"] - v) < 45 * px]
        target = min(near, key=lambda o: np.hypot(o["u"] - u, o["v"] - v), default=None)
        whole = target is not None and all(abs(a / px - b) < TEACH_SIZE_MM for a, b in zip(sorted(target["rect"][1]), want))
        if not whole:
            table, before = aligned_table(color, cv2.imread(str(CAP / "table.png"))), cv2.imread(str(CAP / "teach_prev.png"))
            refs = [table] if table is not None and table.shape == color.shape else []
            if before is not None and before.shape == color.shape and np.hypot(*(np.array(json.loads((CAP / "teach_prev.json").read_text(encoding="utf-8"))) - (u, v))) > (want[1] + 60) * px:
                refs.append(before)  # 앞 사진에서는 이 자리가 비어 있었다. 조명이 똑같아 가장 믿을 만하다
            shapes = [np.array(x["outline"], float) for x in job.lessons().get(item["id"], [])[:3]]
            shapes = [s - (s.max(0) + s.min(0)) / 2 for s in shapes]
            ev = evidence(color, depth, floor, refs) if refs else None
            fit = find_shape(ev, shapes, u, v, round(45 * px)) if shapes and refs else None
            moved = [o for o in objects if all(abs(a / px - b) < TEACH_SIZE_MM for a, b in zip(sorted(o["rect"][1]), want))]
            if fit is None and len(moved) == 1:  # 놓다가 미끄러졌다. 작업대에 그 물건 하나뿐이므로 보이는 자리에서 이어 간다
                target = moved[0]
                print("놓은 자리에서 벗어난 곳에 있는 물건을 찾았습니다")
            elif fit is None:
                job.keep_photo(color, depth, {"size": [color.shape[1], color.shape[0]], "objects": []})
                raise SystemExit(why_lost(objects, color, ev, table, u, v, want, px) + " 사진은 「찍은 사진 보기」에 남았습니다.")
            else:
                mask = cv2.fillPoly(np.zeros(depth.shape, np.uint8), [np.round(fit[0]).astype(np.int32)], 1)
                found = flat_measure(mask, depth, floor)
                print(f"윤곽이 끊겨 등록한 모양으로 맞췄습니다: 맞은 정도 {fit[1]:.2f}, 보이는 비율 {100 * fit[2]:.0f}%")
                found.update(label=target["label"] if target else NEW_LABEL, score=round(fit[1], 2))
                objects[:] = [o for o in objects if np.hypot(o["u"] - u, o["v"] - v) >= 45 * px] + [found]
                target = found
    else:
        if len(objects) != 1:
            raise SystemExit("사진에서 물건을 찾지 못했습니다. 물건이 사진 안에 있는지, 「설정」에서 빈 작업대를 찍어 두었는지 확인하세요." if not objects else f"사진에 물건이 {len(objects)}개 보입니다. 가르칠 물건 하나만 놓으세요.")
        target = objects[0]
    if item.get("tall"):
        job.fill_height(target, item["tall"], depth, floor, job.Eye())
    elif target.get("no_height"):
        raise SystemExit("이 물건의 높이를 재지 못했습니다. 지우고 다시 등록하며 높이를 적으세요.")
    cv2.imwrite(str(CAP / "teach_prev.png"), color)  # 다음 자리에서 견줄 앞 사진
    (CAP / "teach_prev.json").write_text(json.dumps([target["u"], target["v"]]), encoding="utf-8")
    return target


TEACH_SIZE_MM = 6.0  # 자동 촬영에서 찾은 크기가 등록한 크기와 이보다 다르면 윤곽이 잘못 잡힌 것으로 본다


def in_roi(contour: np.ndarray) -> bool:
    """외곽선 점이 모두 ROI_PX 안인가(왼쪽·위 경계는 안, 오른쪽·아래 경계는 밖). ROI_PX가 None이면 늘 True."""
    if ROI_PX is None:
        return True
    u0, v0, u1, v1 = ROI_PX
    pts = contour.reshape(-1, 2)
    return bool(((pts[:, 0] >= u0) & (pts[:, 0] < u1) & (pts[:, 1] >= v0) & (pts[:, 1] < v1)).all())


def label_y(x: int, y0: int, w: int, h: int, used: list[tuple[int, int, int]]) -> int:
    """앞서 쓴 글자와 겹치지 않는 글자 높이. 겹치면 한 줄씩 아래·위로 옮겨 본다."""
    for k in (0, 1, -1, 2, -2, 3, -3):
        y = y0 + k * (h + 12)
        if all(abs(x - ux) >= max(w, uw) or abs(y - uy) >= h + 10 for ux, uy, uw in used):
            return y
    return y0


def draw(color: np.ndarray, objects: list[dict], target: dict | None) -> np.ndarray:
    out = color.copy()
    if ROI_PX is not None:
        cv2.rectangle(out, ROI_PX[:2], ROI_PX[2:], (255, 255, 255), 4)
    used = []  # 이미 쓴 글자 자리. 같은 물체를 두 번 찾으면 글자가 겹치므로 한 줄씩 아래·위로 옮긴다
    for i, o in enumerate(objects):
        line, width = (ORANGE, 5) if o is target else (GRAY, 3)
        cv2.drawContours(out, [o["contour"]], -1, (0, 0, 0), 2)
        cv2.polylines(out, [cv2.boxPoints(o["rect"]).astype(np.int32)], True, line, width)
        center = (round(o["u"]), round(o["v"]))
        cv2.circle(out, center, 8, line, -1)
        label = f"#{i} {o['label']} {o['angle']:.0f}deg"
        (w, h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 5)
        x, y0 = min(center[0] + 12, out.shape[1] - w - 4), center[1] - 12  # 오른쪽 끝에서 잘리지 않게
        y = label_y(x, y0, w, h, used)
        used.append((x, y, w))
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 5)  # 흰 바탕 글자: 물체 색과 겹쳐도 보이게
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.9, line, 2)
    return out


def save_objects(objects: list[dict]) -> None:
    """물체 표를 objects.csv로 저장한다 (제출 파일)."""
    with open(OBJECTS_PATH, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["no", "class", "score", "u", "v", "z_mm", "z_top_mm", "angle_deg", "area_px", "nan_pct"])
        for i, o in enumerate(objects):
            w.writerow([i, o["label"], round(o["score"], 2), round(o["u"], 1), round(o["v"], 1), round(o["z"], 1), round(o["z_top"], 1), round(o["angle"], 1), int(o["area"]), round(o["nan_pct"], 1)])


def log_run(objects: list[dict], target: dict | None) -> None:
    """실행 한 번의 결과를 runs.csv 끝에 한 줄 덧붙인다 (제출 파일). 목표 물체가 없으면 뒤 칸을 비운다."""
    new = not RUNS_PATH.exists()
    with open(RUNS_PATH, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["score_min", "found", "target_found", "class", "score", "u", "v", "z_mm", "angle_deg"])
        row = [SCORE_MIN, len(objects), int(target is not None)]
        if target is not None:
            row += [target["label"], round(target["score"], 2), round(target["u"], 1), round(target["v"], 1), round(target["z"], 1), round(target["angle"], 1)]
        w.writerow(row)


def main() -> None:
    TARGET_PATH.unlink(missing_ok=True)  # 이번에 못 찾거나 장면이 없으면 지난 결과가 남지 않게 먼저 지운다
    MASK_PATH.unlink(missing_ok=True)
    color = cv2.imread(str(COLOR_PATH))
    depth = cv2.imread(str(DEPTH_PATH), cv2.IMREAD_UNCHANGED)
    if color is None or depth is None:
        how = "python make_sample.py 번호를 먼저 실행하세요" if PRACTICE else "capture_scene.py를 먼저 실행하세요. 카메라가 없으면 python make_sample.py 다음 python pick_target.py sample로 연습합니다"
        raise SystemExit(f"{CAP.as_posix()} 폴더에 장면이 없습니다. {how}. 터미널이 src/vision 폴더인지도 확인하세요.")
    if color.shape[:2] != depth.shape:
        raise SystemExit("컬러와 depth map 크기가 다릅니다. 담당자에게 알려 주세요.")

    def lap(label, _t=[_START]):
        now = time.monotonic()
        print(f"[시간] {label}: {now - _t[0]:.2f} s", flush=True)
        _t[0] = now
    lap("import(torch 등)·사진 읽기")
    dev = device()
    model, classes = load_model(dev)
    lap("모델 불러오기")
    if TARGET not in classes:
        raise SystemExit(f"TARGET = {TARGET}이 model.pt의 클래스에 없습니다. 클래스: {classes}")
    masks, labels, scores = detect(model, color, dev)
    lap("검출(추론)")

    floor = cv2.imread(str(CAP / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED) if JOB else None
    floor = floor if floor is not None and floor.shape == depth.shape else None
    objects = []
    for mask, label, score in zip(masks, labels, scores):
        o = measure(mask, depth) if floor is None else flat_measure(mask, depth, floor)
        if o is None:
            print(f"제외: 클래스 {label} 점수 {score:.2f} (마스크 안이 모두 빈 픽셀)")
            continue
        o["label"], o["score"] = int(label), float(score)
        objects.append(o)

    if floor is not None:
        table = aligned_table(color, cv2.imread(str(CAP / "table.png")))
        changed = changed_color(color, table)
        sizes = big_sizes() if JOB else []
        if table is not None and table.shape == color.shape and any(o["label"] in (1, 2) for o in objects):
            ev, fx = evidence(color, depth, floor, [table]), json.loads((Path(__file__).resolve().parent.parent / "calibration" / "intrinsics.json").read_text(encoding="utf-8"))["fx"]
            for o in objects:
                if o["label"] in (1, 2):  # 테이프나 캐릭터로 본 둥근 물건. 타이어는 잘려 보이면 캐릭터로도 나온다
                    whole_round(o, ev, fx, sizes=sizes)
        fresh = raised_objects(depth, floor, objects, changed)
        if changed is not None:  # 어두운 곳의 검은 물건은 윤곽이 끊기므로 밝기 비율로 한 번 더 보고, 훨씬 온전하게 잡힌 쪽을 쓴다
            for o in raised_objects(depth, floor, objects, evidence(color, depth, floor, [table]) > 0.75):
                same = [x for x in fresh if (x["region"] & o["region"]).any()]
                if not same or (len(same) == 1 and o["area"] > 1.25 * same[0]["area"]):
                    fresh = [x for x in fresh if not any(x is y for y in same)] + [o]
        if table is not None and table.shape == color.shape and fresh:  # AI가 놓친 둥근 물건도 원으로 맞춰야 등록한 크기와 같게 나온다
            ev, fx = evidence(color, depth, floor, [table]), json.loads((Path(__file__).resolve().parent.parent / "calibration" / "intrinsics.json").read_text(encoding="utf-8"))["fx"]
            for o in fresh:
                whole_round(o, ev, fx, 0.95, sizes)
        objects += fresh
        marks = [o for o in objects if is_mark(o, depth, floor)]
        if marks:
            print(f"작업대 표시로 보고 뺀 것: {len(marks)}개 (테두리 테이프, 종이처럼 납작함)")
            objects = [o for o in objects if not any(o is m for m in marks)]
        classes = {**classes, NEW_LABEL: NEW_NAME}
    if JOB:  # 같은 사진으로 이어서 옮길 때: 물건이 떠난 자리에 남은 그림 흔적은 물건이 아니다
        try:
            left = json.loads((CAP / "left_uv.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            left = []
        objects = [o for o in objects if all(np.hypot(o["u"] - u, o["v"] - v) > LEFT_PX for u, v in left)]

    print(f"찾은 물체: {len(objects)}개  (SCORE_MIN={SCORE_MIN}, 클래스 {classes})")
    print(" #  클래스  점수       u       v   Z(mm)  위Z(mm)  각도(°)  면적(px)  빈칸(%)")
    for i, o in enumerate(objects):
        print(f"{i:2d} {o['label']:6d} {o['score']:5.2f} {o['u']:7.1f} {o['v']:7.1f} {o['z']:7.1f} {o['z_top']:8.1f} {o['angle']:8.1f} {o['area']:9.0f} {o['nan_pct']:8.1f}")

    lap("물체별 3D 측정")
    save_objects(objects)
    dest = None
    target = choose(objects) if not JOB else None
    if ONLY:
        if len(objects) != 1:
            raise SystemExit("사진에서 테이프를 찾지 못했습니다. 그리퍼에 남아 있는지, 사진 밖에 있는지 확인하세요." if not objects else f"사진에 물체가 {len(objects)}개 보입니다. 위치 보정은 테이프를 하나만 놓고 합니다.")
        target = objects[0]
    elif TEACH:
        target = choose_taught(objects, color, depth, floor)
        choose_by_job(objects, color, depth, classes)
        cv2.imwrite(str(DEPTH_PATH), depth)
    elif JOB:
        target, dest = choose_by_job(objects, color, depth, classes)
    log_run(objects, target)
    cv2.imwrite(str(RESULT_PATH), draw(color, objects, target))
    print("저장:", RESULT_PATH.as_posix())
    lap("저장·그림")
    if target is None:
        raise SystemExit("목표 물체(옮길 물체)가 없습니다." if JOB else f"목표 물체(클래스 {TARGET} {classes[TARGET]})가 없습니다. target.json을 만들지 않았습니다.")

    k = next(i for i, o in enumerate(objects) if o is target)
    result = {
        "class": target["label"],
        "name": classes[target["label"]],
        "score": round(target["score"], 2),
        "u": round(target["u"], 1),
        "v": round(target["v"], 1),
        "z_mm": round(target["z"], 1),
        "z_top_mm": round(target["z_top"], 1),
        "angle_deg": round(target["angle"], 1),
        "color": COLOR_PATH.as_posix(),
        "depth": DEPTH_PATH.as_posix(),
        "mask": MASK_PATH.as_posix(),
    }
    if target.get("grown") and not target.get("filled"):
        result["center_z_mm"] = round(half_depth(target, cv2.imread(str(CAP / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED)), 1)
    if dest:
        result["dest"] = dest
    cv2.imwrite(str(MASK_PATH), target["region"] * 255)
    TARGET_PATH.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"목표 물체: #{k} {result['name']}  u {result['u']}  v {result['v']}  Z {result['z_mm']} mm  각도 {result['angle_deg']}°  위Z {result['z_top_mm']} mm")
    print("저장:", MASK_PATH.as_posix())
    print("저장:", TARGET_PATH.as_posix())


if __name__ == "__main__":
    main()
