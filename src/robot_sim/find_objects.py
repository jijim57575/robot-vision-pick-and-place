"""3_find_objects.py의 완성본에 실제 장비에서 생기는 문제(depth 구멍, 끈)를 처리하는 추가 코드를 더한 파일이다. 2_crop_blobs.py가 이 파일의 find_objects 함수를 쓴다.

H_MIN, MIN_AREA는 직접 맞춘 값으로 고친다. 그 아래 처리 크기 상수는 고치지 않는다.
어두운 물체·반투명 물체는 depth가 비어 조각으로 나오므로 구멍을 메우고 가까운 조각을 묶는다. 서로 붙은 물체는 한 contour로 나온다.
"""

import cv2
import numpy as np

H_MIN = 17.0  # mm. 바닥보다 이만큼 넘게 높으면 물체로 본다
MIN_AREA = 500  # px. 이보다 작은 contour는 버린다
KERNEL = np.ones((5, 5), np.uint8)  # 작은 점 지우기(opening)에 쓰는 5×5 네모. 이보다 작은 점이 지워진다

# 어두운 물체(검은 줄자)와 반투명 물체(피규어)는 depth가 비어 물체 하나가 조각 여러 개로 나온다.
# 물체에 붙은 끈이 바닥에 깔려 물체로 잡히기도 한다. 아래 값은 실제 크기(mm)이고, 픽셀 크기는 바닥 거리에서 계산한다.
FX = 1811.6  # px. Mech-Eye NANO-GL 초점거리(intrinsics.json의 fx)
CLOSE_MM = 12.0  # 이 크기까지 depth 구멍을 메운다 (작은 구멍 메우기, 닫기)
CUT_MM = 8.0  # 이보다 가는 부분(끈)을 지운다 (작은 점 지우기, opening)
GROUP_GAP_MM = 15.0  # 조각 가장자리 간격이 이보다 가까우면 한 물체로 묶는다. 연습 사진 물체 사이 가장자리 간격은 22 mm 넘게 띄웠으므로 15 mm보다 크게 바꾸면 연습 물체가 묶인다
OBJ_MIN_H = 3.0  # mm. contour 높이 중앙값이 이보다 낮으면 바닥에 깔린 종이나 끈이다 (가장 낮은 물체가 약 5 mm)
# mm → px: px = mm × FX ÷ 카메라와 바닥 거리. 실제 장비 촬영에서 잰 홈 포즈 거리 355 mm에서 15 mm ≈ 77 px (실측 시험은 480 mm에서 30 mm = 113 px였다)


def mm_to_px(mm: float, floor_mm: float) -> int:
    """실제 길이(mm)를 사진 위 픽셀 수로 바꾼다. 타원 커널이 되도록 홀수로 돌려준다."""
    return int(mm * FX / floor_mm) // 2 * 2 + 1


def long_side_angle(w: float, h: float, angle: float) -> float:
    """minAreaRect의 각도를 '긴 변 방향, −90°~90°'로 바꾼다. 화면에서 +는 시계 방향.

    OpenCV 버전마다 minAreaRect의 각도 범위와 w·h 기준이 달라서 하나로 맞춘다.
    """
    if w < h:
        angle += 90
    return (angle + 90) % 180 - 90


def inside_larger(obj: dict, objects: list[dict]) -> bool:
    """obj의 윤곽이 더 큰 contour의 볼록 껍질 안에 모두 들어가면 True. 볼록 껍질 = 윤곽을 모두 포함하는 가장 작은 다각형.

    윗면에 검은 라벨이 붙은 물체는 라벨 부분 depth가 비어, 라벨 안쪽이 따로 contour로 잡힌다.
    이런 조각은 큰 물체의 일부라서 물체 목록에서 뺀다.
    """
    for other in objects:
        if other["area"] <= obj["area"]:
            continue
        hull = cv2.convexHull(other["contour"])
        if all(cv2.pointPolygonTest(hull, (float(x), float(y)), False) >= 0 for x, y in obj["contour"][:, 0]):
            return True
    return False


def group_fragments(mask: np.ndarray, height: np.ndarray, valid: np.ndarray, gap_px: int) -> list[np.ndarray]:
    """가장자리 간격이 gap_px보다 가까운 조각을 묶어, 묶음마다 볼록 껍질 윤곽 하나를 돌려준다.

    높이 중앙값이 OBJ_MIN_H보다 낮거나 MIN_AREA보다 작은 조각은 묶기 전에 버린다.
    """
    pieces, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    kept = np.zeros(mask.shape, np.uint8)
    for piece in pieces:
        region = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(region, [piece], -1, 255, cv2.FILLED)
        tall = (region > 0) & valid & (height > H_MIN)
        if cv2.contourArea(piece) >= MIN_AREA and tall.any() and np.median(height[tall]) >= OBJ_MIN_H:
            kept |= region
    near = cv2.dilate(kept, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (gap_px, gap_px)))  # 간격 gap_px 이내면 서로 이어진다
    n, labels = cv2.connectedComponents(near)
    hulls = []
    for i in range(1, n):
        ys, xs = np.nonzero((labels == i) & (kept > 0))
        if xs.size:
            hulls.append(cv2.convexHull(np.column_stack([xs, ys]).astype(np.int32).reshape(-1, 1, 2)))
    return hulls


def find_objects(floor: np.ndarray, depth: np.ndarray) -> tuple[list[dict], np.ndarray]:
    """바닥 depth와 장면 depth로 물체를 찾는다. (물체 목록, 마스크)를 돌려준다."""
    valid = np.isfinite(floor) & np.isfinite(depth) & (floor > 0) & (depth > 0)
    height = np.where(valid, floor - depth, 0).astype(np.float32)

    mask = (height > H_MIN).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    floor_mm = float(np.median(floor[valid])) if valid.any() else 1.0
    ellipse = lambda k: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, ellipse(mm_to_px(CLOSE_MM, floor_mm)))  # depth 빈 구멍 메우기
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, ellipse(mm_to_px(CUT_MM, floor_mm)))  # 물체에 붙은 끈 끊기
    contours = group_fragments(mask, height, valid, mm_to_px(GROUP_GAP_MM, floor_mm))  # 가까운 조각은 한 물체로

    objects = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < MIN_AREA:
            continue
        rect = cv2.minAreaRect(contour)
        (u, v), (w, h), angle = rect
        region = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(region, [contour], -1, 255, cv2.FILLED)
        inside = (region > 0) & valid
        if not inside.any():
            continue
        if np.median(height[inside & (height > H_MIN)]) < OBJ_MIN_H:  # 낮게 깔린 끈 조각은 뺀다
            continue
        objects.append({
            "u": u,
            "v": v,
            "z": float(np.median(depth[inside])),  # 중심 한 점 대신 contour 안 중앙값
            "height": float(np.median(height[inside])),
            "angle": long_side_angle(w, h, angle),
            "area": area,
            "contour": contour,
            "rect": rect,
        })
    objects = [o for o in objects if not inside_larger(o, objects)]  # 큰 물체 안쪽 조각은 뺀다
    objects.sort(key=lambda o: (o["v"], o["u"]))  # 위에서 아래 순서로 번호를 붙인다
    return objects, mask
