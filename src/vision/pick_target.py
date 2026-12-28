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
GRAY, ORANGE = (90, 90, 90), (0, 120, 255)  # BGR
TOP_NEAR_PCT = 5  # 위Z: 마스크 안 depth의 이 백분위. 최솟값 대신 5%를 써서 튀는 픽셀 하나에 끌려가지 않는다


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
    return {
        "u": u,
        "v": v,
        "z": float(np.median(depth[inside])),  # 중심 한 점 대신 마스크 안 중앙값
        "z_top": float(np.percentile(depth[inside], TOP_NEAR_PCT)),  # 카메라에서 가장 가까운 쪽 = 가장 높은 곳 근처
        "angle": long_side_angle(w, h, angle),
        "area": cv2.contourArea(contour),
        "nan_pct": 100 * (1 - float(inside.sum()) / float(region.sum())),  # 조각 안에서 depth가 빈 픽셀 비율(%). 옆면·번들거리는 면이 크면 커진다
        "contour": contour,
        "rect": rect,
        "region": region,
    }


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
    view, target, dest = job.judge(objects, color, depth, floor, classes, in_roi, how)
    (CAP / "job_view.json").write_text(json.dumps(view, ensure_ascii=False), encoding="utf-8")
    print("판단:", ", ".join(f"{o['name']} {view['states'][o['state']]}" for o in view["objects"]) or "물체 없음")
    return target, dest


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

    objects = []
    for mask, label, score in zip(masks, labels, scores):
        o = measure(mask, depth)
        if o is None:
            print(f"제외: 클래스 {label} 점수 {score:.2f} (마스크 안이 모두 빈 픽셀)")
            continue
        o["label"], o["score"] = int(label), float(score)
        objects.append(o)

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
            raise SystemExit(f"사진에 물체가 {len(objects)}개 보입니다. 위치 보정은 테이프를 하나만 놓고 합니다.")
        target = objects[0]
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
    if dest:
        result["dest"] = dest
    cv2.imwrite(str(MASK_PATH), target["region"] * 255)
    TARGET_PATH.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"목표 물체: #{k} {result['name']}  u {result['u']}  v {result['v']}  Z {result['z_mm']} mm  각도 {result['angle_deg']}°  위Z {result['z_top_mm']} mm")
    print("저장:", MASK_PATH.as_posix())
    print("저장:", TARGET_PATH.as_posix())


if __name__ == "__main__":
    main()
