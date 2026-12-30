"""— vision가 찾은 목표 물체를 로봇 베이스 좌표(mm)로 바꿔 base_target.json에 저장한다.

  픽셀 (u, v) + depth Z  →  카메라 좌표 (X, Y, Z)  →  로봇 베이스 좌표 (X, Y, Z)
        내부 파라미터 fx, fy, cx, cy            extrinsic T_base_cam (4×4)
한 점만 바꾸지 않고, vision 마스크(target_mask.png) 안에서 depth가 있는 픽셀을 모두 같은 식으로 베이스 좌표 점으로 바꾼다.
물체 윗면이 평평하지 않거나(비정형 물체) 카메라가 작업대를 비스듬히 봐도, 베이스 좌표에서는 Z가 곧 높이라 가장 높은 곳을 바로 고를 수 있다.
실행: python to_base.py      (src/calibration가 src/vision 옆에 있어야 한다)
연습: python to_base.py sample   (vision python pick_target.py sample이 captures/sample에 쓴 연습 target.json을 읽는다. 결과 base_target.json은 연습 파일(practice true)이 된다.
                                     model.pt 없이 target.json만 있으면 mask가 없으므로 높이로 그린 마스크를 쓴다)
필요: ../vision/target.json과 그것이 가리키는 장면 depth·target_mask.png·floor_depth.tiff, intrinsics.json, T_base_cam.json
      연습이면 make_sample.py가 intrinsics.json과 T_base_cam.json을 만든다.
      실제 장비면 save_intrinsics.py가 intrinsics.json을 만들고, T_base_cam.json은 save_home.py real이 만든다.
결과: base_target.json
      x_mm, y_mm: 마스크 점들의 베이스 X, Y 중앙값(물체 가운데)
      z_mm: 마스크 점들의 베이스 Z TOP_PCT 백분위(물체의 가장 높은 곳). 끝단은 이보다 위에 세운다
      table_z_mm: 같은 픽셀의 빈 작업대 점들의 베이스 Z 중앙값, height_mm = z_mm − table_z_mm (물체 높이)
      yaw_base_deg: 베이스 XY에서 점들이 가장 길게 퍼진 방향을 X축에서 잰 각도(−90 초과 90 이하, °). 퍼짐 비(spread_ratio, 긴 쪽 / 짧은 쪽)가
        ROUND_RATIO보다 작으면 둥근 물체로 보고 null이다(motion·gripper은 손목을 돌리지 않는다). image_angle_deg는 vision 사진 속 긴 변 각도 그대로다
      one_point_mm: 예전 방식(vision 중심 (u, v)와 Z 중앙값 한 점)으로 바꾼 베이스 좌표. 점 전체 결과와 비교만 한다
      captures/base_log.csv  (실행할 때마다 한 줄씩 덧붙는다. 검산에 쓴다)
target.json이 없으면 지난 base_target.json을 지우고 종료 코드 1로 멈춘다.
"""

import csv
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

PRACTICE_TARGET = len(sys.argv) > 1 and sys.argv[1] == "sample"  # vision 연습 장면의 target.json. 실제 장비 intrinsics.json, T_base_cam.json과 함께 써도 연습 결과로 남는다
TARGET_PATH = Path("../vision/captures/sample/target.json") if PRACTICE_TARGET else Path("../vision/target.json")
INTRINSICS_PATH = Path("intrinsics.json")
EXTRINSIC_PATH = Path("T_base_cam.json")
BASE_PATH = Path("base_target.json")
LOG_PATH = Path("captures") / "base_log.csv"
VISION_DIR = Path("../vision")  # target.json 안의 장면·마스크 경로는 vision 폴더 기준이다
TOP_PCT = 95  # 가장 높은 곳 = 마스크 점들의 베이스 Z 이 백분위. 최댓값 대신 95%라 튀는 점 하나에 끌려가지 않는다 [측정 제안]
ROUND_RATIO = 1.2  # 퍼짐 비(긴 쪽 / 짧은 쪽)가 이보다 작으면 둥근 물체로 보고 방향을 정하지 않는다 [측정 제안]
H_MIN_MM = 3.0  # 연습 target.json에 mask가 없을 때: 빈 작업대보다 이만큼 넘게 높은 픽셀을 물체로 본다(robot_sim find_objects와 같은 생각)


def read_json(path: Path, how: str) -> dict:
    if not path.exists():
        raise SystemExit(f"{path.as_posix()}이 없습니다. {how}")
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        raise SystemExit(f"{path.as_posix()}이 깨져 있습니다. 파일을 지운 뒤 이 파일을 만드는 단계를 다시 실행하세요: {how}") from None


def load_intrinsics(path: Path = INTRINSICS_PATH) -> dict:
    """내부 파라미터 fx, fy, cx, cy (px)."""
    k = read_json(path, "연습이면 make_sample.py, 카메라면 save_intrinsics.py를 실행하세요.")
    for key in ("fx", "fy", "cx", "cy"):
        if not isinstance(k.get(key), (int, float)) or k[key] <= 0:
            raise SystemExit(f"intrinsics.json의 {key}가 비어 있거나 0 이하입니다.")
    return k


def load_extrinsic(path: Path = EXTRINSIC_PATH) -> tuple[np.ndarray, bool]:
    """카메라 → 로봇 베이스 4×4 행렬(이동 성분 mm)과 연습 파일 여부.

    T_base_cam.json은 save_home.py real이 만든다(고정 카메라는 카메라 보정 결과. 연습 파일은 make_sample.py가 만든다). 파일 모양이 다르면 이 함수만 고친다.
    """
    data = read_json(path, "연습이면 src/calibration 폴더에서 python make_sample.py를 실행하고, 실제 장비면 eye_in_hand.json을 src/calibration에 두고 python save_home.py real로 T_base_cam.json을 만드세요.")
    if data.get("practice") is not True and data.get("setup") not in ("eye_to_hand", "eye_in_hand"):  # 어느 보정으로 만들었는지 모르는 파일로 실제 로봇을 움직이지 않게 막는다
        raise SystemExit("T_base_cam.json에 보정 방식(setup)이 없습니다. python save_home.py real로 다시 만드세요.")
    t = np.array(data.get("T_base_cam"), dtype=float)
    if t.shape != (4, 4) or not np.allclose(t[3], [0, 0, 0, 1]):
        raise SystemExit("T_base_cam은 4×4 행렬이고 마지막 줄이 [0, 0, 0, 1]이어야 합니다.")
    r = t[:3, :3]
    if not np.allclose(r @ r.T, np.eye(3), atol=1e-3) or not np.isclose(np.linalg.det(r), 1.0, atol=1e-3):
        raise SystemExit("T_base_cam의 방향 R(왼쪽 위 3×3)이 회전 행렬이 아닙니다. 손으로 고치지 말고 카메라 보정을 다시 해 저장하세요(손목 카메라면 python save_home.py real).")
    if np.abs(t[:3, 3]).max() < 10:
        raise SystemExit("T_base_cam의 이동 성분이 모두 10보다 작습니다. 단위가 m이거나 손으로 고친 파일입니다. 손으로 고치지 말고 카메라 보정을 다시 해 저장하세요(손목 카메라면 python save_home.py real).")
    return t, data.get("practice") is True


def pixel_to_camera(u: float, v: float, z: float, k: dict) -> np.ndarray:
    """픽셀 (u, v)와 depth Z(mm) → 카메라 좌표 (X, Y, Z) mm."""
    x = (u - k["cx"]) * z / k["fx"]
    y = (v - k["cy"]) * z / k["fy"]
    return np.array([x, y, z])


def camera_to_base(t_base_cam: np.ndarray, p_cam: np.ndarray) -> np.ndarray:
    """카메라 좌표 → 로봇 베이스 좌표. 4×4 행렬에 곱하려고 끝에 1을 붙인다. p_cam이 점 N개(3×N 배열)여도 같은 식으로 한 번에 바뀐다."""
    p = np.concatenate([p_cam, np.ones_like(p_cam[:1])])  # (X, Y, Z, 1). 점 N개면 맨 아래에 1을 N개 붙여 4×N이 된다
    # M @ v는 4×4 행렬 M과 길이 4 배열 v의 곱이고 길이 4 배열을 돌려준다. 배열 a의 앞 n개는 a[:n]이다. 예: (M @ v)[:2].
    p_base = (t_base_cam @ p)[:3]
    return p_base


def fold_half_turn(deg: float) -> float:
    """직사각형은 180° 돌려도 같은 모양이라 각도를 (−90, 90]로 접는다."""
    deg = (deg + 180.0) % 360.0 - 180.0  # [−180, 180)
    if deg <= -90.0:
        deg += 180.0
    elif deg > 90.0:
        deg -= 180.0
    return deg


def read_image(path: Path, how: str) -> np.ndarray:
    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise SystemExit(f"{path.as_posix()}이 없습니다. {how}")
    return image


def height_mask(depth: np.ndarray, floor: np.ndarray, u: float, v: float) -> np.ndarray:
    """연습용: 모델 마스크 대신 높이(빈 작업대 − 장면 > H_MIN_MM)로 (u, v) 자리 물체의 마스크를 그린다."""
    up = (np.nan_to_num(floor - depth, nan=0.0) > H_MIN_MM).astype(np.uint8)
    up = cv2.morphologyEx(up, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))  # 번들거려 빈 윗면 픽셀을 메운다
    _, labels = cv2.connectedComponents(up)
    r, c = round(v), round(u)
    window = labels[max(r - 40, 0) : r + 40, max(c - 40, 0) : c + 40]
    found = np.bincount(window[window > 0].ravel())
    if found.size == 0:
        raise SystemExit(f"연습 장면 ({u}, {v}) 둘레에 작업대보다 높은 물체가 없습니다. vision에서 python make_sample.py를 다시 실행하세요.")
    return labels == int(found.argmax())


def mask_points(target: dict, k: dict, t_base_cam: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """마스크 안에서 depth가 있는 픽셀을 모두 베이스 좌표 점으로 바꾼다. (물체 점 3×N, 같은 픽셀의 빈 작업대 점 3×M)."""
    how = "src/vision에서 python pick_target.py를 다시 실행하세요(연습이면 sample을 붙입니다). 연습 장면 사진이 없으면 src/vision에서 python make_sample.py를 먼저 실행합니다(model.pt 없이 됩니다)."
    if "mask" not in target and not PRACTICE_TARGET:
        raise SystemExit(f"target.json에 mask가 없습니다. 예전 vision 코드로 만든 파일입니다. {how}")
    depth_path = VISION_DIR / target["depth"]
    depth = read_image(depth_path, how)
    floor = read_image(depth_path.parent / "floor_depth.tiff", "src/vision에서 capture_scene.py(연습은 make_sample.py)로 빈 작업대를 먼저 찍으세요.")
    if "mask" in target:
        mask = read_image(VISION_DIR / target["mask"], how) > 0
    else:
        print("연습: target.json에 mask가 없어 모델 마스크 대신 높이(빈 작업대 − 장면)로 그린 마스크를 씁니다.")
        mask = height_mask(depth, floor, target["u"], target["v"])
    points = []
    for d in (depth, floor):
        v, u = np.nonzero(mask & np.isfinite(d) & (d > 0))  # 빈 픽셀(NaN, 0)은 뺀다
        points.append(camera_to_base(t_base_cam, pixel_to_camera(u, v, d[v, u], k)))
    if points[0].shape[1] == 0:
        raise SystemExit("마스크 안에 depth가 있는 픽셀이 없습니다. vision target.png에서 마스크가 물체 위에 있는지 보세요.")
    if points[1].shape[1] == 0:
        raise SystemExit("마스크 아래 빈 작업대 depth가 모두 비었습니다. 빈 작업대를 다시 찍으세요(vision captures/floor_depth.tiff를 지우고 capture_scene.py).")
    return points[0], points[1]


def spread_yaw(xy: np.ndarray) -> tuple[float | None, float]:
    """베이스 XY 점(2×N)이 가장 길게 퍼진 방향(°, X축에서)과 퍼짐 비(긴 쪽 / 짧은 쪽). 비가 ROUND_RATIO보다 작으면 방향은 None.

    점들의 공분산 행렬(2×2)에서 큰 고윳값의 고유벡터가 가장 길게 퍼진 방향이다(주성분). 고윳값은 그 방향 퍼짐의 제곱이라 비는 제곱근으로 낸다.
    """
    d = xy - xy.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(d @ d.T / d.shape[1])  # 고윳값이 작은 것부터 나온다
    ratio = math.sqrt(values[1] / max(values[0], 1e-9))
    if ratio < ROUND_RATIO:
        return None, ratio
    return fold_half_turn(math.degrees(math.atan2(vectors[1, 1], vectors[0, 1]))), ratio


def summarize(points: np.ndarray, table: np.ndarray) -> dict:
    """물체 점과 작업대 점(베이스, mm)에서 가운데 X, Y, 가장 높은 곳 Z, 작업대 Z, 높이, 방향."""
    top = float(np.percentile(points[2], TOP_PCT))
    table_z = float(np.median(table[2]))
    yaw, ratio = spread_yaw(points[:2])
    return {
        "x_mm": round(float(np.median(points[0])), 1),
        "y_mm": round(float(np.median(points[1])), 1),
        "z_mm": round(top, 1),
        "table_z_mm": round(table_z, 1),
        "height_mm": round(top - table_z, 1),
        "yaw_base_deg": None if yaw is None else round(yaw, 1) + 0.0,  # + 0.0: -0.0을 0.0으로
        "spread_ratio": round(ratio, 2),
        "points": int(points.shape[1]),
    }


def append_log(result: dict) -> None:
    """계산한 베이스 좌표를 base_log.csv 끝에 한 줄 덧붙인다."""
    LOG_PATH.parent.mkdir(exist_ok=True)
    new_file = not LOG_PATH.exists()
    with LOG_PATH.open("a", encoding="utf-8", newline="") as f:
        if new_file:
            f.write("name,x_mm,y_mm,z_mm,practice\n")
        f.write(f"{result['name']},{result['x_mm']},{result['y_mm']},{result['z_mm']},{result['practice']}\n")


def show_check_moves() -> None:
    """검산: base_log.csv의 실제 장비 값 마지막 세 줄에서 이어진 두 줄의 차이(옮긴 뒤 − 옮기기 전). 연습 파일 줄은 세지 않는다."""
    if not LOG_PATH.exists():
        return
    with LOG_PATH.open(encoding="utf-8", newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["practice"] == "False"]
    if len(rows) < 3:
        return
    print("검산(base_log.csv 실제 장비 값 마지막 세 줄: 옮기기 전, +X 50 mm, +Y 50 mm일 때)")
    for name, a, b in (("+X로 옮김", rows[-3], rows[-2]), ("+Y로 옮김", rows[-2], rows[-1])):
        print(f"  {name}: ΔX {float(b['x_mm']) - float(a['x_mm']):+.1f} mm  ΔY {float(b['y_mm']) - float(a['y_mm']):+.1f} mm")


def main() -> None:
    BASE_PATH.unlink(missing_ok=True)  # 이번에 못 바꾸면 지난 결과가 남지 않게 먼저 지운다
    how = "src/vision 폴더에서 python make_sample.py 번호, python pick_target.py sample을 먼저 실행하세요. src/vision에 model.pt가 있어야 합니다(없으면 담당자에게 받으세요)." if PRACTICE_TARGET else "터미널이 src/calibration 폴더인지 먼저 확인하세요(cd src/calibration). 폴더가 맞으면 src/vision 폴더에서 python pick_target.py를 먼저 실행하세요. 연습이면 src/vision에서 python make_sample.py 번호, python pick_target.py sample을 실행한 뒤 python to_base.py sample로 실행합니다(src/vision에 model.pt가 있어야 합니다. 없으면 담당자에게 받으세요). 목표 물체가 없으면 만들어지지 않습니다."
    target = read_json(TARGET_PATH, how)
    k = load_intrinsics()
    t_base_cam, practice_ext = load_extrinsic()
    practice_files = [name for name, is_practice in (("intrinsics.json", k.get("practice") is True),
                                                     ("T_base_cam.json", practice_ext),
                                                     ("vision 연습 장면 target.json", PRACTICE_TARGET)) if is_practice]
    practice = bool(practice_files)
    print(f"목표 물체: {target['name']}  u {target['u']}  v {target['v']}  Z {target['z_mm']} mm  사진 각도 {target.get('angle_deg')}°")
    if practice:
        print(f"연습 파일로 계산합니다({', '.join(practice_files)}). 실제 로봇에는 쓰지 않습니다.")

    p_cam = pixel_to_camera(target["u"], target["v"], target["z_mm"], k)
    print(f"한 점 (vision 중심과 Z 중앙값) 카메라 좌표 (mm): X {p_cam[0]:7.1f}  Y {p_cam[1]:7.1f}  Z {p_cam[2]:7.1f}")
    p_base = camera_to_base(t_base_cam, p_cam)
    print(f"한 점 (vision 중심과 Z 중앙값) 베이스 좌표 (mm): X {p_base[0]:7.1f}  Y {p_base[1]:7.1f}  Z {p_base[2]:7.1f}")

    obj = summarize(*mask_points(target, k, t_base_cam))
    if target.get("center_z_mm"):  # 바깥 원으로 맞춘 물건(타이어). 점들의 가운데는 바퀴살 사이로 보이는 작업대 높이가 섞여 몇 mm 벗어난다
        middle = camera_to_base(t_base_cam, pixel_to_camera(target["u"], target["v"], target["center_z_mm"], k))
        obj.update(x_mm=round(float(middle[0]), 1), y_mm=round(float(middle[1]), 1), yaw_base_deg=None)
    print(f"점 전체 {obj['points']}개 베이스 좌표 (mm): 가운데 X {obj['x_mm']:7.1f}  Y {obj['y_mm']:7.1f}  가장 높은 곳 Z {obj['z_mm']:7.1f}")
    print(f"작업대 Z {obj['table_z_mm']:.1f} mm  물체 높이 {obj['height_mm']:.1f} mm  (한 점과의 차이: ΔX {obj['x_mm'] - p_base[0]:+.1f}  ΔY {obj['y_mm'] - p_base[1]:+.1f}  ΔZ {obj['z_mm'] - p_base[2]:+.1f} mm)")
    yaw = obj["yaw_base_deg"]
    shape = f"둥근 물체로 봄(퍼짐 비 {obj['spread_ratio']} < {ROUND_RATIO}), 손목을 돌리지 않는다" if yaw is None else f"{yaw:.1f}° (−90 초과 90 이하, 퍼짐 비 {obj['spread_ratio']})"
    print("베이스 각도(가장 길게 퍼진 방향, 베이스 X축에서): " + shape)

    result = {
        "name": target["name"],
        **obj,
        "image_angle_deg": target.get("angle_deg"),
        "one_point_mm": [round(float(a), 1) for a in p_base],
        "camera_mm": [round(float(a), 1) for a in p_cam],
        "practice": practice,
    }
    BASE_PATH.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    append_log(result)
    show_check_moves()
    print("저장:", BASE_PATH.as_posix())


if __name__ == "__main__":
    main()
