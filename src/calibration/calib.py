"""손목 카메라(eye-in-hand) 보정 계산 — 보드 사진과 플랜지 자세 쌍으로 T_flange_cam을 구한다. 화면과 로봇 없이 쓴다.

  find_board     사진에서 보드(ChArUco나 체스보드)를 찾아 T_cam_board를 낸다(solvePnP). ChArUco는 모서리 6개 이상만 보이면 된다
  save_pair      플랜지 자세와 T_cam_board를 한 쌍으로 저장한다(사진 있으면 png도)
  solve_wrist    보드를 작업대에 두고 찍은 쌍 3개 이상으로 T_flange_cam과 보정 오차(mm, °)를 낸다(cv2.calibrateHandEye). 6번 축 각도를 함께 쓴다
  save_wrist_result  calibration/eye_in_hand.json으로 저장한다. 옛 파일은 eye_in_hand_<날짜시각>.json으로 남긴다
실행: calibration/handeye.py가 부른다(import calib). 단위는 mm와 °, 플랜지 자세는 로봇 브리지 get_state의 flange_pose [x, y, z, rx, ry, rz]
읽는 것: app/calib_board.json {"type": "chessboard", "cols": 안쪽 모서리 수, "rows": 안쪽 모서리 수, "square_mm": 칸 한 변}
        또는 {"type": "charuco", "cols": 칸 수, "rows": 칸 수, "square_mm": 칸 한 변, "marker_mm": 마커 한 변}, 쌍 폴더의 pair_NNN.json
쓰는 것: 쌍 폴더의 pair_NNN.json(+png), calibration/eye_in_hand.json
오일러 각 규칙은 calibration/save_home.py의 pose_matrix를 그대로 쓴다(R = Rz @ Ry @ Rx).
"""

import importlib.util
import json
import sys
from datetime import datetime
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np

CALIBRATION_DIR = Path(__file__).resolve().parent
APP_ROOT = CALIBRATION_DIR.parent / "app"  # 보드 치수와 찍은 쌍은 전부터 쓰던 app 폴더에 그대로 둔다
BOARD_PATH = APP_ROOT / "calib_board.json"
CALIB_DIR = APP_ROOT / "calib"
MIN_PAIRS = 3
ROTATION_MIN_DEG = 10.0  # 앞 자세와 회전 차이가 이보다 작으면 경고(측정 제안)
JOINT6_SIGNS = (1, -1, 0)  # 6번 축 각도가 늘 때 플랜지가 플랜지 Z축으로 도는 방향(+, −). 0은 카메라가 플랜지와 함께 도는 경우
CHARUCO_DICTS = ("DICT_5X5_1000", "DICT_4X4_1000", "DICT_6X6_1000", "DICT_7X7_1000")  # 작은 사전(_50, _100, _250)은 _1000의 앞부분이라 함께 찾는다
CHARUCO_MIN_CORNERS = 6
SWAP_XY = np.array([[0.0, 1, 0, 0], [1, 0, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]])  # 가로와 세로를 바꿔 찾은 보드 좌표를 입력한 방향으로 돌린다


def load_board(path: Path = BOARD_PATH) -> dict:
    """calib_board.json을 읽는다. 칸 수와 칸 크기가 양수가 아니면 멈춘다."""
    if not path.exists():
        raise ValueError(f"{path.name}이 없습니다. 보드의 안쪽 모서리 수(cols, rows)와 칸 한 변 mm(square_mm)를 적어 두세요.")
    board = json.loads(path.read_text(encoding="utf-8"))
    if board.get("type") not in ("chessboard", "charuco"):
        raise ValueError(f"{path.name}의 type은 chessboard나 charuco여야 합니다.")
    if not (isinstance(board.get("cols"), int) and isinstance(board.get("rows"), int) and board["cols"] >= 3 and board["rows"] >= 3):
        raise ValueError(f"{path.name}의 cols, rows는 3 이상의 정수여야 합니다(체스보드는 안쪽 모서리 수, ChArUco는 칸 수).")
    if not isinstance(board.get("square_mm"), (int, float)) or board["square_mm"] <= 0:
        raise ValueError(f"{path.name}의 square_mm는 0보다 큰 숫자(mm)여야 합니다.")
    if board["type"] == "charuco" and not (isinstance(board.get("marker_mm"), (int, float)) and 0 < board["marker_mm"] < board["square_mm"]):
        raise ValueError(f"{path.name}의 marker_mm는 0보다 크고 square_mm보다 작은 숫자(mm)여야 합니다.")
    return board


def corner_grid(board: dict) -> tuple[int, int]:
    """안쪽 모서리 수(가로, 세로). ChArUco의 cols, rows는 칸 수라 하나씩 적다."""
    less = 1 if board.get("type") == "charuco" else 0
    return board["cols"] - less, board["rows"] - less


def _charuco_points(gray: np.ndarray, board: dict) -> tuple[np.ndarray, np.ndarray, bool] | None:
    """ChArUco 보드에서 보이는 모서리의 (보드 좌표 mm, 사진 좌표, 가로와 세로를 바꿔 찾았는가). 6개가 안 보이면 None.

    마커 번호가 놓인 방향은 보드를 봐서는 알 수 없어 입력한 가로, 세로와 바꾼 것을 모두 찾아본다.
    """
    square = board["square_mm"]
    for name in CHARUCO_DICTS:
        for swap in (False, True):
            size = (board["rows"], board["cols"]) if swap else (board["cols"], board["rows"])
            grid = cv2.aruco.CharucoBoard(size, square, board["marker_mm"], cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name)))
            corners, ids, _, _ = cv2.aruco.CharucoDetector(grid).detectBoard(gray)
            if ids is not None and len(ids) >= CHARUCO_MIN_CORNERS:
                return (grid.getChessboardCorners()[ids.ravel()] - (square, square, 0)).astype(np.float32), corners, swap
    return None


@lru_cache(maxsize=1)
def _save_home_calib():
    if str(CALIBRATION_DIR) not in sys.path:
        sys.path.insert(0, str(CALIBRATION_DIR))  # save_home.py가 robot_io를 import한다
    spec = importlib.util.spec_from_file_location("save_home_calib", CALIBRATION_DIR / "save_home.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _pose_matrix(flange_pose) -> np.ndarray:
    """플랜지 자세 [x, y, z, rx, ry, rz] → 4×4 T_base_flange. calibration save_home.py의 pose_matrix를 그대로 쓴다."""
    module = _save_home_calib()
    x, y, z, rx, ry, rz = (float(v) for v in flange_pose)
    return module.pose_matrix(module.robot_io.Pose(x, y, z, (rx, ry, rz)))


def find_board(gray: np.ndarray, board: dict, k: np.ndarray, dist: np.ndarray | None = None) -> np.ndarray | None:
    """회색 사진에서 보드를 찾아 T_cam_board(4×4, 이동 mm)를 낸다. 못 찾으면 None.

    보드 좌표는 첫 안쪽 모서리가 원점, X는 cols 방향, Y는 rows 방향, Z는 보드 면에 수직이다.
    체스보드는 모든 안쪽 모서리가 보여야 하고, ChArUco는 보이는 모서리만 쓴다.
    """
    swap = False
    if board.get("type") == "charuco":
        seen = _charuco_points(gray, board)
        if seen is None:
            return None
        obj, corners, swap = seen
    else:
        size = (board["cols"], board["rows"])
        found, corners = cv2.findChessboardCorners(gray, size)
        if not found:
            return None
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        obj = np.zeros((size[0] * size[1], 3), np.float32)
        obj[:, :2] = np.mgrid[0 : size[0], 0 : size[1]].T.reshape(-1, 2) * board["square_mm"]
    dist = np.zeros(5) if dist is None else dist
    ok, rvec, tvec = cv2.solvePnP(obj, corners, np.asarray(k, dtype=float), dist)
    if not ok:
        return None
    t = np.eye(4)
    t[:3, :3] = cv2.Rodrigues(rvec)[0]
    t[:3, 3] = tvec.ravel()
    return t @ SWAP_XY if swap else t


def save_pair(flange_pose, t_cam_board: np.ndarray, image: np.ndarray | None = None, calib_dir: Path = CALIB_DIR, joints_deg=None) -> str:
    """한 쌍을 pair_NNN.json(과 pair_NNN.png)으로 저장하고 이름(pair_NNN)을 돌려준다. joints_deg(관절 6개 °)는 손목 카메라 보정에서만 넣는다."""
    calib_dir.mkdir(parents=True, exist_ok=True)
    number = max((int(p.stem[5:]) for p in calib_dir.glob("pair_[0-9][0-9][0-9]*.json")), default=0) + 1
    name = f"pair_{number:03d}"
    if image is not None:
        cv2.imwrite(str(calib_dir / f"{name}.png"), image)
    data = {"flange_pose": [float(v) for v in flange_pose], "T_cam_board": np.asarray(t_cam_board, dtype=float).tolist()}
    if joints_deg is not None:
        data["joints_deg"] = [float(v) for v in joints_deg]
    (calib_dir / f"{name}.json").write_text(json.dumps(data, indent=2), encoding="utf-8")
    return name


def load_pairs(calib_dir: Path = CALIB_DIR) -> list[dict]:
    """저장된 쌍을 이름순으로 읽는다. 각 쌍은 {name, flange_pose(6), T_cam_board(4×4 배열)}. 파일에 joints_deg가 있으면 그것도 넣는다."""
    pairs = []
    for path in sorted(calib_dir.glob("pair_*.json")):
        data = json.loads(path.read_text(encoding="utf-8"))
        pair = {"name": path.stem, "flange_pose": data["flange_pose"], "T_cam_board": np.array(data["T_cam_board"], dtype=float)}
        if "joints_deg" in data:
            pair["joints_deg"] = data["joints_deg"]
        pairs.append(pair)
    return pairs


def _inv(t: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return out


def _angle_deg(r: np.ndarray) -> float:
    return float(np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1.0, 1.0))))


def _mean_rotation(rs: list[np.ndarray]) -> np.ndarray:
    u, _, vt = np.linalg.svd(sum(rs))
    return u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt


def _calibrate(gripper: list[np.ndarray], pairs: list[dict]) -> np.ndarray:
    """cv2.calibrateHandEye(PARK) 한 번. gripper는 쌍마다의 「손」 자세(4×4), 결과는 카메라 → 손이 붙은 쪽 행렬.

    방법은 PARK. 기본값 TSAI는 모사 잡음(0.5 mm, 0.2°) 15쌍에서 위치가 12~141 mm 어긋났고 PARK는 1.3 mm 안이었다.
    """
    r_cam, t_cam = cv2.calibrateHandEye(
        [g[:3, :3] for g in gripper],
        [g[:3, 3].reshape(3, 1) for g in gripper],
        [p["T_cam_board"][:3, :3] for p in pairs],
        [p["T_cam_board"][:3, 3].reshape(3, 1) for p in pairs],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    t = np.eye(4)
    t[:3, :3] = r_cam
    t[:3, 3] = t_cam.ravel()
    return t


def _spread(pairs: list[dict], poses: list[np.ndarray]) -> list[dict]:
    """모든 쌍에서 같아야 하는 자세(poses)가 평균에서 벗어난 정도를 쌍마다 [{name, mm, deg}]로 낸다."""
    mean_t = np.mean([t[:3, 3] for t in poses], axis=0)
    mean_r = _mean_rotation([t[:3, :3] for t in poses])
    return [
        {"name": p.get("name", f"pair_{i + 1:03d}"), "mm": float(np.linalg.norm(t[:3, 3] - mean_t)), "deg": _angle_deg(mean_r.T @ t[:3, :3])}
        for i, (p, t) in enumerate(zip(pairs, poses, strict=True))
    ]


def _rz(deg: float) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = cv2.Rodrigues(np.array([0.0, 0.0, np.radians(deg)]))[0]
    return t


def _joint6(pairs: list[dict]) -> list[float]:
    if any(len(p.get("joints_deg") or ()) != 6 for p in pairs):
        raise ValueError("손목 카메라 보정에는 쌍마다 관절 각도 6개(joints_deg)가 필요합니다. calibration에서 python handeye.py real로 찍은 쌍을 쓰세요.")
    return [float(p["joints_deg"][5]) for p in pairs]


def solve_wrist(pairs: list[dict]) -> dict:
    """손목 카메라(eye-in-hand) 보정. 쌍 3개 이상으로 카메라 자세와 쌍별 보드 자세(T_base_board), 오차를 구한다.

    보드는 작업대에 놓여 움직이지 않고 카메라가 로봇과 함께 움직인다. 카메라가 6번 축 앞 링크에 달려 있으면
    6번 축을 돌려도 카메라는 그대로고 플랜지만 돈다. 그래서 쌍마다 6번 축이 첫 쌍보다 더 돈 각도를 플랜지 자세에서
    되돌린 자세(T_base_flange @ Rz(−부호 × 각도 차))를 「손」으로 쓴다. 플랜지 Z축이 6번 축이라고 본다.
    부호는 JOINT6_SIGNS 세 가지를 모두 계산해 보정 오차가 가장 작은 것을 고른다. by_sign은 부호마다의 오차(mm)다.
    T_flange_cam은 6번 축이 joint6_deg(첫 쌍의 각도)일 때의 카메라 → 플랜지 행렬이다.
    보정 오차 = 쌍마다 T_base_board = 손 @ T_flange_cam @ T_cam_board를 다시 계산했을 때 평균에서 흩어진 정도(이동 mm, 회전 °).
    similar = 앞 쌍과 카메라 방향 차이가 ROTATION_MIN_DEG 미만인 쌍 [{name, deg}].
    """
    if len(pairs) < MIN_PAIRS:
        raise ValueError(f"보정에는 쌍이 {MIN_PAIRS}개 이상 필요합니다. 지금 {len(pairs)}개입니다. 자세를 바꿔 더 찍으세요.")
    q6 = _joint6(pairs)
    flanges = [_pose_matrix(p["flange_pose"]) for p in pairs]
    tried = {}
    for sign in JOINT6_SIGNS:
        hands = [f @ _rz(-sign * (q - q6[0])) for f, q in zip(flanges, q6, strict=True)]
        x = _calibrate(hands, pairs)
        boards = [h @ x @ p["T_cam_board"] for h, p in zip(hands, pairs, strict=True)]
        tried[sign] = (x, boards, _spread(pairs, boards))
    by_sign = {sign: max(q["mm"] for q in per_pair) for sign, (_, _, per_pair) in tried.items()}
    sign = min(by_sign, key=by_sign.get)
    x, boards, per_pair = tried[sign]
    turns = [_angle_deg(a["T_cam_board"][:3, :3] @ b["T_cam_board"][:3, :3].T) for a, b in zip(pairs, pairs[1:])]
    return {
        "T_flange_cam": x,
        "T_base_board": boards,
        "joint6_deg": q6[0],
        "joint6_sign": sign,
        "joint6_range_deg": [min(q6), max(q6)],
        "by_sign": by_sign,
        "err_mm": by_sign[sign],
        "err_deg": max(q["deg"] for q in per_pair),
        "per_pair": per_pair,
        "similar": [{"name": p.get("name", f"pair_{i + 2:03d}"), "deg": deg} for i, (p, deg) in enumerate(zip(pairs[1:], turns)) if deg < ROTATION_MIN_DEG],
    }


def save_wrist_result(result: dict, d6_dir: Path = CALIBRATION_DIR) -> Path:
    """calibration/eye_in_hand.json을 쓴다. 옛 파일이 있으면 먼저 eye_in_hand_<YYYYmmdd_HHMMSS>.json으로 이름을 바꿔 남긴다."""
    path = Path(d6_dir) / "eye_in_hand.json"
    now = datetime.now()
    if path.exists():
        path.rename(path.with_name(f"eye_in_hand_{now:%Y%m%d_%H%M%S}.json"))
    data = {
        "units": "mm",
        "date": now.isoformat(timespec="seconds"),
        "T_flange_cam": np.asarray(result["T_flange_cam"], dtype=float).tolist(),
        "joint6_deg": result["joint6_deg"],
        "joint6_sign": result["joint6_sign"],
        "joint6_range_deg": result["joint6_range_deg"],
        "err_mm": result["err_mm"],
        "err_deg": result["err_deg"],
        "n_pairs": len(result["per_pair"]),
    }
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")
    return path


def _rot_xyz_deg(rng: np.random.Generator, sigma_deg: float) -> np.ndarray:
    """작은 무작위 회전 행렬(축 방향 무작위, 각도 표준편차 sigma_deg)."""
    return cv2.Rodrigues(np.radians(rng.normal(0, sigma_deg, 3)))[0]


def synthetic_wrist_pairs(
    t_flange_cam: np.ndarray, t_base_board: np.ndarray, n: int, sign: int = 1, noise_mm: float = 0.0, noise_deg: float = 0.0, seed: int = 0
) -> list[dict]:
    """손목 카메라 모사 쌍 n개(시험과 연습 모드용). t_flange_cam은 6번 축이 첫 쌍의 각도일 때의 값이다.

    플랜지는 보드 위 300~400 mm에서 아래를 보며 무작위로 기울고(±25°), 6번 축 각도는 쌍마다 ±60° 안에서 다르다.
    카메라 자세 = T_base_flange @ Rz(−sign × 6번 축 각도 차) @ t_flange_cam, T_cam_board = inv(카메라 자세) @ t_base_board에 잡음을 더한다.
    """
    rng = np.random.default_rng(seed)
    center = np.asarray(t_base_board, dtype=float)[:3, 3]
    pairs = []
    for i in range(n):
        x, y, z = center + rng.uniform(-80, 80, 3) + [0.0, 0.0, 350.0]
        rx, ry, rz, q6 = 180.0 + rng.uniform(-25, 25), rng.uniform(-25, 25), rng.uniform(-180, 180), rng.uniform(-60, 60)
        flange_pose = [float(x), float(y), float(z), float(rx), float(ry), float(rz)]
        joints = [0.0, 0.0, 0.0, 0.0, 0.0, float(q6)]
        camera = _pose_matrix(flange_pose) @ _rz(-sign * (q6 - (pairs[0]["joints_deg"][5] if pairs else q6))) @ np.asarray(t_flange_cam, dtype=float)
        t = _inv(camera) @ np.asarray(t_base_board, dtype=float)
        if noise_mm or noise_deg:
            t[:3, :3] = t[:3, :3] @ _rot_xyz_deg(rng, noise_deg)
            t[:3, 3] += rng.normal(0, noise_mm, 3)
        pairs.append({"name": f"pair_{i + 1:03d}", "flange_pose": flange_pose, "joints_deg": joints, "T_cam_board": t})
    return pairs
