"""calibration 손-눈 보정 — 손목 카메라가 로봇의 어디에 어떤 방향으로 달렸는지 구해 eye_in_hand.json으로 저장한다.

카메라나 그리퍼를 다시 달았으면 카메라 위치가 바뀌어 옛 eye_in_hand.json을 쓰지 못한다. 그때 이 코드로 다시 구한다.
보정 보드(ChArUco나 체스보드)를 작업대에 놓고 움직이지 않게 한 뒤, 펜던트로 로봇 자세를 바꿔 가며 보드를 찍는다.
한 장마다 「그때의 플랜지 자세와 관절 각도」와 「카메라가 본 보드 자세」를 한 쌍으로 handeye/에 저장한다.
카메라는 6번 축 앞 링크에 달려 있다. 6번 축을 돌리면 플랜지와 그리퍼만 돌고 카메라는 그대로다.
그래서 계산할 때 쌍마다 6번 축이 돈 만큼을 플랜지 자세에서 되돌린다(../app/calib.py의 solve_wrist).
6번 축 각도가 늘 때 플랜지가 어느 쪽으로 도는지는 두 방향을 모두 계산해 오차가 작은 쪽을 고른다.
찍은 쌍의 6번 축 각도가 서로 다를수록 이 방향이 확실해진다. 홈 포즈의 6번 축 각도는 찍은 범위 안이어야 한다.

실행: python handeye.py          연습: 모사 쌍 12개로 계산만 해 본다. 파일을 쓰지 않는다
      python handeye.py real     실제 장비: Enter마다 한 쌍을 찍고, q로 끝내면 계산해 eye_in_hand.json을 저장한다. 로봇은 움직이지 않는다
      python handeye.py solve    handeye/에 있는 쌍으로 계산만 다시 한다(오차가 큰 쌍의 파일을 지운 뒤)
필요: real은 robot.json의 ip, 실제 카메라의 intrinsics.json(python save_intrinsics.py),
      ../app/calib_board.json {"type": "charuco", "cols": 칸 수, "rows": 칸 수, "square_mm": 칸 한 변, "marker_mm": 마커 한 변}
      (없으면 real과 solve가 조에게 보드 종류와 값을 물어 만든다. 조마다 자기 보드를 세고 잰 값을 넣는다)
결과: handeye/pair_NNN.json과 png, handeye/board_overlay.png, eye_in_hand.json (옛 파일은 eye_in_hand_<날짜시각>.json으로 남긴다)
다음: 조에서 모든 쌍의 보드 정합을 확인하고 합격한 뒤에만 python save_home.py real로 T_base_cam.json을 만든다
"""

import importlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "app"))  # 보드 찾기와 계산은 app calib.py를 그대로 쓴다
calib = importlib.import_module("calib")

PAIR_DIR = Path("handeye")
BOARD_PATH = Path("../app/calib_board.json")
INTRINSICS_PATH = Path("intrinsics.json")
PRACTICE_T_FLANGE_CAM = np.array([[0.0, -1.0, 0.0, -100.0], [1.0, 0.0, 0.0, 30.0], [0.0, 0.0, 1.0, 60.0], [0.0, 0.0, 0.0, 1.0]])  # 연습용 정답
PRACTICE_T_BASE_BOARD = np.array([[1.0, 0.0, 0.0, 400.0], [0.0, 1.0, 0.0, 50.0], [0.0, 0.0, 1.0, 5.0], [0.0, 0.0, 0.0, 1.0]])
SIGN_TEXT = {1: "6번 축 각도가 늘면 플랜지가 +Z로 돈다", -1: "6번 축 각도가 늘면 플랜지가 −Z로 돈다", 0: "카메라가 플랜지와 함께 돈다"}


def report(pairs: list[dict]) -> dict:
    """계산하고 쌍마다의 오차, 6번 축 방향마다의 오차, 고른 방향을 찍는다."""
    try:
        result = calib.solve_wrist(pairs)
    except ValueError as e:
        raise SystemExit(str(e)) from None
    print("글로벌 정합: 보드 첫 안쪽 모서리의 로봇 베이스 좌표(mm)")
    print(f"{'쌍':<10}{'6번 축 °':>10}{'X':>10}{'Y':>10}{'Z':>10}{'어긋남 mm':>12}{'°':>8}")
    for p, q, pose in zip(pairs, result["per_pair"], result["T_base_board"], strict=True):
        x, y, z = pose[:3, 3]
        print(f"{q['name']:<10}{p['joints_deg'][5]:>10.1f}{x:>10.2f}{y:>10.2f}{z:>10.2f}{q['mm']:>12.2f}{q['deg']:>8.2f}")
    for sign, mm in result["by_sign"].items():
        print(f"  {SIGN_TEXT[sign]}고 보면: 보정 오차 {mm:.2f} mm")
    low, high = result["joint6_range_deg"]
    print(f"고른 것: {SIGN_TEXT[result['joint6_sign']]}. 보정 오차 {result['err_mm']:.2f} mm, {result['err_deg']:.2f}° ({len(pairs)}쌍)")
    print(f"찍은 6번 축 범위 {low:.1f}~{high:.1f}°. 홈 포즈의 6번 축 각도가 이 범위 안이어야 save_home.py real이 저장한다.")
    for w in result["similar"]:
        print(f"  {w['name']}: 앞 쌍과 카메라 방향 차이가 {w['deg']:.1f}°뿐이다. 더 기울이거나 돌린 자세로 찍으면 오차가 줄어든다.")
    return result


def board_overlay(result: dict, board: dict) -> np.ndarray:
    """쌍별 보드의 안쪽 모서리를 같은 베이스 좌표와 축척으로 겹친다. 쌍별로 중심을 맞추지 않는다."""
    cols, rows = calib.corner_grid(board)
    corners = np.zeros((3, rows * cols))
    corners[:2] = np.mgrid[0:cols, 0:rows].reshape(2, -1) * board["square_mm"]
    poses = np.asarray(result["T_base_board"])
    points = poses[:, :3, :3] @ corners + poses[:, :3, 3:4]
    low, high = points.min(axis=(0, 2)), points.max(axis=(0, 2))
    center = (low + high) / 2
    scale = 540 / max(high - low)
    pixels = np.rint((points - center[:, None]) * scale).astype(np.int32)
    worst = max(range(len(poses)), key=lambda i: result["per_pair"][i]["mm"])
    blue, red = (176, 100, 20), (35, 55, 210)
    image = np.full((680, 1800, 3), 255, np.uint8)
    label = f"Robot base   |   {len(poses)} pairs   |   {scale:.2f} px/mm   |   ring = first corner"
    cv2.putText(image, label, (30, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (40, 40, 40), 2, cv2.LINE_AA)
    label = f"Max position error: {result['per_pair'][worst]['name']}  ({result['err_mm']:.2f} mm)"
    cv2.putText(image, label, (1120, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8, red, 2, cv2.LINE_AA)
    order = [i for i in range(len(poses)) if i != worst] + [worst]  # 위치 오차가 가장 큰 쌍을 맨 위에 그린다
    for panel, (a, b) in enumerate(((0, 1), (0, 2), (1, 2))):
        left = 600 * panel
        label = f"+{'XYZ'[a]} right, +{'XYZ'[b]} up"
        cv2.putText(image, label, (left + 30, 83), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (40, 40, 40), 2, cv2.LINE_AA)
        for i in order:
            color = red if i == worst else blue
            xy = np.column_stack((left + 300 + pixels[i, a], 380 - pixels[i, b]))
            cv2.polylines(image, [xy[[0, -rows, -1, rows - 1]]], True, color, 1, cv2.LINE_AA)
            for point in xy:
                cv2.circle(image, tuple(point), 2, color, -1, cv2.LINE_AA)
            cv2.circle(image, tuple(xy[0]), 7, color, 2, cv2.LINE_AA)
    return image


def ask_board() -> dict:
    """조에게 보드 종류와 값을 묻는다. 1, 2나 숫자가 아니면 ValueError."""
    kind = input("보드 종류 (1 = ChArUco: 흰 칸마다 마커가 있다, 2 = 체스보드) > ").strip()
    if kind == "1":
        return {"type": "charuco", "cols": int(input("가로 칸 수 > ")), "rows": int(input("세로 칸 수 > ")), "square_mm": float(input("칸 한 변 (mm) > ")), "marker_mm": float(input("마커 한 변 (mm) > "))}
    if kind == "2":
        return {"type": "chessboard", "cols": int(input("안쪽 모서리 가로 수 > ")), "rows": int(input("안쪽 모서리 세로 수 > ")), "square_mm": float(input("칸 한 변 (mm) > "))}
    raise ValueError(kind)


def board_text(board: dict) -> str:
    if board["type"] == "charuco":
        return f"ChArUco 가로 {board['cols']}칸, 세로 {board['rows']}칸, 칸 한 변 {board['square_mm']:g} mm, 마커 한 변 {board['marker_mm']:g} mm"
    return f"체스보드 안쪽 모서리 가로 {board['cols']}, 세로 {board['rows']}, 칸 한 변 {board['square_mm']:g} mm"


def team_board() -> dict:
    """우리 조 보드 값. calib_board.json이 없으면 조에게 보드 종류와 값을 물어 저장하고, 틀린 값이면 다시 묻는다."""
    if BOARD_PATH.exists():
        try:
            board = calib.load_board(BOARD_PATH)
        except (OSError, ValueError) as e:
            raise SystemExit(f"보드 값 파일 {BOARD_PATH.as_posix()}을 읽지 못했습니다({e}). 파일을 지우고 다시 실행하면 값을 다시 묻습니다.") from None
        print(f"보드 값: {board_text(board)}. 우리 조 보드와 다르면 {BOARD_PATH.as_posix()}과 {PAIR_DIR.as_posix()}/의 pair_ 파일을 지우고 다시 실행해 처음부터 찍으세요.")
        return board
    old = len(list(PAIR_DIR.glob("pair_*.json")))
    if old:  # 이 쌍들을 찍을 때의 보드 값을 알 수 없다. 새 값과 섞으면 보정이 틀린다
        raise SystemExit(f"{PAIR_DIR.as_posix()}/에 이미 찍은 쌍이 {old}개 있는데 보드 값 파일이 없습니다. 다른 보드 값이나 옛 카메라 위치에서 찍은 쌍일 수 있어 새 값과 섞어 쓰지 못합니다. pair_ 파일을 지우거나 다른 폴더로 옮긴 뒤 다시 실행해 처음부터 찍으세요.")
    print("우리 조 보정 보드 값을 입력하세요. 칸 수는 세고 길이는 자로 잽니다. 체스보드의 안쪽 모서리 수는 칸 수 − 1입니다.")
    while True:
        try:
            board = ask_board()
        except ValueError:
            print("보드 종류는 1이나 2, 나머지는 숫자만 입력하세요. 칸 수와 모서리 수는 정수입니다.")
            continue
        BOARD_PATH.write_text(json.dumps(board, indent=2), encoding="utf-8")
        try:
            board = calib.load_board(BOARD_PATH)
        except ValueError as e:
            BOARD_PATH.unlink()
            print(f"{e} 다시 입력하세요.")
            continue
        print(f"보드 값 저장: {BOARD_PATH.as_posix()} ({board_text(board)})")
        return board


def camera_matrix() -> np.ndarray:
    k = json.loads(INTRINSICS_PATH.read_text(encoding="utf-8")) if INTRINSICS_PATH.exists() else {}
    if k.get("practice") is not False or not all(isinstance(k.get(key), (int, float)) for key in ("fx", "fy", "cx", "cy")):
        raise SystemExit("실제 카메라의 intrinsics.json이 없습니다. python save_intrinsics.py real을 먼저 실행하세요.")
    return np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.0]])


def shoot_pairs(board: dict) -> None:
    """Enter마다 보드를 찍고 로봇 자세를 읽어 한 쌍을 저장한다. 이미 있는 쌍 뒤에 이어 붙인다."""
    from mecheye.area_scan_3d_camera import Camera, Frame2DAnd3D
    from mecheye.area_scan_3d_camera_utils import find_and_connect
    from mecheye.shared import show_error

    k = camera_matrix()
    home = calib._save_home_calib()  # 로봇 상태 읽기는 save_home.py와 같은 방법을 쓴다
    ip = home.lab_robot_json()[0]["ip"]
    camera = Camera()
    if not find_and_connect(camera):
        raise SystemExit("카메라에 연결하지 못했습니다.")
    try:
        while True:
            count = len(calib.load_pairs(PAIR_DIR))
            if input(f"지금 {count}쌍. 로봇을 다음 자세로 옮기고 멈춘 뒤 Enter (끝내려면 q) > ").strip().lower() == "q":
                return
            frame = Frame2DAnd3D()
            status = camera.capture_2d_and_3d(frame)
            if not status.is_ok():
                show_error(status)
                continue
            color = frame.frame_2d().get_color_image().data()
            t_cam_board = calib.find_board(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), board, k)
            if t_cam_board is None:
                print("보드 못 찾음: 이 자세는 저장하지 않았습니다. 반사가 없게 자세를 바꾸세요. ChArUco는 안쪽 모서리가 6개 이상 보이면 되고, 체스보드는 사진 안에 다 들어와야 합니다.")
                continue
            pose, joints = home.read_real(ip)
            name = calib.save_pair([pose.x_mm, pose.y_mm, pose.z_mm, *pose.rotation_deg], t_cam_board, color, PAIR_DIR, joints)
            print(f"저장: {PAIR_DIR.as_posix()}/{name}.json  6번 축 {joints[5]:.1f}°  카메라에서 보드까지 {np.linalg.norm(t_cam_board[:3, 3]):.0f} mm")
    finally:
        camera.disconnect()


def main() -> None:
    if sys.argv[1:] not in ([], ["real"], ["solve"]):
        raise SystemExit("실행: python handeye.py (연습) | python handeye.py real (찍고 계산) | python handeye.py solve (계산만)")
    if not Path("handeye.py").exists():
        raise SystemExit("터미널이 src/calibration 폴더가 아닙니다. cd src/calibration로 옮긴 뒤 다시 실행하세요.")
    if not sys.argv[1:]:
        result = report(calib.synthetic_wrist_pairs(PRACTICE_T_FLANGE_CAM, PRACTICE_T_BASE_BOARD, 12, noise_mm=0.5, noise_deg=0.2, seed=0))
        off = np.linalg.norm(result["T_flange_cam"][:3, 3] - PRACTICE_T_FLANGE_CAM[:3, 3])
        print(f"연습: 정답 카메라 위치와 {off:.2f} mm 차이. 파일은 쓰지 않았습니다. 실제 장비에서는 python handeye.py real")
        return
    board = team_board()
    if sys.argv[1] == "real":
        shoot_pairs(board)
    result = report(calib.load_pairs(PAIR_DIR))
    overlay = PAIR_DIR / "board_overlay.png"
    if not cv2.imwrite(str(overlay), board_overlay(result, board)):
        raise SystemExit(f"{overlay.as_posix()}을 저장하지 못했습니다. 보정 결과를 갱신하지 않았습니다.")
    print(f"글로벌 정합: {overlay.as_posix()} (빨간색은 위치 오차가 가장 큰 쌍입니다. 불합격 표시가 아닙니다.)")
    path = calib.save_wrist_result(result, Path("."))
    print(f"저장: {path.as_posix()} (T_flange_cam, 6번 축 {result['joint6_deg']:.1f}° 기준). 조에서 정합을 확인하고 합격한 뒤에만 python save_home.py real을 실행하세요.")


if __name__ == "__main__":
    main()
