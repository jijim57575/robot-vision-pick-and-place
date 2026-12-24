"""물체를 섞어 놓은 장면을 찍어 저장한다.

실행: python capture_scene.py
      python capture_scene.py new   빈 작업대부터 다시 찍어 floor_depth.tiff를 덮어쓴다(카메라나 작업대가 움직였을 때)
- captures/floor_depth.tiff가 없으면 빈 작업대를 먼저 찍는다. 3_check_with_depth.py가 이 바닥을 쓴다
- 실행할 때마다 지난 scene_color.png, scene_depth.tiff를 먼저 지우고 장면을 새로 찍는다. 카메라 연결이나 촬영에 실패하면 장면 파일이 없어 pick_target.py가 멈춘다
촬영은 조에서 노트북 한 대로 하고, captures 폴더를 나눈다.
결과: captures/floor_depth.tiff, captures/scene_color.png, captures/scene_depth.tiff
"""

import sys
from pathlib import Path

import cv2
from mecheye.area_scan_3d_camera import Camera, Frame2DAnd3D
from mecheye.area_scan_3d_camera_utils import find_and_connect
from mecheye.shared import show_error

SAVE_DIR = Path("captures")
FLOOR = SAVE_DIR / "floor_depth.tiff"


def capture(camera: Camera):
    """컬러와 depth를 한 번 찍는다. 실패하면 None."""
    frame = Frame2DAnd3D()
    status = camera.capture_2d_and_3d(frame)
    if not status.is_ok():
        show_error(status)
        return None
    color = frame.frame_2d().get_color_image().data()  # H x W x 3, uint8 (BGR)
    depth = frame.frame_3d().get_depth_map().data()  # H x W, float32, 단위 mm
    return color, depth


def main() -> None:
    if sys.argv[1:] not in ([], ["new"]):
        raise SystemExit(f"'{' '.join(sys.argv[1:])}'는 쓸 수 없다. 장면만 찍기는 python capture_scene.py, 빈 작업대부터 다시 찍기는 python capture_scene.py new")
    for name in ("scene_color.png", "scene_depth.tiff"):  # 촬영에 실패했을 때 지난 장면으로 다음 단계가 돌지 않게 먼저 지운다
        (SAVE_DIR / name).unlink(missing_ok=True)
    camera = Camera()
    import builtins, os  # 카메라 번호 입력에 0을 자동으로 넣는다(카메라 1대)
    real_input = builtins.input
    builtins.input = lambda prompt="": (print(f"{prompt}0  (자동 입력)", flush=True), "0")[1]
    try:
        connected = find_and_connect(camera)
    finally:
        builtins.input = real_input
    if os.environ.get("AUTO_ENTER") == "1":  # 앱 연속 모드: 「물체를 섞어 놓되 … Enter」도 자동으로 넘긴다
        builtins.input = lambda prompt="": (print(f"{prompt}(연속 모드: 자동)", flush=True), "")[1]
    if not connected:
        return
    SAVE_DIR.mkdir(exist_ok=True)
    try:
        if sys.argv[1:] == ["new"] or not FLOOR.exists():
            input("작업대 위를 모두 치우고 Enter > ")
            shot = capture(camera)
            if shot is None:
                return
            cv2.imwrite(str(FLOOR), shot[1])  # float32 그대로 저장 (mm 값 보존)
            print("저장:", FLOOR)
        input("물체를 섞어 놓되 서로 떨어뜨리고 Enter > ")
        shot = capture(camera)
        if shot is None:
            return
        cv2.imwrite(str(SAVE_DIR / "scene_color.png"), shot[0])
        cv2.imwrite(str(SAVE_DIR / "scene_depth.tiff"), shot[1])
        print("저장:", SAVE_DIR / "scene_color.png", SAVE_DIR / "scene_depth.tiff")
    finally:
        camera.disconnect()


if __name__ == "__main__":
    main()
