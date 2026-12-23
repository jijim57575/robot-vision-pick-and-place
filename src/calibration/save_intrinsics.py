"""— 실제 Mech-Eye에서 내부 파라미터(fx, fy, cx, cy)를 읽어 intrinsics.json에 저장한다.

실행: python save_intrinsics.py   (조에서 1명. 만든 파일을 나눈다)
depth map의 내부 파라미터(depth camera matrix)를 쓴다. Z와 (u, v)가 depth map 기준이기 때문이다.
컬러와 depth map의 픽셀 위치가 서로 맞는다고 가정한다.
결과: intrinsics.json
"""

import json
from pathlib import Path

from mecheye.area_scan_3d_camera import Camera, CameraIntrinsics
from mecheye.area_scan_3d_camera_utils import find_and_connect
from mecheye.shared import show_error

SAVE_PATH = Path("intrinsics.json")


def main() -> None:
    camera = Camera()
    if not find_and_connect(camera):
        return
    try:
        intrinsics = CameraIntrinsics()
        status = camera.get_camera_intrinsics(intrinsics)
        if not status.is_ok():
            show_error(status)
            return
        m = intrinsics.depth.camera_matrix
        data = {"practice": False, "fx": m.fx, "fy": m.fy, "cx": m.cx, "cy": m.cy}
    finally:
        camera.disconnect()
    SAVE_PATH.write_text(json.dumps(data, indent=2), encoding="utf-8")
    print(f"fx {m.fx:.1f}  fy {m.fy:.1f}  cx {m.cx:.1f}  cy {m.cy:.1f}")
    print("저장:", SAVE_PATH.as_posix())


if __name__ == "__main__":
    main()
