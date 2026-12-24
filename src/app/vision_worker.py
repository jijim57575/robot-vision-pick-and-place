"""비전 상주 프로그램. 앱이 켜질 때 한 번 띄워, 촬영 · 검출 · 좌표변환을 프로그램 하나에서 한다.

- 켤 때: 카메라 찾기(discover)와 검출 모델 읽기·예열을 미리 한다. 그래서 「촬영」을 누른 뒤에는 연결·촬영·추론만 남는다.
- 카메라 연결 유지(ON): 연결해 둔 채로 셔터만 누른다. OFF: 찍을 때마다 미리 찾아 둔 카메라에 연결 → 촬영 → 끊기.
- 앱이 한 줄 명령을 보내면 끝에 "@@DONE <코드> <이유>"를 낸다. 시간은 "[시간] 항목: x s"로 낸다(앱이 timing_log.csv에 남김).
  명령: status | connect | disconnect | keep on|off | capture | detect [sample] | tobase [sample]
- 검출 속도 설정은 src/settings.json의 "vision"에서 바꾼다(없으면 아래 기본값).
직접 실행하지 않는다. 이 파일이 없거나 죽으면 앱은 예전 방식(스크립트를 하나씩 실행)으로 돌아간다.
"""

import importlib
import json
import os
import sys
import time
import traceback
from pathlib import Path

CODE = Path(__file__).resolve().parent.parent
vision, calibration = CODE / "vision", CODE / "calibration"
VISION = {"DETECTIONS_PER_IMG": 20, "RPN_PRE_NMS_TEST": 500, "RPN_POST_NMS_TEST": 300, "MIN_SIZE": 800, "FP16": True, "WARMUP": 2}
try:
    VISION.update(json.loads((CODE / "settings.json").read_text(encoding="utf-8")).get("vision", {}))
except (OSError, ValueError):
    pass

_t = [time.monotonic()]


def lap(label: str) -> None:
    now = time.monotonic()
    print(f"[시간] {label}: {now - _t[0]:.2f} s", flush=True)
    _t[0] = now


def lap_reset() -> None:
    _t[0] = time.monotonic()


# ---------- 카메라 ----------
cam = {"camera": None, "info": None, "connected": False, "keep": False, "error": ""}
try:
    from mecheye.area_scan_3d_camera import Camera, Frame2DAnd3D
    from mecheye.shared import show_error
except ImportError as e:  # 카메라 SDK가 없는 노트북(연습)
    Camera = Frame2DAnd3D = show_error = None
    cam["error"] = f"카메라 SDK가 없습니다({e})"


def discover() -> None:
    if Camera is None:
        return
    lap_reset()
    infos = Camera.discover_cameras()
    lap("카메라 찾기(앱 켤 때 한 번)")
    if not infos:
        cam["error"] = "카메라를 찾지 못했습니다. 카메라 전원과 랜선을 확인하고 앱을 다시 켜세요"
        return
    cam["info"], cam["error"] = infos[0], ""  # 교실은 카메라 1대
    print(f"카메라 찾음: {getattr(infos[0], 'ip_address', '')}", flush=True)


def connect() -> str:
    if cam["connected"]:
        return ""
    if Camera is None or cam["info"] is None:
        discover()
        if cam["info"] is None:
            return cam["error"] or "카메라가 없습니다"
    cam["camera"] = cam["camera"] or Camera()
    status = cam["camera"].connect(cam["info"])
    if not status.is_ok():
        show_error(status)
        return "카메라 연결에 실패했습니다. 카메라 전원과 랜선을 확인하세요"
    cam["connected"] = True
    return ""


def disconnect() -> None:
    if cam["connected"]:
        cam["camera"].disconnect()
        cam["connected"] = False


def capture() -> str:
    import cv2
    save = vision / "captures"
    if not (save / "floor_depth.tiff").exists():
        return "captures/floor_depth.tiff(빈 작업대)가 없습니다. src/vision에서 python capture_scene.py new를 한 번 실행하세요"
    for name in ("scene_color.png", "scene_depth.tiff"):
        (save / name).unlink(missing_ok=True)
    lap_reset()
    was = cam["connected"]
    why = connect()
    lap("카메라 연결" if not was else "카메라 연결(유지 중이라 생략)")
    if why:
        return why
    frame = Frame2DAnd3D()
    status = cam["camera"].capture_2d_and_3d(frame)
    if not status.is_ok():
        show_error(status)
        disconnect()
        return "촬영에 실패했습니다"
    color = frame.frame_2d().get_color_image().data()
    depth = frame.frame_3d().get_depth_map().data()
    lap("촬영(셔터·받기)")
    cv2.imwrite(str(save / "scene_color.png"), color, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    cv2.imwrite(str(save / "scene_depth.tiff"), depth)
    lap("사진 저장")
    if not cam["keep"]:
        disconnect()
        lap("카메라 연결 끊기")
    return ""


# ---------- 검출 모델 ----------
os.chdir(vision)
sys.path.insert(0, str(vision))
lap_reset()
import torch  # noqa: E402
import detector  # noqa: E402

lap("torch import")
_dev = detector.device()
_model, _classes = detector.load_model(_dev)
lap(f"모델 읽기 ({_dev})")
# 속도: 후보 수 줄이기, 입력 크기, cuDNN 자동 선택, 반정밀도(GPU)
_model.roi_heads.detections_per_img = int(VISION["DETECTIONS_PER_IMG"])
_model.rpn._pre_nms_top_n = {"training": 2000, "testing": int(VISION["RPN_PRE_NMS_TEST"])}
_model.rpn._post_nms_top_n = {"training": 2000, "testing": int(VISION["RPN_POST_NMS_TEST"])}
_model.transform.min_size = (int(VISION["MIN_SIZE"]),)
torch.backends.cudnn.benchmark = True
_fp16 = bool(VISION["FP16"]) and _dev.type == "cuda"
_detect = detector.detect


def _fast_detect(model, color, dev):
    with torch.autocast("cuda", dtype=torch.float16, enabled=_fp16):
        out = _detect(model, color, dev)
    if dev.type == "cuda":
        torch.cuda.synchronize()
    return out


detector.detect = _fast_detect
detector.device = lambda: _dev
detector.load_model = lambda dev: (_model, _classes)
import numpy as np  # noqa: E402

for _ in range(int(VISION["WARMUP"])):  # 첫 추론은 GPU 준비 때문에 느리다. 켤 때 미리 돌려 둔다
    _fast_detect(_model, np.zeros((1024, 1280, 3), np.uint8), _dev)
lap(f"예열 추론 {VISION['WARMUP']}회 (FP16 {'켬' if _fp16 else '끔'})")

discover()
print("@@READY", flush=True)

_mods: dict = {}


def run_script(folder: Path, name: str, args: list[str]) -> None:
    os.chdir(folder)
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))
    sys.argv = [name + ".py", *args]
    mod = importlib.reload(_mods[name]) if name in _mods else importlib.import_module(name)
    _mods[name] = mod
    mod.main()


for line in sys.stdin:
    parts = line.split()
    if not parts:
        continue
    cmd, args = parts[0], parts[1:]
    start = time.monotonic()
    code, reason = 0, ""
    try:
        if cmd == "status":
            reason = json.dumps({"found": cam["info"] is not None, "connected": cam["connected"], "keep": cam["keep"], "error": cam["error"]}, ensure_ascii=False)
        elif cmd == "keep":
            cam["keep"] = args[:1] == ["on"]
            why = connect() if cam["keep"] else ""
            if not cam["keep"]:
                disconnect()
            code, reason = (1, why) if why else (0, "")
        elif cmd == "connect":
            why = connect()
            code, reason = (1, why) if why else (0, "")
        elif cmd == "disconnect":
            disconnect()
        elif cmd == "capture":
            why = capture()
            code, reason = (1, why) if why else (0, "")
        elif cmd == "detect":
            lap_reset()
            run_script(vision, "pick_target", args)
        elif cmd == "tobase":
            run_script(calibration, "to_base", args)
        else:
            code, reason = 1, f"모르는 명령: {cmd}"
    except SystemExit as e:
        if e.code not in (None, 0):
            code, reason = 1, str(e.code)
    except Exception as e:  # noqa: BLE001  앱이 멈추지 않게 이유만 돌려준다
        traceback.print_exc()
        code, reason = 1, f"{type(e).__name__}: {e}"
        if cmd == "capture":
            disconnect()
    if cmd in ("capture", "detect", "tobase"):
        print(f"[시간] {cmd} 전체(상주): {time.monotonic() - start:.2f} s", flush=True)
    print(f"@@DONE {code} {reason}".replace("\n", " "), flush=True)
