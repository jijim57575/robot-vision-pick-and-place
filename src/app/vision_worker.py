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
VISION = {"DETECTIONS_PER_IMG": 20, "RPN_PRE_NMS_TEST": 500, "RPN_POST_NMS_TEST": 300, "MIN_SIZE": 640, "FP16": True, "WARMUP": 2,
          "CAMERA_KEEP": True, "IN_MEMORY": True}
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
cam = {"camera": None, "info": None, "connected": False, "keep": bool(VISION.get("CAMERA_KEEP", True)), "error": ""}
Camera = Frame2DAnd3D = show_error = None


def load_camera_sdk() -> None:
    """카메라 SDK는 torch를 불러온 뒤에 불러온다(Windows에서 DLL 충돌로 상주 프로그램이 죽는 것을 피함)."""
    global Camera, Frame2DAnd3D, show_error
    try:
        from mecheye.area_scan_3d_camera import Camera, Frame2DAnd3D
        from mecheye.shared import show_error
    except ImportError as e:  # 카메라 SDK가 없는 노트북(연습)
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


def capture(new_floor: bool = False) -> str:
    import cv2
    save = vision / "captures"
    if not new_floor and not (save / "floor_depth.tiff").exists():
        return "captures/floor_depth.tiff(빈 작업대)가 없습니다. src/vision에서 python capture_scene.py new를 한 번 실행하세요"
    flush_writes()  # 앞 회 파일 쓰기가 남아 있으면 끝낸다
    _cache.clear()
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
    if not status.is_ok() and was:  # 유지하던 연결이 그새 끊겼을 수 있다. 다시 연결해 한 번만 더 찍는다
        show_error(status)
        disconnect()
        why = connect()
        if why:
            return why
        lap("카메라 연결(끊겨서 다시 연결)")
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
    lap("사진 저장(메모리, 파일은 뒤에서 씀)" if VISION.get("IN_MEMORY", True) else "사진 저장")
    if not cam["keep"]:
        disconnect()
        lap("카메라 연결 끊기")
    return ""


# ---------- 검출 모델 ----------
os.chdir(vision)
sys.path.insert(0, str(vision))
lap_reset()
try:
    import torch  # noqa: E402
    import detector  # noqa: E402
except ImportError as e:
    raise SystemExit(f"패키지가 없습니다({e}). 저장소 폴더에서 uv sync --extra gpu를 실행한 뒤 앱을 다시 켜세요") from None
if not (vision / "model.pt").exists():
    raise SystemExit("src/vision/model.pt가 없습니다. src/vision에서 uv run --no-sync python join_model.py를 실행한 뒤 앱을 다시 켜세요")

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

# ---------- 사진을 메모리로 넘기기 ----------
# 촬영·검출·좌표변환이 한 프로그램 안에 있으므로, cv2.imwrite로 쓴 사진은 메모리에 두고 같은 경로의 cv2.imread는 메모리에서 준다.
# 파일 쓰기는 뒤에서(스레드) 하고, 좌표변환이 끝날 때 다 쓴 것을 확인한 뒤 앱에 돌려준다(앱의 색 판정·집기 전 검사가 파일을 읽으므로).
import queue  # noqa: E402
import threading  # noqa: E402

import cv2  # noqa: E402

_cache: dict = {}
_writes: "queue.Queue" = queue.Queue()
_real_imwrite, _real_imread = cv2.imwrite, cv2.imread
_waiting: dict = {}  # 아직 파일로 다 쓰지 못한 횟수. 같은 파일을 이어서 두 번 쓸 때 반쯤 쓴 파일을 읽지 않게 센다
_count = threading.Lock()
_saved: dict = {}  # 우리가 쓴 파일의 수정 시각. 앱이 그 뒤에 파일을 고쳤으면(옮긴 물건을 사진에 반영) 메모리 대신 파일을 읽는다


def _key(path) -> str:
    return str(Path(path).resolve()).lower()


def _writer() -> None:
    while True:
        path, img, params = _writes.get()
        try:
            _real_imwrite(path, img, params) if params is not None else _real_imwrite(path, img)
            with _count:
                if _waiting.get(_key(path)) == 1:
                    _saved[_key(path)] = Path(path).stat().st_mtime_ns
        finally:
            with _count:
                _waiting[_key(path)] = _waiting.get(_key(path), 1) - 1
            _writes.task_done()


def _imwrite(path, img, params=None):
    with _count:
        _saved.pop(_key(path), None)
        _waiting[_key(path)] = _waiting.get(_key(path), 0) + 1
    _cache[_key(path)] = img.copy()
    _writes.put((str(Path(path).resolve()), _cache[_key(path)], params))  # 지금 폴더 기준 절대 경로로(뒤에서 쓸 때는 폴더가 바뀌어 있을 수 있음)
    return True


def _imread(path, flags=cv2.IMREAD_COLOR):
    img, wrote = _cache.get(_key(path)), _saved.get(_key(path))
    if wrote is not None and not _waiting.get(_key(path)) and Path(path).exists() and Path(path).stat().st_mtime_ns != wrote:
        img = None
    if img is None:
        return _real_imread(str(path), flags)
    img = img.copy()  # 받은 쪽이 고쳐도 메모리에 둔 원본(아직 파일로 쓰는 중일 수 있음)은 그대로 둔다
    if flags == cv2.IMREAD_UNCHANGED:
        return img
    if flags == cv2.IMREAD_GRAYSCALE:
        return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img


if VISION.get("IN_MEMORY", True):
    threading.Thread(target=_writer, daemon=True).start()
    cv2.imwrite, cv2.imread = _imwrite, _imread


def flush_writes() -> None:
    if VISION.get("IN_MEMORY", True):
        _writes.join()


load_camera_sdk()
discover()
if cam["keep"] and cam["info"] is not None:  # 연결 유지가 기본(ON)
    lap_reset()
    why = connect()
    lap("카메라 연결(앱 켤 때)" if not why else f"카메라 연결 실패: {why}")
print("\n@@READY", flush=True)

_mods: dict = {}


def code_times() -> dict:
    """앱을 켠 뒤 바뀌면 안 되는 파일의 수정 시각. pick_target.py는 앱이 목표를 바꿀 때 스스로 고치므로 뺀다."""
    return {p.name: p.stat().st_mtime_ns for p in [*(CODE / "app").glob("*.py"), vision / "detector.py"]}


_code = code_times()


def run_script(folder: Path, name: str, args: list[str]) -> None:
    if code_times() != _code:  # 켜 둔 채 새 버전을 받으면 옛 코드와 새 코드가 섞여 엉뚱한 오류가 난다
        raise SystemExit("프로그램이 새 버전으로 바뀌었습니다. 앱을 껐다가 다시 켜세요(터미널에서 Ctrl+C 뒤 다시 실행)")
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
            reason = json.dumps({"found": cam["info"] is not None, "connected": cam["connected"], "keep": cam["keep"], "error": cam["error"], "ip": str(getattr(cam["info"], "ip_address", "") or "")}, ensure_ascii=False)
        elif cmd == "keep":
            cam["keep"] = args[:1] == ["on"]
            why = connect() if cam["keep"] else ""
            if not cam["keep"]:
                disconnect()
            code, reason = (1, why) if why else (0, "")
        elif cmd == "flush":
            flush_writes()
        elif cmd == "connect":
            why = connect()
            code, reason = (1, why) if why else (0, "")
        elif cmd == "disconnect":
            disconnect()
        elif cmd == "capture":
            why = capture(args[:1] == ["floor"])
            code, reason = (1, why) if why else (0, "")
        elif cmd == "detect":
            lap_reset()
            run_script(vision, "pick_target", args)
        elif cmd == "tobase":
            run_script(calibration, "to_base", args)
            lap_reset()
            flush_writes()  # 앱이 사진·마스크 파일을 읽기 전에 다 써 둔다
            lap("파일 쓰기 마무리")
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
    if cmd == "detect" and code:  # 목표 물체가 없으면 좌표변환으로 가지 않으므로 여기서 파일 쓰기를 끝낸다
        flush_writes()
    if cmd in ("capture", "detect", "tobase"):
        print(f"[시간] {cmd} 전체(상주): {time.monotonic() - start:.2f} s", flush=True)
    print("\n" + f"@@DONE {code} {reason}".replace("\n", " "), flush=True)  # 앞에 줄을 바꾼다: SDK가 줄바꿈 없이 쓴 글자에 붙으면 앱이 못 알아본다

# 앱이 꺼지면 여기로 온다. 카메라를 놓아 줘야 다른 프로그램(Mech-Eye Viewer 등)이 연결할 수 있다
flush_writes()
disconnect()
