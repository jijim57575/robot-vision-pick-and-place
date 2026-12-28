"""준비 점검 — 각 단계 결과가 시연 앱에 필요한 모양으로 있는지 M1~M12 항목마다 본다. 파일만 읽고 아무것도 쓰지 않는다.

실행: python readiness.py          연습 모드. 연습 파일(practice: true)도 통과로 본다
      python readiness.py real     실제 장비 모드. 연습 파일은 「연습 값」으로 실패한다
      (src/app에서 실행한다. 점검 대상은 이 파일의 부모 폴더 src/ 아래 각 폴더)
읽는 파일: vision/model.pt, vision/pick_target.py, vision/detector.py, vision/captures/floor_depth.tiff(실제 장비 모드, 있는지만), calibration/intrinsics.json,
          calibration/to_base.py, calibration/T_base_cam.json, calibration/robot.json, calibration/offset.json, motion/place.json, motion/move_path.py, gripper/gripper_io.py,
          app/pick_settings.json
점검 항목 함수 m1~m12는 {id, day, title, status, reason, fix} 딕셔너리 하나를 돌려준다. status는 'ok' | 'fail' | 'warn'. day는 고칠 파일이 있는 날이다.
run_all(root, real)이 12개를 모아 준다.

놓을 곳은 클래스마다 한 자리다(M11, place_spots). motion/place.json의 by_class[이름] 점이고, by_class가 없으면 공통 점(x_mm, y_mm, z_mm) 하나다.
  자리의 Z가 robot.json의 workspace_mm 안이어야 한다. X, Y가 밖이면 경고한다(놓을 곳은 X, Y가 밖이어도 로봇이 간다).

calibration/to_base.py(load_extrinsic)와 calibration/robot_io.py(load_limits)는 importlib으로 불러 그대로 쓴다. 둘 다 import할 때
파일을 읽지 않는다(to_base.py는 sys.argv[1] == "sample"만 본다). torch는 M1에서 model.pt를 읽을 때만 불러온다.
"""

import ast
import importlib.util
import json
import math
import pickle
import sys
import tokenize
from pathlib import Path
from types import ModuleType

ROOT = Path(__file__).resolve().parent.parent  # src/
SYMBOLS = {"ok": "✓ 통과", "fail": "✗ 실패", "warn": "! 경고"}
_MODULES: dict[Path, ModuleType] = {}


# ---------- 공용 읽기 ----------


def _load_module(path: Path) -> ModuleType:
    """이 경로의 파일을 모듈로 불러온다. 숫자로 시작하는 파일 이름(to_base.py)이라 importlib을 쓴다. 같은 경로는 한 번만 불러온다."""
    path = path.resolve()
    if path not in _MODULES:
        name = f"_app_ready_{path.stem}_{abs(hash(path))}"
        spec = importlib.util.spec_from_file_location(name, path)
        if spec is None or spec.loader is None:
            raise ImportError(path.as_posix())
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module  # dataclass가 sys.modules에서 모듈을 찾는다
        spec.loader.exec_module(module)
        _MODULES[path] = module
    return _MODULES[path]


def _read_json(path: Path) -> tuple[dict | None, str]:
    """(내용, 오류 문장). 없거나 깨졌거나 객체가 아니면 내용은 None."""
    if not path.exists():
        return None, f"{path.name}이 없습니다."
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, UnicodeDecodeError):
        return None, f"{path.name}이 깨져 있습니다."
    if not isinstance(data, dict):
        return None, f"{path.name}의 모양이 객체가 아닙니다."
    return data, ""


def _has_blank(path: Path) -> bool:
    """코드 이름으로 쓴 ____가 있는가. 문자열·주석 안의 ____는 세지 않는다."""
    with path.open("rb") as f:
        return "____" in [t.string for t in tokenize.tokenize(f.readline) if t.type == tokenize.NAME]


_MISSING = object()


def _constant(path: Path, name: str):
    """파일 맨 윗단계의 `NAME = 값` 또는 `NAME: 형 = 값`에서 값을 읽는다. 없거나 숫자·문자 같은 상수가 아니면 _MISSING."""
    try:
        tree = ast.parse(path.read_text(encoding="utf-8"))
    except (OSError, SyntaxError, UnicodeDecodeError):
        return _MISSING
    for node in tree.body:
        targets = node.targets if isinstance(node, ast.Assign) else [node.target] if isinstance(node, ast.AnnAssign) else []
        value = getattr(node, "value", None)
        if value is None or not any(isinstance(t, ast.Name) and t.id == name for t in targets):
            continue
        try:
            return ast.literal_eval(value)
        except ValueError:
            return _MISSING
    return _MISSING


def _is_num(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _is_int(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _result(item: str, day: str, title: str, status: str, reason: str, fix: str = "") -> dict:
    return {"id": item, "day": day, "title": title, "status": status, "reason": reason, "fix": fix}


def _ok(item: str, day: str, title: str, reason: str) -> dict:
    return _result(item, day, title, "ok", reason)


def _practice_fail(real: bool, data: dict) -> bool:
    return real and data.get("practice") is True


def _target(root: Path):
    """vision/pick_target.py의 TARGET(정수). 못 읽으면 None."""
    value = _constant(root / "vision/pick_target.py", "TARGET")
    return value if _is_int(value) else None


def _class_names(root: Path) -> dict[int, str] | None:
    """model.pt의 classes {번호: 이름}. torch가 없거나 못 읽으면 None."""
    try:
        import torch
    except ImportError:
        return None
    try:
        saved = torch.load(root / "vision/model.pt", map_location="cpu", weights_only=True)
        return {int(k): str(v) for k, v in saved["classes"].items()}
    except (OSError, EOFError, KeyError, TypeError, ValueError, AttributeError, RuntimeError, pickle.UnpicklingError):  # 손상·모양이 다른 파일은 모두 「못 읽음」
        return None


# ---------- M1 ~ M3 ----------


def m1(root: Path, real: bool) -> dict:
    day, title = "모델", "검출 모델 model.pt"
    fix = "`vision` 폴더에서 `python join_model.py`를 실행한다"
    path = root / "vision/model.pt"
    if not path.exists():
        return _result("M1", day, title, "fail", "vision/model.pt가 없습니다.", fix)
    target = _target(root)
    if target is None:
        return _result("M1", day, title, "fail", "vision/pick_target.py의 TARGET을 읽을 수 없어 클래스를 대조하지 못합니다.", "`TARGET`에 목표 물체의 클래스 번호를 넣는다")
    if importlib.util.find_spec("torch") is None:
        return _result("M1", day, title, "warn", "model.pt가 있습니다. torch가 없어 `classes`에 TARGET 번호가 있는지는 확인하지 못했습니다.", "torch가 설치된 환경에서 다시 점검한다")
    names = _class_names(root)
    if names is None:
        return _result("M1", day, title, "fail", "model.pt를 읽을 수 없거나 `classes`가 없습니다.", fix)
    if target not in names:
        return _result("M1", day, title, "fail", f"model.pt의 클래스 {sorted(names)}에 TARGET {target}이 없습니다.", "목표 물체를 포함해 학습한 model.pt를 복사하거나 vision `TARGET`을 클래스 번호에 맞춘다")
    return _ok("M1", day, title, f"model.pt에 클래스 {target}({names[target]})가 있습니다.")


def m2(root: Path, real: bool) -> dict:
    day, title = "vision", "목표 물체와 작업대 영역(pick_target.py)"
    path = root / "vision/pick_target.py"
    fix = "`ROI_PX`를 작업대 사각형으로 채운다"
    if not path.exists():
        return _result("M2", day, title, "fail", "vision/pick_target.py가 없습니다.", "담당자에게 vision 폴더를 다시 받는다")
    if _has_blank(path):
        return _result("M2", day, title, "fail", "pick_target.py에 빈칸(____)이 남아 있습니다.", "빈칸을 모두 채운다")
    if _target(root) is None:
        return _result("M2", day, title, "fail", "TARGET이 정수가 아닙니다.", "`TARGET`에 목표 물체의 클래스 번호를 넣는다")
    roi = _constant(path, "ROI_PX")
    if not (isinstance(roi, tuple) and len(roi) == 4 and all(_is_num(a) for a in roi)):
        return _result("M2", day, title, "fail", "ROI_PX가 None이거나 (u0, v0, u1, v1) 숫자 4개가 아닙니다.", fix)
    if real and not (root / "vision/captures/floor_depth.tiff").exists():  # calibration가 작업대 Z·물체 높이를 이 사진으로 구한다
        return _result(
            "M2", day, title, "warn", "빈 작업대 사진 vision/captures/floor_depth.tiff가 없습니다. 첫 촬영에서 빈 작업대를 먼저 찍습니다.",
            "첫 촬영 전에 작업대 위 물체를 모두 치운다(vision `capture_scene.py`가 빈 작업대부터 찍는다)",
        )
    return _ok("M2", day, title, f"TARGET {_target(root)}, ROI_PX {roi}")


def m3(root: Path, real: bool) -> dict:
    day, title = "vision", "검출 점수 문턱 SCORE_MIN"
    fix = "vision `detector.py`의 `SCORE_MIN`을 0~1 사이 숫자로 되돌린다"
    value = _constant(root / "vision/detector.py", "SCORE_MIN")
    if not _is_num(value) or not 0 <= value <= 1:
        return _result("M3", day, title, "fail", f"SCORE_MIN이 0~1 사이 숫자가 아닙니다 ({'읽을 수 없음' if value is _MISSING else value}).", fix)
    return _ok("M3", day, title, f"SCORE_MIN {value}")


# ---------- M4 ~ M7 ----------


def m4(root: Path, real: bool) -> dict:
    day, title = "calibration", "카메라 내부값 intrinsics.json, to_base.py"
    fix = "`save_intrinsics.py`"
    to_base = root / "calibration/to_base.py"
    if not to_base.exists() or _has_blank(to_base):
        return _result("M4", day, title, "fail", "calibration/to_base.py가 없거나 빈칸(____)이 남아 있습니다.", "빈칸을 모두 채운다")
    data, err = _read_json(root / "calibration/intrinsics.json")
    if data is None:
        return _result("M4", day, title, "fail", err, fix)
    if _practice_fail(real, data):
        return _result("M4", day, title, "fail", "연습 값입니다 (practice: true). 실제 카메라로 저장한 값이 아닙니다.", fix)
    bad = [k for k in ("fx", "fy", "cx", "cy") if not _is_num(data.get(k)) or data[k] <= 0]
    if bad:
        return _result("M4", day, title, "fail", f"{', '.join(bad)}가 없거나 0 이하입니다.", fix)
    return _ok("M4", day, title, "fx·fy·cx·cy가 숫자입니다.")


def m5(root: Path, real: bool) -> dict:
    day, title = "calibration", "카메라 위치 T_base_cam.json (손목 카메라, eye-in-hand)"
    fix = "src/calibration에서 python handeye.py real로 eye_in_hand.json을 만든 뒤 python save_home.py real을 실행한다"
    path = root / "calibration/T_base_cam.json"
    data, err = _read_json(path)
    if data is None:
        return _result("M5", day, title, "fail", err, fix)
    if _practice_fail(real, data):
        return _result("M5", day, title, "fail", "연습 값입니다 (practice: true). 보정으로 만든 값이 아닙니다.", fix)
    setup = data.get("setup")
    known = setup in ("eye_to_hand", "eye_in_hand")  # 손목 카메라(calibration save_home.py real). eye_to_hand는 예전 고정 카메라 보정 파일
    if not known and data.get("practice") is True:
        return _result("M5", day, title, "warn", "연습 파일이라 실제 장비에서는 카메라 보정을 다시 해야 합니다.", fix)
    if not known:
        return _result("M5", day, title, "fail", "`setup`이 \"eye_to_hand\"도 \"eye_in_hand\"도 아닙니다. 어느 보정으로 만든 파일인지 알 수 없습니다(예전 save_home.py가 만든 파일일 수 있습니다).", fix)
    if setup == "eye_in_hand" and data.get("practice") is not True:  # 손-눈 보정 결과가 없으면 이 장비에서 보정한 값인지 알 수 없고 홈 포즈도 다시 저장하지 못한다
        _, err = _read_json(root / "calibration/eye_in_hand.json")
        if err:
            return _result("M5", day, title, "fail" if real else "warn", f"calibration 손-눈 보정 결과 {err}", fix)
    if not (isinstance(data.get("date"), str) and data["date"].strip()):
        return _result("M5", day, title, "fail", "보정 날짜(`date`)가 없습니다.", fix)
    try:
        _load_module(root / "calibration/to_base.py").load_extrinsic(path)  # 4×4, 회전 행렬, mm 단위 검사
    except SystemExit as e:
        return _result("M5", day, title, "fail", str(e), fix)
    wrist = ". 손목 카메라라 사진은 로봇이 홈 포즈일 때만 찍습니다" if setup == "eye_in_hand" else ""
    return _ok("M5", day, title, f"{setup}, 보정 날짜 {data['date']}{wrist}")


def m6(root: Path, real: bool) -> dict:
    day, title = "calibration", "로봇 안전값 robot.json"
    make = "로봇을 홈 포즈에 두고 calibration에서 `python save_home.py real`을 실행하면 만들어진다 (). 연습만 하는 노트북은 calibration에서 `python make_sample.py`"
    fix = "이유에 나온 값을 `calibration/robot.json`에서 고친다. `save_home.py real`을 다시 실행하면 `offset.json`이 지워지므로, 보정을 이미 잰 조는 먼저 담당자에게 묻는다"
    path = root / "calibration/robot.json"
    data, err = _read_json(path)
    if data is None:
        return _result("M6", day, title, "fail", err, fix if path.exists() else make)
    try:
        limits = _load_module(root / "calibration/robot_io.py").load_limits(path)
    except SystemExit as e:
        return _result("M6", day, title, "fail", str(e), fix)
    if _practice_fail(real, data):
        return _result("M6", day, title, "fail", "연습 값입니다 (practice: true). 실제 로봇의 파일이 아닙니다.", make)
    if data.get("practice") is not True and not (isinstance(limits.ip, str) and limits.ip.strip()):  # 연습 파일은 로봇에 접속하지 않아 ip가 비어 있다
        return _result("M6", day, title, "fail", "robot.json의 `ip`가 비어 있습니다.", fix)
    return _ok("M6", day, title, f"load_limits 통과, ip {limits.ip or '없음(연습 파일)'}")


def m7(root: Path, real: bool) -> dict:
    day, title = "calibration", "위치 보정 offset.json"
    fix = "의 5회 측정 뒤 `make_offset.py`"
    data, err = _read_json(root / "calibration/offset.json")
    if data is None:
        if (root / "calibration/offset.json").exists():
            return _result("M7", day, title, "fail", err, fix)
        note = "보정 없이(dx 0, dy 0) 움직입니다. calibration에서 잰 평균 오차만큼 어긋날 수 있습니다." if real else "연습은 보정 없이 진행합니다."
        return _result("M7", day, title, "warn", f"offset.json이 없습니다. {note}", fix)
    if _practice_fail(real, data):
        return _result("M7", day, title, "fail", "연습 값입니다 (practice: true).", fix)
    if not (_is_num(data.get("dx_mm")) and _is_num(data.get("dy_mm"))):
        return _result("M7", day, title, "fail", "dx_mm, dy_mm가 숫자가 아닙니다.", fix)
    limit = _constant(root / "motion/move_path.py", "OFFSET_LIMIT_MM")
    if not _is_num(limit):
        return _result("M7", day, title, "fail", "motion/move_path.py의 OFFSET_LIMIT_MM을 읽을 수 없어 크기를 견주지 못합니다.", "담당자에게 motion 폴더를 다시 받는다")
    size = math.hypot(data["dx_mm"], data["dy_mm"])
    if size > limit:
        return _result("M7", day, title, "fail", f"보정 크기 {size:.1f} mm가 한도 {limit:g} mm보다 큽니다. 단위나 부호를 확인하세요.", fix)
    if real and data.get("center") != "top":
        return _result("M7", day, title, "warn", "물체 중심을 윗면 기준으로 재도록 바뀌었습니다. 예전 방식으로 잰 보정이라 2 mm쯤 어긋날 수 있습니다.", "「설정」의 「위치 보정」을 한 번 다시 한다")
    return _ok("M7", day, title, f"보정 크기 {size:.1f} mm")


# ---------- M8 ~ M11 ----------


def _point(d) -> tuple[float, float, float] | None:
    if isinstance(d, dict) and all(_is_num(d.get(k)) for k in ("x_mm", "y_mm", "z_mm")):
        return float(d["x_mm"]), float(d["y_mm"]), float(d["z_mm"])
    return None


def _origin(place: dict, name: str) -> tuple[float, float, float] | None:
    """클래스의 놓을 곳 점. by_class에 없으면 공통 점."""
    by_class = place.get("by_class")
    if isinstance(by_class, dict) and name in by_class:
        return _point(by_class[name])
    return _point(place)


def m8(root: Path, real: bool) -> dict:
    day, title = "motion", "놓을 곳 place.json"
    fix = "`save_place.py`"
    data, err = _read_json(root / "motion/place.json")
    if data is None:
        return _result("M8", day, title, "fail", err, fix)
    if _practice_fail(real, data):
        return _result("M8", day, title, "fail", "연습 값입니다 (practice: true). 실제 장비에서 저장한 놓을 곳이 아닙니다.", fix)
    move_path = root / "motion/move_path.py"
    if not move_path.exists() or _has_blank(move_path):
        return _result("M8", day, title, "fail", "motion/move_path.py가 없거나 빈칸(____)이 남아 있습니다.", "빈칸을 모두 채운다")
    names, target = _class_names(root), _target(root)
    name = names.get(target) if names and target is not None else None
    if name is not None:
        if _origin(data, name) is None:
            return _result("M8", day, title, "fail", f"목표 클래스 {name}의 놓을 곳이 없습니다.", f"`save_place.py class`로 {name}의 놓을 곳을 저장한다")
        return _ok("M8", day, title, f"{name}의 놓을 곳이 있습니다.")
    by_class = data.get("by_class")
    if _point(data) is None and not (isinstance(by_class, dict) and any(_point(v) for v in by_class.values())):
        return _result("M8", day, title, "fail", "놓을 곳 점(x_mm, y_mm, z_mm)이 없습니다.", fix)
    return _ok("M8", day, title, "놓을 곳이 있습니다 (클래스 이름은 확인하지 못했습니다).")


def m9(root: Path, real: bool) -> dict:
    day, title = "gripper", "그리퍼 DO 번호·기다림 gripper_io.py"
    fix = "그리퍼 입력 1~4에 물린 DO 번호 네 개를 `GRIPPER_DOS`에 넣는다(기본 배선은 (0, 1, 2, 3))"
    path = root / "gripper/gripper_io.py"
    if not path.exists():
        return _result("M9", day, title, "fail", "gripper/gripper_io.py가 없습니다.", fix)
    if _has_blank(path):
        return _result("M9", day, title, "fail", "gripper_io.py에 빈칸(____)이 남아 있습니다.", fix)
    dos = _constant(path, "GRIPPER_DOS")
    if not (isinstance(dos, tuple) and len(dos) == 4 and all(_is_int(d) and 0 <= d <= 7 for d in dos)):
        return _result("M9", day, title, "fail", f"GRIPPER_DOS {dos}: DO 번호(0~7) 네 개가 아닙니다.", fix)
    if len(set(dos)) != 4:
        return _result("M9", day, title, "fail", f"GRIPPER_DOS {dos}에 같은 DO 번호가 있습니다.", "그리퍼 입력 1~4는 서로 다른 DO에 물려 있다. 배선대로 서로 다른 번호 네 개를 넣는다")
    wait, need = _constant(path, "GRIP_WAIT_S"), _constant(path, "JEGK_MOVE_S")
    if real and _is_num(wait) and _is_num(need) and wait < need:
        return _result("M9", day, title, "fail", f"GRIP_WAIT_S {wait:g} s가 JEGK가 다 여닫는 시간 {need:g} s보다 짧습니다.", f"gripper_io.py의 GRIP_WAIT_S를 {need:g} 이상으로 바꾼다")
    return _ok("M9", day, title, f"GRIPPER_DOS {dos}, GRIP_WAIT_S {wait}")


def m10(root: Path, real: bool) -> dict:
    day, title = "calibration", "촬영 대기 자세 (home_joints_deg, home_tool_pose)"
    fix = "로봇을 사진 찍는 자세에 두고 calibration에서 `python save_home.py real`을 실행한다. 연습만 하는 노트북은 `python save_home.py`"
    data, err = _read_json(root / "calibration/robot.json")
    if data is None:
        return _result("M10", day, title, "fail", err, fix)
    joints, tool = data.get("home_joints_deg"), data.get("home_tool_pose")
    for key, value in (("home_joints_deg", joints), ("home_tool_pose", tool)):
        if not (isinstance(value, list) and len(value) == 6 and all(_is_num(a) for a in value)):
            return _result("M10", day, title, "fail", f"{key}가 비어 있거나 숫자 6개가 아닙니다.", fix)
    return _ok("M10", day, title, "촬영 대기 자세가 저장되어 있습니다.")


def place_spots(root: Path) -> dict:
    """클래스마다 놓을 곳 한 자리: {problem, box, classes: [{key, x_mm, y_mm, z_mm, outside, problem}]}. 앱의 놓을 곳 그림과 M11이 쓴다.

    outside는 X나 Y가 작업 범위 밖인가. 밖이어도 로봇은 가지만 그 자리의 높이와 주변은 코드가 모르므로 경고로 알린다. 맨 위 problem은 그림을 그릴 수 없는 문제다."""
    place, err = _read_json(root / "motion/place.json")
    if place is None:
        return {"problem": err, "box": None, "classes": []}
    try:
        box = _load_module(root / "calibration/robot_io.py").load_limits(root / "calibration/robot.json").workspace_mm
    except SystemExit as e:
        return {"problem": f"작업 범위를 읽을 수 없습니다: {e}", "box": None, "classes": []}
    by_class = place.get("by_class")
    names = list(by_class) if isinstance(by_class, dict) and by_class else ["default"]
    classes = []
    for name in names:
        point = _origin(place, name)
        if point is None:
            classes.append({"key": name, "x_mm": None, "y_mm": None, "z_mm": None, "outside": False, "problem": f"{name}: motion/place.json에 놓을 곳 점(x_mm, y_mm, z_mm)이 없습니다."})
            continue
        (x, y, z), (z_low, z_high) = point, box[2]
        problem = "" if z_low <= z <= z_high else f"{name}: 놓을 곳의 Z {z:.0f} mm가 작업 범위 {z_low:.0f}~{z_high:.0f} mm 밖입니다."
        outside = not all(low <= v <= high for v, (low, high) in zip((x, y), box))
        classes.append({"key": name, "x_mm": x, "y_mm": y, "z_mm": z, "outside": outside, "problem": problem})
    return {"problem": "", "box": [list(axis) for axis in box], "classes": classes}


def m11(root: Path, real: bool) -> dict:
    day, title = "motion", "클래스마다 놓을 곳 한 자리 (place.json by_class)"
    fix = "`save_place.py class`로 그 클래스의 놓을 곳을 다시 저장한다"
    spots = place_spots(root)
    if spots["problem"]:
        if _read_json(root / "motion/place.json")[0] is None:
            return _result("M11", day, title, "fail", spots["problem"], "위 M8(`place.json`)을 먼저 고친다")
        return _result("M11", "calibration", title, "fail", spots["problem"], "위 M6(`robot.json`)을 먼저 고친다")
    problem = next((c["problem"] for c in spots["classes"] if c["problem"]), "")
    if problem:
        return _result("M11", day, title, "fail", problem, fix)
    outside = [c["key"] for c in spots["classes"] if c["outside"]]
    if outside:
        return _result("M11", day, title, "warn", f"놓을 곳이 작업 범위 X, Y 밖입니다: {', '.join(outside)}. 로봇은 그 자리로 갑니다. 그 자리의 높이와 주변이 비었는지는 코드가 확인하지 못합니다.", "「놓을 곳」 그림을 보고, 그 자리를 눈으로 확인한다")
    return _ok("M11", day, title, f"놓을 곳 {len(spots['classes'])}개가 모두 작업 범위 안입니다.")


SETTING_RULES = (  # pick_settings.json 키: (맞는 값인지, 틀렸을 때 문장). 없는 키는 motion move_path.py 값을 쓴다
    ("TRAVEL_MM_S", lambda v: _is_num(v) and v > 0, "TRAVEL_MM_S는 0보다 큰 숫자여야 합니다."),
    ("NEAR_MM_S", lambda v: _is_num(v) and v > 0, "NEAR_MM_S는 0보다 큰 숫자여야 합니다."),
    ("SAFE_Z_MM", lambda v: _is_num(v) and v > 0, "SAFE_Z_MM이 0보다 큰 숫자가 아닙니다."),
    ("DOWN_MM", lambda v: _is_num(v) and v > 0, "DOWN_MM이 0보다 큰 숫자가 아닙니다."),
    ("GRIP_DEPTH_MM", lambda v: _is_num(v) and v > 0, "GRIP_DEPTH_MM이 0보다 큰 숫자가 아닙니다."),
    ("JAW_OFFSET_FROM_TOOL_X_DEG", _is_num, "JAW_OFFSET_FROM_TOOL_X_DEG가 숫자가 아닙니다."),
    ("WRIST_RZ_RANGE_DEG", lambda v: isinstance(v, list) and len(v) == 2 and all(_is_num(a) for a in v) and v[0] < v[1], "WRIST_RZ_RANGE_DEG가 [작은 값, 큰 값] 숫자 2개가 아닙니다."),
    ("jaw_symmetry_deg", lambda v: _is_num(v) and v > 0, "jaw_symmetry_deg가 0보다 큰 숫자가 아닙니다 (2지 180, 3지 120)."),
)


def _grip_floor_error(root: Path, robot: dict) -> str:
    """z_min_mm·작업 범위 Z 하한은 손가락 끝 기준이다. 둘 중 높은 값이 작업대 Z(base_target.json table_z_mm) + FLOOR_CLEAR_MM보다 높으면
    윗면 아래로 집는 경로(GRIP_DEPTH_MM)가 막힌다. 그 문장을, 문제가 없거나 base_target.json이 없으면 빈 문자열."""
    target, _ = _read_json(root / "calibration/base_target.json")
    table = (target or {}).get("table_z_mm")
    z_low = ((robot.get("workspace_mm") or {}).get("z") or [None])[0]
    checks = root / "gripper/grasp_check.py"  # FLOOR_CLEAR_MM이 여기 있다. 파일이 없으면 「경로」 단계가 알린다
    if not (_is_num(table) and _is_num(robot.get("z_min_mm")) and _is_num(z_low) and checks.exists()):
        return ""
    floor = max(robot["z_min_mm"], z_low)
    clear = _load_module(checks).FLOOR_CLEAR_MM
    allowed = table + clear
    if floor <= allowed:
        return ""
    return f"z_min_mm·작업 범위 Z 하한 중 높은 값 {floor:.1f} mm가 작업대 Z {table:.1f} mm + {clear:g} mm보다 높아 손가락이 윗면 아래로 내려가지 못합니다. {allowed:.1f} mm 이하로 낮춥니다."


def _m12_robot_problem(root: Path) -> tuple[str, str, str] | None:
    """실제 장비: robot.json의 그리퍼 길이나 Z 하한이 틀렸으면 (고칠 파일이 있는 날, 이유, 고칠 것)."""
    robot, err = _read_json(root / "calibration/robot.json")
    if robot is None:
        return "calibration", err, "위 M6(`robot.json`)을 먼저 고친다"
    offset = robot.get("tool_offset_mm")
    if not (_is_num(offset) and offset > 0):  # 펜던트 TCP가 0이라 그리퍼 길이를 robot.json에 넣지 않으면 플랜지를 손가락 끝 자리로 보내 그리퍼가 작업대에 부딪힌다
        return "calibration", "calibration/robot.json의 tool_offset_mm(플랜지 → 손가락 끝 mm)이 비어 있거나 0입니다.", "그리퍼를 단 뒤 플랜지 면에서 다 닫은 손가락 끝까지 자로 재어 `calibration/robot.json`의 `tool_offset_mm`에 적는다 (실측 177. )"
    low = _grip_floor_error(root, robot)
    if low:
        return "calibration", low, "담당자와 함께 `calibration/robot.json`의 `z_min_mm`과 `workspace_mm`의 `z` 첫째 값을 작업대 Z + 5 mm로 낮춘다 ()"
    return None


def _m12_settings_problem(root: Path, real: bool, data: dict, fix: str) -> tuple[str, str, str] | None:
    """pick_settings.json이나 gripper 턱 길이가 틀렸으면 (고칠 파일이 있는 날, 이유, 고칠 것)."""
    if _practice_fail(real, data):
        return "app", "연습 값입니다 (practice: true). 실제 그리퍼로 정한 값이 아닙니다.", fix
    if real and data.get("GRIP_DEPTH_MM") is None:  # 그리퍼를 단 날에 없으면 손가락이 윗면 위 DOWN_MM에서 닫혀 허공을 집는다
        return "app", "GRIP_DEPTH_MM(윗면 아래로 손가락 끝이 내려가는 깊이)이 없습니다.", fix
    jaw_length = _constant(root / "gripper/gripper_io.py", "JAW_LENGTH_MM")
    if real and not (_is_num(jaw_length) and jaw_length > 0):  # 없으면 실제 장비 「경로」 단계가 윗면 아래로 내려가지 않고 멈춘다
        return "gripper", "gripper/gripper_io.py의 JAW_LENGTH_MM(벌린 턱 끝에서 턱 받침까지 mm)이 비어 있습니다.", "벌린 턱 끝에서 그 위로 가장 먼저 걸리는 곳(턱 받침이나 그리퍼 몸체 밑면)까지 자로 재어 gripper `gripper_io.py`의 `JAW_LENGTH_MM`에 넣는다"
    bad = next((msg for key, good, msg in SETTING_RULES if data.get(key) is not None and not good(data[key])), "")
    if real and not bad:
        robot, _ = _read_json(root / "calibration/robot.json")
        limit = (robot or {}).get("speed_max_mm_s")
        for key in ("TRAVEL_MM_S", "NEAR_MM_S"):
            if _is_num(limit) and data.get(key) is not None and data[key] > limit:
                return "app", f"{key}가 로봇 상한 {limit:g} mm/s를 넘습니다.", f"pick_settings.json의 {key}를 {limit:g} 이하로 낮추세요."
    return ("app", bad, fix) if bad else None


def m12(root: Path, real: bool) -> dict:
    day, title = "app", "그리퍼 길이·하강·손목 설정 (robot.json tool_offset_mm, pick_settings.json)"
    fix = "담당자와 실제 그리퍼 값(GRIP_DEPTH_MM, 손목 범위, 턱 대칭)을 정해 `app/pick_settings.json`에 적고 `practice`를 false로 바꾼다"
    path = root / "app/pick_settings.json"
    bad = _m12_robot_problem(root) if real else None
    if bad is None and real and not path.exists():  # 파일이 없으면 GRIP_DEPTH_MM도 없어 손가락이 윗면 위에서 닫힌다. 집지 못해도 완주로 남는다
        bad = "app", "pick_settings.json이 없습니다. 실제 장비는 이 파일의 GRIP_DEPTH_MM이 있어야 물체를 집습니다.", fix
    if bad:
        return _result("M12", bad[0], title, "fail", *bad[1:])
    if not path.exists():
        return _result("M12", day, title, "warn", "pick_settings.json이 없어 motion move_path.py의 DOWN_MM, 손목 범위와 2지 그리퍼(180°)로 경로를 만듭니다.", fix)
    data, err = _read_json(path)
    if data is None:
        return _result("M12", day, title, "fail", err, fix)
    bad = _m12_settings_problem(root, real, data, fix)
    if bad:
        return _result("M12", bad[0], title, "fail", *bad[1:])
    shown = ", ".join(f"{key} {data[key]}" for key, _, _ in SETTING_RULES if data.get(key) is not None)
    return _ok("M12", day, title, shown or "덮어쓰는 값이 없어 motion move_path.py 값을 씁니다.")


CHECKS = (m1, m2, m3, m4, m5, m6, m7, m8, m9, m10, m11, m12)


def run_all(root: Path, real: bool, nooffset: bool = False) -> list[dict]:
    """M1~M12를 순서대로 점검한 결과. root는 src/ 폴더, real이면 실제 장비 모드. nooffset이면 M7은 offset.json을 보지 않고 경고만 낸다."""
    # 앱을 nooffset으로 열면 pick_engine이 offset.json을 읽지 않으므로 M7도 읽지 않는다
    skipped = _result("M7", "calibration", "위치 보정 offset.json", "warn", "nooffset으로 열어 offset.json을 쓰지 않습니다. 보정 없이 움직입니다.", "보정하려면 nooffset 없이 다시 연다")
    return [skipped if nooffset and check is m7 else check(Path(root), real) for check in CHECKS]


def main() -> None:
    real = "real" in sys.argv[1:]
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    print(f"준비 점검 — {'실제 장비' if real else '연습'} 모드")
    results = run_all(ROOT, real, "nooffset" in sys.argv[1:])
    for r in results:
        print(f"{r['id']:<4}{SYMBOLS[r['status']]:<8}{r['day']:<8}{r['title']}")
        if r["status"] != "ok":
            print(f"      이유: {r['reason']}\n      고치기: {r['fix']}")
    passed = sum(r["status"] == "ok" for r in results)
    print(f"통과 {passed}개 / {len(results)}개 (경고 {sum(r['status'] == 'warn' for r in results)}개)")


if __name__ == "__main__":
    main()
