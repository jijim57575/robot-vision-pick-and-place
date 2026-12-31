"""작업 설정: 어떤 물체를 어느 자리에 놓을지. 앱의 「작업 설정」 화면에서 바꾸고 app/job.json에 저장한다.

- 물체 = 모델이 찾은 모양(클래스) + 색. 색은 사진에서 물체 바깥쪽 띠의 색으로 비교하고, 등록한 색과 다르면 집지 않는다
- 자리 = 사진 안에 보이는 놓을 곳. 물체 하나에 자리를 여러 개 줄 수 있고, 카메라로 보아 비어 있는 첫 자리에 놓는다
- 사진 한 장의 판단은 job_view.json에 남기고 화면이 그대로 그린다

실행: 단독 실행 없음. vision/pick_target.py job과 앱(app.py)이 쓴다
"""

import base64
import json
import math
import re
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

import orders

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
JOB_PATH = HERE / "job.json"

IN_SPOT_MM = 10.0  # 칸 가운데에서 이 안이면 바르게 놓인 것으로 본다
LEARN_MAX = 32.0  # 방금 그 칸에 놓은 물건이면 색이 이만큼 달라 보여도 같은 물건으로 보고, 그 색을 기억한다
AT_SPOT_MM = 45.0  # 자리에서 이 안에 있는 물체는 그 자리에 놓인 것으로 본다
CLEAR_MM = 75.0  # 놓을 때 벌린 턱이 닿지 않도록, 자리에서 이 안에 다른 물체가 있으면 쓰지 않는다
SPOT_GAP_MM = 85.0  # 자리 사이 거리. 실제로 나란히 놓아 본 두 자리가 약 87 mm다
JAW_CLEAR_MM = 3.0  # 이보다 가까운 자리도, 벌린 턱이 옆 자리 테이프에서 이만큼 떨어지면 쓴다
JAW_OUT_MM, JAW_HALF_MM, TAPE_R_MM = 48.8, 7.0, 21.5  # 놓을 때 벌린 턱의 바깥 끝(대기 2번 지름 81.5 ÷ 2 + 두께 8), 턱 폭의 반, 테이프 반지름
COLUMN_STEP_MM = 74.0  # 세로로 세 칸을 놓을 때 칸 사이 거리. 턱 방향 때문에 세로로는 더 붙일 수 있다
TAPE_MM = 25.0  # 자리 표시와 「사진 안에 다 보이는가」 검사에 쓰는 반지름
DRAW_MM = 24.0  # 화면에 그리는 자리 원의 반지름. 테이프(약 22.5 mm)보다 살짝 크다
CLOSE_MM = 45.0  # 로봇 몸과 이보다 가까운 물체는 집지 않는다. clearance.LIMIT_MM에 지도 눈금 여유를 더한 값
CALIB_EDGE_MM = 40.0  # 위치 보정은 사진 끝에서 이만큼 안쪽에서만 한다
CALIB_STEP_MM = 62.0  # 위치 보정에서 이어지는 두 자리의 최소 간격. move_path.py의 SAME_SPOT_MM(50)에 보정이 틀린 만큼의 여유를 더한 값
CALIB_GAP_MM = 60.0  # 위치 보정은 로봇 몸에서 이만큼 떨어진 곳에서만 한다
RAISED_MM = 6.0  # 빈 작업대보다 이만큼 높으면 무언가 놓여 있다
RELEASE_GAP_MM = 3.0  # 바닥에서 이만큼 띄워 놓는다(누르지 않게)
NEW_CLASS = 9  # 모델이 배우지 않은 물건(vision/pick_target.py의 NEW_LABEL). 색에 크기와 높이까지 맞아야 같은 물건으로 본다
MODEL_CLASSES = (1, 2, 3)  # 처음 모델이 배운 모양. 그 위 번호는 vision/learn.py가 새로 가르친 물건이다
SIZE_TOL_MM = 8.0
NEW_TOL_MM = 10.0  # 등록한 새 물건은 AI 없이 윤곽만으로 잴 때가 있어 조금 더 봐준다
TAPE_CLASS, TAPE_BIG_MM = 2, 10.0  # 테이프(지름 43 mm)보다 이만큼 더 크면 테이프로 보지 않는다
SIZE_BONUS = 5.0  # 모양과 색이 비슷한 물건이 둘이면 크기까지 맞는 쪽을 이만큼 앞세운다(검정 테이프와 검은 타이어)
TALL_MM = (11.0, 80.0)  # 손으로 적는 높이의 범위. 11 mm보다 낮으면 손가락이 작업대에 닿지 않게 집을 수 없다
TEACH_TURNS = (0, 40, -40, 20, -20, 60, -60, 30)  # 자동 촬영에서 자리마다 놓을 때 손목을 돌리는 각도. 자리 수도 이것으로 정한다
LESSON_MAX, LESSON_FAR = 12, (40.0, 20.0)  # 물건마다 모아 두는 학습 사진 수. 자리(px)나 각도(도)가 이만큼 다를 때만 새로 모은다
GRIP_MM = (36.0, 76.0)  # 이 그리퍼로 잡을 수 있는 짧은 변의 최소, 긴 변의 최대. 대기 2번(43.7 mm)으로 벌리면 안쪽이 81.5 mm다
COLOR_MAX = 13.0  # 밝기를 맞춘 뒤에도 등록한 색과의 차이가 이보다 크면 모르는 물체
LIGHT_L = 50.0  # 색을 비교할 때 맞추는 밝기
GRAY_AB, GRAY_FREE = 10.0, 15.0  # 둘 다 무채색이고 한쪽만 검정이면 밝기 차이를 이만큼만 봐준다. 회색 3D 출력물(밝기 46~85)을 검정 테이프(4~27)로 봤다(12/30)
BLACK_L = 35.0  # 이보다 어두우면 검정. 회색끼리는 조명 차이로 본다. 같은 회색 출력물이 작업대 왼쪽에서 57, 조명 밑에서 85로 찍혔다(12/30)
LIGHT_FREE = 30.0  # 밝기가 이만큼 다른 것까지는 조명 차이로 본다. 같은 주황 테이프가 작업대 왼쪽에서 27, 오른쪽에서 52로 찍혔다
# 위치 보정을 하기 전에만 쓴다. 로봇이 (x, y)에 놓은 테이프가 사진 계산에서는 이만큼 옆에 보인다. 실제 사진의 테이프 두 개로 쟀다: (+9.9, +1.8), (+11.0, +1.4)
SEEN_MM = (10.5, 1.6)
STATES = {
    "tall": "높이를 모름", "aside": "잠깐 비켜 놓기", "extra": "이번 주문에 없음", "shape": "둥글지 않음", "blocked": "지금은 못 집음", "size": "그리퍼에 안 맞는 크기",
    "todo": "옮길 물체", "placed": "놓음", "unknown": "모르는 물체", "off": "안 옮김", "full": "빈자리 없음", "nospot": "놓을 칸을 안 정함", "edge": "사진 끝에 걸림", "close": "로봇 몸에 가까움",
}


# ---------- 좌표 ----------


class Eye:
    """사진 픽셀 ↔ 로봇 베이스 좌표. 촬영 대기 자세에서 찍은 사진에만 맞는다."""

    def __init__(self, root: Path = ROOT) -> None:
        cal = root / "calibration"
        self.k = json.loads((cal / "intrinsics.json").read_text(encoding="utf-8"))
        self.t = np.array(json.loads((cal / "T_base_cam.json").read_text(encoding="utf-8"))["T_base_cam"], dtype=float)
        self.back = np.linalg.inv(self.t)
        try:
            self.offset = json.loads((cal / "offset.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            self.offset = {}

    def seen(self, x: float, y: float) -> tuple[float, float]:
        """로봇이 (x, y)에 놓은 물체가 사진 계산에서 보이는 X, Y. 위치 보정을 했으면 그 결과를 거꾸로 푼다."""
        if not self.offset.get("by_placing"):
            return x + SEEN_MM[0], y + SEEN_MM[1]
        u, v = x, y
        for _ in range(8):
            dx, dy = shift(self.offset, u, v)
            u, v = x - dx, y - dy
        return u, v

    def unseen(self, u: float, v: float) -> tuple[float, float]:
        """사진 계산의 X, Y → 로봇이 그곳에 놓으려면 가야 할 X, Y."""
        if not self.offset.get("by_placing"):
            return u - SEEN_MM[0], v - SEEN_MM[1]
        dx, dy = shift(self.offset, u, v)
        return u + dx, v + dy

    def to_base(self, u: float, v: float, depth: float) -> np.ndarray:
        k = self.k
        return (self.t @ np.array([(u - k["cx"]) * depth / k["fx"], (v - k["cy"]) * depth / k["fy"], depth, 1.0]))[:3]

    def to_pixel(self, x: float, y: float, z: float) -> tuple[float, float]:
        c = self.back @ np.array([x, y, z, 1.0])
        return float(self.k["fx"] * c[0] / c[2] + self.k["cx"]), float(self.k["fy"] * c[1] / c[2] + self.k["cy"])

    def on_plane(self, u: float, v: float, z: float) -> tuple[float, float]:
        """픽셀 (u, v) 방향이 높이 z인 평면과 만나는 로봇 좌표 X, Y. 사진 밖의 점도 된다."""
        k = self.k
        ray = self.t[:3, :3] @ np.array([(u - k["cx"]) / k["fx"], (v - k["cy"]) / k["fy"], 1.0])
        s = (z - self.t[2, 3]) / ray[2]
        return float(self.t[0, 3] + s * ray[0]), float(self.t[1, 3] + s * ray[1])

    def on_table(self, floor: np.ndarray, u: float, v: float) -> np.ndarray | None:
        """픽셀 (u, v)가 가리키는 빈 작업대의 베이스 좌표. depth가 비었으면 None."""
        r, c, n = round(v), round(u), 25
        if not (0 <= r < floor.shape[0] and 0 <= c < floor.shape[1]):
            return None
        near = floor[max(0, r - n):r + n, max(0, c - n):c + n]
        near = near[np.isfinite(near) & (near > 0)]
        return self.to_base(u, v, float(np.median(near))) if near.size else None

    def spot_pixel(self, spot: dict, floor: np.ndarray) -> tuple[float, float, float] | None:
        """자리가 사진에서 보이는 (u, v)와 그 자리 작업대의 베이스 Z. 작업대가 보이지 않으면 None."""
        z = 8.0
        for _ in range(2):  # 작업대 높이를 보고 한 번 더 맞춘다
            u, v = self.to_pixel(*self.seen(spot["x_mm"], spot["y_mm"]), z)
            p = self.on_table(floor, u, v)
            if p is None:
                return None
            z = float(p[2])
        return u, v, z

    def px_per_mm(self, z: float = 8.0) -> float:
        return self.k["fx"] / abs(self.t[2, 3] - z)


# ---------- 설정 ----------


def default_job(root: Path = ROOT) -> dict:
    """처음 설정. 오른쪽 세로 3칸과, 실제 사진에서 색을 잰 테이프 세 가지(색마다 어두운 곳과 밝은 곳에서 잰 값)."""
    return {
        "spots": [{"id": f"c{n}", "name": f"{n}번", "x_mm": x, "y_mm": -213.4} for n, x in enumerate((295.6, 221.6, 147.6), 1)],
        "items": [
            {"id": "purple", "name": "보라 테이프", "class": 2, "color": "#6d3f9c", "samples": [[24, 14, -6], [22, 10, -3]], "spots": ["c1"], "on": True},
            {"id": "orange", "name": "주황 테이프", "class": 2, "color": "#e2691e", "samples": [[58, 62, 57], [50, 51, 46], [27.4, 34, 31.1]], "spots": ["c2"], "on": True},
            {"id": "black", "name": "검정 테이프", "class": 2, "color": "#3a3634", "samples": [[5.4, 0.8, 0.9], [18.7, 2.3, 1.0], [26.4, 4.3, 15.1]], "spots": ["c3"], "on": True},
        ],
    }


def true_class(label: int, size: list[float] | None) -> int:
    """AI가 붙인 번호를 크기로 바로잡는다. 테이프보다 훨씬 큰 것은 AI가 테이프나 캐릭터라고 해도 새 물건이다."""
    return NEW_CLASS if label in (1, TAPE_CLASS) and size and max(size[:2]) > 2 * TAPE_R_MM + TAPE_BIG_MM else label


def load(root: Path = ROOT) -> dict:
    path = root / "app" / "job.json"
    path = path if path.exists() else path.with_name("items_start.json")  # 처음 받은 노트북: 저장소에 올려 둔 물건 목록(12/31)으로 시작한다. 바꾸면 job.json에 따로 저장된다
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        for i in data.get("items", []):  # 전에 테이프로 등록한 큰 물건(바퀴)도 새 물건으로 읽는다. AI가 놓쳐도 크기와 색으로 알아보고, 가르칠 수도 있다
            if true_class(i["class"], i.get("size")) != i["class"]:
                i.update({"class": NEW_CLASS, "learn": True, "seen": TAPE_CLASS})
        return data
    except FileNotFoundError:
        return default_job(root)
    except ValueError:
        raise SystemExit("app/job.json이 깨져 있습니다. 「작업 설정」에서 「처음 설정으로」를 누르세요.") from None


def order_now(root: Path = ROOT) -> dict:
    """지금 하는 주문 {"id", "want": {자리 id: 물건 id}}. 주문 없이 분류만 할 때는 빈 dict."""
    try:
        return json.loads((root / "app" / "order_now.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def fixed_want(job: dict, root: Path = ROOT) -> dict:
    """고정 주문을 쓰는 중이면 {자리 id: 물건 id}. 주문을 시작하기 전에도 칸이 정해진 것으로 보이게 한다."""
    plan, ids = orders.fixed(root), {i["name"]: i["id"] for i in job["items"]}
    return {s["id"]: ids[n] for s, n in zip(job["spots"], plan["names"]) if n in ids} if plan["on"] else {}


def jaw_first(root: Path = ROOT) -> float | None:
    """놓을 때 첫째 턱이 향하는 방향(베이스 기준 °). 설정을 못 읽으면 None."""
    try:
        rz = json.loads((root / "calibration" / "robot.json").read_text(encoding="utf-8"))["tool_rotation_deg"][2]
        return rz + json.loads((root / "settings.json").read_text(encoding="utf-8"))["move_path"]["JAW_OFFSET_FROM_TOOL_X_DEG"]
    except (OSError, ValueError, KeyError, IndexError):
        return None


def room_at(a: dict, b: dict, first_deg: float, r_mm: float) -> float:
    """첫째 턱이 first_deg를 향하게 자리 a에 놓고 벌릴 때, 자리 b에 있는 반지름 r_mm 물건까지 남는 거리(mm). 음수면 닿는다."""
    dx, dy, room = b["x_mm"] - a["x_mm"], b["y_mm"] - a["y_mm"], math.inf
    for n in range(3):
        t = math.radians(first_deg + 120 * n)
        along, side = dx * math.cos(t) + dy * math.sin(t), -dx * math.sin(t) + dy * math.cos(t)
        room = min(room, math.hypot(along - min(max(along, 0.0), JAW_OUT_MM), side - min(max(side, -JAW_HALF_MM), JAW_HALF_MM)) - r_mm)
    return room


def jaw_room(a: dict, b: dict, root: Path = ROOT) -> float:
    """자리 a에 손목을 돌리지 않고 놓고 턱을 벌릴 때 자리 b에 있는 테이프까지 남는 거리(mm). 음수면 닿는다."""
    first = jaw_first(root)
    return -1.0 if first is None else room_at(a, b, first, TAPE_R_MM)


PLACE_TURNS = (0, 10, -10, 20, -20, 30, -30, 40, -40, 50, -50, 60)  # 놓을 때 손목을 돌려 볼 각도(°). 턱 셋이 120°마다 있어 60°까지면 모든 방향이다
ROOM_GOOD_MM = 12.0  # 이만큼 남으면 충분하다. 벌릴 때 손가락 위쪽 팔이 손가락보다 넓어, 계산으로 4.5 mm 남아도 옆 타이어를 살짝 건드렸다(12/30)


class PlaceOrder:
    """어느 칸부터, 손목을 몇 도 돌려 놓아야 이미 놓인 옆 물건에 손가락이 가장 안 닿는지 계산한다."""

    def __init__(self, root: Path, radius: dict[str, float], spins: dict[str, bool]) -> None:
        self.first, self.radius, self.spins, self.memo = jaw_first(root), radius, spins, {}  # 칸 id마다 거기 놓을(놓인) 물건의 반지름과, 돌려 놓아도 되는(둥근) 물건인지

    def best(self, s: dict, filled: list[dict]) -> tuple[float, int]:
        """filled 칸이 찬 상태에서 s에 놓을 때 (남는 거리, 손목을 돌릴 각도). 충분하면 가장 적게 돌린다."""
        if not filled or self.first is None:
            return ROOM_GOOD_MM, 0
        key = (s["id"], *sorted(t["id"] for t in filled))
        if key not in self.memo:
            turns = PLACE_TURNS if self.spins.get(s["id"]) else (0,)
            rooms = [(min(ROOM_GOOD_MM, min(room_at(s, t, self.first + turn, self.radius.get(t["id"], TAPE_R_MM)) for t in filled)), turn) for turn in turns]
            self.memo[key] = sorted(rooms, key=lambda x: -x[0])
        return self.memo[key][0]

    def turns(self, s: dict, filled: list[dict]) -> list[int]:
        """옆 물건에 닿지 않는 각도들. 여유가 큰 것부터."""
        self.best(s, filled)
        return [t for room, t in self.memo.get((s["id"], *sorted(x["id"] for x in filled)), [(0, 0)]) if room >= 0]

    def worst(self, s: dict, filled: list[dict], left: list[dict]) -> float:
        """s에 먼저 놓고 남은 칸(left)을 가장 좋은 순서로 채울 때, 그 가운데 가장 좁은 여유(mm)."""
        now = self.best(s, filled)[0]
        rest = [t for t in left if t["id"] != s["id"]]
        if not rest or len(rest) > 5:
            return now
        return min(now, max(self.worst(t, [*filled, s], rest) for t in rest))


def column_spots(floor: np.ndarray, root: Path = ROOT, count: int = 3) -> list[dict]:
    """사진 오른쪽 끝에 세로로 놓을 자리 count개. 위에서부터 1번이다."""
    eye = Eye(root)
    h, w = floor.shape[:2]
    p = eye.on_table(floor, w - (TAPE_MM + 5) * eye.px_per_mm(), h / 2)
    x, y = eye.unseen(float(p[0]), float(p[1]))
    return [{"id": f"c{n + 1}", "name": f"{n + 1}번", "x_mm": round(x + COLUMN_STEP_MM * ((count - 1) / 2 - n), 1), "y_mm": round(y, 1)} for n in range(count)]


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def clean(data: dict, root: Path = ROOT) -> dict:
    """화면에서 받은 설정에서 쓰는 값만 골라 검사한다. 틀리면 ValueError에 화면에 보일 이유를 담는다."""
    spots, items = [], []
    for s in data.get("spots") or []:
        if not (isinstance(s, dict) and _num(s.get("x_mm")) and _num(s.get("y_mm"))):
            raise ValueError("자리의 좌표가 숫자가 아닙니다.")
        spots.append({"id": str(s["id"])[:20], "name": str(s.get("name") or "").strip()[:12] or "자리", "x_mm": round(s["x_mm"], 1), "y_mm": round(s["y_mm"], 1)})
    ids = [s["id"] for s in spots]
    if len(set(ids)) != len(ids):
        raise ValueError("같은 자리가 두 번 들어 있습니다.")
    for i, a in enumerate(spots):
        for b in spots[:i]:
            gap = math.dist((a["x_mm"], a["y_mm"]), (b["x_mm"], b["y_mm"]))
            if gap < SPOT_GAP_MM and (gap < COLUMN_STEP_MM - 1 or min(jaw_room(a, b, root), jaw_room(b, a, root)) < JAW_CLEAR_MM):
                raise ValueError(f"「{b['name']}」 자리와 {gap:.0f} mm밖에 떨어지지 않았습니다. 그리퍼가 옆 물체에 닿지 않게 {SPOT_GAP_MM:.0f} mm 넘게 띄우세요.")
    taken: dict[str, str] = {}
    for it in data.get("items") or []:
        name = str(it.get("name") or "").strip()[:16]
        if not name:
            raise ValueError("물체 이름을 적으세요.")
        if name in [x["name"] for x in items]:
            raise ValueError(f"「{name}」이 이미 있습니다. 다른 이름을 쓰세요.")
        samples = [[round(float(c), 1) for c in s] for s in (it.get("samples") or [])[-8:] if len(s) == 3 and all(_num(c) for c in s)]
        if it.get("class") not in range(1, NEW_CLASS + 1) or not samples:
            raise ValueError(f"「{name}」의 모양이나 색이 없습니다. 사진에서 물체를 눌러 다시 추가하세요.")
        mine = [s for s in dict.fromkeys(it.get("spots") or []) if s in ids]
        for s in mine:
            if s in taken:
                raise ValueError(f"자리 하나를 「{taken[s]}」과 「{name}」이 같이 쓸 수 없습니다.")
            taken[s] = name
        color = it.get("color") if re.fullmatch(r"#[0-9a-fA-F]{6}", str(it.get("color"))) else "#5b6b75"
        made = {"id": str(it["id"])[:20], "name": name, "class": it["class"], "color": color, "samples": samples, "spots": mine, "on": bool(it.get("on", True))}
        if len(it.get("size") or []) == 3 and all(_num(v) for v in it["size"]):
            made["size"] = [round(float(v), 1) for v in it["size"]]
        elif it["class"] not in MODEL_CLASSES:
            raise ValueError(f"「{name}」의 크기가 없습니다. 사진을 다시 찍고 추가하세요.")
        if _num(it.get("tall")):
            if not TALL_MM[0] <= it["tall"] <= TALL_MM[1]:
                raise ValueError(f"「{name}」의 높이는 {TALL_MM[0]:.0f}~{TALL_MM[1]:.0f} mm로 적으세요.")
            made["tall"] = round(float(it["tall"]), 1)
        if it.get("grip") in range(1, 11) and not isinstance(it["grip"], bool):  # 이 물건을 잡을 때 쓰는 JRT 파지 위치 번호와 집는 깊이. 「그리퍼 맞추기」에서 저장한다
            made["grip"] = it["grip"]
        if _num(it.get("depth")) and 3 <= it["depth"] <= 60:
            made["depth"] = round(float(it["depth"]), 1)
        if it.get("learn"):  # AI에게 새로 가르칠 물건. seen은 배우기 전 모델이 이 물건을 부른 번호
            made["learn"], made["seen"] = True, it["seen"] if it.get("seen") in (*MODEL_CLASSES, NEW_CLASS) else NEW_CLASS
        if re.fullmatch(r"data:image/jpeg;base64,[A-Za-z0-9+/=]{1,60000}", str(it.get("photo") or "")):
            made["photo"] = it["photo"]
        items.append(made)
    if not items:
        raise ValueError("물체가 하나는 있어야 합니다.")
    return {"spots": spots, "items": items}


def save(job: dict, root: Path = ROOT) -> None:
    path = root / "app" / "job.json"
    path.with_suffix(".tmp").write_text(json.dumps(job, ensure_ascii=False, indent=2), encoding="utf-8")
    path.with_suffix(".tmp").replace(path)


# ---------- 사진 한 장 판단 ----------


def band_color(lab: np.ndarray, region: np.ndarray, short_px: float, part: tuple[float, float] = (0.01, 0.06)) -> tuple[list[float], str]:
    """물체 바깥쪽 띠의 색(Lab 중앙값)과 화면에 쓸 #rrggbb. 가운데 종이 심지와 구멍은 보지 않는다."""
    edge = cv2.distanceTransform((region > 0).astype(np.uint8), cv2.DIST_L2, 5)
    band = (edge > short_px * part[0]) & (edge < short_px * part[1])  # 검정 테이프는 띠가 얇게 잡혀서 더 안쪽을 보면 종이 심지 색이 섞인다
    values = lab[band] if band.any() else lab[region > 0]
    mid = np.median(values, axis=0)
    b, g, r = (cv2.cvtColor(mid.reshape(1, 1, 3).astype(np.float32), cv2.COLOR_LAB2BGR).ravel() * 255).clip(0, 255).astype(int)
    return [round(float(c), 1) for c in mid], f"#{r:02x}{g:02x}{b:02x}"


def same_light(lab: list[float]) -> tuple[float, float]:
    """밝기를 LIGHT_L로 맞췄을 때의 색(Lab의 a, b). 조명이 밝아지면 빛의 양이 같은 비율로 커지므로, 비율은 그대로 두고 밝기만 맞춘다."""
    fy = (lab[0] + 16) / 116
    x, y, z = (f ** 3 if f > 6 / 29 else 3 * (6 / 29) ** 2 * (f - 4 / 29) for f in (fy + lab[1] / 500, fy, fy - lab[2] / 200))
    k = ((LIGHT_L + 16) / 116) ** 3 / max(y, 0.008)  # 아주 어두우면 잡음까지 커지므로 여기까지만 키운다
    x, y, z = (v ** (1 / 3) if v > (6 / 29) ** 3 else v / (3 * (6 / 29) ** 2) + 4 / 29 for v in (x * k, y * k, z * k))
    return 500 * (x - y), 200 * (y - z)


def color_gap(one: list[float], two: list[float]) -> float:
    """두 색의 차이. 밝기는 조명 때문에 바뀌므로 LIGHT_FREE를 넘는 만큼만 더한다."""
    a, b = same_light(one), same_light(two)
    gray = max(math.hypot(*a), math.hypot(*b)) < GRAY_AB and min(one[0], two[0]) < BLACK_L <= max(one[0], two[0])
    free = GRAY_FREE if gray else LIGHT_FREE  # 검정과 회색은 색으로 못 가르고 밝기만 다르다
    return math.dist(a, b) + max(0.0, abs(one[0] - two[0]) - free)


def match(job: dict, label: int, color: list[float], size: list[float] | None = None, flat: bool = False) -> dict | None:
    """모양이 같고 색이 가장 가까운 물체. 가까운 것도 COLOR_MAX보다 다르면 None(모르는 물체). flat = 높이를 못 잰 물체라 높이는 비교하지 않는다."""
    if label not in MODEL_CLASSES and label != NEW_CLASS:  # AI가 이 물건만 따로 배웠다. 자리마다 달라 보이는 색과 크기로 다시 의심하지 않는다
        return next((i for i in job["items"] if i["class"] == label), None)
    label, best, best_d = true_class(label, size), None, math.inf
    for item in job["items"]:
        blind = flat and bool(item.get("tall") and item.get("learn"))  # 이 물건처럼 높이가 안 재어진다. AI가 다른 이름을 붙였어도 크기가 같으면 이 물건인지 본다(테이프는 종이 심지의 높이가 재어진다)
        if item["class"] != label and not blind and not (label == NEW_CLASS and item["class"] not in MODEL_CLASSES):  # 새로 배운 물건을 모델이 놓쳐도 크기와 색으로 알아본다
            continue
        same = bool(size and item.get("size")) and all(abs(a - b) <= (NEW_TOL_MM if label == NEW_CLASS else SIZE_TOL_MM) for a, b in list(zip(size, item["size"]))[: 2 if flat or item.get("tall") else 3])
        if not same and (label not in MODEL_CLASSES or item.get("learn")):
            continue
        d = min(color_gap(color, s) for s in item["samples"])
        sure = same and flat == bool(item.get("tall"))
        bonus = SIZE_BONUS if sure else 0.0  # 검정 테이프는 종이 심지의 높이가 재어지고, 검은 타이어는 높이가 비어 있다
        limit = LEARN_MAX if sure and blind else COLOR_MAX  # 검은 물건은 빛이 조금만 비쳐도 색이 크게 달라 보인다
        if d <= limit and d - bonus < best_d:
            best, best_d = item, d - bonus
    return best


ORDERS = {"score": lambda o: -o["score"], "left": lambda o: o["u"], "right": lambda o: -o["u"], "top": lambda o: o["v"], "bottom": lambda o: -o["v"]}


NEAR_MM = 300.0  # 카메라에서 이보다 가까우면 제조사가 정한 거리 밖이라 높이가 틀릴 수 있다
TOP_MM = 5.0  # 가장 높은 곳에서 이만큼 아래까지를 윗면으로 본다
CUT_MAX = 0.25  # 원으로 다시 맞춘 물건은 지름의 이만큼까지 사진 밖으로 나가도 가운데를 믿는다


ROUND_SIDE, ROUND_FILL = 0.75, 0.72  # 짧은 변 ÷ 긴 변, 감싼 원을 채운 비율. 둘 다 넘어야 둥근 물건이다


def is_round(o: dict) -> bool:
    """위에서 봤을 때 둥근가. 3지 그리퍼는 둥근 물건을 가운데로 모아 잡는다."""
    if o.get("grown"):
        return True
    short, long = sorted(o["rect"][1])
    r = cv2.minEnclosingCircle(o["contour"])[1]
    return short >= ROUND_SIDE * long and cv2.contourArea(cv2.convexHull(o["contour"])) >= ROUND_FILL * math.pi * r * r


def near_whole(o: dict, shape: tuple) -> bool:
    """원으로 맞춘 물건이 사진 안에 거의 다 들어왔는가. 가운데를 원으로 구했으므로 끝이 조금 잘려도 위치가 맞다."""
    (u, v), (d, _), _ = o["rect"]
    out = max(d / 2 - u, d / 2 - v, u + d / 2 - shape[1], v + d / 2 - shape[0])
    return out <= CUT_MAX * d


def top_color(lab: np.ndarray, o: dict, depth: np.ndarray) -> list[float]:
    """윗면의 바깥쪽 띠 색. 사진 끝에 걸린 테이프는 옆면의 그림과 그림자가 띠에 섞여 색이 달라 보인다. 윗면을 못 고르면 빈 목록."""
    inside = (o["region"] > 0) & (depth > 0)
    if o.get("no_height") or not inside.any():
        return []
    top = inside & (depth < np.percentile(depth[inside], 5) + TOP_MM)
    if top.sum() <= 0.2 * (o["region"] > 0).sum():
        return []
    ring = max(cv2.findContours(top.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
    whole = cv2.drawContours(np.zeros(top.shape, np.uint8), [ring], -1, 1, -1)  # 가운데 구멍을 메운다. 구멍 둘레의 종이 심지 색이 섞이지 않게
    return band_color(lab, whole, min(o["rect"][1]), (0.03, 0.12))[0]


def placed_list(root: Path = ROOT) -> list[dict]:
    """로봇이 집기 신호를 받고 끝까지 옮겨 놓은 물건 [{"x_mm", "y_mm", "item"}]. 다시 집어 가면 그 줄이 빠지고, 새 주문을 시작하면 비운다."""
    try:
        return json.loads((root / "app" / "placed.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []


def keep_placed(root: Path, item: str | None, taken: list[float] | None, at: tuple[float, float] | None) -> None:
    """taken(사진 좌표)에서 물건을 집어 at(로봇 좌표)에 놓았다고 적는다. 모두 None이면 비운다."""
    eye = Eye(root)
    rows = [p for p in placed_list(root) if taken and math.dist(eye.seen(p["x_mm"], p["y_mm"]), taken) > AT_SPOT_MM and (not at or math.dist((p["x_mm"], p["y_mm"]), at) > AT_SPOT_MM)]
    if item and at:
        rows.append({"x_mm": at[0], "y_mm": at[1], "item": item})
    (root / "app" / "placed.json").write_text(json.dumps(rows), encoding="utf-8")


TOLD_IN, TOLD_RAISED = 0.7, 0.06  # 로봇이 놓은 물건으로 볼 조건: 잡힌 영역의 이 비율이 놓은 자리 원 안에 있다. 아무것도 못 찾았으면 원의 이 비율이 솟아 있다. 빈 칸은 0, 칸에 담긴 타이어는 0.11~0.16이다(고무가 검고 휠 사이가 비어 높이가 조금만 잡힌다)


def tell_placed(objects: list[dict], depth: np.ndarray, floor: np.ndarray, items: list[dict], eye: Eye, placed: list[dict], matched) -> None:
    """로봇이 방금 놓은 자리에 무언가 있는데 무엇인지 못 알아봤으면, 로봇이 놓은 그 물건으로 본다(told). 사진 끝에서 잘린 타이어처럼 모양이 다 안 보일 때다(12/31 10:54).

    등록한 다른 물건으로 알아봤거나, 자리에서 벗어났거나, 크기가 많이 다르면 고치지 않는다. 그때는 전처럼 멈추고 사람이 본다."""
    known = {i["id"]: i for i in items}
    h, w = depth.shape[:2]
    for p in placed:
        item = known.get(p["item"])
        at = eye.spot_pixel(p, floor)
        if not item or not item.get("size") or at is None or any(o.get("told") and math.dist((o["u"], o["v"]), at[:2]) < AT_SPOT_MM * eye.px_per_mm() for o in objects):
            continue
        high = float(item.get("tall") or item["size"][2])
        u, v = eye.to_pixel(*eye.seen(p["x_mm"], p["y_mm"]), at[2] + high / 2)
        z_top = abs(eye.t[2, 3] - at[2]) - high
        r = max(item["size"][:2]) / 2 * eye.k["fx"] / z_top
        turn = np.radians(np.arange(0, 360, 5))
        contour = np.round(np.column_stack([u + r * np.cos(turn), v + r * np.sin(turn)])).astype(np.int32).reshape(-1, 1, 2)
        disk = cv2.fillPoly(np.zeros((h, w), np.uint8), [contour], 1)
        near = [o for o in objects if math.hypot(o["u"] - u, o["v"] - v) < AT_SPOT_MM * eye.px_per_mm() or (o["region"] > 0)[disk > 0].mean() > 0.2]
        if len(near) > 1 or near and matched(near[0]) is not None:
            continue
        if near:
            region = near[0]["region"] > 0
            if (region & (disk > 0)).sum() < TOLD_IN * region.sum() or max(near[0]["rect"][1]) < 0.6 * 2 * r:
                continue
        else:
            with np.errstate(invalid="ignore"):
                if float(((floor - depth) > RAISED_MM)[disk > 0].mean()) < TOLD_RAISED:
                    continue
        o = near[0] if near else {"score": 0.0, "label": item["class"], "angle": 0.0, "z": z_top + high / 2, "nan_pct": 0.0}
        o.update(contour=contour, region=disk, u=u, v=v, z_top=z_top, rect=((u, v), (2 * r, 2 * r), 0.0), area=float(disk.sum()), grown=True, told=item["id"])
        if not near:
            objects.append(o)
        print(f"「{item['name']}」: 로봇이 놓은 자리에 있고 크기가 맞아 그 물건으로 봅니다.", flush=True)


def keep_still(objects: list[dict], shape: tuple[int, int], root: Path, fx: float) -> None:
    """한 번 찍고 연달아 옮길 때, 아직 안 옮긴 물건은 앞 판단을 그대로 쓴다. 같은 사진인데 다시 알아보다가 끝에 걸린 타이어가 빠지면 홈으로 돌아가 다시 찍게 된다(12/31 11:06)."""
    folder = root / "vision" / "captures"
    try:
        gone = json.loads((folder / "left_uv.json").read_text(encoding="utf-8"))  # 이 사진에서 옮긴 물건이 있던 곳. 새로 찍으면 없어진다
        before = json.loads((folder / "job_view.json").read_text(encoding="utf-8"))["objects"]
    except (OSError, ValueError, KeyError):
        return
    if not gone:
        return
    for b in before:
        if not b.get("item") or not b.get("z_top") or any(math.hypot(b["u"] - u, b["v"] - v) < 30 for u, v in gone):
            continue
        contour = np.array(b["outline"], np.int32).reshape(-1, 1, 2)
        region = cv2.fillPoly(np.zeros(shape, np.uint8), [contour], 1)
        same = [o for o in objects if (region[o["region"] > 0] > 0).mean() > 0.5]
        objects[:] = [o for o in objects if not any(o is s for s in same)]
        sides = [side * fx / b["z_top"] for side in b["size"][:2]]
        base = max(same, key=lambda o: o["area"]) if same else {"label": b["class"], "score": b["score"], "z": b["z_top"] + b["size"][2] / 2, "nan_pct": 0.0}
        objects.append({**base, "contour": contour, "region": region, "u": b["u"], "v": b["v"], "z_top": b["z_top"], "rect": ((b["u"], b["v"]), tuple(sides), b["angle"]), "angle": b["angle"], "area": float(region.sum()), "grown": b.get("grown", False), "told": b["item"], "whole": b["inside"]})


def judge(objects: list[dict], color: np.ndarray, depth: np.ndarray, floor: np.ndarray, names: dict, in_roi, how: str, root: Path = ROOT) -> tuple[dict, dict | None, dict | None]:
    """찾은 물체마다 무엇인지, 어디로 갈지 정한다. (화면용 기록, 이번에 집을 물체, 놓을 자리)를 돌려준다."""
    eye = Eye(root)
    lab = cv2.cvtColor(color.astype(np.float32) / 255, cv2.COLOR_BGR2LAB)
    rows, job = [], load(root)

    def matched(o: dict) -> dict | None:
        size = [side * o["z_top"] / eye.k["fx"] for side in sorted(o["rect"][1])]
        seen = floor[(o["region"] > 0) & (floor > 0)]
        size.append(float(np.median(seen)) - o["z_top"] if seen.size else 0.0)
        dark = bool(o.get("no_height") or o.get("filled"))
        colors = [band_color(lab, o["region"], min(o["rect"][1]))[0], band_color(lab, o["region"], min(o["rect"][1]), (0.03, 0.12))[0], top_color(lab, o, depth)]
        return next((i for c in colors if c and (i := match(job, true_class(o["label"], size), c, size, dark))), None)

    keep_still(objects, depth.shape[:2], root, eye.k["fx"])
    tell_placed(objects, depth, floor, job["items"], eye, placed_list(root), matched)
    for n, o in enumerate(objects):
        if o["label"] not in MODEL_CLASSES or o.get("no_height"):  # 높이를 손으로 적어 둔 물건이면 그 높이로 채운다
            size = [side * o["z_top"] / eye.k["fx"] for side in sorted(o["rect"][1])] + [0.0]
            one = match(job, o["label"], band_color(lab, o["region"], min(o["rect"][1]))[0], size, True)
            if one and one.get("tall"):
                fill_height(o, one["tall"], depth, floor, eye)
        sample, shown = band_color(lab, o["region"], min(o["rect"][1]))
        seen_floor = floor[(o["region"] > 0) & (floor > 0)]
        high = float(np.median(seen_floor)) - o["z_top"] if seen_floor.size else 0.0
        p = eye.to_base(o["u"], o["v"], o["z_top"] + (high / 2 if o.get("grown") and not o.get("filled") else 0.0))  # 바깥 원의 가운데는 물건 높이의 절반에 해당한다(vision/pick_target.py의 half_depth)
        size = [round(side * o["z_top"] / eye.k["fx"], 1) for side in sorted(o["rect"][1])] + [round(high, 1)]
        kind = true_class(o["label"], size)
        outline = cv2.approxPolyDP(o["contour"], 0.5 if o.get("grown") else 3, True).reshape(-1, 2)
        rows.append({
            "n": n, "class": kind, "class_name": "물건" if kind == NEW_CLASS else names.get(o["label"], str(o["label"])), "score": round(o["score"], 2), "u": round(o["u"], 1), "v": round(o["v"], 1),
            "x_mm": round(float(p[0]), 1), "y_mm": round(float(p[1]), 1), "sample": sample, "wide": band_color(lab, o["region"], min(o["rect"][1]), (0.03, 0.12))[0], "top": top_color(lab, o, depth), "shown": shown, "size": size, "flat": bool(o.get("no_height")), "round": is_round(o), "near": bool(o["z_top"] < NEAR_MM), "told": o.get("told"), "z_top": round(float(o["z_top"]), 2), "grown": bool(o.get("grown")), "filled": bool(o.get("filled")), "angle": round(float(o["angle"]), 1), "outline": outline.tolist(), "inside": o["whole"] if "whole" in o else bool(o.get("told")) or bool(in_roi(o["contour"])) or bool(o.get("grown")) and near_whole(o, color.shape),
        })
    view, dest = assign(rows, depth, floor, how, root)
    return view, objects[view["chosen"]] if dest else None, dest


def tallest(view: dict, depth: np.ndarray, floor: np.ndarray, items: list[dict]) -> float | None:
    """지금 사진에서 작업대 위로 가장 높이 솟은 곳(mm). 물건이 넘어지거나 등록하지 않은 것이 있어도 잡히게 사진의 높이를 그대로 본다. 높이를 모르는 물건이 있으면 None."""
    known = {i["id"]: i.get("tall") or (i.get("size") or [0, 0, 0])[2] for i in items}
    tops = []
    for o in view.get("objects") or []:
        high = max(known.get(o.get("item")) or 0.0, 0.0 if o.get("flat") else o["size"][2])
        if high <= 0:
            return None
        tops.append(high)
    ok = np.isfinite(depth) & np.isfinite(floor) & (depth > 0) & (floor > 0)
    raised = np.where(ok, floor - depth, 0).astype(np.float32)
    return round(max([*tops, float(cv2.erode(raised, np.ones((9, 9), np.uint8)).max())]), 1)  # 9칸(약 2 mm)보다 작은 점은 잡음


def fill_height(o: dict, tall: float, depth: np.ndarray, floor: np.ndarray, eye: Eye) -> None:
    """높이가 안 재어진 물건 o의 depth를 작업대 + tall로 채우고, 옆면 때문에 치우친 윤곽 중심을 윗면 중심으로 고친다. depth를 고쳐 쓴다."""
    inside = o["region"] > 0
    base = float(np.median(floor[inside & (floor > 0)]))
    depth[inside] = np.where(floor[inside] > 0, floor[inside], base) - tall
    want = np.array(cv2.minAreaRect(o["contour"])[0])  # 윤곽은 밑면과 윗면이 겹친 모양이라 중심이 둘의 가운데에 온다
    u, v = want
    for _ in range(4):
        x, y, z = eye.to_base(u, v, base - tall)
        low = np.array(eye.to_pixel(x, y, z - tall))
        u, v = want + (np.array([u, v]) - low) / 2
    o.update(u=float(u), v=float(v), z=base - tall, z_top=base - tall, no_height=False, filled=True)


def spot_radius(item: dict | None) -> float:
    """칸에 놓을 물건의 반지름(mm). 크기를 모르면 테이프로 본다."""
    size = (item or {}).get("size")
    return max(size[:2]) / 2 if size else TAPE_R_MM


def assign(rows: list[dict], depth: np.ndarray, floor: np.ndarray, how: str, root: Path = ROOT) -> tuple[dict, dict | None]:
    """잰 물체(rows)를 지금 설정과 맞춰 할 일과 자리를 정한다. 설정만 바꿨을 때는 사진을 다시 찍지 않고 이것만 다시 한다."""
    job, eye, now = load(root), Eye(root), order_now(root)
    if now.get("spots"):  # 담은 물건을 되돌려 놓는 중이면 되돌릴 자리를 칸으로 쓴다(repeat.py). 저장한 칸은 바꾸지 않는다
        job["spots"] = now["spots"]
    items = {i["id"]: i for i in job["items"]}
    want = now.get("want") or fixed_want(job, root)
    if want:  # 주문이 있으면 주문서의 칸 배정을 쓰고, 주문에 없는 물건은 건드리지 않는다
        items = {k: {**i, "on": True, "spots": [s for s, x in want.items() if x == k]} for k, i in items.items()}
    owner = {s: i for i in items.values() for s in i["spots"]}
    for o in rows:
        dark = bool(o.get("flat") or o.get("filled"))
        item = match(job, o["class"], o["sample"], o.get("size"), dark) or match(job, o["class"], o.get("wide", o["sample"]), o.get("size"), dark)  # 예전에 등록한 색은 더 안쪽까지 본 색이다
        if item is None and o.get("top"):
            item = match(job, o["class"], o["top"], o.get("size"), dark)
        item = next((i for i in job["items"] if i["id"] == o.get("told")), item)  # 로봇이 놓은 것을 아는 물건
        o.update(item=item and item["id"], name=item["name"] if item else f"모르는 {o['class_name']}", state="", spot=None)
    px = eye.px_per_mm()
    skipped = skip_list(root)
    put = put_list(root)
    spots = []
    for s in job["spots"]:
        at = eye.spot_pixel(s, floor)
        row = {**s, "item": owner[s["id"]]["id"] if s["id"] in owner else None, "u": None, "v": None, "r": round(TAPE_MM * px), "full": True, "holds": None}
        spots.append(row)
        if at is None:
            continue
        row.update(u=round(at[0], 1), v=round(at[1], 1), z_mm=round(at[2], 1))
        here = [o for o in rows if math.dist((o["x_mm"], o["y_mm"]), eye.seen(s["x_mm"], s["y_mm"])) < AT_SPOT_MM]
        if s["id"] in put and here:  # 이 사진으로 옮기기를 시작한 뒤 로봇이 놓은 물건. 사진에는 옮겨 그린 것이라 끝이 잘려 못 알아보거나 다른 물건으로 볼 수 있다. 새로 찍기 전까지는 로봇이 놓은 물건이라고 본다
            o, item = min(here, key=lambda o: math.dist((o["x_mm"], o["y_mm"]), eye.seen(s["x_mm"], s["y_mm"]))), items.get(put[s["id"]])
            if item and o["item"] != item["id"]:
                o.update(item=item["id"], name=item["name"], size=item.get("size") or o["size"])
        for o in here:  # 제자리에 있는 물체만 「놓음」이다. 다른 물체는 자리를 막고 있을 뿐이라 아래에서 따로 판단한다
            if row["item"] and o["item"] == row["item"]:
                row["holds"], o["spot"], o["state"] = o["n"], s["id"], "placed"
        disk = np.zeros(depth.shape, np.uint8)
        cv2.circle(disk, (round(at[0]), round(at[1])), round(TAPE_MM * px), 1, -1)
        with np.errstate(invalid="ignore"):
            raised = (floor - depth) > RAISED_MM  # 모델이 모르는 물건이 놓여 있어도 알아챈다
        row["full"] = bool(here) or float(raised[disk > 0].mean()) > 0.1

    def in_next(x: dict, s: dict) -> bool:
        """x가 옆 칸 안에 바르게 놓인 테이프 크기 물건인가. 칸 사이 거리는 저장할 때 턱이 닿지 않는지 검사했으므로 옆 칸 물건은 막는 것으로 보지 않는다."""
        return x.get("size", [0, 0])[1] <= 2 * TAPE_R_MM + 5 and any(t["id"] != s["id"] and math.dist((x["x_mm"], x["y_mm"]), eye.seen(t["x_mm"], t["y_mm"])) < IN_SPOT_MM for t in job["spots"])

    order = sorted((o for o in rows if not o["state"]), key=ORDERS.get(how, ORDERS["score"]))
    filled, empty = [s for s in spots if s["holds"] is not None], [s for s in spots if not s["full"] and s["item"]]
    plan = PlaceOrder(root, {s["id"]: spot_radius(items.get(s["item"])) for s in spots}, {s["id"]: (items.get(s["item"]) or {}).get("class") != 3 for s in spots})
    rank = {s["id"]: n for n, s in enumerate(sorted(empty, key=lambda s: -plan.worst(s, filled, empty)))}  # 옆 물건에 가장 안 닿는 순서. 여유가 같으면 설정에 적힌 칸 순서
    given: set[str] = set()
    for o in order:
        item = items.get(o["item"])
        if item is None:
            o["state"] = "edge" if not o["inside"] else "unknown" if o.get("round", True) else "shape"  # 잘려서 알아볼 수 없는 것을 「처음 보는 물건」이라고 하지 않는다
        elif want and not item["spots"]:
            o["state"] = "extra"
        elif not item["on"]:
            o["state"] = "off"
        elif o.get("flat"):  # 높이를 모르면 얼마나 내려가야 할지 알 수 없다
            o["state"] = "tall"
        elif (o["class"] not in MODEL_CLASSES or item.get("learn")) and not (GRIP_MM[0] <= o["size"][0] and o["size"][1] <= GRIP_MM[1]):
            o["state"] = "size"
        elif any(math.hypot(o["u"] - b["u"], o["v"] - b["v"]) < 30 for b in skipped):  # 이 사진에서 손가락이나 팔이 닿아 못 집은 물건. 다른 물건부터 옮긴다
            o["state"] = "blocked"
        elif not o["inside"]:
            o["state"] = "edge"
        elif gap_at(root, *(a + b for a, b in zip((o["x_mm"], o["y_mm"]), shift(eye.offset, o["x_mm"], o["y_mm"])))) < CLOSE_MM:
            o["state"] = "close"
        elif not item["spots"] and any(math.dist((o["x_mm"], o["y_mm"]), eye.seen(s["x_mm"], s["y_mm"])) < AT_SPOT_MM for s in job["spots"]):  # 주문으로 담아 둔 물건. 주문이 끝나 칸 배정이 지워졌어도 담긴 것이다
            o["state"] = "placed"
        elif not item["spots"]:  # 칸이 찬 것이 아니라 이 물건의 칸을 정하지 않았다
            o["state"] = "nospot"
        else:
            mine = [s for sid in item["spots"] for s in spots if s["id"] == sid]
            o["state"] = "extra" if want and mine and all(s["id"] in given or s["holds"] is not None for s in mine) else "full"  # 주문한 만큼 이미 담았거나 담을 것이 정해졌으면 남는 물건이다. 칸이 막힌 것과 다르다
            for s in sorted(mine, key=lambda s: rank.get(s["id"], 99)):
                near = [x for x in rows if x is not o and x["state"] != "placed" and not in_next(x, s) and math.dist((x["x_mm"], x["y_mm"]), eye.seen(s["x_mm"], s["y_mm"])) < CLEAR_MM]
                if near and "block" not in o:
                    o["block"] = [s["name"], near[0]["name"]]  # 칸 옆에 있어 못 놓게 하는 물건. 화면이 이유로 보여 준다
                tight = s["id"] in rank and plan.best(s, filled)[0] < 0  # 어느 쪽으로 돌려도 손가락이 옆 칸 물건에 닿는다
                if not s["full"] and not near and tight and "block" not in o:
                    o["block"] = [s["name"], "옆 칸에 놓인 물건"]
                if not s["full"] and s["id"] not in given and not near and not tight:
                    o["state"], o["spot"] = "todo", s["id"]
                    given.add(s["id"])
                    break
    sits = lambda o: any(math.dist((o["x_mm"], o["y_mm"]), eye.seen(s["x_mm"], s["y_mm"])) < CLEAR_MM for s in job["spots"])  # noqa: E731
    alone = lambda o: min((math.dist((o["x_mm"], o["y_mm"]), (x["x_mm"], x["y_mm"])) for x in rows if x is not o), default=999.0)  # noqa: E731  막힌 물건이 있으면 가장 떨어져 있는 것부터 해 본다
    ready = sorted((o for o in order if o["state"] == "todo"), key=lambda o: (not sits(o), -alone(o) if skipped else 0, rank.get(o["spot"], 99)))  # 남의 자리를 막고 있는 물건부터 옮기면 뒤 물건이 들어갈 자리가 생긴다
    again = read_again(root)
    if again:  # 앞에서 담지 못한 물건을 먼저 다시 한다. 다른 물건으로 넘어가지 않는다
        ready = [o for o in ready if o["item"] == again]
    chosen, away = (ready[0], None) if ready else (None, None) if again else step_aside(order, spots, items, floor, depth, eye, root)
    dest = away or next(({k: s[k] for k in ("id", "name", "x_mm", "y_mm", "z_mm")} for s in spots if chosen and s["id"] == chosen["spot"]), None)
    pick = read_pick(root)
    if pick:  # 「그리퍼 맞추기」에서 사람이 고른 물건. 주문이나 놓을 칸과 상관없이 그 물건 앞으로 간다
        chosen = min((o for o in rows if can_hold(o)), key=lambda o: math.hypot(o["u"] - pick[0], o["v"] - pick[1]), default=None)
        chosen = chosen if chosen and math.hypot(chosen["u"] - pick[0], chosen["v"] - pick[1]) < 30 else None
        at = next((s for s in spots if chosen and s["id"] == chosen["spot"] and s["u"] is not None), None) or next((s for s in spots if s["u"] is not None), None)
        away, dest = None, chosen and at and {k: at[k] for k in ("id", "name", "x_mm", "y_mm", "z_mm")}
    if dest and not pick and not away and chosen["spot"] in rank:
        dest["turns_deg"] = plan.turns(next(s for s in spots if s["id"] == chosen["spot"]), filled)
    view = {"size": [depth.shape[1], depth.shape[0]], "objects": rows, "spots": spots, "chosen": chosen and chosen["n"], "states": STATES}
    return view, dest


def can_hold(o: dict) -> bool:
    """「그리퍼 맞추기」에서 그 앞까지 내려갈 수 있는 물건인가."""
    return bool(o["item"]) and (bool(o["inside"]) or circle_seen(o)) and not o.get("flat") and o["state"] not in ("size", "close", "shape", "tall")


HOLD_CUT_MAX = 0.4  # 앞에 서 보기만 할 때는 원으로 맞춘 물건이 지름의 이만큼까지 사진 밖으로 나가도 된다


def circle_seen(o: dict, size: tuple[int, int] = (1280, 1024)) -> bool:
    """칸에 놓여 사진 끝에서 잘렸지만 원으로 맞춰 가운데를 아는 물건인가. 외곽선이 사진 밖까지 이어진 온전한 원이면 맞춘 것이고, 사진 끝에서 끊겼으면 가운데를 모르는 것이다."""
    xs, ys = zip(*o["outline"])
    w, h = max(xs) - min(xs), max(ys) - min(ys)
    out = max(-min(xs), -min(ys), max(xs) - size[0], max(ys) - size[1])
    return 0 < out <= HOLD_CUT_MAX * max(w, h) and abs(w - h) < 0.05 * max(w, h)


def read_pick(root: Path) -> list[float] | None:
    """「그리퍼 맞추기」에서 고른 물건의 사진 위치 [u, v]. 새로 찍거나 다 내려가면 비운다."""
    try:
        return json.loads((root / "vision" / "captures" / "pick.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def read_again(root: Path) -> str | None:
    """이 사진에서 먼저 다시 옮겨야 하는 물건 id. 앱이 놓은 뒤 확인에서 적고, 새로 찍으면 비운다."""
    try:
        return json.loads((root / "vision" / "captures" / "again.json").read_text(encoding="utf-8"))["item"]
    except (OSError, ValueError, KeyError):
        return None


def put_list(root: Path) -> dict[str, str]:
    """지금 사진으로 옮기기를 시작한 뒤 로봇이 놓은 것 {자리 id: 물건 id}. 새로 찍으면 비운다."""
    try:
        return json.loads((root / "vision" / "captures" / "put.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def skip_list(root: Path) -> list[dict]:
    """지금 사진에서 못 집는다고 확인한 물건 자리 [{"u", "v"}]. 새로 찍으면 비운다."""
    try:
        return json.loads((root / "vision" / "captures" / "skip_uv.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []


def step_aside(order: list[dict], spots: list[dict], items: dict, floor: np.ndarray, depth: np.ndarray, eye: Eye, root: Path) -> tuple[dict | None, dict | None]:
    """서로 자리를 막아 옮길 것이 없을 때, 막고 있는 물건 하나를 빈 곳에 잠깐 비켜 놓는다. (옮길 물건, 놓을 곳). 비켜 놓을 수 없으면 (None, None)."""
    at = lambda s: eye.seen(s["x_mm"], s["y_mm"])  # noqa: E731
    waiting = {s for o in order if o["state"] == "full" for s in items[o["item"]]["spots"]}
    for s in (s for s in spots if s["id"] in waiting):
        for o in order:
            if o["state"] not in ("full", "nospot", "extra") or not o["inside"] or math.dist((o["x_mm"], o["y_mm"]), at(s)) >= CLEAR_MM or s["id"] in items[o["item"]]["spots"]:
                continue
            for p in sorted(open_points(eye, floor, root), key=lambda p: math.dist(p["seen"], (o["x_mm"], o["y_mm"]))):
                if any(math.dist(p["seen"], (x["x_mm"], x["y_mm"])) < CLEAR_MM + 10 for x in order) or any(math.dist(p["seen"], at(x)) < CLEAR_MM + 10 for x in spots):
                    continue
                disk = np.zeros(depth.shape, np.uint8)
                cv2.circle(disk, (p["u"], p["v"]), round(TAPE_MM * eye.px_per_mm()), 1, -1)
                with np.errstate(invalid="ignore"):
                    if ((floor - depth)[disk > 0] > RAISED_MM).mean() > 0.05:
                        continue
                x, y = eye.unseen(*p["seen"])
                o["state"], o["spot"] = "aside", "aside"
                return o, {"id": "aside", "name": "빈 곳", "x_mm": round(x, 1), "y_mm": round(y, 1), "z_mm": p["z_mm"]}
    return None, None


HERE_MM = 20.0  # 집기 전 자리와 이만큼 안이면 그대로 있는 것으로 본다


def why_missing(view: dict, spot: dict, run: dict, eye: Eye) -> str:
    """놓은 뒤 사진에서 run의 물건이 spot에 없는 이유. 사진으로 알 수 있는 것만 쓰고, 구분할 수 없으면 확인할 것을 적는다. 「짧은 이름: 설명」 모양이다."""
    name, aim = run["item"], eye.seen(spot["x_mm"], spot["y_mm"])
    far = lambda o, at: math.dist((o["x_mm"], o["y_mm"]), at)  # noqa: E731
    here = min((o for o in view["objects"] if far(o, aim) < AT_SPOT_MM), key=lambda o: far(o, aim), default=None)
    if here is not None and here["state"] == "unknown":
        return f"알아보지 못함: 칸에 물건이 있지만 「{name}」인지 알아보지 못했습니다. 색이나 크기가 등록한 것과 다르게 찍혔습니다"
    if here is not None and here["name"] != name:
        return f"다른 물건으로 보임: 칸에 있는 물건을 「{here['name']}」로 알아봤습니다"
    before = run.get("others") or []  # 옮기기 전부터 따로 있던 같은 물건은 뺀다
    same = [o for o in view["objects"] if o["name"] == name and o["state"] != "placed" and all(far(o, at) > HERE_MM for at in before)]
    if same:
        o = min(same, key=lambda o: far(o, aim))
        if run.get("from") and far(o, run["from"]) < HERE_MM:
            return "집지 못함: 물건이 집기 전 자리에 그대로 있습니다. 집는 높이나 파지위치를 확인하세요"
        if far(o, aim) < 60:
            return f"벗어나서 놓임: 칸에서 {far(o, aim):.0f} mm 떨어져 있습니다. 놓을 때 밀렸거나 굴렀습니다"
        return f"칸 밖에 있음: 칸에서 {far(o, aim):.0f} mm 떨어진 곳에 있습니다. 옮기다 떨어졌거나 놓은 뒤 굴러간 것으로 보입니다"
    if spot.get("full"):
        return f"윤곽을 못 찾음: 칸에 무언가 있지만 「{name}」의 윤곽을 찾지 못했습니다. 일부만 보이거나 어두워서 그럴 수 있습니다"
    return "사진에 안 보임: 칸이 비어 있고 다른 곳에도 보이지 않습니다. 그리퍼에 남아 있는지, 사진 밖으로 떨어졌는지 확인하세요"


def view_path(root: Path, real: bool) -> Path:
    return root / "vision" / "captures" / ("" if real else "sample") / "job_view.json"


def spot_from_pixel(u: float, v: float, floor: np.ndarray, root: Path = ROOT) -> dict:
    """사진에서 누른 곳을 자리 좌표로. 사진 안에 물체가 다 보일 만큼 들어와야 한다."""
    eye = Eye(root)
    r = TAPE_MM * eye.px_per_mm()
    h, w = floor.shape[:2]
    if not (r <= u <= w - r and r <= v <= h - r):
        raise ValueError("사진 끝에 너무 가깝습니다. 놓은 물체가 사진에 다 보이는 곳을 누르세요.")
    p = eye.on_table(floor, u, v)
    if p is None:
        raise ValueError("이곳은 작업대 높이를 재지 못했습니다. 조금 옆을 누르세요.")
    x, y = eye.unseen(float(p[0]), float(p[1]))
    return {"x_mm": round(x, 1), "y_mm": round(y, 1)}


def gap_at(root: Path, x: float, y: float) -> float:
    """미리 계산한 지도(clear_map.json)에서 로봇 좌표 (x, y)로 내려갈 때 로봇 몸과의 거리. 지도가 없으면 무한대(경로를 만들 때 다시 검사한다)."""
    try:
        m = json.loads((root / "app" / "captures" / "clear_map.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return math.inf
    return min(m["cells"], key=lambda c: math.dist(c[:2], (x, y)))[2]


# ---------- 위치 보정 ----------


def shift(offset: dict, x: float, y: float) -> tuple[float, float]:
    """offset.json이 사진 좌표 (x, y)에 더하는 값. motion/move_path.py의 apply_offset과 같은 식."""
    t, s = (y - offset["y0_mm"], x - offset.get("x0_mm", x)) if "y0_mm" in offset else (0.0, 0.0)
    return tuple(offset.get(f"{k}_mm", 0.0) + offset.get(f"{k}_per_y", 0.0) * t + offset.get(f"{k}_per_x", 0.0) * s for k in ("dx", "dy"))


def calib_points(floor: np.ndarray, root: Path = ROOT, count: int = 9, edge: float = CALIB_EDGE_MM) -> list[dict]:
    """테이프를 놓아 볼 자리(사진에서 보일 곳). 사진 끝에서 CALIB_EDGE_MM 안쪽이고 로봇 몸에서 CALIB_GAP_MM 넘게 떨어진 곳에서 고르게 고른다."""
    near = open_points(Eye(root), floor, root, edge)
    if not near:
        return []
    mid = np.mean([p["seen"] for p in near], axis=0)
    chosen = [min(near, key=lambda p: math.dist(p["seen"], mid))]
    while len(chosen) < min(count, len(near)):  # 이미 고른 자리에서 가장 먼 곳을 차례로 더한다
        chosen.append(max(near, key=lambda p: min(math.dist(p["seen"], c["seen"]) for c in chosen)))
    return chosen


def open_points(eye: Eye, floor: np.ndarray, root: Path, edge: float = CALIB_EDGE_MM) -> list[dict]:
    """사진 안쪽이고 로봇 몸과 부딪히지 않아 물건을 놓을 수 있는 점들."""
    near = []
    h, w = floor.shape[:2]
    m = edge * eye.px_per_mm()
    for v in np.arange(m, h - m + 1, 35):
        for u in np.arange(m, w - m + 1, 35):
            p = eye.on_table(floor, u, v)
            if p is not None and gap_at(root, *eye.unseen(float(p[0]), float(p[1]))) >= CALIB_GAP_MM:
                near.append({"seen": [round(float(p[0]), 1), round(float(p[1]), 1)], "z_mm": round(float(p[2]), 1), "u": round(float(u)), "v": round(float(v))})
    return near


def order_points(points: list[dict], start: tuple[float, float], apart: float = CALIB_STEP_MM) -> list[dict]:
    """start에 있는 테이프를 차례로 옮길 순서. 이어지는 두 자리가 apart보다 가까우면 「같은 자리」로 거절되므로 모두 그보다 멀게 한다.

    모두 멀게 할 수 없으면 가장 많이 들를 수 있는 순서를 돌려준다."""
    best: list[dict] = []

    def visit(at, left: list[dict], done: list[dict]) -> bool:
        nonlocal best
        if len(done) > len(best):
            best = done
        if not left:
            return True
        near = sorted((p for p in left if math.dist(p["seen"], at) > apart), key=lambda p: math.dist(p["seen"], at))
        return any(visit(p["seen"], [q for q in left if q is not p], [*done, p]) for p in near)

    visit(start, points, [])
    return best


def calib_target(point: dict, pairs: list[dict], offset: dict) -> dict:
    """사진의 point 자리에 보이게 하려면 로봇이 갈 곳. 지금까지 잰 짝이 있으면 그것으로 어림해, 틀린 보정 때문에 사진 밖에 놓는 일을 막는다."""
    x, y = point["seen"]
    if len(pairs) >= 5:
        dx, dy = shift(fit_offset(pairs), x, y)
    elif pairs:
        near = min(pairs, key=lambda p: math.dist(p["seen"], (x, y)))
        dx, dy = near["robot"][0] - near["seen"][0], near["robot"][1] - near["seen"][1]
    else:
        dx, dy = shift(offset, x, y)
    return {"x_mm": round(x + dx, 1), "y_mm": round(y + dy, 1), "z_mm": point["z_mm"]}


def fit_offset(pairs: list[dict]) -> dict:
    """(사진 좌표, 로봇 좌표) 짝들로 보정식을 만든다. error는 한 점씩 빼고 만든 식으로 그 점을 맞혀 본 오차라, 처음 보는 자리에서 날 오차에 가깝다."""
    seen, true = np.array([p["seen"] for p in pairs], dtype=float), np.array([p["robot"] for p in pairs], dtype=float)
    mid = seen.mean(axis=0)
    a, d = np.column_stack([np.ones(len(seen)), seen - mid]), true - seen
    solve = lambda keep: np.linalg.lstsq(a[keep], d[keep], rcond=None)[0]  # noqa: E731
    every = np.arange(len(seen))
    c = solve(every)
    errors = [float(np.linalg.norm(a[i] @ solve(every != i) - d[i])) for i in every]
    (x0, y0), k = mid, c
    return {
        "dx_mm": round(k[0, 0], 2), "dy_mm": round(k[0, 1], 2), "x0_mm": round(x0, 1), "y0_mm": round(y0, 1),
        "dx_per_x": round(k[1, 0], 4), "dy_per_x": round(k[1, 1], 4), "dx_per_y": round(k[2, 0], 4), "dy_per_y": round(k[2, 1], 4),
        "n": len(pairs), "by_placing": True, "center": "top", "practice": False, "error_mm": [round(e, 1) for e in errors],
    }


# ---------- 물건 등록 ----------


def photo(color: np.ndarray, outline: list) -> str:
    """등록 화면과 「주문하기」 화면에 쓸 물건 사진(JPEG data URI). 물건만 남기고 배경은 희게, 어두운 사진은 밝게 한다."""
    points = np.array(outline, np.int32)
    x, y, w, h = cv2.boundingRect(points)
    side = round(max(w, h) * 1.08)
    mask = np.zeros(color.shape[:2], np.uint8)
    cv2.fillPoly(mask, [points], 255)
    gain = min(4.0, 190.0 / max(1.0, float(np.percentile(color[mask > 0].max(axis=1), 90))))
    cut = np.full((side, side, 3), 255, np.uint8)
    soft = cv2.GaussianBlur(mask, (0, 0), 1.5)[y:y + h, x:x + w, None] / 255.0
    top, left = (side - h) // 2, (side - w) // 2
    cut[top:top + h, left:left + w] = (np.clip(color[y:y + h, x:x + w] * gain, 0, 255) * soft + 255 * (1 - soft)).astype(np.uint8)
    ok, data = cv2.imencode(".jpg", cv2.resize(cut, (240, 240), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 82])
    return "data:image/jpeg;base64," + base64.b64encode(data.tobytes()).decode() if ok else ""


def lessons(root: Path = ROOT) -> dict[str, list[dict]]:
    """물건 id마다 모아 둔 학습 사진(윤곽 json)."""
    found: dict[str, list[dict]] = {}
    for path in sorted((root / "app" / "lessons").glob("*.json")):
        try:
            one = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if one.get("item") and (path.parent / str(one.get("image"))).exists():
            found.setdefault(one["item"], []).append(one)
    return found


def keep_lesson(color: np.ndarray, o: dict, item: dict, root: Path = ROOT) -> bool:
    """AI 모델을 추가 학습시킬 때 쓰도록 사진과 물건 외곽선을 남긴다. 사람이 외곽선을 그리지 않아도 된다. 앞에 모은 것과 자리도 각도도 비슷하면 남기지 않는다."""
    old = lessons(root).get(item["id"], [])
    turn = lambda x: abs((x - o.get("angle", 0.0) + 90) % 180 - 90)  # noqa: E731
    if len(old) >= LESSON_MAX or any(math.dist(x["at"], (o["u"], o["v"])) < LESSON_FAR[0] and turn(x["angle"]) < LESSON_FAR[1] for x in old):
        return False
    folder = root / "app" / "lessons"
    folder.mkdir(exist_ok=True)
    stem = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{o['n']}"
    cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tofile(str(folder / f"{stem}.jpg"))
    (folder / f"{stem}.json").write_text(json.dumps({"image": f"{stem}.jpg", "item": item["id"], "name": item["name"], "at": [o["u"], o["v"]], "angle": o.get("angle", 0.0), "outline": o["outline"]}, ensure_ascii=False), encoding="utf-8")
    return True


def keep_photo(color: np.ndarray, depth: np.ndarray, view: dict, root: Path = ROOT) -> None:
    """찍은 사진과 앱의 판단을 app/photos/날짜에 남긴다. 다음 촬영이 덮어써도 왜 그렇게 판단했는지 다시 볼 수 있다."""
    now = datetime.now()
    folder = root / "app" / "photos" / f"{now:%Y%m%d}"
    folder.mkdir(parents=True, exist_ok=True)
    stem, odd = f"{now:%H%M%S}", not view["objects"] or any(o["state"] in ("unknown", "size", "tall") for o in view["objects"])
    cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tofile(str(folder / f"{stem}.jpg"))
    if odd:  # 모르는 물건이 있으면 높이도 남긴다(0.1 mm 단위, 0은 못 잰 곳)
        cv2.imencode(".png", (np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0).clip(0, 6500) * 10).astype(np.uint16))[1].tofile(str(folder / f"{stem}_depth.png"))
    rows = [{k: o.get(k) for k in ("name", "class_name", "score", "state", "size", "flat", "sample", "outline")} for o in view["objects"]]
    (folder / f"{stem}.json").write_text(json.dumps({"size": view["size"], "objects": rows, "odd": odd}, ensure_ascii=False), encoding="utf-8")


# ---------- 연습 장면 ----------


def move_in_scene(folder: Path, region: np.ndarray, spot: dict, root: Path = ROOT) -> None:
    """연습 장면에서 물체(region)를 자리로 옮겨 그린다. 떠난 자리는 가까운 빈 작업대로 덮는다."""
    color, depth = cv2.imread(str(folder / "scene_color.png")), cv2.imread(str(folder / "scene_depth.tiff"), cv2.IMREAD_UNCHANGED)
    floor = cv2.imread(str(folder / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED)
    with np.errstate(invalid="ignore"):
        lump = (((floor - depth) > 3) | (~np.isfinite(depth) & np.isfinite(floor))).astype(np.uint8)
    _, marks = cv2.connectedComponents(cv2.morphologyEx(lump, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)))
    ids = [i for i in np.unique(marks[region > 0]) if i]  # 모델 마스크가 가장자리를 놓쳐도 물체를 통째로 옮긴다
    whole = (np.isin(marks, ids) | (region > 0)).astype(np.uint8)
    outline, _ = cv2.findContours(whole, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    whole = cv2.drawContours(np.zeros_like(whole), [max(outline, key=cv2.contourArea)], -1, 1, cv2.FILLED)
    mask = cv2.dilate(whole, np.ones((13, 13), np.uint8))
    x, y, w, h = cv2.boundingRect(cv2.dilate(mask, np.ones((25, 25), np.uint8)))
    x2, y2 = x + w, y + h
    part, height, soft = color[y:y2, x:x2].copy(), (floor - depth)[y:y2, x:x2].copy(), cv2.GaussianBlur(mask[y:y2, x:x2].astype(np.float32), (0, 0), 3)[..., None]
    wide = cv2.dilate(mask, np.ones((31, 31), np.uint8))
    busy = cv2.dilate(lump, np.ones((25, 25), np.uint8))
    best = None
    for dy in range(-600, 601, 40):  # 덮을 빈 작업대를 가까운 곳부터 찾는다
        for dx in range(-600, 601, 40):
            if x + dx < 0 or y + dy < 0 or x2 + dx > color.shape[1] or y2 + dy > color.shape[0]:
                continue
            if busy[y + dy:y2 + dy, x + dx:x2 + dx][wide[y:y2, x:x2] > 0].any():
                continue
            if best is None or math.hypot(dx, dy) < math.hypot(*best):
                best = (dx, dy)
    cover = cv2.GaussianBlur(wide[y:y2, x:x2].astype(np.float32), (0, 0), 4)[..., None]
    fill = color[y + best[1]:y2 + best[1], x + best[0]:x2 + best[0]] if best else np.full_like(part, np.median(color[wide == 0], axis=0).astype(np.uint8))
    color[y:y2, x:x2] = (fill * cover + part * (1 - cover)).astype(np.uint8)
    depth[wide > 0] = floor[wide > 0]
    eye, tall = Eye(root), float(np.nanpercentile(height[mask[y:y2, x:x2] > 0], 85))
    at = eye.to_pixel(*eye.seen(spot["x_mm"], spot["y_mm"]), eye.spot_pixel(spot, floor)[2] + tall)  # 카메라가 비스듬해 윗면은 바닥과 다른 곳에 보인다
    m = cv2.moments(mask, binaryImage=True)
    nx, ny = round(at[0] - (m["m10"] / m["m00"] - x)), round(at[1] - (m["m01"] / m["m00"] - y))
    a, b = max(0, -nx), max(0, -ny)
    c, d = min(w, color.shape[1] - nx), min(h, color.shape[0] - ny)
    to = (slice(ny + b, ny + d), slice(nx + a, nx + c))
    s = soft[b:d, a:c]
    color[to] = (part[b:d, a:c] * s + color[to] * (1 - s)).astype(np.uint8)
    put = mask[y:y2, x:x2][b:d, a:c] > 0
    depth[to] = np.where(put, floor[to] - height[b:d, a:c], depth[to])
    cv2.imwrite(str(folder / "scene_color.png"), color)
    cv2.imwrite(str(folder / "scene_depth.tiff"), depth)
