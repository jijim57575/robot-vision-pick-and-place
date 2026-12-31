"""반복 시험: 담은 물건을 되돌려 놓을 자리를 정하고, 한 번 할 때마다 결과를 orders/trials.csv에 적는다.

- 되돌리기는 「놓을 칸만 다른 주문」이다. order_now.json에 되돌릴 자리(spots)를 적으면 job.assign이 그 자리를 칸으로 쓴다.
  그래서 손가락 부딪힘 검사, 놓은 뒤 확인, 실패하면 멈추기가 주문할 때와 똑같이 적용된다
- 자리를 정하는 방법: first(처음 집었던 자리), saved(저장한 자리), random(매번 무작위)

실행: 단독 실행 없음. app.py가 쓴다
"""

import csv
import io
import json
import math
import random
from datetime import datetime
from pathlib import Path

import numpy as np

import job

BACK_ID = "되돌리기"
MODES = {"first": "처음 자리로", "saved": "저장한 자리로", "random": "매번 무작위"}
GAP_MM = 28.0  # 물건 가장자리끼리 이만큼 넘게 띄운다. 12/31 실제 로봇에서 회색(지름 43)과 타이어(67.5)를 가운데 거리 83 mm로 놓고 모두 집었다
SPOT_FAR_MM = 80.0  # 놓을 칸 가운데에서 이만큼은 떨어뜨린다. 더 가까우면 그 칸에 놓을 때 손가락이 닿는다(job.CLEAR_MM 75)
EDGE_MM = (12.0, 5.0)  # 사진 끝에서 물건 가장자리까지 남기는 거리. 끝에 바짝 두면 손가락이 내려갈 자리가 사진 밖이나 그림자라 확인하지 못한다. 앞의 값으로 자리가 안 나오면 뒤의 값으로 찾는다
BODY_MM = 60.0  # 무작위로 정할 때 로봇 몸과 띄우는 거리. 허용(40 mm)에 가깝게 두면 거기서 손목을 돌려 다음 물건으로 바로 떠날 때 걸린다
KNOWN_MM = 15.0  # 칸에 담긴 물건이 칸 가운데에서 이 안에 보이면 로봇이 놓은 그대로라고 본다
TRIES = (200, 1500)
COLS = ["시각", "주문번호", "방법", "물건 수", "맞게 담은 수", "결과", "담은 시간(초)", "확인까지(초)", "가장 큰 차이(mm)", "평균 차이(mm)", "속도(mm/s)", "멈춘 횟수", "멈춘 이유", "처음 자리"]
OK, LATE, STOP, HUMAN = "성공", "멈춘 뒤 완료", "멈춤", "사람이 정지"


def _folder(root: Path) -> Path:
    return root / "app" / "orders"


def _read(path: Path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


# ---------- 되돌릴 자리 ----------


def keep_first(root: Path, view: dict, want: dict) -> None:
    """주문의 첫 사진에서 물건마다 어디에 있었는지 적어 둔다. 로봇이 그 자리에 놓으려면 가야 할 좌표로 바꿔 적는다."""
    eye, places = job.Eye(root), {}
    for item in set(want.values()):
        places[item] = [[round(a, 1) for a in eye.unseen(o["x_mm"], o["y_mm"])] for o in view.get("objects", []) if o.get("item") == item]
    _folder(root).mkdir(parents=True, exist_ok=True)
    (_folder(root) / "first.json").write_text(json.dumps(places), encoding="utf-8")


def first(root: Path) -> dict:
    return _read(_folder(root) / "first.json") or {}


def saved(root: Path) -> dict:
    return _read(_folder(root) / "back.json") or {}


def save_places(root: Path, places: dict) -> None:
    _folder(root).mkdir(parents=True, exist_ok=True)
    (_folder(root) / "back.json").write_text(json.dumps(places), encoding="utf-8")


def scatter(root: Path, floor: np.ndarray, sizes: list[float], spots: list[dict], spot_sizes: list[float], fits, seed: int | None = None) -> list[tuple[float, float]] | None:
    """물건(반지름 sizes)을 겹치지 않고 사진 안에, 칸(spots)에서 떨어지게 흩어 놓을 자리. 큰 것부터 정한다. 못 찾으면 None.

    fits(x, y)는 로봇이 그 자리에 갈 수 있는지 본다. 느리므로 다른 조건을 다 지킨 자리만 물어본다."""
    eye, rng = job.Eye(root), random.Random(seed)
    h, w = floor.shape[:2]
    px, order = eye.px_per_mm(), sorted(range(len(sizes)), key=lambda i: -sizes[i])
    known: dict[tuple[float, float], bool] = {}
    for margin in (m for m, n in zip(EDGE_MM, TRIES) for _ in range(n)):
        done: dict[int, tuple[float, float]] = {}
        for i in order:
            edge = (sizes[i] + margin) * px
            if 2 * edge >= min(w, h):
                return None
            for _ in range(60):
                p = eye.on_table(floor, rng.uniform(edge, w - edge), rng.uniform(edge, h - edge))
                if p is None:
                    continue
                x, y = (round(a, 1) for a in eye.unseen(float(p[0]), float(p[1])))
                if any(math.dist((x, y), at) < sizes[i] + sizes[j] + GAP_MM for j, at in done.items()):
                    continue
                if any(math.dist((x, y), (s["x_mm"], s["y_mm"])) < max(SPOT_FAR_MM, sizes[i] + r + GAP_MM) for s, r in zip(spots, spot_sizes)):
                    continue
                if (x, y) not in known:
                    known[(x, y)] = fits(x, y)
                if known[(x, y)]:
                    done[i] = (x, y)
                    break
            else:
                break
        if len(done) == len(sizes):
            return [done[i] for i in range(len(sizes))]
    return None


def back_order(want: list[tuple[str, str]], places: list[tuple[float, float]], names: dict[str, str]) -> dict:
    """order_now.json에 적을 되돌리기 일. want는 (칸 id, 물건 id), places는 물건마다 되돌릴 좌표."""
    spots = [{"id": f"b{n}", "name": f"되돌릴 곳 {n}", "x_mm": x, "y_mm": y} for n, (x, y) in enumerate(places, 1)]
    return {"id": BACK_ID, "back": True, "fresh": False, "spots": spots, "want": {s["id"]: item for s, (_, item) in zip(spots, want)}, "lines": [{"spot": s["name"], "item": names[item]} for s, (_, item) in zip(spots, want)]}


# ---------- 결과 ----------


def off_by(root: Path, view: dict, want: dict) -> list[float]:
    """칸마다 담긴 물건이 칸 가운데에서 얼마나 벗어나 보이는지(mm). 사진으로 잰 값이다."""
    eye = job.Eye(root)
    out = []
    for s in view.get("spots", []):
        o = next((o for o in view["objects"] if o["n"] == s["holds"]), None) if s["id"] in want and s["holds"] is not None else None
        if o and not o.get("told"):  # 로봇이 놓은 자리로 채워 넣은 물건은 사진으로 잰 것이 아니다
            out.append(round(math.dist((o["x_mm"], o["y_mm"]), eye.seen(s["x_mm"], s["y_mm"])), 1))
    return out


def rows(root: Path) -> list[dict]:
    path = _folder(root) / "trials.csv"
    return list(csv.DictReader(io.StringIO(path.read_text(encoding="utf-8-sig")))) if path.exists() else []


def note(root: Path, number: str, **values) -> None:
    """주문 하나의 결과 한 줄을 새로 적거나 고친다."""
    keep = rows(root)
    row = next((r for r in keep if r["주문번호"] == number), None)
    if row is None:
        row = {c: "" for c in COLS} | {"주문번호": number}
        keep.append(row)
    row.update({"시각": f"{datetime.now():%Y-%m-%d %H:%M:%S}", **{k: str(v) for k, v in values.items()}})
    out = io.StringIO()
    w = csv.DictWriter(out, COLS, extrasaction="ignore", lineterminator="\r\n")
    w.writeheader()
    w.writerows(keep)
    _folder(root).mkdir(parents=True, exist_ok=True)
    (_folder(root) / "trials.csv").write_text("\ufeff" + out.getvalue(), encoding="utf-8", newline="")


def stopped(root: Path, number: str, reason: str, human: bool, **values) -> None:
    before = next((r for r in rows(root) if r["주문번호"] == number), {})
    times = int(before.get("멈춘 횟수") or 0)
    reasons = " / ".join(x for x in (before.get("멈춘 이유"), reason.strip()[:120]) if x)
    note(root, number, **{"결과": HUMAN if human and not times else STOP, "멈춘 횟수": times + (not human), "멈춘 이유": reasons}, **values)


def finished(root: Path, number: str, **values) -> None:
    before = next((r for r in rows(root) if r["주문번호"] == number), {})
    note(root, number, **{"결과": LATE if before.get("결과") else OK, "멈춘 횟수": before.get("멈춘 횟수") or 0}, **values)


def summary(found: list[dict]) -> dict:
    """발표에 쓸 숫자. 사람이 정지한 회는 성공률에서 뺀다. 시간과 위치 차이는 한 번도 멈추지 않은 회만 센다."""
    num = lambda r, c: float(r[c]) if r.get(c) else None  # noqa: E731
    counted = [r for r in found if r["결과"] in (OK, LATE, STOP) and not (r["결과"] == LATE and r.get("멈춘 횟수") in ("0", ""))]
    good = [r for r in found if r["결과"] == OK]
    times = [t for r in good if (t := num(r, "확인까지(초)")) is not None]
    work = [t for r in good if (t := num(r, "담은 시간(초)")) is not None]
    mean = [t for r in good if (t := num(r, "평균 차이(mm)")) is not None]
    worst = [t for r in good if (t := num(r, "가장 큰 차이(mm)")) is not None]
    avg = lambda v, n=1: round(sum(v) / len(v), n) if v else None  # noqa: E731
    return {
        "tries": len(counted), "good": len(good), "rate": round(100 * len(good) / len(counted)) if counted else None,
        "items": sum(int(r["물건 수"] or 0) for r in counted), "right": sum(int(r["맞게 담은 수"] or 0) for r in counted),
        "time": avg(times), "fast": min(times, default=None), "slow": max(times, default=None), "work": avg(work),
        "off": avg(mean), "off_max": max(worst, default=None), "human": sum(r["결과"] == HUMAN for r in found),
    }
