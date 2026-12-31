"""주문서: 「주문하기」 화면에서 받은 주문을 orders/orders.csv에 적고, 그 파일을 읽어 로봇이 할 일(order_now.json)을 만든다.

- 한 줄이 물건 하나다. 엑셀로 열어 고치거나 줄을 더한 뒤 저장하면 다음에 읽을 때 그대로 반영한다
- 상태: 대기 → 작업 중 → 완료. 취소한 주문은 「취소」로 남고, 화면에서 「지우기」를 누르면 목록에서 빠져 orders/deleted.csv로 옮겨진다
- 「완료」는 로봇이 다 움직인 때가 아니라, 마지막 사진에서 모든 칸에 맞는 물건이 보일 때 적는다

실행: 단독 실행 없음. app.py가 쓴다
"""

import csv
import io
import json
import threading
from datetime import datetime
from pathlib import Path

COLS = ["주문번호", "주문시각", "주문자", "칸", "품목", "상태", "완료시각", "걸린시간(초)"]
WAIT, DOING, DONE, CANCEL = "대기", "작업 중", "완료", "취소"

LOCK = threading.RLock()  # 주문을 받는 일과 완료를 적는 일이 겹쳐도 한 줄도 잃지 않게


class OrderError(ValueError):
    """화면에 그대로 보일 이유."""


def _one_at_a_time(func):
    def run(*args, **kwargs):
        with LOCK:
            return func(*args, **kwargs)
    return run


def _path(root: Path) -> Path:
    return root / "app" / "orders" / "orders.csv"


def _safe(text) -> str:
    """엑셀이 수식으로 읽는 글자로 시작하면 떼어 낸다."""
    return str(text or "").strip().lstrip("=+-@\t\r")[:24]


def parse(text: str) -> list[dict]:
    rows = list(csv.DictReader(io.StringIO(text.lstrip("\ufeff"))))
    if rows and "품목" not in rows[0]:
        raise OrderError("주문서에 「품목」 열이 없습니다. 「빈 양식」으로 받은 파일에 적어 주세요.")
    return [{c: (r.get(c) or "").strip() for c in [*COLS, "수량"]} for r in rows if (r.get("품목") or "").strip()]


def read(root: Path) -> list[dict]:
    path = _path(root)
    if not path.exists():
        return []
    raw = path.read_bytes()
    try:
        return parse(raw.decode("utf-8-sig"))
    except UnicodeDecodeError:  # 엑셀에서 「CSV(쉼표로 분리)」로 저장하면 cp949가 된다
        return parse(raw.decode("cp949", errors="replace"))


def dump(rows: list[dict]) -> str:
    out = io.StringIO()
    w = csv.DictWriter(out, COLS, extrasaction="ignore", lineterminator="\r\n")
    w.writeheader()
    w.writerows(rows)
    return out.getvalue()


def write(root: Path, rows: list[dict]) -> None:
    path = _path(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        path.write_text("\ufeff" + dump(rows), encoding="utf-8", newline="")
    except PermissionError:
        raise OrderError("주문서가 엑셀에서 열려 있어 저장하지 못했습니다. 엑셀을 닫고 다시 누르세요.") from None


def listing(root: Path) -> list[dict]:
    """주문별로 묶은 목록. 오래된 것부터."""
    orders: dict[str, dict] = {}
    for r in read(root):
        o = orders.setdefault(r["주문번호"], {"id": r["주문번호"], "time": r["주문시각"], "who": r["주문자"], "state": r["상태"] or WAIT, "done": r["완료시각"], "seconds": r["걸린시간(초)"], "lines": []})
        o["lines"].append({"spot": r["칸"], "item": r["품목"]})
    return list(orders.values())


@_one_at_a_time
def add(root: Path, who: str, names: list[str], spots: list[str], known: list[str]) -> dict:
    """주문 하나를 적는다. 품목은 앞에서부터 1번 칸, 2번 칸… 순서로 들어간다."""
    names = [str(n).strip() for n in names if str(n).strip()]
    strange = sorted({n for n in names if n not in known})
    if not names:
        raise OrderError("물건을 하나 넘게 고르세요.")
    if strange:
        raise OrderError(f"등록하지 않은 물건입니다: {', '.join(strange)}. 「설정」 화면에서 먼저 추가하세요.")
    if len(names) > len(spots):
        raise OrderError(f"한 번에 {len(spots)}개까지 주문할 수 있습니다(놓을 칸이 {len(spots)}개).")
    rows, now = read(root), datetime.now()
    day = f"{now:%m%d}-"
    last = max((int(r["주문번호"][5:]) for r in [*rows, *_deleted(root)] if r["주문번호"].startswith(day) and r["주문번호"][5:].isdigit()), default=0)
    number = f"{day}{last + 1:03d}"
    rows += [{"주문번호": number, "주문시각": f"{now:%Y-%m-%d %H:%M:%S}", "주문자": _safe(who) or "손님", "칸": s, "품목": n, "상태": WAIT, "완료시각": "", "걸린시간(초)": ""} for s, n in zip(spots, names)]
    write(root, rows)
    return next(o for o in listing(root) if o["id"] == number)


@_one_at_a_time
def take_in(root: Path, text: str, spots: list[str], known: list[str]) -> int:
    """밖에서 만든 주문서를 읽어 새 주문으로 더한다. 같은 주문번호끼리 한 주문이고, 번호가 비면 주문자끼리 묶는다. 더한 주문 수를 돌려준다."""
    groups: dict[str, dict] = {}
    for r in parse(text):
        g = groups.setdefault(r["주문번호"] or r["주문자"] or "1", {"who": r["주문자"], "names": []})
        count = int(r["수량"]) if r["수량"].isdigit() else 1
        g["names"] += [r["품목"]] * min(count, 20)
    if not groups:
        raise OrderError("주문서에 적힌 물건이 없습니다.")
    before = read(root)
    try:
        for g in groups.values():
            add(root, g["who"], g["names"], spots, known)
    except OrderError:
        write(root, before)  # 하나라도 틀리면 아무것도 더하지 않는다
        raise
    return len(groups)


@_one_at_a_time
def mark(root: Path, number: str, state: str, seconds: float | None = None) -> None:
    rows = read(root)
    if not any(r["주문번호"] == number for r in rows):
        raise OrderError(f"주문 {number}을 찾지 못했습니다.")
    for r in rows:
        if r["주문번호"] == number:
            r["상태"] = state
            r["완료시각"] = f"{datetime.now():%Y-%m-%d %H:%M:%S}" if state == DONE else ""
            r["걸린시간(초)"] = f"{seconds:.0f}" if state == DONE and seconds else ""
    write(root, rows)


def _deleted(root: Path) -> list[dict]:
    path = _path(root).with_name("deleted.csv")
    return parse(path.read_text(encoding="utf-8-sig")) if path.exists() else []


@_one_at_a_time
def remove(root: Path, numbers: list[str]) -> int:
    """주문을 목록에서 지운다. 지운 줄은 deleted.csv에 남겨 되찾을 수 있다. 작업 중인 주문은 지우지 않는다. 지운 주문 수를 돌려준다."""
    rows, gone = read(root), set(numbers)
    out = [r for r in rows if r["주문번호"] in gone]
    if any(r["상태"] == DOING for r in out):
        raise OrderError("작업 중인 주문은 지울 수 없습니다. 먼저 「취소」를 누르세요.")
    if not out:
        raise OrderError("지울 주문이 없습니다.")
    _path(root).with_name("deleted.csv").write_text("\ufeff" + dump([*_deleted(root), *out]), encoding="utf-8", newline="")
    write(root, [r for r in rows if r["주문번호"] not in gone])
    return len({r["주문번호"] for r in out})


def fixed(root: Path) -> dict:
    """고정 주문 {"on": 쓰는 중인가, "names": 칸 순서대로 물건 이름(빈 글자면 비워 둠)}. 한 번 정하면 앱을 다시 켜도 남는다."""
    try:
        data = json.loads(_path(root).with_name("fixed.json").read_text(encoding="utf-8"))
        return {"on": data["on"] is True, "names": [str(n) for n in data["names"]], "times": int(data.get("times", 1)), "back": str(data.get("back", "first"))}
    except (OSError, ValueError, KeyError, TypeError):
        return {"on": False, "names": [], "times": 1, "back": "first"}


@_one_at_a_time
def set_fixed(root: Path, on: bool, names: list[str], known: list[str], times: int = 1, back: str = "first") -> None:
    strange = sorted({n for n in names if n and n not in known})
    if strange:
        raise OrderError(f"등록하지 않은 물건입니다: {', '.join(strange)}.")
    if on and not any(names):
        raise OrderError("고정 주문에 물건을 하나 넘게 고르세요.")
    path = _path(root).with_name("fixed.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"on": on, "names": names, "times": times, "back": back}, ensure_ascii=False), encoding="utf-8")


def set_now(root: Path, order: dict | None, job: dict, fresh: bool = True) -> None:
    """로봇이 지금 할 주문을 order_now.json에 적는다. None이면 지운다. fresh면 첫 사진에서 칸이 모두 비었는지부터 본다."""
    path = root / "app" / "order_now.json"
    if order is None:
        path.unlink(missing_ok=True)
        return
    items, spots = {i["name"]: i["id"] for i in job["items"]}, {s["name"]: s["id"] for s in job["spots"]}
    lost = [x["item"] for x in order["lines"] if x["item"] not in items]
    if lost:
        raise OrderError(f"등록하지 않은 물건이 있습니다: {', '.join(lost)}")
    gone = [x["spot"] for x in order["lines"] if x["spot"] not in spots]
    if gone:
        raise OrderError(f"주문서의 칸이 지금 설정에 없습니다: {', '.join(gone)}. 물건·칸 설정을 확인하세요.")
    path.write_text(json.dumps({"id": order["id"], "fresh": fresh, "want": {spots[x["spot"]]: items[x["item"]] for x in order["lines"]}}, ensure_ascii=False), encoding="utf-8")
