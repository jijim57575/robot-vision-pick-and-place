"""기록, 로그, 설정, 사진 파일을 앱 화면에서 바로 열어 본다. 읽기만 한다(고치거나 지우지 않는다).

GROUPS에 적은 자리의 파일만 보여 준다. 주소를 바꿔 다른 파일을 읽지 못하게, 열 때마다 이 목록에 있는지 다시 본다.
"""

import csv
import io
import json
from datetime import datetime
from pathlib import Path

ROWS_MAX, TEXT_MAX, SHOTS_MAX = 20_000, 200_000, 150  # 화면에 보내는 줄, 글자, 사진 수. 찾기는 이 줄 모두에서 한다. 전체는 「내려받기」로 본다
KINDS = {".csv": "table", ".jsonl": "table", ".json": "json", ".log": "text", ".md": "text", ".jpg": "image", ".png": "image"}
GROUPS = (  # (묶음 이름, ((파일 자리, 화면에 보일 이름), ...)). 자리는 저장소 폴더 기준
    ("작업 기록", (
        ("src/app/orders/orders.csv", "주문"), ("src/app/orders/trials.csv", "반복 시험 결과"), ("src/app/demo_log.csv", "옮긴 물건마다 결과"),
        ("src/app/app_log.csv", "집은 위치와 놓은 위치"), ("src/app/orders/deleted.csv", "지운 주문"),
    )),
    ("장비 로그", (
        ("src/app/timing_log.csv", "단계별 시간, 건너뛴 까닭"), ("src/app/status_log.jsonl", "그리퍼 신호"),
        ("src/app/vision_worker.log", "카메라와 AI 모델"), ("src/app/learn.log", "AI 학습"),
    )),
    ("오류", (("src/app/errors/*/*.jpg", ""), ("src/app/errors/*/*.json", ""))),
    ("찍은 사진", (
        ("src/vision/captures/target.png", "마지막으로 알아본 결과"), ("src/gripper/captures/grasp_check.png", "마지막 손가락 자리"),
        ("src/vision/captures/table.png", "빈 작업대"), ("src/app/photos/*/*.jpg", ""),
    )),
    ("설정값", (
        ("src/app/job.json", "물건과 칸"), ("src/app/pick_settings.json", "속도와 높이"), ("src/settings.json", "그리퍼와 검사 기준"),
        ("src/calibration/robot.json", "로봇 범위와 촬영 자세"), ("src/calibration/offset.json", "위치 보정"),
        ("src/calibration/T_base_cam.json", "카메라 위치"), ("src/calibration/obstacles.json", "벽과 상자"),
    )),
    ("설명서", (("CHANGES.md", "바꾼 기록"), ("docs/errors.md", "오류와 고친 방법"), ("docs/limits.md", "한계와 개선"), ("docs/today.md", "켜는 순서"), ("docs/when_things_change.md", "장비가 바뀌면"), ("docs/next_ideas.md", "다음에 해 볼 것"), ("presentation/cases.md", "비슷한 사례"), ("docs/understand.md", "코드 이해하기"))),
)


def _found(repo: Path) -> dict[str, list[tuple[Path, str]]]:
    out = {}
    for group, places in GROUPS:
        rows = []
        for place, label in places:
            if "*" not in place:
                rows += [(repo / place, label)] if (repo / place).is_file() else []
                continue
            shots = sorted(repo.glob(place), key=lambda p: p.as_posix(), reverse=True)[:SHOTS_MAX]
            rows += [(p, f"{p.parent.name[4:6]}/{p.parent.name[6:]} {p.stem[:2]}:{p.stem[2:4]}:{p.stem[4:6]}{p.stem[6:].replace('_', ' #')}") for p in shots]
        if any(not label or "*" in place for place, label in places):  # 사진과 그 설명을 시각 순서로 붙여 둔다
            fixed = [r for r in rows if "/" not in r[1]]
            rows = fixed + sorted((r for r in rows if "/" in r[1]), key=lambda r: (r[0].parent.name, r[0].stem, r[0].suffix), reverse=True)
        out[group] = rows
    return out


def listing(repo: Path) -> list[dict]:
    def row(p: Path, label: str) -> dict:
        s = p.stat()
        return {"path": p.relative_to(repo).as_posix(), "label": label, "kind": KINDS[p.suffix], "size": s.st_size, "time": datetime.fromtimestamp(s.st_mtime).strftime("%m/%d %H:%M")}
    return [{"name": g, "files": [row(p, label) for p, label in rows]} for g, rows in _found(repo).items() if rows]


def find(repo: Path, path: str) -> Path | None:
    """목록에 있는 파일만 돌려준다. 다른 자리(../ 등)는 None."""
    return next((p for rows in _found(repo).values() for p, _ in rows if p.relative_to(repo).as_posix() == path), None)


def _text(path: Path) -> str:
    data = path.read_bytes()
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError:  # 엑셀에서 고쳐 저장하면 cp949가 된다
        return data.decode("cp949", errors="replace")


def read(path: Path) -> dict:
    """표는 새 줄이 위로 오게, 긴 글은 끝부분을 준다."""
    kind, text = KINDS[path.suffix], _text(path)
    if path.suffix == ".csv":
        rows = [r for r in csv.reader(io.StringIO(text)) if r]
        head, body = (rows[0], rows[1:]) if rows else ([], [])
    elif path.suffix == ".jsonl":
        items = []
        for line in text.splitlines():
            try:
                items.append(json.loads(line))
            except ValueError:  # 쓰다가 앱이 꺼진 줄
                continue
        head = list(dict.fromkeys(k for i in items for k in i))
        body = [[i[k] if isinstance(i.get(k), str) else json.dumps(i[k], ensure_ascii=False) if k in i else "" for k in head] for i in items]
    else:
        if path.suffix == ".json":
            try:
                text = json.dumps(json.loads(text), ensure_ascii=False, indent=2)
            except ValueError:
                pass
        cut = text[:TEXT_MAX] if path.suffix in (".json", ".md") else text[-TEXT_MAX:]
        return {"kind": kind, "text": cut, "all": len(cut) == len(text)}
    return {"kind": kind, "head": head, "rows": body[::-1][:ROWS_MAX], "total": len(body)}
