"""오류 모음(app/errors): 남기기, 보여 주기, 고친 점 적기, 엑셀 표로 내보내기. 로봇과 카메라를 모른다."""

import csv
import io
import json
import re
from datetime import datetime
from pathlib import Path

import cv2

import frozen
import job
from reply import Reply, read_json

ERROR_KEY = re.compile(r"\d{8}/\d{6}_\d{1,2}")


def keep(root: Path, kind: str, reason: str, scene: Path, view: dict, since: float) -> str:
    """오류 하나를 그때의 사진, 판단, 프로그램 버전과 함께 app/errors에 따로 남긴다. 사람이 보는 기록이고, 앱은 물건을 알아볼 때 읽지 않는다.

    since보다 뒤에 찍은 사진만 붙인다. 앞서 찍은 사진은 이 오류와 상관없다."""
    now = datetime.now()
    fresh = scene.exists() and scene.stat().st_mtime > since
    folder = root / "app" / "errors" / f"{now:%Y%m%d}"
    folder.mkdir(parents=True, exist_ok=True)
    stem = next(n for n in (f"{now:%H%M%S}_{k}" for k in range(100)) if not (folder / f"{n}.json").exists())
    color = cv2.imread(str(scene)) if fresh else None
    if color is not None:
        cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tofile(str(folder / f"{stem}.jpg"))
    rows = [{k: o.get(k) for k in ("name", "state", "size", "outline")} for o in view.get("objects", [])] if color is not None else []
    shot = datetime.fromtimestamp(scene.stat().st_mtime) if color is not None else None
    one = {"kind": kind, "reason": reason, "version": frozen.version(), "shot": shot and f"{shot:%m/%d %H:%M:%S}", "size": view.get("size") if rows else color is not None and [color.shape[1], color.shape[0]] or None, "objects": rows, "fixed": False, "note": ""}
    (folder / f"{stem}.json").write_text(json.dumps(one, ensure_ascii=False), encoding="utf-8")
    return f"{folder.name}/{stem}"


def recent(root: Path) -> dict:
    """오류 모음. 새 것부터 200개."""
    made = []
    for path in sorted((root / "app" / "errors").glob("*/*.json"), reverse=True)[:200]:
        one = read_json(path)
        if one:
            d, t = path.parent.name, path.stem
            made.append({"key": f"{d}/{t}", "time": f"{d[4:6]}/{d[6:]} {t[:2]}:{t[2:4]}:{t[4:6]}", "image": path.with_suffix(".jpg").exists(), **one})
    return {"ok": True, "errors": made, "states": job.STATES}


def fix(root: Path, body: dict) -> dict:
    """오류 하나에 무엇을 고쳤는지 적고, 고쳤음으로 표시한다."""
    key = str(body.get("key") or "")
    path = root / "app" / "errors" / f"{key}.json"
    one = read_json(path) if ERROR_KEY.fullmatch(key) else None
    if not one:
        raise Reply("오류 기록을 찾지 못했습니다. 화면을 새로 고치세요.")
    one.update(fixed=bool(body.get("fixed")), note=str(body.get("note") or "").strip()[:300])
    path.write_text(json.dumps(one, ensure_ascii=False), encoding="utf-8")
    return {"ok": True}


def table(root: Path) -> bytes:
    """오류와 수정점을 엑셀에서 여는 표(CSV)로."""
    out = io.StringIO()
    w = csv.writer(out)
    w.writerow(["시각", "어디서", "오류", "프로그램 버전", "고쳤나", "수정한 점"])
    safe = lambda v: "'" + v if v[:1] in ("=", "+", "-", "@") else v  # noqa: E731  엑셀이 계산식으로 읽지 않게 한다
    w.writerows([e["time"], e["kind"], safe(e["reason"]), e["version"], "예" if e["fixed"] else "아니오", safe(e["note"])] for e in recent(root)["errors"])
    return out.getvalue().encode("utf-8-sig")
