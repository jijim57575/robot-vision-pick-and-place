"""시간 기록(timing_log.csv)을 물건 하나에 한 줄인 표로 묶는다. 로봇, 카메라, 화면을 모른다."""

import csv
import re
from datetime import datetime
from pathlib import Path

COLS = ["카메라 연결", "촬영", "저장", "검출", "좌표", "경로", "동작 전 점검", "로봇 연결", "이동", "그리퍼", "합계"]
PLAN_LAPS = ("오프셋 적용", "색 판정·놓을 곳·경로 계산", "집는 깊이 검사", "경로 안전 검사", "팔 도달 검사", "집기 전 검사(턱 자리)")
PARTS = ["찍고 찾기", "계산과 점검", "집기", "옮겨 놓기", "그리퍼 여닫기", "홈 복귀"]


def table(path: Path) -> dict:
    """시간 기록 파일(app/timing_log.csv)을 물건 하나 옮길 때마다 한 줄로 묶는다. 초기화한 뒤의 기록만 있다.

    cols는 표에 쓰는 세부 항목, parts는 그래프에 쓰는 여섯 구간이다. 회 번호가 없는 줄은 위치 보정이라, 경로를 새로 만들 때마다 나눈다."""
    runs: list[dict] = []
    now: dict[str, dict] = {}  # 회 번호 → 지금 채우는 줄
    lines = list(csv.DictReader(path.open(encoding="utf-8-sig"))) if path.exists() else []
    for row in lines:
        rid, label = row.get("회") or "", row.get("항목") or ""
        try:
            sec = float(row.get("초") or "0")
        except ValueError:
            continue
        r = now.get(rid)
        if r is None or (not rid and label == "경로 만들기 시작" and r["이동"]):
            r = now[rid] = {"종류": "작업" if rid else "보정", "날짜": row.get("시각", "")[:10], "시각": row.get("시각", "")[11:19], "속도": None, **{c: 0.0 for c in COLS}, "parts": dict.fromkeys(PARTS, 0.0)}
            runs.append(r)
        if label == "속도(mm/s)":
            r["속도"] = sec
            continue
        if label == "단계 촬영":  # 상주 프로그램이 없을 때(예전 방식)만 쓴다. 아래에서 처리
            r["_shot"] = r.get("_shot", 0.0) + sec
            continue
        col = next((c for start, c in (("촬영 카메라 연결", "카메라 연결"), ("촬영 촬영(", "촬영"), ("촬영 사진 저장", "저장")) if label.startswith(start)), None)
        col = col or {"단계 검출": "검출", "단계 좌표변환": "좌표", "동작 전 준비 점검": "동작 전 점검", "로봇 연결": "로봇 연결"}.get(label)
        part = "찍고 찾기" if col in ("카메라 연결", "촬영", "저장", "검출", "좌표") else "계산과 점검"
        stop = re.match(r"경유점 (\d)\(", label)
        if label in PLAN_LAPS or label == "충돌 거리 검사":
            col = "경로"
        elif stop:
            col, part = "이동", "집기" if int(stop[1]) <= 3 else "옮겨 놓기"
        elif label == "홈 복귀":
            col, part = "이동", "홈 복귀"
        elif label.startswith("그리퍼") and label != "그리퍼 연결":
            col, part = "그리퍼", "그리퍼 여닫기"
        if col:
            r[col] += sec
            r["합계"] += sec
            r["parts"][part] += sec
    for r in runs:  # 세부 시간이 없는 회(예전 방식)는 촬영 단계 전체를 촬영 칸에
        shot = r.pop("_shot", 0.0)
        if not (r["카메라 연결"] or r["촬영"] or r["저장"]):
            r["촬영"] += shot
            r["합계"] += shot
            r["parts"]["찍고 찾기"] += shot
    rows = [{k: ({p: round(s, 1) for p, s in v.items()} if k == "parts" else round(v, 1) if isinstance(v, float) else v) for k, v in r.items()} for r in runs]
    return {"ok": True, "cols": COLS, "parts": PARTS, "rows": rows}


def reset(path: Path) -> dict:
    """시간 기록을 비운다. 지운 기록은 timing_log_시각.csv로 이름을 바꿔 남긴다."""
    if path.exists():
        path.rename(path.with_name(f"timing_log_{datetime.now():%Y%m%d_%H%M%S}.csv"))
    return {"ok": True, "reason": "시간 기록을 비웠습니다. 이전 기록은 app/timing_log_날짜.csv로 남겼습니다."}
