"""시간 비교표 . 기준 시각 전과 후의 앱 실제 장비 회를 단계별로 비교해 마크다운 표로 낸다.

실행(src/app에서): uv run python compare_timing.py              기준 시각 기본값 2026-12-24 15:20
                    uv run python compare_timing.py "2026-12-24 16:00"
- 단계 시간(촬영·검출·좌표·모션)은 demo_log.csv에서 읽는다. 「완주」한 회만 센다.
- 세부 시간(검출 안의 모델 읽기·추론 등)은 timing_log.csv에서 읽는다. 이 파일은 뒤에만 생긴다.
- 결과는 화면에 내고 compare_timing.md로도 저장한다.
"""

import csv
import sys
from collections import defaultdict
from pathlib import Path
from statistics import mean

HERE = Path(__file__).resolve().parent
CUT = sys.argv[1] if len(sys.argv) > 1 else "2026-12-24 15:20"
STAGES = ["촬영_s", "검출_s", "좌표변환_s", "모션+DO_s"]


def stat(values: list[float]) -> str:
    if not values:
        return "-"
    return f"{mean(values):.1f} ({min(values):.1f}~{max(values):.1f})"


def read_demo() -> tuple[dict, dict]:
    before, after = defaultdict(list), defaultdict(list)
    path = HERE / "demo_log.csv"
    if not path.exists():
        return before, after
    for row in csv.DictReader(path.open(encoding="utf-8-sig")):
        if row.get("모드") != "실제 장비" or row.get("결과") != "완주" or row.get("물체") != "테이프":
            continue
        side = before if row["시각"] < CUT else after
        side["n"].append(1)
        for k in STAGES:
            try:
                side[k].append(float(row[k]))
            except (KeyError, ValueError):
                pass
    return before, after


def read_detail() -> dict:
    out = defaultdict(list)
    path = HERE / "timing_log.csv"
    if not path.exists():
        return out
    for row in csv.DictReader(path.open(encoding="utf-8-sig")):
        if row["시각"] >= CUT:
            try:
                out[row["항목"]].append(float(row["초"]))
            except ValueError:
                pass
    return out


def main() -> None:
    before, after = read_demo()
    lines = [f"# 시간 비교 (기준 {CUT})", "", f"완주한 회: 전 {len(before['n'])}회, 후 {len(after['n'])}회. 값은 평균 (최소~최대) s", "",
             "| 단계 | 수정 전 | 수정 후 | 차이(평균) |", "|---|---|---|---|"]
    for k in STAGES:
        b, a = before[k], after[k]
        diff = f"{mean(a) - mean(b):+.1f}" if a and b else "-"
        lines.append(f"| {k[:-2]} | {stat(b)} | {stat(a)} | {diff} |")
    sb = [sum(v) for v in zip(*(before[k] for k in STAGES[:3]))]
    sa = [sum(v) for v in zip(*(after[k] for k in STAGES[:3]))]
    diff = f"{mean(sa) - mean(sb):+.1f}" if sa and sb else "-"
    lines.append(f"| 이동 제외 합계(촬영+검출+좌표) | {stat(sb)} | {stat(sa)} | {diff} |")
    detail = read_detail()
    if detail:
        lines += ["", "## 수정 후 세부 시간 (timing_log.csv)", "", "| 항목 | 횟수 | 평균 (최소~최대) s |", "|---|---|---|"]
        for label, vals in detail.items():
            lines.append(f"| {label} | {len(vals)} | {stat(vals)} |")
    text = "\n".join(lines)
    print(text)
    (HERE / "compare_timing.md").write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
