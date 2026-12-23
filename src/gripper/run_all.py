"""— 4단계를 차례로 실행한다. 한 단계가 멈추면 다음 단계로 가지 않는다.

  1 촬영      ../vision  capture_scene.py (실제 장비) / make_sample.py 장면번호 (연습)  → ../vision/captures/scene_color.png (연습은 ../vision/captures/sample/)
  2 검출      ../vision  pick_target.py [sample]                                     → ../vision/target.json (연습은 ../vision/captures/sample/target.json)
  3 좌표변환  ../calibration  to_base.py [sample]                                         → ../calibration/base_target.json (연습 결과는 practice true)
  4 모션+DO   ./     pick_place.py [real]                                        → 로봇 이동, DO 켜기·끄기
실행: python run_all.py          연습 (장면 0번)
      python run_all.py 3        연습 장면 3번
      python run_all.py real     실제 카메라와 로봇 HCR-3A (조가 스스로 실행한다. 필요하면 담당자를 부른다)
      python run_all.py real nooffset   4단계를 calibration 보정(offset.json) 없이 실행한다. 연습에도 붙일 수 있다(python run_all.py 3 nooffset)
      python run_all.py summary  run_log.csv와 pick_place_log.csv를 읽어 단계별 평균, 멈춘 실행, DO 횟수, 한 회 예상과 실측을 보여 준다 (아무것도 실행하지 않는다)
- 단계를 시작하기 전에 그 단계의 출력 파일을 지운다. 지난 결과로 다음 단계가 돌지 않게 한다
- 단계는 종료 코드(끝날 때 돌려주는 숫자, 0이면 정상)가 0이고 출력 파일이 새로 생겨야 통과다
- 분류 미션: vision pick_target.py의 TARGET을 바꿔 같은 장면을 클래스별로 실행하면, 4단계가 place.json by_class의 그 클래스 자리로 보낸다. 완주하면 「분류:」 줄에 어느 물체가 어느 자리로 갔는지 나온다
- 로봇은 홈 포즈에서 촬영하고, 4단계가 끝나면 홈 포즈로 돌아와 있다. 4단계가 중간에 멈추면 홈이 아닐 수 있다. 홈으로 돌려놓은 뒤 처음부터 다시 실행한다
실행마다 run_log.csv에 한 줄을 더한다: 시각, 모드, 장면, 결과(완주 또는 멈춘 단계), 멈춘 이유, 단계별 걸린 시간(s)
"""

import codecs
import csv
import os
import subprocess
import sys
import time
from datetime import datetime, timedelta
from pathlib import Path

LOG_PATH = Path("run_log.csv")
PICK_LOG = Path("captures/pick_place_log.csv")  # 4단계(pick_place.py)가 쓴다
STAGES = ("촬영", "검출", "좌표변환", "모션+DO")
USAGE = "python run_all.py, python run_all.py 3 (연습 장면 번호), python run_all.py real, python run_all.py summary 중 하나로 실행하세요. calibration 보정을 빼려면 뒤에 nooffset을 붙입니다(summary에는 붙이지 않습니다)."
TIME_FORMAT = "%Y-%m-%d %H:%M:%S"  # run_log.csv의 시각 열과 pick_place_log.csv의 time 열이 쓰는 모양


def stage_plan(real: bool, scene: int, nooffset: bool = False) -> list[tuple[str, Path, list[str], list[Path]]]:
    """(단계 이름, 실행 폴더, 스크립트와 인자, 출력 파일) 4개."""
    d5, d6 = Path("../vision"), Path("../calibration")
    shot = ["capture_scene.py"] if real else ["make_sample.py", str(scene)]
    sample = [] if real else ["sample"]  # 연습은 vision captures/sample 폴더만 읽고 쓴다. 실제 captures와 target.json은 건드리지 않는다
    scene_dir = d5 / "captures" if real else d5 / "captures/sample"
    target_json = d5 / "target.json" if real else scene_dir / "target.json"
    return [
        ("촬영", d5, shot, [scene_dir / "scene_color.png", scene_dir / "scene_depth.tiff"]),
        ("검출", d5, ["pick_target.py", *sample], [target_json]),
        ("좌표변환", d6, ["to_base.py", *sample], [d6 / "base_target.json"]),
        ("모션+DO", Path("."), ["pick_place.py"] + (["real"] if real else []) + (["nooffset"] if nooffset else []), []),
    ]


def run_stage(folder: Path, args: list[str], outputs: list[Path]) -> str:
    """한 단계를 실행한다. 통과하면 "", 멈추면 멈춘 이유 한 줄."""
    script = folder / args[0]
    if not script.exists():
        return f"{script.as_posix()}가 없습니다"
    if any("_" * 4 in line.split("#")[0] for line in script.read_text(encoding="utf-8").splitlines()):
        return f"{script.as_posix()}에 빈칸(밑줄 4개)이 남아 있습니다. 그 파일의 TODO 빈칸을 먼저 채우세요"
    for out in outputs:
        out.unlink(missing_ok=True)
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}  # 멈춘 이유(stderr, 오류 메시지를 내보내는 통로)를 한글 그대로 읽는다
    proc = subprocess.Popen([sys.executable, *args], cwd=folder, env=env, stderr=subprocess.PIPE)
    # input()의 안내 문구(「…Enter >」)는 stderr로 나온다. 모아 두기만 하면 화면에 안 보여 멈춘 것처럼 보이므로, 받는 대로 화면에도 낸다
    decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
    parts = []
    while chunk := proc.stderr.read1(4096):
        text = decoder.decode(chunk)
        sys.stderr.write(text)
        sys.stderr.flush()
        parts.append(text)
    proc.wait()
    lines = "".join(parts).splitlines()
    last = max((i for i, line in enumerate(lines) if line.strip()), default=None)
    if proc.returncode != 0 and last is not None:
        reason = lines[last]
        if "No module named 'mecheye'" in reason:
            reason += " (카메라 SDK가 없다. 연습 노트북에서 real을 돌렸다면 정상이다)"
        elif "No module named" in reason:
            reason += " (torch 같은 패키지가 없다. 저장소 폴더에서 uv sync --extra gpu를 실행하세요)"
    elif proc.returncode != 0:
        reason = f"종료 코드 {proc.returncode}"
    else:
        reason = ""
    if reason:
        return reason
    missing = [out.as_posix() for out in outputs if not out.exists()]
    if missing:
        return f"출력 파일이 만들어지지 않았습니다: {', '.join(missing)}"
    return ""


def write_log(row: list[str]) -> None:
    new = not LOG_PATH.exists()
    with LOG_PATH.open("a", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["시각", "모드", "장면", "결과", "멈춘 이유", *(f"{s}_s" for s in STAGES)])
        w.writerow(row)


def placement_line() -> str:
    """방금 4단계가 pick_place_log.csv에 남긴 마지막 줄에서 어느 물체를 어느 자리로 보냈는지 한 줄로."""
    with PICK_LOG.open(encoding="utf-8", newline="") as f:
        last = list(csv.DictReader(f))[-1]
    spot = "단일 자리" if last["place_spot"] == "single" else f"{last['place_spot']} 자리 (by_class)"
    return f"분류: {last['object_name']} → {spot}  X {float(last['place_x_mm']):.1f}  Y {float(last['place_y_mm']):.1f}"


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def averages(rows: list[dict[str, str]]) -> list[float]:
    return [sum(float(r[f"{s}_s"]) for r in rows) / len(rows) for s in STAGES]


def average_line(label: str, rows: list[dict[str, str]]) -> list[float]:
    """단계별 평균 한 줄을 내고 평균을 돌려준다."""
    avg = averages(rows)
    print(f"{label} 평균 (s, 완주 {len(rows)}회): " + " / ".join(f"{s} {a:.1f}" for s, a in zip(STAGES, avg)) + f"   가장 오래 걸린 단계: {STAGES[avg.index(max(avg))]}")
    return avg


def mean_of(rows: list[dict[str, str]], column: str) -> float | None:
    """pick_place_log.csv 열의 평균. 값이 빈 줄은 뺀다. 값이 한 줄도 없으면 None."""
    values = [float(r[column]) for r in rows if r.get(column)]
    return sum(values) / len(values) if values else None


def measured_lines(done: list[dict[str, str]], runs: list[dict[str, str]]) -> None:
    """pick_place.py가 실제 장비에서 직접 잰 값과 예상을 견주고, 모션+DO 단계 시간을 잰 것과 나머지로 나눈다."""
    first, move, on, home = (mean_of(runs, c) for c in ("actual_first_leg_s", "actual_total_s", "actual_do_on_s", "home_return_s"))
    exp_first, exp_move, exp_on = (mean_of(runs, c) for c in ("expected_first_leg_s", "expected_total_s", "expected_do_on_s"))
    if None in (first, move, on, home, exp_first, exp_move, exp_on):
        return  # 옛 로그이거나 재지 못한 회뿐이다
    print(f"프로그램이 잰 평균 (s): 1번 구간 {first:.1f} (예상 {exp_first:.1f}) / 이동 2~6번 {move:.1f} (예상 {exp_move:.1f}) / DO 켜진 시간 {on:.1f} (예상 {exp_on:.1f}) / 홈 복귀 {home:.1f}")
    motion = averages(done)[3]
    waits = 2 * (mean_of(runs, "grip_wait_s") or 0.0)
    rest = motion - (first + move + waits + home)
    print(f"모션+DO 단계 {motion:.1f} s = 잰 것 {first + move + waits + home:.1f} (1번 구간 + 이동 2~6번 + DO 대기 {waits:.1f} + 홈 복귀) + 나머지 {rest:.1f} (Enter와 브리지 접속을 기다린 시간)")


def gap_line(done: list[dict[str, str]], practice_avg: list[float], runs: list[dict[str, str]]) -> str:
    """단계마다 실측 평균에서 예상을 뺀 값. 예상은 앞의 세 단계가 연습 평균, 모션+DO는 경로 합계 + 대기 1.0 s다."""
    exp = [*practice_avg[:3], sum(float(r["expected_total_s"]) for r in runs) / len(runs) + 1.0]
    return "단계별 차이 (실측 − 예상, s): " + " / ".join(f"{s} {a - e:+.1f}" for s, a, e in zip(STAGES, averages(done), exp))


def clock(text: str | None) -> datetime | None:
    try:
        return datetime.strptime(text or "", TIME_FORMAT)
    except ValueError:
        return None


def runs_of(done: list[dict[str, str]], pick: list[dict[str, str]]) -> list[dict[str, str]]:
    """done(run_log.csv의 완주 줄)의 4단계가 pick_place_log.csv에 남긴 실제 장비 완주 줄. pick_place.py를 따로 실행한 줄과 뺀 시간대의 줄은 빠진다.

    4단계는 끝날 때 줄을 쓴다. 그 시각이 실행 시작과, 시작에 네 단계 시간을 더한 때(여유 5 s) 사이면 그 실행의 줄이다.
    """
    spans = [(start, start + timedelta(seconds=sum(averages([r])) + 5)) for r in done if (start := clock(r["시각"]))]
    return [r for r in pick if r["mode"] == "real" and r["completed"] == "true" and (t := clock(r.get("time"))) and any(a <= t <= b for a, b in spans)]


def predicted_lines(done: list[dict[str, str]], practice_avg: list[float], runs: list[dict[str, str]]) -> None:
    predicted = sum(practice_avg[:3]) + sum(float(r["expected_total_s"]) for r in runs) / len(runs) + 1.0
    actual = sum(sum(averages([r])) for r in done) / len(done)
    print(f"한 회 예상 {predicted:.1f} s (연습 평균 촬영+검출+좌표변환 + 경로 합계 + 1.0) / 실측 평균 {actual:.1f} s / 차이 {actual - predicted:+.1f} s")
    print(gap_line(done, practice_avg, runs))


def real_summary(real: list[dict[str, str]], practice_avg: list[float] | None, pick: list[dict[str, str]]) -> None:
    done = [r for r in real if r["결과"] == "완주"]
    stops = [r for r in real if r["결과"] != "완주"]
    print(f"실제 장비 완주 {len(done)}회, 멈춤 {len(stops)}회" + "".join(f"\n  {r['시각'][11:16]}  {r['결과']}: {r['멈춘 이유']}" for r in stops))
    runs = runs_of(done, pick)  # 완주 횟수, DO 횟수, 실측 평균이 같은 실행을 세게 한다
    do_ok = [r["do_on_waypoint"] == "2" and r["do_off_waypoint"] == "5" for r in runs]
    print(f"위 완주 중 DO가 2번에서 켜지고 5번에서 꺼진 횟수: {sum(do_ok)}/{len(do_ok)}")
    if done:
        average_line("실제 장비", done)
    if practice_avg and done and runs:
        predicted_lines(done, practice_avg, runs)
    if done and runs:
        measured_lines(done, runs)


def summary() -> None:
    """run_log.csv와 pick_place_log.csv를 읽어 요약한다. 아무것도 실행하지 않는다."""
    log, pick = read_csv(LOG_PATH), read_csv(PICK_LOG)
    last = {r["장면"]: r for r in log if r["모드"] == "연습" and r["결과"] == "완주"}  # 장면마다 마지막 완주 줄
    practice = list(last.values())
    practice_avg = average_line(f"연습 (장면 {len(practice)}개)", practice) if practice else None
    first = next((r for r in pick if r["mode"] == "practice" and r["completed"] == "true"), None)
    if practice_avg and first:
        print(f"실제 장비 1회 예상(홈 복귀, 1번 구간 제외): {sum(practice_avg[:3]) + float(first['expected_total_s']) + 1.0:.1f} s (연습 평균 촬영+검출+좌표변환 + 연습 첫 완주 줄의 예상 합계 + 1.0)")
    real = [r for r in log if r["모드"] == "실제 장비"]
    real_summary(real, practice_avg, pick)


def parse_args(argv: list[str]) -> tuple[str, bool]:
    """인자를 (모드, nooffset)으로 푼다. 모드는 real, summary, 연습 장면 번호 중 하나(없으면 "0")다. 모르는 말이 섞이면 아무것도 실행하지 않고 멈춘다."""
    words = [a for a in argv if a != "nooffset"]
    nooffset = len(words) != len(argv)
    arg = words[0] if words else "0"
    known = arg in ("real", "summary") or arg.isdigit()
    if not known or len(words) > 1 or argv.count("nooffset") > 1 or (nooffset and arg == "summary"):
        raise SystemExit(USAGE)
    return arg, nooffset


def main() -> None:
    arg, nooffset = parse_args(sys.argv[1:])
    real = arg == "real"
    if arg == "summary":
        summary()
        return
    scene = "-" if real else arg
    when = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    print(f"{'실제 장비' if real else '연습'} 실행  장면 {scene}")

    seconds: list[str] = []
    result, reason = "완주", ""
    for i, (name, folder, args, outputs) in enumerate(stage_plan(real, 0 if real else int(arg), nooffset), 1):
        print(f"\n[{i}/4 {name}] {folder.as_posix()}  python {' '.join(args)}", flush=True)
        start = time.monotonic()
        reason = run_stage(folder, args, outputs)
        seconds.append(f"{time.monotonic() - start:.1f}")
        if reason:
            result = f"{i}단계 {name}"
            print(f"\n{i}단계 {name}에서 멈췄습니다: {reason}")
            print("다음 단계는 실행하지 않았습니다.")
            break
    else:
        print("\n4단계 완주: 촬영 → 검출 → 좌표변환 → 모션+DO")
        print(placement_line())

    write_log([when, "실제 장비" if real else "연습", scene, result, reason, *seconds, *[""] * (4 - len(seconds))])
    print(f"기록: {LOG_PATH.as_posix()}  단계별 시간 {' / '.join(seconds)} s")
    if reason:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
