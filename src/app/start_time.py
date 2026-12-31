"""앱을 켤 때 AI 준비가 왜 오래 걸리는지 잰다. 로봇과 카메라는 쓰지 않는다.
실행(src/app에서, 앱을 끈 뒤): uv run --no-sync python start_time.py
설정마다 프로그램을 새로 켜서 재므로 2~3분 걸린다. 결과는 화면과 start_time.csv에 남는다.
"""

import csv
import json
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
VISION = HERE.parent / "vision"
CASES = [("지금 설정", False, True), ("자동 고르기 켬", True, True), ("FP16 끔", False, False), ("지금 설정 한 번 더", False, True)]


def photo():
    import cv2
    for p in (VISION / "captures" / "scene_color.png", VISION / "sample_source" / "scene_color.jpg"):
        if p.exists():
            return cv2.imread(str(p))
    raise SystemExit("시험할 사진이 없습니다")


def one(bench: bool, half: bool) -> dict:
    out, t = {}, time.perf_counter()

    def lap(name):
        nonlocal t
        out[name], t = round(time.perf_counter() - t, 2), time.perf_counter()

    sys.path.insert(0, str(VISION))
    import os
    os.chdir(VISION)
    import numpy as np
    import torch
    import detector
    lap("불러오기")
    dev = detector.device()
    model, _ = detector.load_model(dev)
    cfg = json.loads((HERE.parent / "settings.json").read_text(encoding="utf-8"))["vision"]
    model.roi_heads.detections_per_img = int(cfg["DETECTIONS_PER_IMG"])
    model.rpn._pre_nms_top_n = {"training": 2000, "testing": int(cfg["RPN_PRE_NMS_TEST"])}
    model.rpn._post_nms_top_n = {"training": 2000, "testing": int(cfg["RPN_POST_NMS_TEST"])}
    model.transform.min_size = (int(cfg["MIN_SIZE"]),)
    lap("모델 읽기")
    torch.backends.cudnn.benchmark = bench

    def run(img):
        with torch.autocast("cuda", dtype=torch.float16, enabled=half and dev.type == "cuda"):
            found = detector.detect(model, img, dev)
        if dev.type == "cuda":
            torch.cuda.synchronize()
        return found

    blank, real = np.zeros((1024, 1280, 3), np.uint8), photo()
    run(blank)
    lap("예열 1회째")
    run(blank)
    lap("예열 2회째")
    run(real)
    lap("첫 사진")
    for _ in range(5):
        masks, _, scores = run(real)
    lap("다음 5장")
    out["다음 5장"] = round(out["다음 5장"] / 5, 3)
    out["찾은 수"], out["점수"] = len(masks), round(float(sum(scores)) / max(len(scores), 1), 3)
    return out


def main() -> None:
    if len(sys.argv) == 3:
        print("@@" + json.dumps(one(sys.argv[1] == "1", sys.argv[2] == "1"), ensure_ascii=False))
        return
    rows = []
    for i, (name, bench, half) in enumerate(CASES, 1):
        print(f"[{i}/{len(CASES)}] {name} 재는 중...", flush=True)
        r = subprocess.run([sys.executable, "-X", "utf8", __file__, str(int(bench)), str(int(half))], cwd=HERE, capture_output=True, text=True, encoding="utf-8", errors="replace")
        line = next((x[2:] for x in r.stdout.splitlines() if x.startswith("@@")), None)
        if line is None:
            raise SystemExit(f"재지 못했습니다: {(r.stdout + r.stderr).strip()[-600:]}")
        rows.append({"설정": name, **json.loads(line)})
        print("   " + ", ".join(f"{k} {v}" for k, v in rows[-1].items() if k != "설정"), flush=True)
    with (HERE / "start_time.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    print("끝났습니다. 위 줄들을 그대로 보내 주세요(start_time.csv에도 있습니다).")


if __name__ == "__main__":
    main()
