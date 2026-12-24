"""model_parts/의 조각을 합쳐 src/vision/model.pt를 만든다.
GitHub는 100 MB가 넘는 파일을 받지 않아서 모델(176 MB)을 85 MB 조각으로 나눠 올렸다.
실행(src/vision에서): uv run python join_model.py
"""
import hashlib
from pathlib import Path

here = Path(__file__).resolve().parent
parts = sorted((here / "model_parts").glob("model.pt.part*"))
out = here / "model.pt"
if out.exists():
    raise SystemExit("model.pt가 이미 있습니다. 다시 만들려면 먼저 지우세요.")
with out.open("wb") as f:
    for p in parts:
        f.write(p.read_bytes())
want = (here / "model_parts" / "model.pt.sha256").read_text().strip()
got = hashlib.sha256(out.read_bytes()).hexdigest()
if got != want:
    out.unlink()
    raise SystemExit("합친 파일이 원본과 다릅니다. 저장소를 다시 받으세요.")
print(f"model.pt를 만들었습니다 ({out.stat().st_size / 1e6:.0f} MB, 조각 {len(parts)}개, 확인 통과)")
