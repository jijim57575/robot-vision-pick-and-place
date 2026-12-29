"""작업자가 등록한 새 물건을 AI 모델에 추가로 가르친다. 앱의 「AI 학습」이 부른다.

- 정답 사진을 사람이 그리지 않는다. 등록할 때 모인 사진(app/lessons)의 윤곽대로 물건을 오려, 다른 사진 위에 자리·방향·밝기를 바꿔 붙여 학습 사진을 만든다
- 이미 아는 물건을 잊지 않게, 처음 모델을 가르친 사진(lessons_base)을 같이 보여 준다
- 지금 model.pt에서 이어서 배운다. 사진에서 특징을 뽑는 앞부분은 그대로 두고, 물건을 찾고 이름 붙이는 뒷부분만 고친다
- 끝나면 학습에 쓰지 않은 사진으로 시험한다. 새 물건을 찾고, 알던 물건도 전만큼 찾을 때만 합격이다. 모델을 바꾸는 일은 앱이 한다

실행(src/vision에서): python learn.py [--cpu]
화면: @@STEP 지금 전체, 끝나면 @@RESULT {json}
결과: model_new.pt (합격 여부와 상관없이 쓴다. model.pt는 건드리지 않는다)
"""

import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import torch
from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
from torchvision.models.detection.mask_rcnn import MaskRCNNPredictor

import detector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "app"))
import job  # noqa: E402

BASE, NEW_MODEL = HERE / "lessons_base", HERE / "model_new.pt"
STEPS = int(os.environ.get("LEARN_STEPS", 400))  # 한 번에 사진 BATCH장을 보고 고치는 횟수
BATCH, LR, SEED = 2, 0.005, 0
MIN_LESSONS = 4  # 물건마다 필요한 사진 수. 이 가운데 한 장은 학습에 쓰지 않고 시험에 쓴다
CHECK_SCENES = 12  # 새 물건 시험 사진 수
IOU_MIN = 0.6  # 찾은 모양이 정답과 이만큼 겹쳐야 맞힌 것으로 본다
PASS_NEW = 0.9  # 새 물건을 이 비율 넘게 찾아야 합격


def read(path: Path) -> np.ndarray:
    return cv2.imdecode(np.fromfile(str(path), np.uint8), cv2.IMREAD_COLOR)


def fill(outlines: list, shape: tuple[int, int]) -> np.ndarray:
    """외곽선들 → 마스크. 안쪽 외곽선은 구멍이 된다."""
    mask = np.zeros(shape, np.uint8)
    cv2.fillPoly(mask, [np.array(o, np.int32) for o in outlines], 1)
    return mask


def cut(color: np.ndarray, outline: list) -> tuple[np.ndarray, np.ndarray]:
    """물건만 잘라 낸 (사진, 마스크). 돌려도 잘리지 않게 정사각형으로 둔다."""
    mask = fill([outline], color.shape[:2])
    (u, v), r = cv2.minEnclosingCircle(np.array(outline, np.float32))
    n = int(r) + 8
    pad = lambda x: cv2.copyMakeBorder(x, n, n, n, n, cv2.BORDER_REPLICATE if x.ndim == 3 else cv2.BORDER_CONSTANT)  # noqa: E731
    box = (slice(int(v), int(v) + 2 * n), slice(int(u), int(u) + 2 * n))
    return pad(color)[box], pad(mask)[box]


def paste(color: np.ndarray, masks: list[np.ndarray], piece: tuple[np.ndarray, np.ndarray], rng: np.random.Generator, hide: bool = False) -> tuple[np.ndarray, list[np.ndarray]] | None:
    """물건 조각을 빈 곳에 자리·방향·크기·밝기를 바꿔 붙인다. 빈 곳을 못 찾으면 None. hide면 가끔 한쪽을 가려, 일부만 보여도 알아보게 가르친다."""
    h, w = color.shape[:2]
    part, mask = piece
    n = part.shape[0]
    busy = np.any(masks, axis=0).astype(np.uint8) if masks else np.zeros((h, w), np.uint8)
    for _ in range(30):
        m = cv2.getRotationMatrix2D((n / 2, n / 2), rng.uniform(0, 360), rng.uniform(0.93, 1.07))
        m[:, 2] += rng.uniform((0.1 * n, 0.1 * n), (w - 0.1 * n, h - 0.1 * n)) - n / 2
        put = cv2.warpAffine(mask, m, (w, h))
        if put.sum() < 0.6 * mask.sum() or (busy & put).any():  # 사진 끝에 반쯤 걸린 것은 뺀다
            continue
        if hide and rng.random() < 0.35:
            x, y, bw, bh = cv2.boundingRect(put)
            turn = rng.uniform(0, 2 * np.pi)
            side = (np.arange(w)[None, :] - x - bw / 2) * np.cos(turn) + (np.arange(h)[:, None] - y - bh / 2) * np.sin(turn)
            put = put * (side < rng.uniform(0.05, 0.4) * max(bw, bh)).astype(np.uint8)
        light = rng.uniform(0.6, 1.6)
        soft = cv2.GaussianBlur(put.astype(np.float32), (0, 0), 1.2)[..., None]
        shade = cv2.GaussianBlur(cv2.warpAffine(put, np.float32([[1, 0, rng.uniform(-25, 25)], [0, 1, rng.uniform(-25, 25)]]), (w, h)).astype(np.float32), (0, 0), 8)[..., None]
        moved = cv2.warpAffine(part, m, (w, h), borderMode=cv2.BORDER_REPLICATE).astype(np.float32) * light
        under = color.astype(np.float32) * (1 - rng.uniform(0.2, 0.6) * shade)
        return np.clip(moved * soft + under * (1 - soft), 0, 255).astype(np.uint8), [*masks, put]
    return None


class Scenes:
    """학습 사진을 그때그때 만든다. pieces = {클래스 번호: [조각]}."""

    def __init__(self, base: list, table: np.ndarray | None, pieces: dict[int, list], old: dict[int, list], hide: bool = False) -> None:
        self.base, self.table, self.pieces, self.old, self.hide = base, table, pieces, old, hide

    def make(self, rng: np.random.Generator) -> tuple[np.ndarray, list[np.ndarray], list[int]]:
        if self.table is not None and rng.random() < 0.4:  # 빈 작업대에 알던 물건을 0~2개 붙이고 시작한다
            color, masks, labels = self.table, [], []
            for label in rng.choice(list(self.old), rng.integers(0, 3), replace=False):
                done = paste(color, masks, self.old[label][rng.integers(len(self.old[label]))], rng)
                if done:
                    (color, masks), labels = done, [*labels, int(label)]
        else:
            color, masks, labels = self.base[rng.integers(len(self.base))]
        for label, pieces in self.pieces.items():
            for _ in range(rng.integers(1, 3)):
                done = paste(color, masks, pieces[rng.integers(len(pieces))], rng, self.hide)
                if done:
                    (color, masks), labels = done, [*labels, label]
        color = np.clip(color.astype(np.float32) * rng.uniform(0.75, 1.3), 0, 255).astype(np.uint8)
        return color, list(masks), list(labels)


def load_base() -> tuple[list, list, dict[int, list]]:
    """(학습용 사진, 시험용 사진, 알던 물건 조각)."""
    train, check, old = [], [], {}
    for name, one in json.loads((BASE / "labels.json").read_text(encoding="utf-8")).items():
        color = read(BASE / f"{name}.jpg")
        shot = (color, [fill(o["outlines"], color.shape[:2]) for o in one["objects"]], [o["class"] for o in one["objects"]])
        (check if one["check"] else train).append(shot)
        for o in one["objects"] if not one["check"] else []:
            whole = max(o["outlines"], key=lambda c: cv2.contourArea(np.array(c, np.int32)))
            old.setdefault(o["class"], []).append(cut(color, whole))
    return train, check, old


def widen(model: torch.nn.Module, count: int) -> None:
    """이름표 자리를 count개(배경 포함)로 늘린다. 이미 배운 이름의 값은 그대로 옮긴다."""
    heads, old_box, old_mask = model.roi_heads, model.roi_heads.box_predictor, model.roi_heads.mask_predictor
    n = old_box.cls_score.out_features
    if count <= n:
        return
    box, mask = FastRCNNPredictor(old_box.cls_score.in_features, count), MaskRCNNPredictor(old_mask.conv5_mask.in_channels, old_mask.conv5_mask.out_channels, count)
    with torch.no_grad():
        box.cls_score.bias.fill_(-2.0)
        for new, old, k in ((box.cls_score, old_box.cls_score, 1), (box.bbox_pred, old_box.bbox_pred, 4), (mask.mask_fcn_logits, old_mask.mask_fcn_logits, 1)):
            new.weight[: n * k], new.bias[: n * k] = old.weight, old.bias
        mask.conv5_mask.load_state_dict(old_mask.conv5_mask.state_dict())
    heads.box_predictor, heads.mask_predictor = box, mask


def answers(masks: list[np.ndarray], labels: list[int], dev: torch.device) -> dict[str, torch.Tensor]:
    boxes = []
    for m in masks:
        x, y, w, h = cv2.boundingRect(m)
        boxes.append([x, y, x + w, y + h])
    return {"boxes": torch.tensor(boxes, dtype=torch.float32, device=dev), "labels": torch.tensor(labels, device=dev), "masks": torch.from_numpy(np.stack(masks)).to(dev)}


def test(model: torch.nn.Module, shots: list, dev: torch.device, only: set[int]) -> dict:
    """only 물건의 {있는 수, 맞힌 수}와 엉뚱하게 이름 붙인 수."""
    model.eval()
    there = found = wrong = 0
    for color, masks, labels in shots:
        got, names, _ = detector.detect(model, color, dev)
        for g, name in zip(got, names):
            fit = [label for m, label in zip(masks, labels) if (g & (m > 0)).sum() >= 0.5 * g.sum()]
            wrong += bool(fit) and int(name) not in fit
        for m, label in zip(masks, labels):
            if label not in only:
                continue
            there += 1
            found += any(int(name) == label and (g & (m > 0)).sum() / max((g | (m > 0)).sum(), 1) >= IOU_MIN for g, name in zip(got, names))
    return {"there": there, "found": found, "wrong": wrong}


def main() -> None:
    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    if dev.type == "cpu" and "--cpu" not in sys.argv:
        raise SystemExit("GPU를 쓸 수 없어 학습하지 않습니다. 등록한 물건은 학습하지 않아도 색과 크기로 찾습니다.")
    os.chdir(HERE)
    model, classes = detector.load_model(dev)
    model.transform.min_size = (640,)  # 앱이 물건을 찾을 때 쓰는 크기(settings.json의 MIN_SIZE)
    before_classes, items, kept = dict(classes), [i for i in job.load()["items"] if i.get("learn")], job.lessons()
    items = [i for i in items if len(kept.get(i["id"], [])) >= MIN_LESSONS]
    if not items:
        raise SystemExit(f"사진이 {MIN_LESSONS}장 넘게 모인 새 물건이 없습니다.")
    ids, free = {}, [n for n in range(len(job.MODEL_CLASSES) + 1, job.NEW_CLASS)]
    for i in items:
        if i["class"] not in job.MODEL_CLASSES and i["class"] in classes:  # 전에 배운 물건은 그 번호를 이어 쓴다
            ids[i["id"]] = i["class"]
    for i in items:
        if i["id"] not in ids:
            empty = [n for n in free if n not in classes and n not in ids.values()]
            if not empty:
                raise SystemExit(f"AI 모델에 새로 가르칠 수 있는 물건은 {len(free)}개까지입니다.")
            ids[i["id"]] = empty[0]
        classes[ids[i["id"]]] = i["name"]

    train, check, old = load_base()
    pieces, held = {}, {}
    for i in items:
        cuts = [cut(read(HERE.parent / "app" / "lessons" / one["image"]), one["outline"]) for one in kept[i["id"]]]
        held[ids[i["id"]]], pieces[ids[i["id"]]] = cuts[-1:], cuts[:-1]
    table = HERE / "captures" / "table.png"
    scenes = Scenes(train, read(table) if table.exists() else None, pieces, old, hide=True)
    rng = np.random.default_rng(SEED + 1)
    new_check = [Scenes(check, scenes.table, held, old).make(rng) for _ in range(CHECK_SCENES)]
    known = {n for n in before_classes if n not in ids.values()}
    print(f"배울 물건 {', '.join(i['name'] for i in items)}, 사진 {sum(map(len, pieces.values()))}장. 알던 물건 사진 {len(train)}장을 같이 봅니다", flush=True)
    before = test(model, check, dev, known)

    torch.manual_seed(SEED)
    widen(model, max(classes) + 1)
    model.to(dev).train()
    for p in model.backbone.parameters():
        p.requires_grad = False
    model.rpn._post_nms_top_n["training"] = 500  # 물건이 몇 개뿐인 사진이라 후보를 줄여 빨리 배운다
    model.roi_heads.fg_bg_sampler.batch_size_per_image = 128
    optimizer = torch.optim.SGD([p for p in model.parameters() if p.requires_grad], lr=LR, momentum=0.9, weight_decay=0.0005)
    schedule = torch.optim.lr_scheduler.LambdaLR(optimizer, lambda n: min((n + 1) / 20, 1.0) * (0.1 if n > 0.75 * STEPS else 1.0))  # 처음에는 살살, 마지막 4분의 1은 조금씩
    rng = np.random.default_rng(SEED)
    for step in range(1, STEPS + 1):
        shots = [scenes.make(rng) for _ in range(BATCH)]
        loss = sum(model([detector.to_tensor(c, dev) for c, _, _ in shots], [answers(m, n, dev) for _, m, n in shots]).values())
        if not torch.isfinite(loss):
            raise SystemExit("학습 값이 튀어 멈췄습니다. 지금 모델은 그대로입니다.")
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        schedule.step()
        if step % 5 == 0 or step == STEPS:
            print(f"@@STEP {step} {STEPS} {loss.item():.3f}", flush=True)

    after, new = test(model, check, dev, known), test(model, new_check, dev, set(ids.values()))
    good = new["found"] >= PASS_NEW * new["there"] and after["found"] >= before["found"] and after["wrong"] <= before["wrong"]
    torch.save({"state_dict": model.state_dict(), "classes": classes}, NEW_MODEL)
    print("@@RESULT " + json.dumps({"ok": good, "ids": ids, "names": {str(ids[i["id"]]): i["name"] for i in items}, "new": new, "before": before, "after": after}, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
