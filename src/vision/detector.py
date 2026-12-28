"""Mask R-CNN 검출 모델을 만들고, 저장하고, 사진 한 장에서 물체를 찾는다.

모델은 torchvision이 COCO 사진으로 미리 학습해 둔 Mask R-CNN이다. 마지막 판단 부분(클래스·마스크를 내는 층)만
우리 클래스 수에 맞게 새로 붙이고 우리 사진으로 이어서 학습한다(전이학습).

설치 (노트북마다 한 번):
  python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
  cu128은 드라이버가 CUDA 12.8 이상을 지원할 때 쓴다(nvidia-smi 출력 표 오른쪽 위의 CUDA Version, 새 드라이버에서는 CUDA UMD Version). 더 낮으면 담당자가 알려 주는 판 이름을 쓰고, CUDA Version보다 높은 판은 깔지 않는다.
  처음 학습할 때 사전학습 가중치(약 170 MB)를 인터넷에서 받는다.
"""

from pathlib import Path

import numpy as np
import torch
from torchvision.models.detection import (
    MaskRCNN_ResNet50_FPN_Weights,
    maskrcnn_resnet50_fpn,
)
from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
from torchvision.models.detection.mask_rcnn import MaskRCNNPredictor

MODEL_PATH = Path("model.pt")
SCORE_MIN = 0.7  # 이 점수보다 낮은 검출은 버린다 (0~1). 검정 테이프가 어두운 쪽에서 0.87로 나와 0.9에서는 빠졌다. 헛검출은 0.05까지 낮춰도 없었다(작업대 사진 2장)
# 두 마스크가 작은 쪽 넓이의 이 비율 이상 겹치면 같은 물체로 보고 점수 낮은 쪽을 버린다 (0~1).
# 모델은 클래스마다 따로 겹침을 걸러서, 한 물체를 두 클래스로 찾으면 둘 다 남는다. 붙어 놓인 다른 물체끼리는
# 마스크가 거의 겹치지 않으므로 절반을 경계로 잡았다.
DUP_OVERLAP = 0.5


def device() -> torch.device:
    if torch.cuda.is_available():
        return torch.device("cuda")
    print("GPU를 쓸 수 없어 CPU로 돌립니다. 매우 느립니다. torch가 CPU판일 수 있습니다. "
          "python -m pip uninstall -y torch torchvision 후 저장소 폴더에서 uv sync --extra gpu로 다시 설치하세요.")
    return torch.device("cpu")


def build_model(num_classes: int, pretrained: bool) -> torch.nn.Module:
    """num_classes = 가장 큰 클래스 번호 + 1 (0번은 배경). pretrained=True면 COCO 가중치에서 시작한다."""
    weights = MaskRCNN_ResNet50_FPN_Weights.DEFAULT if pretrained else None
    model = maskrcnn_resnet50_fpn(weights=weights, weights_backbone=None)  # 저장한 모델을 읽을 때는 아무것도 받지 않는다
    box_in = model.roi_heads.box_predictor.cls_score.in_features
    model.roi_heads.box_predictor = FastRCNNPredictor(box_in, num_classes)
    mask_in = model.roi_heads.mask_predictor.conv5_mask.in_channels
    model.roi_heads.mask_predictor = MaskRCNNPredictor(mask_in, 256, num_classes)
    return model


def to_tensor(color: np.ndarray, dev: torch.device) -> torch.Tensor:
    """OpenCV 컬러(BGR, 세로×가로×3, 0~255) -> 모델 입력(RGB, 3×세로×가로, 0~1)."""
    rgb = np.ascontiguousarray(color[:, :, ::-1].transpose(2, 0, 1))
    return torch.from_numpy(rgb).to(dev).float() / 255


def save_model(model: torch.nn.Module, classes: dict[int, str]) -> None:
    torch.save({"state_dict": model.state_dict(), "classes": classes}, MODEL_PATH)


def load_model(dev: torch.device) -> tuple[torch.nn.Module, dict[int, str]]:
    """학습한 model.pt를 읽는다. (모델, 클래스 번호 → 이름)."""
    if not MODEL_PATH.exists():
        raise SystemExit("model.pt가 없습니다. src/vision에서 python join_model.py를 실행하세요.")
    saved = torch.load(MODEL_PATH, map_location=dev)
    classes = {int(k): name for k, name in saved["classes"].items()}
    model = build_model(max(classes) + 1, pretrained=False)
    model.load_state_dict(saved["state_dict"])
    return model.to(dev).eval(), classes


def same_object(a: np.ndarray, b: np.ndarray) -> bool:
    """두 bool 마스크가 작은 쪽 넓이의 DUP_OVERLAP 이상 겹치면 True."""
    smaller = min(a.sum(), b.sum())
    return bool(smaller > 0 and (a & b).sum() >= DUP_OVERLAP * smaller)


@torch.no_grad()
def detect(model: torch.nn.Module, color: np.ndarray, dev: torch.device):
    """사진 한 장에서 물체를 찾는다. (마스크들 bool 물체 수×세로×가로, 클래스 번호들, 점수들), 점수 높은 순.

    같은 물체를 두 번 찾은 검출은 점수 높은 것 하나만 남긴다(DUP_OVERLAP).
    """
    out = model([to_tensor(color, dev)])[0]
    keep = out["scores"] >= SCORE_MIN
    masks = (out["masks"][keep, 0] > 0.3).cpu().numpy()  # 모델 마스크는 0~1 값이라 0.3에서 자른다(마스크가 물체보다 작게 나와 0.5→0.3)
    labels, scores = out["labels"][keep].cpu().numpy(), out["scores"][keep].cpu().numpy()
    kept: list[int] = []  # 점수 높은 순으로 보므로 먼저 남긴 검출이 점수가 더 높다
    for i in range(len(masks)):
        if not any(same_object(masks[i], masks[j]) for j in kept):
            kept.append(i)
    return masks[kept], labels[kept], scores[kept]
