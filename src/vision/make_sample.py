"""장비 없이 앱을 돌려 볼 체험 장면을 만든다.

실제 카메라로 찍은 테이프 두 개의 사진과 depth에서 테이프만 오려, 빈 자리에 옮겨 붙인 합성 장면이다.
물체의 색·모양·높이는 실제로 잰 값이고, 놓인 자리만 바꿨다. 번호마다 자리가 다르다.

실행: python make_sample.py          0번 장면
      python make_sample.py 3        3번 장면
결과: captures/sample/scene_color.png, scene_depth.tiff, floor_depth.tiff
"""

import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
SRC, OUT = HERE / "sample_source", HERE / "captures" / "sample"
# 실제 사진에서 테이프가 있던 자리(중심 u, v와 오릴 반지름 px)
TAPES = ((917, 289, 140), (934, 766, 152))
# 장면마다 (테이프 번호, 색 돌리기, 옮겨 놓을 중심 u, v). 색 돌리기 0은 실제 색, 다른 값은 새 색을 등록해 보는 연습용으로 바꾼 색이다
SCENES = (  # 로봇 몸에서 먼 쪽(사진 위와 왼쪽 위)에만 놓는다
    ((0, 0, 520, 170), (1, 0, 180, 500)),
    ((0, 0, 170, 170), (1, 0, 200, 440), (1, 0, 460, 170), (0, 0, 510, 470)),
    ((0, 0, 200, 200), (1, 0, 470, 180), (1, 50, 510, 490)),
    ((0, 0, 440, 170), (1, 0, 230, 430)),
    ((1, 0, 400, 420),),  # 마지막은 위치 보정 연습용: 테이프 하나
)
RAISED_MM = 3.0  # 빈 작업대보다 이만큼 높으면 물체로 본다


def main() -> None:
    n = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].lstrip("-").isdigit() else 0
    color = cv2.imread(str(SRC / "scene_color.jpg"))
    depth = cv2.imread(str(SRC / "scene_depth.tiff"), cv2.IMREAD_UNCHANGED)
    floor = cv2.imread(str(HERE / "captures" / "floor_depth.tiff"), cv2.IMREAD_UNCHANGED)
    if color is None or depth is None or floor is None:
        raise SystemExit("sample_source의 사진이나 captures/floor_depth.tiff가 없습니다. 저장소를 다시 받으세요.")
    height = floor - depth  # 물체 높이(mm). 빈 픽셀은 NaN 그대로 둔다
    new_color, new_depth = color.copy(), depth.copy()
    # 원래 자리를 지운다: 컬러는 왼쪽의 빈 작업대를 옮겨 붙이고, depth는 빈 작업대 값
    for u, v, r in TAPES:
        r += 25
        empty = color[v - r:v + r, u - 560 - r:u - 560 + r]
        new_color = cv2.seamlessClone(empty, new_color, np.full(empty.shape, 255, np.uint8), (u, v), cv2.NORMAL_CLONE)
        new_depth[v - r:v + r, u - r:u + r] = floor[v - r:v + r, u - r:u + r]
    table = new_color.copy()
    for tape, turn, tu, tv in SCENES[n if n < 0 else n % (len(SCENES) - 1)]:
        u, v, r = TAPES[tape]
        yy, xx = np.mgrid[-r:r, -r:r]
        disk = xx * xx + yy * yy < r * r
        body = (r - 25) ** 2  # 컬러는 테이프에 바짝 붙여 오린다
        soft = cv2.GaussianBlur((xx * xx + yy * yy < body).astype(np.float32), (0, 0), 3)[..., None]
        patch = color[v - r:v + r, u - r:u + r].copy()
        if turn:  # 선명한 부분(테이프)만 색을 돌리고 종이 심지는 그대로 둔다
            hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
            vivid = (hsv[..., 1] > 150) & (hsv[..., 2] > 90)
            hsv[..., 0] = np.where(vivid, (hsv[..., 0].astype(int) + turn) % 180, hsv[..., 0])
            patch = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        patch = patch.astype(np.float32)
        area = (slice(tv - r, tv + r), slice(tu - r, tu + r))
        new_color[area] = (patch * soft + new_color[area] * (1 - soft)).astype(np.uint8)
        h = height[v - r:v + r, u - r:u + r]
        put = disk & ~(np.abs(h) < RAISED_MM)  # 물체와 물체 둘레의 빈 픽셀(NaN)만 옮긴다
        new_depth[area] = np.where(put, floor[area] - h, new_depth[area])
    OUT.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(OUT / "scene_color.png"), new_color)
    cv2.imwrite(str(OUT / "table.png"), table)
    cv2.imwrite(str(OUT / "scene_depth.tiff"), new_depth)
    cv2.imwrite(str(OUT / "floor_depth.tiff"), floor)
    print(f"체험 장면 {n} 저장: {OUT.name} (실제 사진을 옮겨 붙인 합성 장면)")


if __name__ == "__main__":
    main()
