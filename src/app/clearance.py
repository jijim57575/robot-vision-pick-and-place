"""충돌 거리: 그리퍼·카메라가 로봇 몸(받침·어깨·팔)에 얼마나 가까워지는지 움직이기 전에 계산한다.

팔이 닿는 자리여도 몸에 너무 가까우면 그리퍼가 긁힌다. 경로를 잘게 나눠 자리마다 거리를 재고 LIMIT_MM보다 가까우면 막는다.
- 로봇 모양은 robot_sim의 HCR-3A 모델, 그리퍼는 벌린 손가락과 몸통, 카메라는 6번 관절 앞마디에 붙은 상자로 본다(T_base_cam.json과 촬영 대기 자세에서 계산)
- 케이블과 브래킷은 모델에 없다. LIMIT_MM은 그만큼 여유를 둔 값이라 줄이지 않는다

실행: 단독 실행 없음. pick_engine.py와 app.py가 쓴다
"""

import json
import math
from pathlib import Path

import numpy as np

LIMIT_MM = 40.0  # 이보다 가까우면 움직이지 않는다. 실제로 닿은 자리는 0~1 mm, 닿지는 않았지만 아슬아슬했던 자리는 17 mm였다
STEP_MM = 12.0  # 직선 이동을 이 간격으로 나눠 본다
BODY_R_MM = 42.0  # 그리퍼 몸통 반지름(JEGK-4276 도면의 바깥 지름 84 mm로 어림)
CAMERA_MM = (150.0, 60.0, 95.0)  # Mech-Eye NANO-GL 몸체를 조금 크게 잡은 상자


def _surface(v: np.ndarray, f: np.ndarray, n: int) -> np.ndarray:
    """메쉬 겉면에 고르게 뿌린 점 n개."""
    t = v[f].astype(float)
    area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
    rng = np.random.default_rng(0)
    k, u = rng.choice(len(f), n, p=area / area.sum()), rng.random((n, 2))
    u[u.sum(axis=1) > 1] = 1 - u[u.sum(axis=1) > 1]
    return t[k, 0] + u[:, :1] * (t[k, 1] - t[k, 0]) + u[:, 1:] * (t[k, 2] - t[k, 0])


def _tool(length: float, jaw0_deg: float, open_r: float, thick: float, jaw_len: float) -> np.ndarray:
    """손가락 끝 좌표계에서 본 그리퍼 겉면 점. 몸 쪽이 -Z다."""
    points = []
    for a in np.linspace(0, 2 * math.pi, 20, endpoint=False):
        points += [[BODY_R_MM * math.cos(a), BODY_R_MM * math.sin(a), z] for z in np.arange(-length + 12, -jaw_len + 1, 15)]
    for k in range(3):
        a = math.radians(jaw0_deg + 120 * k)
        for r in (open_r, open_r + thick):
            for w in (-7, 7):
                points += [[r * math.cos(a) - w * math.sin(a), r * math.sin(a) + w * math.cos(a), z] for z in np.arange(-jaw_len, 1, 9)]
    return np.array(points)


class Checker:
    def __init__(self, root: Path, view, limits, to_flange: np.ndarray, jaw0_deg: float, jaw) -> None:
        self.view, self.limits, self.to_flange, self.dh = view, limits, to_flange, view.load_dh()
        self.tip = np.linalg.inv(to_flange)
        data = np.load(view.MODEL_PATH)
        self.fine = [_surface(data[f"v{i}"], data[f"f{i}"], 5000) for i in range(4)]
        self.rough = [s[:700] for s in self.fine]
        try:
            camera = np.linalg.inv(view.link_frames(self.dh, limits.home_joints_deg)[5]) @ np.array(json.loads((root / "calibration" / "T_base_cam.json").read_text(encoding="utf-8"))["T_base_cam"], dtype=float)
            l, w, d = CAMERA_MM
            box = np.array([[x, y, z] for x in np.linspace(-l / 2, l / 2, 8) for y in np.linspace(-w / 2, w / 2, 4) for z in np.linspace(-d, 0, 5)])
            self.camera = box @ camera[:3, :3].T + camera[:3, 3]  # 6번 관절 앞마디에서 본 카메라 겉면. 손목을 돌려도 따라 돌지 않는다
        except (OSError, ValueError, KeyError):
            self.camera = np.empty((0, 3))
        self.tool = _tool(float(np.linalg.norm(self.tip[:3, 3])), jaw0_deg, jaw.JAW_OPEN_DIAMETER_MM / 2, jaw.JAW_THICK_MM, jaw.JAW_LENGTH_MM or 38.0)

    def at(self, joints) -> float:
        """이 관절 자세에서 그리퍼·카메라와 로봇 몸 사이 가장 가까운 거리(mm). 멀면 성긴 점으로만 본다."""
        frames = self.view.link_frames(self.dh, joints)
        t = frames[6] @ self.tip
        w = frames[5]
        tool = np.vstack([self.tool @ t[:3, :3].T + t[:3, 3], self.camera @ w[:3, :3].T + w[:3, 3]]).astype(np.float32)
        near = min(self._gap(tool, frames, self.rough, i) for i in range(4))
        return near if near > LIMIT_MM + 40 else min(self._gap(tool, frames, self.fine, i) for i in range(4))

    @staticmethod
    def _gap(tool: np.ndarray, frames: np.ndarray, body: list[np.ndarray], i: int) -> float:
        s = (body[i] @ frames[i][:3, :3].T + frames[i][:3, 3]).astype(np.float32)
        return float(np.sqrt(max(0.0, ((tool**2).sum(1)[:, None] + (s**2).sum(1)[None] - 2 * tool @ s.T).min())))

    def joints(self, pose, near):
        return self.view.solve(self.dh, near, self.view.pose_matrix(self.view.pose6(pose)) @ self.to_flange)

    def along(self, poses: list, start, home=None) -> tuple[float, int]:
        """start 관절에서 poses를 차례로 직선으로 지나고 home으로 돌아갈 때 가장 가까운 거리와 그때의 구간 번호(1부터). 풀지 못하면 0."""
        q, best, last = np.array(start, dtype=float), (self.at(start), 0), None
        make = type(poses[0])
        for n, pose in enumerate(poses, 1):
            a = last or pose
            d = math.dist((a.x_mm, a.y_mm, a.z_mm), (pose.x_mm, pose.y_mm, pose.z_mm))
            count = max(1, math.ceil(d / STEP_MM))
            before = q
            for i in range(1, count + 1):
                k = i / count
                q = self.joints(make(*(p + (r - p) * k for p, r in ((a.x_mm, pose.x_mm), (a.y_mm, pose.y_mm), (a.z_mm, pose.z_mm))), pose.rotation_deg), q)
                if q is None:
                    return 0.0, n
                best = min(best, (self.at(q), n))
            if last is None:  # 홈에서 첫 경유점까지는 관절을 고르게 바꾼 길로 어림한다
                best = min(best, *((self.at(before + (q - before) * k), n) for k in (0.25, 0.5, 0.75)))
            last = pose
        if home is not None:
            best = min(best, *((self.at(q + (np.array(home) - q) * k), len(poses) + 1) for k in np.linspace(0.1, 1, 8)))
        return best

    def spot(self, x: float, y: float, z_top: float, z_low: float, rotation, start) -> float:
        """(x, y)에서 z_top부터 z_low까지 곧게 내려갈 때 가장 가까운 거리."""
        from_pose = type(self.limits.home_pose)
        q, best = self.joints(from_pose(x, y, z_top, rotation), start), math.inf
        for z in np.linspace(z_top, z_low, 9):
            q = q if q is None else self.joints(from_pose(x, y, float(z), rotation), q)
            if q is None:
                return 0.0
            best = min(best, self.at(q))
            if best < 1:
                break
        return best
