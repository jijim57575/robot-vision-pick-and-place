"""충돌 거리: 그리퍼·카메라가 로봇 몸(받침·어깨·팔)에 얼마나 가까워지는지 움직이기 전에 계산한다.

팔이 닿는 자리여도 몸에 너무 가까우면 그리퍼가 긁힌다. 경로를 잘게 나눠 자리마다 거리를 재고 LIMIT_MM보다 가까우면 막는다.
- 로봇 모양은 robot_sim의 HCR-3A 모델, 그리퍼는 벌린 손가락과 몸통, 카메라는 6번 관절 앞마디에 붙은 상자로 본다(T_base_cam.json과 촬영 대기 자세에서 계산)
- 케이블과 브래킷은 로봇 몸과의 거리에는 없다. LIMIT_MM은 그만큼 여유를 둔 값이라 줄이지 않는다
- 둘레: 사진에 찍힌 높은 물건과, 화면에서 그려 둔 벽·상자(calibration/obstacles.json)에 그리퍼·카메라·팔·늘어진 케이블이 닿는지도 본다.
  높이로만 판단하므로 작업대에 붙인 테두리 테이프, 종이처럼 납작한 것은 장애물이 아니다

실행: 단독 실행 없음. pick_engine.py와 app.py가 쓴다
"""

import json
import math
from pathlib import Path

import numpy as np

LIMIT_MM = 40.0  # 이보다 가까우면 움직이지 않는다. 실제로 닿은 자리는 0~1 mm, 닿지는 않았지만 아슬아슬했던 자리는 17 mm였다
STEP_MM = 12.0  # 직선 이동을 이 간격으로 나눠 본다
BODY_R_MM = 42.0  # 그리퍼 몸통 반지름(JEGK-4276 도면의 바깥 지름 84 mm로 어림)
BOX_GAP_MM, CELL_GAP_MM, CABLE_GAP_MM = 30.0, 8.0, 20.0  # 띄울 거리: 손으로 그린 벽·상자 / 사진에서 높이를 잰 물건 / 케이블과 벽·상자
LOW_MM = 15.0  # 작업대보다 이만큼 넘게 솟아야 장애물이다. 테두리 테이프(0.2 mm쯤)와 타공판 잡음은 빠진다
CELL_MM, CELL_POINTS = 10.0, 60  # 사진의 높은 곳을 묶는 눈금, 한 눈금에 필요한 점 수(잡음은 점이 적다)
CABLE_OUT_MM = 45.0  # 카메라 옆 단자에서 케이블이 꺾여 내려가는 곳까지. 실제 장비 사진을 보고 어림한 값
CABLE_TWIST_DEG = 150.0  # 그리퍼 케이블이 감기지 않게, 6번 관절이 촬영 자세에서 이만큼 넘게 돌지 않는다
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


def _box_gap(points: np.ndarray, box: dict) -> np.ndarray:
    """점마다 상자(바닥 네 모서리와 높이)까지의 거리(mm). 안에 있으면 0."""
    c = np.array(box["corners"], dtype=float)
    p, inside, flat = points[:, :2], np.zeros(len(points), dtype=bool), np.full(len(points), np.inf)
    for a, b in zip(c, np.roll(c, -1, axis=0)):
        side = b - a
        k = np.clip(((p - a) @ side) / max(float(side @ side), 1e-9), 0, 1)
        flat = np.minimum(flat, np.linalg.norm(p - (a + k[:, None] * side), axis=1))
        cross = (a[1] > p[:, 1]) != (b[1] > p[:, 1])
        with np.errstate(divide="ignore", invalid="ignore"):
            inside ^= cross & (p[:, 0] < (b[0] - a[0]) * (p[:, 1] - a[1]) / (b[1] - a[1]) + a[0])
    flat[inside] = 0.0
    return np.hypot(flat, np.maximum(0.0, points[:, 2] - box["top_mm"]))


def cells_from(points: np.ndarray, skip: np.ndarray, table_z: float, home_xy: tuple[float, float], home_z: float) -> np.ndarray:
    """사진에서 잰 점(3×N)을 눈금마다 묶은 높은 곳 [x, y, 윗면 z]. skip = 집을 물건의 점. 촬영 자세의 그리퍼 손가락이 찍힌 점은 뺀다."""
    own = (np.hypot(points[0] - home_xy[0], points[1] - home_xy[1]) < 110) & (points[2] > home_z - 120)
    x, y, z = points[:, (points[2] > table_z + LOW_MM) & ~skip & ~own]
    if not x.size:
        return np.empty((0, 3))
    key, where, count = np.unique(np.stack([np.floor(x / CELL_MM), np.floor(y / CELL_MM)]), axis=1, return_inverse=True, return_counts=True)
    where = where.ravel()
    top = np.full(len(count), -np.inf)
    np.maximum.at(top, where, z)
    good = count >= CELL_POINTS
    return np.column_stack([(key[0] + 0.5) * CELL_MM, (key[1] + 0.5) * CELL_MM, top])[good]


def load_boxes(root: Path) -> list[dict]:
    """화면에서 그려 둔 벽·상자. 파일이 없으면 빈 목록, 깨졌으면 SystemExit(모르는 채로 움직이지 않는다)."""
    path = root / "calibration" / "obstacles.json"
    if not path.exists():
        return []
    try:
        return [{"name": str(b["name"]), "corners": [[float(x), float(y)] for x, y in b["corners"]], "top_mm": float(b["top_mm"])} for b in json.loads(path.read_text(encoding="utf-8"))["boxes"]]
    except (OSError, ValueError, KeyError, TypeError):
        raise SystemExit("calibration/obstacles.json이 깨져 있습니다. 「설정 → 벽·상자」에서 다시 그리세요.") from None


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
            # 단자는 카메라의 +x쪽 짧은 면(사진 오른쪽)에 있고 케이블이 거기서 아래로 늘어진다. 실제 장비 사진(images/robot.jpg)에서 확인
            self.plug = np.array([[l / 2 + out, y, -d / 2] for out in (10.0, CABLE_OUT_MM) for y in (-20.0, 20.0)]) @ camera[:3, :3].T + camera[:3, 3]
        except (OSError, ValueError, KeyError):
            self.camera, self.plug = np.empty((0, 3)), np.empty((0, 3))
        self.arm = [_surface(data[f"v{i}"], data[f"f{i}"], 250) for i in range(2, 6)]
        self.trace: list = []  # along이 지나간 (관절, 구간 번호)
        self.jaw_len = jaw.JAW_LENGTH_MM or 38.0
        self.tool = _tool(float(np.linalg.norm(self.tip[:3, 3])), jaw0_deg, jaw.JAW_OPEN_DIAMETER_MM / 2, jaw.JAW_THICK_MM, jaw.JAW_LENGTH_MM or 38.0)

    def parts(self, joints, table_z: float) -> dict[str, np.ndarray]:
        """이 자세에서 부분마다 겉면 점(베이스 좌표). 케이블은 단자에서 작업대까지 곧게 늘어진 것으로 본다."""
        frames = self.view.link_frames(self.dh, joints)
        t, w = frames[6] @ self.tip, frames[5]
        move = lambda p, f: p @ f[:3, :3].T + f[:3, 3]  # noqa: E731
        body = self.tool[self.tool[:, 2] < -self.jaw_len]
        ends = move(self.plug, w)
        cable = np.array([[x, y, h] for x, y, z in ends for h in np.arange(table_z + 10, z, 20)]) if len(ends) else ends
        return {"그리퍼": move(body, t), "손가락": move(self.tool[self.tool[:, 2] >= -self.jaw_len], t), "카메라": move(self.camera, w), "로봇 팔": np.vstack([move(p, frames[i]) for p, i in zip(self.arm, range(2, 6))]), "케이블": cable, "끝": t[:3, 3][None]}

    def around(self, boxes: list[dict], cells: np.ndarray, table_z: float, held: dict | None = None) -> dict | None:
        """마지막 along이 지나간 길에서 둘레의 벽·상자(boxes)나 사진 속 높은 물건(cells: x, y, 윗면 z)에 너무 가까운 첫 곳. 없으면 None.

        held = 들고 가는 물건 {"r", "down"(손가락 끝에서 아래로 나온 길이), "legs"(들고 있는 구간), "wide"(옆으로 옮기는 구간)}.
        손가락과 사진 속 물건은 여기서 보지 않는다. 집기 전 검사가 손가락 자리를 따로 더 자세히 본다."""
        for joints, leg in self.trace:
            if abs(joints[5] - self.limits.home_joints_deg[5]) > CABLE_TWIST_DEG:
                return {"part": "케이블", "who": None, "leg": leg, "gap": 0.0, "at": None}
            parts = self.parts(joints, table_z)
            tip = parts.pop("끝")[0]
            if held and leg in held["legs"]:
                a = np.linspace(0, 2 * math.pi, 16, endpoint=False)
                parts["들고 있는 물건"] = np.column_stack([tip[0] + held["r"] * np.cos(a), tip[1] + held["r"] * np.sin(a), np.full(16, tip[2] - held["down"])])
            for part, points in parts.items():
                if not len(points):
                    continue
                for box in boxes:
                    need = CABLE_GAP_MM if part == "케이블" else BOX_GAP_MM
                    gap = _box_gap(points, box)
                    if gap.min() < need:
                        return {"part": part, "who": box["name"], "leg": leg, "gap": float(gap.min()), "at": points[gap.argmin()].round(1).tolist()}
                if part in ("손가락", "케이블") or not len(cells) or part == "들고 있는 물건" and leg not in held["wide"]:
                    continue
                tall = cells[cells[:, 2] > points[:, 2].min() - CELL_GAP_MM]
                if not len(tall):
                    continue
                flat = np.maximum(0.0, np.hypot(points[:, 0, None] - tall[None, :, 0], points[:, 1, None] - tall[None, :, 1]) - CELL_MM / 2)
                gap = np.hypot(flat, np.maximum(0.0, points[:, 2, None] - tall[None, :, 2]))
                if gap.min() < CELL_GAP_MM:
                    k = np.unravel_index(gap.argmin(), gap.shape)[1]
                    return {"part": part, "who": "", "leg": leg, "gap": float(gap.min()), "at": tall[k].round(1).tolist()}
        return None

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
        self.trace = [(q, 0)]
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
                self.trace.append((q, n))
            if last is None:  # 홈에서 첫 경유점까지는 관절을 고르게 바꾼 길로 어림한다
                best = min(best, *((self.at(before + (q - before) * k), n) for k in (0.25, 0.5, 0.75)))
                self.trace += [(before + (q - before) * k, n) for k in (0.25, 0.5, 0.75)]
            last = pose
        if home is not None:
            self.trace += [(q + (np.array(home) - q) * k, len(poses) + 1) for k in np.linspace(0.1, 1, 8)]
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
