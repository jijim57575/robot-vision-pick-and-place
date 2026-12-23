"""화면 속 HCR-3A. 관절값으로 로봇 자세를 계산해 3D 창에 그린다. 로봇에 명령을 보내지 않는다.

쓰는 곳: 7_robot_move.py가 움직이기 전에 「지금 자리 → 목표 자리」를 이 창으로 먼저 보여 준다.
- 관절값(°) 6개 → 링크마다 자리(link_frames). 끝단 자리에서 거꾸로 관절값을 구하는 계산(solve)도 여기 있다
- 직선 이동은 끝단이 곧게 가도록 길을 잘게 나눠 자리마다 관절값을 구한다(linear_path)
- 관절 이동은 관절값을 처음에서 끝까지 고르게 바꾼다(joint_path). 끝단이 가는 길은 굽는다
- 로봇 모양은 robot_model/hcr3a.npz에서 읽는다
- 창은 open3d로 띄운다. 창을 닫거나 Q를 누르면 프로그램이 이어진다
- 자세 숫자 6개(x, y, z, rx, ry, rz)는 mm와 °이고, 방향은 R = Rz(rz)·Ry(ry)·Rx(rx)다(HCR-3A와 같은 규칙)
"""

import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

FOLDER = Path(__file__).resolve().parent / "robot_model"
MODEL_PATH = FOLDER / "hcr3a.npz"
WAYPOINT_MM = 2.0  # 직선 이동 길을 이 간격으로 나눈다
WAYPOINT_DEG = 1.0  # 방향이 바뀌는 이동은 이 각도마다 나눈다
JUMP_DEG = 10.0  # 이웃한 자리 사이에 관절이 이보다 많이 돌면 그 길로는 못 간다고 본다
GAP_SIDE_MM = 5.0  # 모델과 로봇의 플랜지 자리 차이 허용값 (플랜지 면에 나란한 쪽)
GAP_DEPTH_MM = 25.0  # 같은 차이의 허용값 (플랜지 면에서 나오는 쪽. 플랜지 면을 재는 곳이 모델마다 다르다)
GAP_ANGLE_DEG = 2.0  # 모델과 로봇의 플랜지 방향 차이 허용값
FRAME_S = 0.03  # 화면을 다시 그리는 간격
HOLD_FRAMES = (20, 30)  # 처음 자리와 목표 자리에서 멈춰 보여 주는 화면 수
SHOW = True  # False면 창을 띄우지 않는다. 계산과 검사는 그대로 한다

ROBOT_COLOR = (0.80, 0.81, 0.83)
ACCENT = (0.76, 0.25, 0.05)
GRAY = (0.45, 0.46, 0.50)
FLOOR_COLOR = (0.93, 0.93, 0.92)


def rotation(rx: float, ry: float, rz: float) -> np.ndarray:
    """R = Rz(rz)·Ry(ry)·Rx(rx). 각도는 °."""
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    x = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    y = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    z = np.array([[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]])
    return z @ y @ x


def pose_matrix(pose) -> np.ndarray:
    """자세 숫자 6개(x, y, z, rx, ry, rz) → 4×4 행렬."""
    m = np.eye(4)
    m[:3, :3] = rotation(*pose[3:6])
    m[:3, 3] = pose[:3]
    return m


def matrix_pose(m: np.ndarray) -> tuple[float, ...]:
    """4×4 행렬 → 자세 숫자 6개. pose_matrix의 반대."""
    r = m[:3, :3]
    ry = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(math.cos(ry)) > 1e-6:
        rx, rz = math.atan2(r[2, 1], r[2, 2]), math.atan2(r[1, 0], r[0, 0])
    else:
        rx, rz = math.atan2(-r[1, 2], r[1, 1]), 0.0
    return (*(float(v) for v in m[:3, 3]), math.degrees(rx), math.degrees(ry), math.degrees(rz))


def turn_vector(r: np.ndarray) -> np.ndarray:
    """회전 행렬 → 회전축 × 회전각(rad)."""
    angle = math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if angle < 1e-9:
        return np.zeros(3)
    if math.pi - angle < 1e-6:  # 반 바퀴: 축을 대각선 성분에서 구한다
        axis = np.sqrt(np.maximum((np.diag(r) + 1) / 2, 0))
        return axis / np.linalg.norm(axis) * angle
    return axis / (2 * math.sin(angle)) * angle


def turn_matrix(v: np.ndarray) -> np.ndarray:
    """회전축 × 회전각(rad) → 회전 행렬. turn_vector의 반대."""
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.eye(3)
    x, y, z = v / angle
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def link_frames(dh: np.ndarray, joints_deg) -> np.ndarray:
    """관절값(°) 6개 → 받침과 링크 6개의 자리(4×4 행렬 7개, mm). 마지막이 플랜지다."""
    frames = [np.eye(4)]
    for (a, alpha, d), q in zip(dh, np.radians(joints_deg)):
        cq, sq, ca, sa = math.cos(q), math.sin(q), math.cos(alpha), math.sin(alpha)
        step = np.array([[cq, -sq * ca, sq * sa, a * cq], [sq, cq * ca, -cq * sa, a * sq], [0, sa, ca, d], [0, 0, 0, 1]])
        frames.append(frames[-1] @ step)
    return np.array(frames)


def solve(dh: np.ndarray, joints_deg, target: np.ndarray, tries: int = 60):
    """플랜지가 target(4×4)에 오는 관절값(°)을 joints_deg에서 조금씩 고쳐 가며 구한다. 못 구하면 None."""
    q = np.radians(np.array(joints_deg, dtype=float))
    weight = np.array([1, 1, 1, 100, 100, 100.0])  # 방향 차이(rad)를 위치 차이(mm)와 견줄 수 있게 키운다
    for _ in range(tries):
        frames = link_frames(dh, np.degrees(q))
        end = frames[6]
        error = np.concatenate([target[:3, 3] - end[:3, 3], turn_vector(target[:3, :3] @ end[:3, :3].T)])
        if np.linalg.norm(error[:3]) < 0.01 and np.linalg.norm(error[3:]) < 1e-5:
            return np.degrees(q)
        axes, origins = frames[:6, :3, 2], frames[:6, :3, 3]
        jacobian = np.vstack([np.cross(axes, end[:3, 3] - origins).T, axes.T]) * weight[:, None]
        step = np.linalg.solve(jacobian.T @ jacobian + 1e-3 * np.eye(6), jacobian.T @ (error * weight))
        q += np.clip(step, -0.2, 0.2)
    return None


def linear_steps(dh: np.ndarray, joints_deg, target: np.ndarray) -> tuple[list, bool]:
    """직선 이동: 플랜지가 지금 자리에서 target 쪽으로 곧게 갈 수 있는 데까지의 관절값 목록과, 끝까지 갔는지."""
    start = link_frames(dh, joints_deg)[6]
    turn = turn_vector(target[:3, :3] @ start[:3, :3].T)
    distance = float(np.linalg.norm(target[:3, 3] - start[:3, 3]))
    count = max(1, math.ceil(max(distance / WAYPOINT_MM, math.degrees(np.linalg.norm(turn)) / WAYPOINT_DEG)))
    path = [np.array(joints_deg, dtype=float)]
    for i in range(1, count + 1):
        point = np.eye(4)
        point[:3, :3] = turn_matrix(turn * i / count) @ start[:3, :3]
        point[:3, 3] = start[:3, 3] + (target[:3, 3] - start[:3, 3]) * i / count
        joints = solve(dh, path[-1], point)
        if joints is None or np.abs(joints - path[-1]).max() > JUMP_DEG:
            return path, False
        path.append(joints)
    return path, True


def linear_path(dh: np.ndarray, joints_deg, target: np.ndarray):
    """직선 이동: 플랜지가 지금 자리에서 target까지 곧게 가는 관절값 목록. 못 가는 자리가 있으면 None."""
    path, done = linear_steps(dh, joints_deg, target)
    return path if done else None


def singular_margin(joints_deg) -> tuple[float, float]:
    """특이점 자세에서 떨어진 각도(°): (팔꿈치 = 관절 3이 0°나 180°에서, 손목 = 관절 5가 0°나 180°에서).

    관절 3이 0°면 팔이 곧게 펴지고, 관절 5가 0°면 관절 4와 관절 6의 축이 나란해진다. 그 자세에서는 끝단을 못 보내는 방향이 생긴다."""
    elbow, wrist = (90.0 - abs(90.0 - abs(float(joints_deg[i])) % 180.0) for i in (2, 4))
    return elbow, wrist

def turn_per_mm(path, distance_mm: float) -> float:
    """직선 이동 길에서 끝단이 1 mm 갈 때 가장 많이 도는 관절이 도는 각도(°/mm). 이 값에 이동 속도(mm/s)를 곱하면 관절 속도(°/s)다."""
    if len(path) < 2 or distance_mm <= 0:
        return 0.0
    return float(np.abs(np.diff(np.array(path), axis=0)).max() * (len(path) - 1) / distance_mm)


def joint_path(joints_from, joints_to) -> list[np.ndarray]:
    """관절 이동: 관절값을 처음에서 끝까지 고르게 바꾼 목록. 가장 많이 도는 관절이 WAYPOINT_DEG씩 돈다."""
    a, b = np.array(joints_from, dtype=float), np.array(joints_to, dtype=float)
    count = max(1, math.ceil(np.abs(b - a).max() / WAYPOINT_DEG))
    return [a + (b - a) * i / count for i in range(count + 1)]


def model_gap(dh: np.ndarray, joints_deg, flange_pose) -> tuple[float, float, float]:
    """로봇이 준 관절값으로 계산한 플랜지와 로봇이 준 플랜지의 차이: (면에 나란한 쪽 mm, 면에서 나오는 쪽 mm, 방향 °)."""
    model, robot = link_frames(dh, joints_deg)[6], pose_matrix(flange_pose)
    offset = robot[:3, :3].T @ (model[:3, 3] - robot[:3, 3])  # 로봇 플랜지 좌표계에서 본 차이
    angle = math.degrees(np.linalg.norm(turn_vector(model[:3, :3] @ robot[:3, :3].T)))
    return float(np.hypot(offset[0], offset[1])), float(offset[2]), angle


def gap_ok(gap: tuple[float, float, float]) -> bool:
    return gap[0] <= GAP_SIDE_MM and abs(gap[1]) <= GAP_DEPTH_MM and gap[2] <= GAP_ANGLE_DEG


def load_dh() -> np.ndarray:
    return np.load(MODEL_PATH)["dh"]



class Scene:
    """창에 그릴 물체들. 로봇 링크와 끝단 표시는 set_joints()로 자세를 바꾼다."""

    def __init__(self, tool: np.ndarray | None = None) -> None:
        import open3d as o3d

        self.o3d = o3d
        data = np.load(MODEL_PATH)
        self.dh = data["dh"]
        self.tool = np.eye(4) if tool is None else tool  # 플랜지 → 끝단(TCP)
        self.moving = []  # (물체, 붙은 링크 번호, 링크에서 본 점, 링크에서 본 법선)
        self.fixed = [self._floor()]
        for i in range(7):
            mesh = self._mesh(data[f"v{i}"], data[f"f{i}"], ROBOT_COLOR)
            self._attach(mesh, i)
        if np.linalg.norm(self.tool[:3, 3]) > 1.0:
            self._attach(self._moved(o3d.geometry.TriangleMesh.create_sphere(6.0, 12), self.tool, GRAY), 6)

    def _mesh(self, vertices, triangles, color):
        mesh = self.o3d.geometry.TriangleMesh(self.o3d.utility.Vector3dVector(np.asarray(vertices, dtype=float)), self.o3d.utility.Vector3iVector(triangles))
        mesh.paint_uniform_color(color)
        mesh.compute_vertex_normals()
        return mesh

    def _moved(self, mesh, matrix: np.ndarray, color):
        mesh.transform(matrix)
        mesh.paint_uniform_color(color)
        mesh.compute_vertex_normals()
        return mesh

    def _attach(self, geometry, link: int) -> None:
        is_mesh = hasattr(geometry, "vertices")
        points = np.asarray(geometry.vertices if is_mesh else geometry.points).copy()
        normals = np.asarray(geometry.vertex_normals).copy() if is_mesh else None
        self.moving.append((geometry, link, points, normals))

    def _floor(self):
        floor = self.o3d.geometry.TriangleMesh.create_box(800.0, 800.0, 2.0)
        return self._moved(floor, pose_matrix((-400.0, -400.0, -2.0, 0, 0, 0)), FLOOR_COLOR)

    def add_tool_shape(self, mesh, color) -> None:
        """플랜지에 붙어 같이 움직이는 모양을 더한다(플랜지 좌표, mm). 창을 띄우기 전에 부른다."""
        mesh.paint_uniform_color(color)
        mesh.compute_vertex_normals()
        self._attach(mesh, 6)

    def tool_point(self, joints_deg) -> np.ndarray:
        """그 관절값에서 끝단(TCP)의 자리(mm)."""
        return (link_frames(self.dh, joints_deg)[6] @ self.tool)[:3, 3]

    def set_joints(self, joints_deg) -> None:
        frames = link_frames(self.dh, joints_deg)
        for geometry, link, points, normals in self.moving:
            r, t = frames[link][:3, :3], frames[link][:3, 3]
            placed = self.o3d.utility.Vector3dVector(points @ r.T + t)
            if normals is None:
                geometry.points = placed
            else:
                geometry.vertices = placed
                geometry.vertex_normals = self.o3d.utility.Vector3dVector(normals @ r.T)

    def add_dots(self, points, color, radius: float = 2.5) -> None:
        """점들을 작은 공으로 그린다(끝단이 가는 길)."""
        dots = self.o3d.geometry.TriangleMesh()
        for point in points:
            ball = self.o3d.geometry.TriangleMesh.create_sphere(radius, 6)
            ball.translate(point)
            dots += ball
        dots.paint_uniform_color(color)
        dots.compute_vertex_normals()
        self.fixed.append(dots)

    def add_axes(self) -> None:
        """로봇 받침 좌표계: 빨강 X, 초록 Y, 파랑 Z."""
        self.fixed.append(self.o3d.geometry.TriangleMesh.create_coordinate_frame(size=220.0))

    def add_path(self, path, color=ACCENT) -> None:
        """관절값 목록을 따라 끝단이 가는 길과 끝 자리를 그린다."""
        points = [self.tool_point(joints) for joints in path]
        keep = [points[0]]
        for point in points[1:]:
            if np.linalg.norm(point - keep[-1]) >= 6.0:
                keep.append(point)
        self.add_dots(keep, color)
        self.add_dots([points[-1]], color, 7.0)

    def geometries(self) -> list:
        return self.fixed + [item[0] for item in self.moving]


PRACTICE_SEEDS = [(q1, -90.0, 90.0, -90.0, -90.0, 0.0) for q1 in (180.0, 90.0, 0.0, -90.0)]  # 연습 로봇의 관절값을 찾기 시작할 자세
KEY_MOVES = {262: (1, 0, 0), 263: (-1, 0, 0), 265: (0, 1, 0), 264: (0, -1, 0), 266: (0, 0, 1), 267: (0, 0, -1)}  # → ← ↑ ↓ PageUp PageDown


def pose6(pose) -> tuple[float, ...]:
    """robot_io.Pose → 자세 숫자 6개."""
    return (pose.x_mm, pose.y_mm, pose.z_mm, *pose.rotation_deg)


def gap_text(gap: tuple[float, float, float]) -> str:
    return f"시뮬레이션 모델과 로봇의 플랜지 차이: 옆으로 {gap[0]:.1f} mm, 앞뒤로 {gap[1]:.1f} mm, 방향 {gap[2]:.1f}° (허용 {GAP_SIDE_MM:g} mm, {GAP_DEPTH_MM:g} mm, {GAP_ANGLE_DEG:g}°)"


def practice_joints(dh: np.ndarray, pose, near=None):
    """연습 로봇: 끝단이 pose(robot_io.Pose)에 오는 관절값(°). near가 있으면 그 관절값에서 가까운 답을 먼저 찾는다. 없으면 None."""
    flange = pose_matrix(pose6(pose))
    for seed in ([near] if near is not None else []) + PRACTICE_SEEDS:
        joints = solve(dh, seed, flange)
        if joints is not None:
            return joints
    return None


class Preview:
    """움직이기 전에 화면 속 로봇으로 먼저 보여 준다.

    실제 로봇은 로봇이 준 관절값으로 그린다. 그 관절값으로 계산한 플랜지가 로봇이 준 플랜지와 다르면
    모델이 이 로봇과 맞지 않는 것이므로 그리지 않는다. 연습 로봇은 관절값이 없어서 끝단 자리에서 거꾸로 구한다.
    """

    def __init__(self, real: bool) -> None:
        self.real = real
        self.dh = load_dh()
        self.joints = None  # 연습 로봇의 관절값

    def read(self, robot, tell: bool = True):
        """(관절값, 플랜지에서 본 끝단) 또는 None(그릴 수 없다). tell이 False면 그릴 수 없는 이유를 출력하지 않는다."""
        tcp = pose_matrix(pose6(robot.tool_pose()))
        if not self.real:
            self.joints = practice_joints(self.dh, robot.tool_pose(), self.joints)
            if self.joints is None:
                if tell:
                    print("시뮬레이션: 화면 속 로봇의 팔이 지금 자리에 닿지 않아 그리지 않습니다.")
                return None
            return self.joints, np.eye(4)
        joints, flange = robot.joints_deg(), pose6(robot.flange_pose())
        gap = model_gap(self.dh, joints, flange)
        if not gap_ok(gap):
            if tell:
                print(gap_text(gap))
                print("모델이 이 로봇과 맞지 않아 시뮬레이션 창을 띄우지 않습니다. 담당자에게 알리세요.")
            return None
        return np.array(joints), np.linalg.inv(pose_matrix(flange)) @ tcp

    def line_path(self, robot, target):
        """지금 자리에서 target(robot_io.Pose)까지 곧게 가는 (관절값 목록, 플랜지에서 본 끝단). 그릴 수 없으면 None."""
        state = self.read(robot)
        if state is None:
            return None
        joints, tool = state
        path = linear_path(self.dh, joints, pose_matrix(pose6(target)) @ np.linalg.inv(tool))
        if path is None:
            print("시뮬레이션: 화면 속 로봇은 이 자리까지 곧게 가지 못합니다(팔이 닿지 않거나 관절이 갑자기 크게 도는 자리).")
            return None
        return path, tool

    def show_now(self, robot, title: str) -> bool:
        """지금 자세를 창으로 보여 준다."""
        state = self.read(robot)
        if state is None:
            return False
        scene = Scene(state[1])
        scene.add_axes()
        return play(scene, [[state[0]]], title)

    def show_line(self, robot, target, title: str) -> bool:
        """지금 자리에서 target까지 직선 이동을 창으로 보여 준다. 창을 닫으면 돌아온다."""
        found = self.line_path(robot, target)
        if found is None:
            return False
        scene = Scene(found[1])
        scene.add_axes()
        scene.add_path(found[0])
        return play(scene, [found[0]], title)

    def drive(self, robot, plan, act, title: str) -> bool:
        """방향키 창을 띄운다. plan(방향)과 act()는 drive()에 그대로 넘긴다."""
        state = self.read(robot)
        if state is None:
            return False
        scene = Scene(state[1])
        scene.add_axes()
        return drive(scene, state[0], plan, act, title)

    def show_both(self, robot, target, joints_to, title: str, joint_first: bool) -> bool:
        """같은 목표로 가는 직선 이동과 관절 이동을 차례로 보여 준다. 먼저 보여 주는 쪽이 주황, 다른 쪽이 회색이다."""
        found = self.line_path(robot, target)
        if found is None:
            return False
        line, tool = found
        joint = joint_path(line[0], line[-1] if joints_to is None else joints_to)
        first, second = (joint, line) if joint_first else (line, joint)
        scene = Scene(tool)
        scene.add_axes()
        scene.add_path(second, GRAY)
        scene.add_path(first, ACCENT)
        return play(scene, [first, second], title)

    def plan_paths(self, robot, targets, tell: bool = True):
        """지금 자리에서 targets(robot_io.Pose 여러 개)를 차례로 곧게 잇는 (구간마다의 관절값 목록, 플랜지에서 본 끝단, 끝까지 갔는지).

        곧게 가지 못하는 구간이 나오면 그 구간은 갈 수 있는 데까지만 넣고 멈춘다. 그릴 수 없으면 None."""
        state = self.read(robot, tell)
        if state is None:
            return None
        joints, tool = state
        back = np.linalg.inv(tool)
        paths = []
        for target in targets:
            path, done = linear_steps(self.dh, joints, pose_matrix(pose6(target)) @ back)
            paths.append(path)
            if not done:
                return paths, tool, False
            joints = path[-1]
        return paths, tool, True

    def show_paths(self, paths, tool, title: str) -> bool:
        """plan_paths()가 준 구간들을 처음부터 끝까지 이어서 창으로 보여 준다."""
        scene = Scene(tool)
        scene.add_axes()
        for path in paths:
            scene.add_path(path)
        return play(scene, paths, title)


def _window(scene: Scene, title: str, visible: bool = True, keys: bool = False):
    """창을 만들고 물체를 넣는다. 창을 만들지 못하면(그래픽 드라이버, 원격 접속) None."""
    if visible and not SHOW:
        print("시뮬레이션 창을 끈 상태라 창을 띄우지 않습니다(SIM_WINDOW = False).")
        return None
    o3d = scene.o3d
    window = o3d.visualization.VisualizerWithKeyCallback() if keys else o3d.visualization.Visualizer()
    if not window.create_window(window_name=title, width=1000, height=760, visible=visible):
        print("시뮬레이션 창을 만들지 못했습니다. 창 없이 이어 갑니다.")
        return None
    for geometry in scene.geometries():
        window.add_geometry(geometry)
    view = window.get_view_control()
    view.set_lookat((170.0, 60.0, 200.0))
    view.set_front((0.75, -0.95, 0.55))
    view.set_up((0.0, 0.0, 1.0))
    view.set_zoom(0.58)
    return window


def _redraw(window, scene: Scene, joints_deg) -> None:
    scene.set_joints(joints_deg)
    for geometry, *_ in scene.moving:
        window.update_geometry(geometry)
    window.update_renderer()


def frames_of(paths) -> list:
    """관절값 목록 여러 개를 차례로 보여 줄 화면 순서. 목록마다 처음과 끝에서 잠깐 멈춘다."""
    shown = []
    for path in paths:
        shown += [path[0]] * HOLD_FRAMES[0] + list(path) + [path[-1]] * HOLD_FRAMES[1]
    return shown


def play(scene: Scene, paths, title: str) -> bool:
    """창을 띄워 paths(관절값 목록 여러 개)를 되풀이해 보여 준다. 창을 닫거나 Q를 누르면 돌아온다. 창을 못 띄우면 False."""
    shown = frames_of(paths)
    window = _window(scene, title)
    if window is None:
        return False
    print("시뮬레이션 창을 띄웠습니다. 다 봤으면 창을 닫으세요(Q).")
    i = 0
    while window.poll_events():
        _redraw(window, scene, shown[i])
        time.sleep(FRAME_S)
        i = (i + 1) % len(shown)
    window.destroy_window()
    return True


def play_steps(scene: Scene, paths, names, title: str) -> bool:
    """창을 띄워 paths를 구간 하나씩 되풀이해 보여 준다. Space나 →는 다음 구간, ←는 앞 구간이다. 창을 닫거나 Q를 누르면 돌아온다. 창을 못 띄우면 False."""
    window = _window(scene, title, keys=True)
    if window is None:
        return False
    turns = []
    for key, turn in ((32, 1), (262, 1), (263, -1)):  # Space, →, ←
        window.register_key_callback(key, lambda _window, t=turn: turns.append(t) or False)
    print("시뮬레이션 창을 띄웠습니다. Space나 →를 누르면 다음 구간, ←는 앞 구간입니다. 다 봤으면 창을 닫으세요(Q).")
    step, shown, i = -1, [], 0
    turns.append(1)  # 첫 구간부터 보여 준다
    while window.poll_events():
        if turns:
            step = min(len(paths) - 1, max(0, step + turns[0]))
            turns.clear()  # 그리는 동안 쌓인 입력은 버린다
            shown, i = frames_of([paths[step]]), 0
            print(f"  시뮬레이션 {step + 1}/{len(paths)}: {names[step]}")
        _redraw(window, scene, shown[i])
        time.sleep(FRAME_S)
        i = (i + 1) % len(shown)
    window.destroy_window()
    return True


def _key_queue(window) -> list:
    """누른 방향키가 차례로 쌓이는 목록. 키를 누르고 있으면 되풀이해 쌓인다."""
    pressed = []
    for key, direction in KEY_MOVES.items():
        window.register_key_callback(key, lambda _window, d=direction: pressed.append(d) or False)
    return pressed


def _act_pumping(window, act) -> None:
    """act()를 다른 스레드에서 돌리고, 끝날 때까지 창이 입력에 응답하게 둔다. act()가 낸 오류는 여기서 다시 난다.

    로봇이 움직이는 동안 창이 멈춰 있으면 Windows가 창을 「응답 없음」으로 바꾼다."""
    with ThreadPoolExecutor(max_workers=1) as pool:
        moving = pool.submit(act)
        while not moving.done():
            window.poll_events()
            window.update_renderer()
            time.sleep(FRAME_S)
        moving.result()


def drive(scene: Scene, joints_deg, plan, act, title: str) -> bool:
    """방향키 창. 키를 누를 때마다 plan(방향)이 준 관절값 목록을 따라 그린 뒤 act()를 부른다. plan이 None을 주면 그대로 둔다.

    방향은 (x, y, z) 가운데 하나가 +1이나 -1이다: → ← 는 X, ↑ ↓ 는 Y, PageUp PageDown 은 Z.
    """
    window = _window(scene, title, keys=True)
    if window is None:
        return False
    pressed = _key_queue(window)
    print("방향키 창을 띄웠습니다. → ← 는 X, ↑ ↓ 는 Y, PageUp PageDown 은 Z. 끝내려면 창을 닫으세요(Q).")
    _redraw(window, scene, joints_deg)
    while window.poll_events():
        if not pressed:
            window.update_renderer()
            time.sleep(FRAME_S)
            continue
        path = plan(pressed[0])
        for joints in path or []:
            _redraw(window, scene, joints)
            window.poll_events()
        if path is not None:
            _act_pumping(window, act)
        pressed.clear()  # 움직이는 동안 쌓인 입력은 버린다
    window.destroy_window()
    return True


def save_pictures(scene: Scene, joints_list, paths_png) -> None:
    """창을 띄우지 않고 관절값마다 그림 파일로 저장한다(확인용)."""
    window = _window(scene, "robot_view", visible=False)
    for joints, path in zip(joints_list, paths_png):
        _redraw(window, scene, joints)
        window.poll_events()
        window.capture_screen_image(str(path), do_render=True)
    window.destroy_window()
