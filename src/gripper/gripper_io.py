"""gripper — 그리퍼 DO 신호. 실제 그리퍼는 JRT JEGK-4276P(3지 전동 그리퍼)다.

  grip()     닫기 = 물체를 잡는다. 파지 위치 번호(GRIP_PRESET)의 신호 조합을 켠다
  release()  열기 = 물체를 놓는다. 대기 위치 번호(WAIT_PRESET)의 신호 조합을 켠다
- JEGK는 그리퍼 입력 4개의 켬·끔 조합으로 미리 저장한 위치 번호(대기 1~5, 파지 1~10)를 부른다. 조합은 JRT 신호조합표(WAIT_SIGNALS, GRIP_SIGNALS)이고 교실 JEGK에서 맞는 것을 담당자가 확인했다.
  그래서 DO 하나를 끄는 것으로는 열리지 않는다. 입력이 모두 꺼지면 「명령 없음」이다 [확인 필요]
- 잡는 세기는 이 파일에 없다. JRT GUI(Gripper System Setup)에서 위치 번호마다 설정위치, 속도(%), 토크(%), 입력시간(ms)을 그리퍼에 저장한다.
  물체마다 세기가 달라야 하면 다른 파지 위치 번호에 저장하고 GRIP_PRESET_BY_CLASS로 물체 이름과 번호를 잇는다
- 그리퍼는 입력이 켜지는 순간(상승 엣지)에만 움직인다(확인함). 켜 둔 시간은 상관없다. JRT GUI는 위치 번호를 저장할 때만 쓰고, 실행 중에 그리퍼를 움직이는 것은 DO다.
- 다른 위치 번호로 갈 때는 언제나 DO 네 개를 모두 끈 다음 새 번호의 DO를 켠다(정함). 두 번호가 같은 DO를 써도 껐다가 켜야 상승 엣지가 생긴다.
  DO는 한 번에 하나씩 바뀐다. 입력 두 개 이상을 켜는 번호(대기 3~5, 파지 3~10)를 쓰면 JRT GUI의 입력시간을 넉넉히 저장한다. 짧으면 먼저 켜진 DO만으로 다른 번호로 움직일 수 있다
- 그리퍼의 완료·에러 출력(대기 완료, 파지 완료, 에러)은 아직 읽지 않는다. 펜던트 브리지에 DI 읽기가 없어서 GRIP_WAIT_S만큼 기다린다
- FakeGripper: 연습 그리퍼. 화면에 출력만 한다. 「DO 켬(닫기)·DO 끔(열기)」은 닫기·열기 명령을 줄여 쓴 말이다
- RealGripper: 실제 HCR-3A 컨트롤러 일반 DO. 로봇과 같은 브리지 연결(robot.set_do)로 켜고 끈다. 펜던트 스크립트는 PC에 한 번만 접속하므로 DO용 연결을 따로 열지 않는다
- JAW_OPEN_DIAMETER_MM, JAW_THICK_MM, JAW_WIDTH_MM: 턱 치수. 집기 전 검사(grasp_check.py)가 턱이 내려갈 자리를 정할 때 쓴다. 비우면(None) 실제 장비에서 실행하지 않는다
- GRIP_DEPTH_MM, JAW_LENGTH_MM: 물체를 집으려고 손가락 끝을 윗면 아래로 내리는 깊이와 그 한계. pick_place.py와 앱이 grasp_check.checked_depth()로 검사한다
GRIPPER_DOS가 서로 다른 DO 번호 네 개가 아니거나, 위치 번호가 범위 밖이거나, GRIP_WAIT_S가 JEGK_MOVE_S보다 짧거나, robot.json의 tool_offset_mm이 0이면 실제 장비에서 실행하지 않는다.
"""

import time
from typing import Protocol

GRIPPER_DOS: tuple[int, int, int, int] | None = (1, 0, 2, 3)  # 우리 장비는 OUT-1 선이 DO 1에, OUT-2 선이 DO 0에 꽂혀 있어 (1, 0)으로 둔다(12/30 제어기 사진으로 확인. OUT-3은 DO 2, OUT-4는 DO 3, OUT-5는 DO 4인데 그리퍼 입력은 4개라 쓰지 않는다). 배선을 바로잡으면 (0, 1, 2, 3)으로 되돌린다. 그리퍼 입력 1~4에 물린 컨트롤러 일반 DO 번호(0~7) 네 개. 기본 배선은 (0, 1, 2, 3)이다 (시작 전에 넣는다)
WAIT_PRESET = 2  # 2번으로만 벌린다. 12/30 13:34 대기 1번 신호로는 잡은 테이프를 놓지 못했다(신호는 세 번 보냄). 2번은 그날 오전까지 늘 쓰던 선(DO 0)이다. 열 때 부르는 대기 위치 번호(1~5). JRT GUI의 「대기위치 n」
GRIP_PRESET = 1  # 닫을 때 부르는 파지 위치 번호(1~10). JRT GUI의 「파지위치 n」에 물체에 맞는 속도와 토크를 저장한다
OFFSET_ADD_BY_CLASS: dict[str, tuple[float, float]] = {"타이레놀": (0.0, 18.0)}  # offset.json 보정 뒤 물체별로 더 옮길 X, Y(mm). 키가 다른 물체는 보정이 다를 수 있다. +Y로 더 가려면 Y를 +로
GRIP_SHIFT_BY_CLASS: dict[str, float] = {"타이레놀": 6.5}  # 긴 물체를 턱 하나/턱 둘로 나눠 물 때 그리퍼 가운데를 옮길 거리(mm). 짧은 변 폭 ÷ 6 (타이레놀 39 mm)
GRIP_PRESET_BY_CLASS: dict[str, int] = {"타이레놀": 2}  # 물체 이름마다 다른 파지 위치 번호. 예: {"cup": 2}. 여기 없는 이름은 GRIP_PRESET을 쓴다
WAIT_SIGNALS = {1: (1, 0, 0, 0), 2: (0, 1, 0, 0), 3: (1, 1, 0, 0), 4: (1, 1, 1, 0), 5: (1, 1, 1, 1)}  # JRT 신호조합표. 대기 위치 번호: 그리퍼 입력 1~4 (1 = 켬)
GRIP_SIGNALS = {  # JRT 신호조합표. 파지 위치 번호: 그리퍼 입력 1~4 (1 = 켬)
    1: (0, 0, 1, 0), 2: (0, 0, 0, 1), 3: (1, 0, 1, 0), 4: (1, 0, 0, 1), 5: (0, 1, 1, 0),
    6: (0, 1, 0, 1), 7: (0, 0, 1, 1), 8: (1, 1, 0, 1), 9: (1, 0, 1, 1), 10: (0, 1, 1, 1),
}
GRIP_WAIT_S = 3.0  # DO를 바꾼 뒤 다음 이동까지 기다리는 시간(s). 0.5는 연습 가정값이다. 실제 장비에서는 JEGK_MOVE_S 이상으로 바꾼다. JRT GUI에서 속도를 낮춘 위치 번호를 쓰면 76 ÷ (75.8 × 속도 비율)초 이상으로 더 늘린다
FAKE_CLOSE_S = 0.4  # 연습 그리퍼가 DO를 바꾼 뒤 다 닫히거나 열리는 데 걸린다고 가정한 시간(s). 강의용 가정이고 실제 그리퍼의 값이 아니다. GRIP_WAIT_S가 이보다 짧으면 연습 그리퍼가 경고한다
JEGK_MOVE_S = 1.3  # JEGK가 끝에서 끝까지 여닫는 시간(s). 76 mm ÷ (75.8 mm/s × 출하 속도 80%) = 1.25 s를 올림 [계산: 사양값, 실측 전]
GRIP_DEPTH_BY_CLASS: dict[str, float] = {"테이프": 18.0, "타이레놀": 28.0}  # 물체 이름마다 다른 집는 깊이(mm). 예: {"상자": 15.0, "원통": 23.0}. 여기 없는 이름은 GRIP_DEPTH_MM(앱은 pick_settings.json의 값)을 쓴다
JAW_OPEN_DIAMETER_MM: float | None = 81.5  # 대기 2번(43.7 mm)으로 벌렸을 때 세 턱 안쪽 면에 닿는 원의 지름(mm). 12/30 실측: 타이어(67.5 mm)와 틈이 한쪽 약 7 mm. 끝까지 벌리면 도면으로 111.9 mm다. 턱에 부품을 덧붙였으면 단 상태에서 재서 바꾼다
JAW_THICK_MM: float | None = 8.0  # 턱 두께(mm). 물체 가운데에서 바깥 방향. 같은 도면
JAW_WIDTH_MM: float | None = 14.0  # 턱 폭(mm). 턱이 움직이는 방향에 직각. 같은 도면
JAW_CLOSED_DIAMETER_MM: float | None = 35.0  # 다 닫았을 때 세 턱 안쪽 면에 닿는 원의 지름(mm). 같은 도면의 반지름 17.5. 턱에 부품을 덧붙였으면 단 상태에서 재서 바꾼다
GRIP_DEPTH_MM: float | None = 18.0  # 조 설정. 2번·5번에서 손가락 끝이 윗면 아래로 내려가는 깊이(mm). None이면 윗면 위 DOWN_MM에서 닫아 물체를 집지 않는다. 물체 높이 − 5 mm보다 깊거나 JAW_LENGTH_MM 이상이면 움직이기 전에 멈춘다. 앱은 이 값이 아니라 pick_settings.json의 GRIP_DEPTH_MM을 읽는다
JAW_LENGTH_MM: float | None = 38.0  # 벌린 턱 끝에서 그 위로 가장 먼저 걸리는 곳(턱 받침이나 그리퍼 몸체 밑면)까지(mm). 실제 장비에서 자로 재서 넣는다. 도면으로는 턱 막대가 턱 받침 위로 28 mm 나와 있다 [확인 필요: 실측]. 비어 있으면 실제 장비에서 윗면 아래로 내려가지 않는다


def grip_depth(name: str, default: float | None) -> float | None:
    """물체 이름의 집는 깊이. GRIP_DEPTH_BY_CLASS에 없으면 default. gripper pick_place.py와 앱이 함께 쓴다."""
    return GRIP_DEPTH_BY_CLASS.get(name, default)


class Gripper(Protocol):
    def grip(self) -> None: ...
    def release(self) -> None: ...
    def disconnect(self) -> None: ...
    def settled(self, wait_s: float) -> bool: ...


class FakeGripper:
    """연습 그리퍼. 아무 신호도 바꾸지 않는다."""

    def grip(self) -> None:
        print("연습 그리퍼: DO 켬 (닫기)")

    def release(self) -> None:
        print("연습 그리퍼: DO 끔 (열기)")

    def disconnect(self) -> None:
        pass

    def settled(self, wait_s: float) -> bool:
        """DO를 바꾼 뒤 wait_s만 기다렸을 때 연습 그리퍼가 다 닫히거나 열렸는가."""
        return wait_s >= FAKE_CLOSE_S


DO_GAP_S = 0.3  # DO를 끈 뒤 새 조합을 켜기까지 기다리는 시간(s)
DO_STEP_S = 0.8  # 파지 3·4·8·9번처럼 DO 0과 다른 DO를 함께 켜는 번호에서, DO 0을 켠 뒤 다음 DO를 켜기까지 기다리는 시간(s). DO 0만 켜진 순간은 대기 1(벌리기)과 같은 신호라서, 그 명령이 끝난 다음에 나머지를 켠다. 실제 장비 확인 전 값
RELEASE_RESEND = True  # 열기 신호를 한 번 더 보낼지
DO_HOLD_S = 0.5  # 열기 신호를 다시 보내기 전 기다리는 시간(s)


class RealGripper:
    """실제 JEGK. 로봇 연결(robot)의 set_do로 HCR-3A 컨트롤러 일반 DO 네 개(그리퍼 입력 1~4)를 위치 번호의 신호 조합으로 맞춘다.

    grip, release는 DO를 바꾼 뒤 바로 돌아온다. 기다리는 시간은 pick_place.py가 GRIP_WAIT_S로 정한다.
    disconnect는 DO를 바꾸지 않는다. pick_place.py는 이동 중 멈춘 뒤에도 finally에서 disconnect를 부른다.
    robot은 pick_place.py가 gripper보다 오래 열어 둔다(robot.close가 gripper.disconnect 뒤에 온다).
    """

    def __init__(self, robot, dos: tuple[int, ...], wait_preset: int, grip_preset: int) -> None:
        self._robot, self._dos = robot, dos
        self._wait, self._grip = WAIT_SIGNALS[wait_preset], GRIP_SIGNALS[grip_preset]
        self._now: list[int | None] = [None] * len(dos)  # 이 연결에서 마지막으로 보낸 값. 처음에는 모르므로 네 개를 다 보낸다

    def _send(self, signals: tuple[int, ...]) -> None:
        """켜져 있거나 상태를 모르는 DO를 모두 끈 다음 signals에서 1인 DO를 켠다. 이미 signals와 같으면 보내지 않는다."""
        if self._now == list(signals):
            return
        # 끄고 켜는 사이에 간격을 둔다. 바로 이어 보내면 그리퍼가 새 조합의 상승 엣지를 놓칠 때가 있다
        offs = [(i, 0) for i, now in enumerate(self._now) if now != 0]
        for i, value in offs:
            self._robot.set_do(self._dos[i], value)
            self._now[i] = value
        if offs:
            time.sleep(DO_GAP_S)
        # [수정] 기존: 켤 DO를 쉬지 않고 이어서 켬 → 변경: 앞의 신호가 대기 1과 같으면 DO_STEP_S만큼 기다린 뒤 나머지를 켬
        # 이유: DO는 하나씩만 바뀐다. 파지 3번(DO 0, 2)은 DO 0만 켜진 순간 대기 1로 읽혀 닫히지 않을 수 있다
        ons = [i for i, on in enumerate(signals) if on]
        for n, i in enumerate(ons):
            self._robot.set_do(self._dos[i], 1)  # 브리지가 바꿨다고 답한 뒤에 돌아온다
            self._now[i] = 1
            if n == 0 and len(ons) > 1 and signals in GRIP_SIGNALS.values() and i == 0:
                time.sleep(DO_STEP_S)

    def grip(self) -> None:
        self._send(self._grip)

    def release_once(self) -> None:
        """시작할 때처럼 이미 열려 있을 때는 재전송 없이 한 번만 보낸다."""
        self._send(self._wait)

    def release(self) -> None:
        self._send(self._wait)
        if not RELEASE_RESEND:  # settings.json에서 끌 수 있다
            return
        time.sleep(DO_HOLD_S)  # 한 번 더 보낸다(놓칠 때 대비). 이미 열렸으면 그대로다
        self._now = [None] * len(self._dos)
        self._send(self._wait)

    def disconnect(self) -> None:
        pass

    def settled(self, wait_s: float) -> bool:
        """wait_s가 JEGK가 끝에서 끝까지 여닫는 시간(사양 계산값) 이상인가. 완료 신호(DI)는 아직 읽지 않는다."""
        return wait_s >= JEGK_MOVE_S


def _settings_problem() -> str | None:
    """GRIPPER_DOS나 위치 번호를 쓸 수 없으면 그 이유. 쓸 수 있으면 None."""
    if GRIPPER_DOS is None:
        return "gripper_io.py의 GRIPPER_DOS가 비어 있습니다. 그리퍼 입력 1~4에 물린 DO 번호 네 개를 넣으세요. 기본 배선은 (0, 1, 2, 3)입니다."
    if len(GRIPPER_DOS) != 4 or len(set(GRIPPER_DOS)) != 4 or not all(type(d) is int and 0 <= d <= 7 for d in GRIPPER_DOS):
        return f"GRIPPER_DOS {GRIPPER_DOS}: 서로 다른 DO 번호(0~7) 네 개여야 합니다. 그리퍼 입력 1~4에 물린 순서로 넣으세요."
    if WAIT_PRESET not in WAIT_SIGNALS:
        return f"WAIT_PRESET {WAIT_PRESET}: 대기 위치 번호는 1~5여야 합니다."
    bad = [n for n in (GRIP_PRESET, *GRIP_PRESET_BY_CLASS.values()) if n not in GRIP_SIGNALS]
    if bad:
        return f"GRIP_PRESET과 GRIP_PRESET_BY_CLASS의 파지 위치 번호는 1~10이어야 합니다. 맞지 않는 값: {bad}"
    return None


def _on_dos(signals: tuple[int, ...]) -> str:
    """위치 번호를 부를 때 켜지는 컨트롤러 DO. 예: 「DO 1, 3 켬」. 펜던트 I/O 화면과 견줄 때 쓴다."""
    return f"DO {', '.join(str(do) for do, on in zip(GRIPPER_DOS or (), signals) if on)} 켬"


def connect_gripper(real: bool, limits, robot, name: str | None = None) -> Gripper:
    """real이 아니면 연습 그리퍼(robot은 쓰지 않는다). 실제 장비면 robot과 같은 연결로 DO를 바꾼다. 아래 값이 맞지 않으면 실제 장비 DO를 바꾸지 않는다.

    name은 집을 물체 이름이다. GRIP_PRESET_BY_CLASS에 있으면 그 파지 위치 번호로, 없으면 GRIP_PRESET으로 닫는다."""
    if not real:
        print("연습 그리퍼로 실행합니다. 실제 장비 DO 신호는 바뀌지 않습니다.")
        return FakeGripper()
    if limits.practice:
        raise SystemExit("robot.json이 연습 파일입니다. src/calibration 폴더에서 python save_home.py real을 실행해 실제 장비 파일로 바꾸세요.")
    problem = _settings_problem()
    if problem:
        raise SystemExit(problem)
    if GRIP_WAIT_S < JEGK_MOVE_S:
        raise SystemExit(f"GRIP_WAIT_S {GRIP_WAIT_S:g} s는 JEGK가 다 여닫는 시간 {JEGK_MOVE_S:g} s보다 짧습니다. GRIP_WAIT_S를 {JEGK_MOVE_S:g} 이상으로 바꾸세요.")
    if not limits.tool_offset_mm > 0:
        raise SystemExit("robot.json의 tool_offset_mm이 0입니다. 펜던트 TCP는 0이라, 그리퍼 길이를 넣지 않으면 플랜지를 손가락 끝 자리로 보내 그리퍼가 작업대에 부딪힙니다. 담당자에게 그리퍼 길이를 받아 넣으세요.")
    preset = GRIP_PRESET_BY_CLASS.get(name, GRIP_PRESET)
    if GRIP_PRESET_BY_CLASS and name not in GRIP_PRESET_BY_CLASS:  # 이름을 잘못 적으면 다른 물체의 세기로 잡는다
        print(f"경고: GRIP_PRESET_BY_CLASS에 물체 이름 '{name}'이 없어 GRIP_PRESET {GRIP_PRESET}번으로 잡습니다.")
    print(f"그리퍼 위치 번호: 열 때 대기 {WAIT_PRESET} ({_on_dos(WAIT_SIGNALS[WAIT_PRESET])}), 닫을 때 파지 {preset} ({_on_dos(GRIP_SIGNALS[preset])})" + (f", 물체 이름 '{name}'" if name in GRIP_PRESET_BY_CLASS else ""))
    return RealGripper(robot, GRIPPER_DOS, WAIT_PRESET, preset)


# ---- src/settings.json의 「gripper_io」 값으로 덮어쓴다. 파일이 없으면 이 파일 값 그대로 ----
def _apply_settings() -> None:
    import json as _json
    from pathlib import Path as _Path
    p = _Path(__file__).resolve().parent.parent / "settings.json"
    try:
        cfg = _json.loads(p.read_text(encoding="utf-8")).get("gripper_io", {})
    except (OSError, ValueError):
        return
    for k, v in cfg.items():
        if k in globals():
            globals()[k] = tuple(v) if isinstance(globals()[k], tuple) and isinstance(v, list) else v


_apply_settings()
