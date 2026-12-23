"""gripper — 그리퍼 DO 신호. 실제 그리퍼는 JRT JEGK-4276P(3지 전동 그리퍼)다.

  grip()     닫기 = 물체를 잡는다. OPEN_DO 끔 → CLOSE_DO 켬
  release()  열기 = 물체를 놓는다. CLOSE_DO 끔 → OPEN_DO 켬
- JEGK는 그리퍼 입력 4개의 켬·끔 조합으로 미리 저장한 위치를 부른다. 출하 설정은 입력 1 = 다 열기(대기 1), 입력 3 = 닫기(파지 1)다.
  그래서 DO 하나를 끄는 것으로는 열리지 않는다. 입력이 모두 꺼지면 「명령 없음」이다 [확인 필요: JEGK 전용 신호표를 못 찾아 같은 회사 공통 매뉴얼로 읽었다]
- 두 DO를 함께 켜지 않는다(입력 1·3이 함께 켜지면 파지 3이라는 다른 명령이다 [확인 필요: 공통 매뉴얼 조합표]). 그래서 켜기 전에 다른 쪽을 먼저 끈다.
  그 사이 잠깐 두 입력이 모두 꺼지는데, JEGK가 이것을 「명령 없음」으로 읽고 무시하는지는 [확인 필요]다
- 신호를 동작 끝까지 켜 두어야 하는지(레벨) 한 번만 주면 되는지(펄스)는 자료에 없다 [확인 필요]. 둘 다에서 동작하도록 켠 DO는 다음 명령까지 켜 둔다
- 그리퍼의 완료·에러 출력(대기 완료, 파지 완료, 에러)은 아직 읽지 않는다. 펜던트 브리지에 DI 읽기가 없어서 GRIP_WAIT_S만큼 기다린다
- FakeGripper: 연습 그리퍼. 화면에 출력만 한다. 「DO 켬(닫기)·DO 끔(열기)」은 닫기·열기 명령을 줄여 쓴 말이다
- RealGripper: 실제 HCR-3A 컨트롤러 일반 DO. 로봇과 같은 브리지 연결(robot.set_do)로 켜고 끈다. 펜던트 스크립트는 PC에 한 번만 접속하므로 DO용 연결을 따로 열지 않는다
- JAW_OPEN_DIAMETER_MM, JAW_THICK_MM, JAW_WIDTH_MM: 턱 치수. 집기 전 검사(grasp_check.py)가 턱이 내려갈 자리를 정할 때 쓴다. 비우면(None) 실제 장비에서 실행하지 않는다
- GRIP_DEPTH_MM, JAW_LENGTH_MM: 물체를 집으려고 손가락 끝을 윗면 아래로 내리는 깊이와 그 한계. pick_place.py와 앱이 grasp_check.checked_depth()로 검사한다
OPEN_DO·CLOSE_DO가 비었거나 같거나, GRIP_WAIT_S가 JEGK_MOVE_S보다 짧거나, robot.json의 tool_offset_mm이 0이면 실제 장비에서 실행하지 않는다.
"""

from typing import Protocol

OPEN_DO: int | None = 0  # 그리퍼 입력 1(다 열기)에 물린 컨트롤러 일반 DO 번호(0~7). 담당자가 알려 주는 번호를 넣는다 (시작 전에 받는다)
CLOSE_DO: int | None = 2  # 그리퍼 입력 3(닫기)에 물린 컨트롤러 일반 DO 번호(0~7). OPEN_DO와 달라야 한다
GRIP_WAIT_S = 1.3  # DO를 바꾼 뒤 다음 이동까지 기다리는 시간(s). 0.5는 연습 가정값이다. 실제 장비에서는 JEGK_MOVE_S 이상으로 바꾼다
FAKE_CLOSE_S = 0.4  # 연습 그리퍼가 DO를 바꾼 뒤 다 닫히거나 열리는 데 걸린다고 가정한 시간(s). 강의용 가정이고 실제 그리퍼의 값이 아니다. GRIP_WAIT_S가 이보다 짧으면 연습 그리퍼가 경고한다
JEGK_MOVE_S = 1.3  # JEGK가 끝에서 끝까지 여닫는 시간(s). 76 mm ÷ (75.8 mm/s × 출하 속도 80%) = 1.25 s를 올림 [계산: 사양값, 실측 전]
JAW_OPEN_DIAMETER_MM: float | None = 111.9  # 다 벌렸을 때 세 턱 안쪽 면에 닿는 원의 지름(mm). JRT 2D 도면 JEGK-4276-241001ASSY의 반지름 55.94. 턱에 부품을 덧붙였으면 단 상태에서 재서 바꾼다
JAW_THICK_MM: float | None = 8.0  # 턱 두께(mm). 물체 가운데에서 바깥 방향. 같은 도면
JAW_WIDTH_MM: float | None = 14.0  # 턱 폭(mm). 턱이 움직이는 방향에 직각. 같은 도면
JAW_CLOSED_DIAMETER_MM: float | None = 35.0  # 다 닫았을 때 세 턱 안쪽 면에 닿는 원의 지름(mm). 같은 도면의 반지름 17.5. 턱에 부품을 덧붙였으면 단 상태에서 재서 바꾼다
GRIP_DEPTH_MM: float | None = 18.0  # 조 설정. 2번·5번에서 손가락 끝이 윗면 아래로 내려가는 깊이(mm). None이면 윗면 위 DOWN_MM에서 닫아 물체를 집지 않는다. 물체 높이 − 5 mm보다 깊거나 JAW_LENGTH_MM 이상이면 움직이기 전에 멈춘다. 앱은 이 값이 아니라 pick_settings.json의 GRIP_DEPTH_MM을 읽는다
JAW_LENGTH_MM: float | None = 38.0  # 벌린 턱 끝에서 그 위로 가장 먼저 걸리는 곳(턱 받침이나 그리퍼 몸체 밑면)까지(mm). 실제 장비에서 자로 재서 넣는다. 도면으로는 턱 막대가 턱 받침 위로 28 mm 나와 있다 [확인 필요: 실측]. 비어 있으면 실제 장비에서 윗면 아래로 내려가지 않는다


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


class RealGripper:
    """실제 JEGK. 로봇 연결(robot)의 set_do로 HCR-3A 컨트롤러 일반 DO 두 개(열기·닫기)를 바꾼다.

    grip, release는 DO를 바꾼 뒤 바로 돌아온다. 기다리는 시간은 pick_place.py가 GRIP_WAIT_S로 정한다.
    disconnect는 DO를 바꾸지 않는다. pick_place.py는 이동 중 멈춘 뒤에도 finally에서 disconnect를 부른다.
    robot은 pick_place.py가 gripper보다 오래 열어 둔다(robot.close가 gripper.disconnect 뒤에 온다).
    """

    def __init__(self, robot, open_do: int, close_do: int) -> None:
        self._robot = robot
        self._open_do, self._close_do = open_do, close_do

    def grip(self) -> None:
        self._robot.set_do(self._open_do, 0)
        self._robot.set_do(self._close_do, 1)

    def release(self) -> None:
        self._robot.set_do(self._close_do, 0)
        self._robot.set_do(self._open_do, 1)

    def disconnect(self) -> None:
        pass

    def settled(self, wait_s: float) -> bool:
        """wait_s가 JEGK가 끝에서 끝까지 여닫는 시간(사양 계산값) 이상인가. 완료 신호(DI)는 아직 읽지 않는다."""
        return wait_s >= JEGK_MOVE_S


def connect_gripper(real: bool, limits, robot) -> Gripper:
    """real이 아니면 연습 그리퍼(robot은 쓰지 않는다). 실제 장비면 robot과 같은 연결로 DO를 바꾼다. 아래 값이 맞지 않으면 실제 장비 DO를 바꾸지 않는다."""
    if not real:
        print("연습 그리퍼로 실행합니다. 실제 장비 DO 신호는 바뀌지 않습니다.")
        return FakeGripper()
    if limits.practice:
        raise SystemExit("robot.json이 연습 파일입니다. src/calibration 폴더에서 python save_home.py real을 실행해 실제 장비 파일로 바꾸세요.")
    if OPEN_DO is None or CLOSE_DO is None:
        raise SystemExit("gripper_io.py의 OPEN_DO 또는 CLOSE_DO가 비어 있습니다. 담당자에게 그리퍼 입력 1(열기)·3(닫기)에 물린 DO 번호를 받아 넣으세요.")
    if OPEN_DO == CLOSE_DO:
        raise SystemExit(f"OPEN_DO와 CLOSE_DO가 같은 DO {OPEN_DO}입니다. JEGK는 열기와 닫기가 다른 입력이라 서로 다른 DO 두 개가 필요합니다.")
    if GRIP_WAIT_S < JEGK_MOVE_S:
        raise SystemExit(f"GRIP_WAIT_S {GRIP_WAIT_S:g} s는 JEGK가 다 여닫는 시간 {JEGK_MOVE_S:g} s보다 짧습니다. GRIP_WAIT_S를 {JEGK_MOVE_S:g} 이상으로 바꾸세요.")
    if not limits.tool_offset_mm > 0:
        raise SystemExit("robot.json의 tool_offset_mm이 0입니다. 펜던트 TCP는 0이라, 그리퍼 길이를 넣지 않으면 플랜지를 손가락 끝 자리로 보내 그리퍼가 작업대에 부딪힙니다. 담당자에게 그리퍼 길이를 받아 넣으세요.")
    return RealGripper(robot, OPEN_DO, CLOSE_DO)
