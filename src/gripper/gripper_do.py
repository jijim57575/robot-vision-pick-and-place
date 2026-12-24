"""그리퍼 DO만 직접 바꾼다(로봇은 움직이지 않는다). .
실행 (src/gripper, 브리지 켜 둔 상태):
  uv run python gripper_do.py off      DO 네 개(GRIPPER_DOS)를 모두 끈다. JRT GUI로 그리퍼를 조작하기 전에 한다
  uv run python gripper_do.py open     대기 위치 번호(WAIT_PRESET)로 연다
  uv run python gripper_do.py close    파지 위치 번호(GRIP_PRESET)로 닫는다. 이름을 붙이면 GRIP_PRESET_BY_CLASS 번호: close 테이프
pick_place.py는 끝날 때 DO를 그대로 둔다(마지막은 열기 DO가 켜진 상태). 이 상태에서는 GUI의 CLOSE·JOG가 그리퍼 입력과 겹쳐 제대로 안 움직인다.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "calibration"))
import robot_io  # noqa: E402
import gripper_io  # noqa: E402

cmd = sys.argv[1] if len(sys.argv) > 1 else ""
if cmd not in ("off", "open", "close"):
    raise SystemExit(__doc__)
dos = gripper_io.GRIPPER_DOS
if not dos or len(set(dos)) != 4:
    raise SystemExit("gripper_io.py의 GRIPPER_DOS에 DO 번호 네 개를 넣으세요. 기본 배선은 (0, 1, 2, 3)")
limits = robot_io.load_limits(Path(__file__).resolve().parent.parent / "calibration" / "robot.json")
robot = robot_io.connect(True, limits)
try:
    if cmd == "off":
        for pin in dos:
            robot.set_do(pin, 0)
        print(f"DO {dos} 모두 끔. 이제 JRT GUI로 그리퍼를 조작할 수 있다")
    else:
        name = sys.argv[2] if len(sys.argv) > 2 else None
        gripper = gripper_io.connect_gripper(True, limits, robot, name)
        (gripper.release if cmd == "open" else gripper.grip)()
        print("열기 DO를 켰다" if cmd == "open" else "닫기 DO를 켰다", "(GUI로 조작하려면 off를 먼저 실행)")
finally:
    robot.close()
