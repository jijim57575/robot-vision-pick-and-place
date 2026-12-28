"""화면 맨 위 상태등: 카메라, 로봇, 펜던트, 그리퍼, AI 모델이 지금 쓸 수 있는 상태인지 알려 준다.

색: ok 초록(정상), warn 노랑(기다리거나 확인할 것), fail 빨강(지금 쓸 수 없음), run 파랑(실행 중), off 회색(모름·안 씀)
- 로봇은 상태 포트에서 받기만 한다. 명령을 보내지 않으므로 움직이지 않는다
- 확인하지 못한 것을 초록으로 보여 주지 않는다. 그리퍼는 완료 신호(DI)를 읽지 않아 늘 회색이다

실행: 단독 실행 없음. 앱(app.py)이 /api/lights에서 부른다
"""

import json
import socket
import subprocess
import sys
import time

LIMIT_S = 1.5  # 로봇 상태를 이만큼 기다려도 안 오면 끊긴 것으로 본다
OPERATION, JOINTS = "status/operation", "motion/joint/position"
# 안전 상태 항목마다 화면에 보일 말. robot_io.SAFE_OPERATION과 이름이 같다
WHY = {
    "emergencyButtonStatus": "비상정지 눌림",
    "emergencySWStatus": "비상정지 눌림",
    "isCollision": "충돌 감지",
    "safeguardEvent": "안전 정지",
    "malfunctionEvent": "로봇 고장 신호",
}


def light(name: str, kind: str, text: str, tip: str = "") -> dict:
    return {"name": name, "kind": kind, "text": text, "tip": tip}


def ping(ip: str) -> bool:
    """장비가 네트워크에서 응답하는가. Windows는 실패해도 0을 돌려줄 때가 있어 응답 글자(TTL)로 본다."""
    args = ["ping", "-n", "1", "-w", "700", ip] if sys.platform == "win32" else ["ping", "-c", "1", "-W", "1", ip]
    try:
        out = subprocess.run(args, capture_output=True, timeout=3).stdout
    except (OSError, subprocess.TimeoutExpired):
        return False
    return b"ttl=" in out.lower()


def read_robot(robot_io, ip: str) -> dict:
    """상태 포트에서 안전 상태와 관절값을 한 번 받는다. 연결하지 못하면 OSError."""
    got, buffer, deadline = {}, b"", time.monotonic() + LIMIT_S
    with socket.create_connection((ip, robot_io.STATUS_PORT), timeout=1) as sock:
        while time.monotonic() < deadline and not (OPERATION in got and JOINTS in got):
            sock.settimeout(max(0.05, deadline - time.monotonic()))
            try:
                chunk = sock.recv(65536)
            except TimeoutError:
                break
            if not chunk:
                break
            *messages, buffer = (buffer + chunk).split(robot_io.STATUS_SEP)
            for raw in messages:
                try:
                    message = json.loads(raw)
                    got[message["type"]] = message["data"]["data"].get("data")
                except (ValueError, KeyError, TypeError, AttributeError):
                    continue  # 모르는 모양의 메시지는 버린다
    return got


def robot_light(robot_io, limits) -> dict:
    if limits.practice or not limits.ip:
        return light("로봇", "fail", "주소 없음", "robot.json에 실제 로봇 값이 없습니다.")
    try:
        got = read_robot(robot_io, limits.ip)
    except ConnectionRefusedError:
        return light("로봇", "warn", "상태 못 읽음", "로봇은 응답하지만 상태 포트가 닫혀 있어 비상정지·충돌을 볼 수 없습니다. 펜던트에서 확인하세요.")
    except OSError:
        return light("로봇", "fail", "연결 안 됨", "로봇 전원과 랜선을 확인하세요.")
    operation, joints = got.get(OPERATION), got.get(JOINTS)
    if not isinstance(operation, dict):
        return light("로봇", "warn", "상태 못 읽음", "로봇에는 닿았지만 안전 상태가 오지 않습니다. 펜던트를 확인하세요.")
    for key, safe in robot_io.SAFE_OPERATION.items():
        if operation.get(key) != safe:
            return light("로봇", "fail", WHY.get(key, "움직일 수 없음"), "원인을 없애고 펜던트에서 풀어 주세요.")
    home = limits.home_joints_deg
    try:
        far = max(abs(float(joints[n]) - h) for n, h in zip(robot_io.JOINT_NAMES, home))
    except (TypeError, KeyError, ValueError):
        return light("로봇", "warn", "자세 모름", "안전 상태는 정상이지만 관절값이나 저장한 촬영 자세를 읽지 못했습니다.")
    if far > robot_io.HOME_TOL_DEG:
        return light("로봇", "warn", "촬영 자세 아님", f"관절이 최대 {far:.1f}° 다릅니다. 「촬영」을 누르면 「촬영 대기 자세로 보내기」가 나옵니다.")
    return light("로봇", "ok", "준비됨", "비상정지·충돌이 없고 촬영 대기 자세입니다.")


class CameraLight:
    """연결 표시만 믿지 않고 카메라가 실제로 응답하는지도 본다. 랜선이 빠져도 연결 표시는 그대로 남기 때문이다."""

    def __init__(self) -> None:
        self.answered, self.misses = False, 0  # 한 번이라도 응답했는가, 이어서 응답하지 않은 횟수

    def read(self, info: dict) -> dict:
        if not info.get("found"):
            return light("카메라", "fail", "없음", info.get("error") or "카메라 전원과 랜선을 확인하고 앱을 다시 켜세요.")
        if ping(info.get("ip", "")) if info.get("ip") else False:
            self.answered, self.misses = True, 0
        else:
            self.misses += 1
        if self.answered and self.misses >= 2:
            return light("카메라", "fail", "끊김", "카메라가 응답하지 않습니다. 전원과 랜선을 확인하세요.")
        if not info.get("connected"):
            return light("카메라", "warn", "연결 전", "카메라는 찾았습니다. 「촬영」할 때 연결합니다.")
        if not self.answered:
            return light("카메라", "warn", "응답 미확인", "프로그램은 연결됐지만 네트워크 응답을 확인하지 못했습니다. 사진이 찍히면 써도 됩니다.")
        return light("카메라", "ok", "연결됨", "카메라가 응답하고 있습니다.")
