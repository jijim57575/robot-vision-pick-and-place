"""화면에 돌려줄 한 줄. app.py와 app.py가 부르는 파일이 함께 쓴다."""

import json
from pathlib import Path


class Reply(Exception):
    """요청을 여기서 끝내고 쉬운 말 한 줄로 답한다(로봇·파일은 그대로)."""

    def __init__(self, reason: str, status: int = 200) -> None:
        super().__init__(reason)
        self.reason, self.status = reason, status


def read_json(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
