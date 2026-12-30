"""앱을 켠 순간의 코드를 기억해 두고, 끌 때까지 그 코드만 쓴다.

켜 둔 채 새 버전을 받으면 옛 코드와 새 코드가 섞여 엉뚱한 오류가 난다. 파일이 바뀌어도 하던 일은 옛 버전으로 끝까지 하고,
화면에 「새 버전 적용」 단추만 보여 준다. app.py와 vision_worker.py가 다른 파일을 불러오기 전에 keep()을 부른다.
"""

import re
from datetime import datetime
from importlib.machinery import SourceFileLoader
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent
WEB = SRC / "app" / "web"
TARGET = re.compile(rb"(?m)^TARGET = \d+")  # vision/pick_target.py의 이 줄은 앱이 화면에서 고른 값으로 고쳐 쓴다. 새 버전이 아니다
_kept: dict[Path, tuple[int, int, bytes]] = {}  # 경로 → (수정 시각 ns, 크기, 내용)
_seen: dict[Path, tuple[int, int, bool]] = {}  # 경로 → 마지막으로 본 (수정 시각 ns, 크기, 내용이 다른가)


def _files() -> list[Path]:
    return [*(p for d in ("app", "vision", "calibration", "motion", "gripper", "robot_sim") for p in (SRC / d).glob("*.py")), *(p for p in WEB.rglob("*") if p.is_file())]


def _plain(data: bytes) -> bytes:
    return TARGET.sub(b"TARGET = 0", data.replace(b"\r\n", b"\n"), count=1)


def _source(path: Path) -> bytes | None:
    """이 파일의 켤 때 내용. 화면에서 고른 TARGET 값만 지금 파일의 것을 넣는다. 기억한 파일이 아니면 None."""
    if path not in _kept:
        return None
    data = _kept[path][2]
    if path.name == "pick_target.py":
        now = TARGET.search(path.read_bytes()) if path.exists() else None
        if now:
            data = TARGET.sub(now.group(0), data, count=1)
    return data


def version() -> str:
    """켤 때 기억한 코드 가운데 가장 새 파일의 때(예: 12/30 09:16). 어느 버전에서 난 오류인지 가린다."""
    times = [k[0] for k in _kept.values()]
    return f"{datetime.fromtimestamp(max(times) / 1e9):%m/%d %H:%M}" if times else ""


def keep() -> None:
    for path in _files():
        info = path.stat()
        _kept[path] = (info.st_mtime_ns, info.st_size, path.read_bytes())
    read, stats = SourceFileLoader.get_data, SourceFileLoader.path_stats

    def get_data(self, path):
        data = _source(Path(path).resolve()) if str(path).endswith(".py") else None
        return read(self, path) if data is None else data

    def path_stats(self, path):
        where = Path(path).resolve()
        if where not in _kept:
            return stats(self, path)
        if where.name == "pick_target.py":  # 고른 값이 바뀔 수 있으므로 미리 번역해 둔 파일(.pyc)을 쓰지 않는다
            raise OSError
        return {"mtime": _kept[where][0] / 1e9, "size": _kept[where][1]}

    SourceFileLoader.get_data, SourceFileLoader.path_stats = get_data, path_stats


def web_file(name: str) -> bytes | None:
    """화면 파일의 켤 때 내용."""
    path = (WEB / name).resolve()
    return _kept[path][2] if path in _kept else None


def newer() -> bool:
    """켠 뒤에 코드가 바뀌었는가. 수정 시각만 바뀌고 내용이 같으면 아니다."""
    for path, (when, size, data) in _kept.items():
        try:
            info = path.stat()
            if (info.st_mtime_ns, info.st_size) == (when, size):
                continue
            seen = _seen.get(path)
            if seen is None or seen[:2] != (info.st_mtime_ns, info.st_size):
                seen = _seen[path] = (info.st_mtime_ns, info.st_size, _plain(path.read_bytes()) != _plain(data))
            if seen[2]:
                return True
        except OSError:  # 지금 바꿔 쓰는 중이다. 다음에 다시 본다
            continue
    return False
