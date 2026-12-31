"""사진 모음과 노트북끼리 옮기기: 최근 사진 보기, 내보내기, 가져오기, 깃의 photos 가지에 올리기. 로봇과 카메라를 모른다."""

import io
import json
import os
import re
import subprocess
import time
import zipfile
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

import job
from reply import Reply, read_json

PACK_MAX = 400 * 1024 * 1024  # 「가져오기」로 받는 파일의 크기 상한
PACK_NAME = re.compile(r"(lessons|photos/\d{8})/[0-9_a-z]{1,40}\.(jpg|png|json)")


def photos(root: Path) -> dict:
    """최근에 찍은 사진과 그때의 판단. 새 것부터 100장."""
    made = []
    for path in sorted((root / "app" / "photos").glob("*/*.json"), reverse=True)[:100]:
        one = read_json(path)
        if one:
            made.append({"key": f"{path.parent.name}/{path.stem}", "time": f"{path.parent.name[4:6]}/{path.parent.name[6:]} {path.stem[:2]}:{path.stem[2:4]}:{path.stem[4:6]}", "states": job.STATES, **one})
    return {"ok": True, "photos": made}


def pack(root: Path) -> bytes:
    """등록한 물건, 학습 사진, 최근 사진 200장을 압축 파일 하나로. 모델과 로봇 보정값은 노트북마다 달라 넣지 않는다."""
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED) as z:
        z.writestr("items.json", json.dumps(job.load(root)["items"], ensure_ascii=False))
        for path in sorted((root / "app" / "lessons").glob("*.*")):
            z.write(path, f"lessons/{path.name}")
        for shot in sorted((root / "app" / "photos").glob("*/*.json"))[-200:]:
            for path in shot.parent.glob(f"{shot.stem}*"):
                z.write(path, f"photos/{path.parent.name}/{path.name}")
    return out.getvalue()


def upload(root: Path) -> dict:
    """최근 사진과 학습 사진을 깃허브의 photos 가지에 올린다. 지금 작업 중인 가지와 파일은 건드리지 않는다(색인을 따로 쓴다)."""
    repo, app_dir, cap = root.parent, root / "app", root / "vision" / "captures"
    index = app_dir / "photos.index"
    env = {**os.environ, "GIT_INDEX_FILE": str(index), "GIT_TERMINAL_PROMPT": "0", **{f"GIT_{who}_{k}": v for who in ("AUTHOR", "COMMITTER") for k, v in (("NAME", "robot-app"), ("EMAIL", "robot-app@users.noreply.github.com"))}}

    def git(*args: str, data: bytes | None = None) -> str:
        out = subprocess.run(["git", *args], cwd=repo, env=env, input=data, capture_output=True, timeout=300, check=False)
        if out.returncode:
            raise Reply(f"깃에 올리지 못했습니다: {out.stderr.decode('utf-8', 'replace').strip()[-300:]}")
        return out.stdout.decode("utf-8", "replace").strip()

    files: dict[str, bytes] = {"items.json": json.dumps(job.load(root)["items"], ensure_ascii=False).encode()}
    for path in sorted((app_dir / "lessons").glob("*.*")):
        files[f"lessons/{path.name}"] = path.read_bytes()
    for shot in sorted((app_dir / "photos").glob("*/*.json"))[-40:]:
        for path in shot.parent.glob(f"{shot.stem}*"):
            files[f"photos/{path.parent.name}/{path.name}"] = path.read_bytes()
    for name in ("table.png", "scene_color.png"):
        image = cv2.imread(str(cap / name))
        if image is not None:
            files[f"now/{name[:-4]}.jpg"] = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()
    for name in ("floor_depth.tiff", "scene_depth.tiff"):
        image = cv2.imread(str(cap / name), cv2.IMREAD_UNCHANGED)
        if image is not None:
            files[f"now/{name[:-5]}.png"] = cv2.imencode(".png", (np.nan_to_num(image, nan=0.0, posinf=0.0, neginf=0.0).clip(0, 6500) * 10).astype(np.uint16))[1].tobytes()
    try:
        index.unlink(missing_ok=True)
        here = read_json(app_dir / "laptop.json") or {"id": f"{time.time_ns() // 1_000_000 % 100000:05d}"}  # 노트북 이름 대신 아무 뜻 없는 번호로 나눈다
        (app_dir / "laptop.json").write_text(json.dumps(here), encoding="utf-8")
        old = git("ls-remote", "origin", "refs/heads/photos").split()
        if old:
            git("fetch", "origin", "photos")
            git("read-tree", old[0])
        lines = [f"100644 {git('hash-object', '-w', '--stdin', data=data)}\t{here['id']}/{name}" for name, data in files.items()]
        git("update-index", "--add", "--index-info", data=("\n".join(lines) + "\n").encode())
        made = git("commit-tree", git("write-tree"), *(["-p", old[0]] if old else []), "-m", f"사진 {datetime.now():%m-%d %H:%M}")
        git("push", "origin", f"{made}:refs/heads/photos")
    except FileNotFoundError:
        raise Reply("이 노트북에 git이 없거나 저장소가 압축 파일로 받은 것이라 올릴 수 없습니다. 「내보내기」를 쓰세요.") from None
    except subprocess.TimeoutExpired:
        raise Reply("5분 안에 올리지 못했습니다. 인터넷을 확인하세요.") from None
    finally:
        index.unlink(missing_ok=True)
    return {"ok": True, "reason": f"사진을 깃에 올렸습니다(photos 가지, {here['id']} 폴더)"}


def unpack(root: Path, data: bytes) -> dict:
    """pack으로 만든 파일을 더한다. 이미 있는 물건과 사진은 그대로 둔다. 정한 이름과 모양의 파일만 받는다."""
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            if sum(i.file_size for i in z.infolist()) > 4 * PACK_MAX:
                raise Reply("파일이 너무 큽니다.")
            items, files = json.loads(z.read("items.json")), {i.filename: z.read(i) for i in z.infolist() if PACK_NAME.fullmatch(i.filename)}
    except (zipfile.BadZipFile, KeyError, ValueError):
        raise Reply("이 앱에서 「내보내기」로 만든 파일이 아닙니다.") from None
    work = job.load(root)
    ids, names, added = {i["id"] for i in work["items"]}, {i["name"] for i in work["items"]}, []
    for i in items if isinstance(items, list) else []:
        if not isinstance(i, dict) or i.get("id") in ids or i.get("name") in names:
            continue
        if i.get("class") not in job.MODEL_CLASSES:  # 저쪽 모델이 배운 번호는 이쪽 모델에 없다
            i["class"] = i.get("seen") or job.NEW_CLASS
        added.append({**i, "spots": []})
    try:
        work = job.clean({**work, "items": [*work["items"], *added]}, root)
    except (ValueError, KeyError, TypeError, AttributeError):
        raise Reply("파일 안의 물건 정보가 맞지 않습니다.") from None
    count = 0
    for name, raw in files.items():
        path = root / "app" / name
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(raw)
            count += name.endswith(".jpg")
    job.save(work, root)
    return {"ok": True, "reason": f"물건 {len(added)}개와 사진 {count}장을 가져왔습니다. 놓을 칸은 「설정」에서 정하세요"}
