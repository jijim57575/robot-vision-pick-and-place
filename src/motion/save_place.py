"""— 놓을 곳에 둔 물체의 베이스 좌표(../calibration/base_target.json)를 place.json으로 저장한다.

실행: python save_place.py          공통 놓을 곳으로 저장한다(place.json의 x_mm, y_mm, z_mm)
      python save_place.py class    그 물체의 클래스(base_target.json의 name) 전용 놓을 곳으로 저장한다(place.json의 by_class)
순서: 물체를 놓을 곳에 둔다 → vision capture_scene.py, pick_target.py → calibration to_base.py → python save_place.py 또는 python save_place.py class
저장한 뒤에는 물체를 집을 자리로 옮기고 vision, calibration을 다시 실행한다. 그래야 base_target.json이 집을 자리가 된다.
놓을 곳은 카메라 화면 안이어야 한다. class로 저장한 자리는 그 클래스의 물체만 간다. 다른 클래스는 공통 놓을 곳으로 간다.
"""

import json
import sys
from pathlib import Path

BASE_PATH = Path("../calibration/base_target.json")
PLACE_PATH = Path("place.json")


def read_old() -> dict | None:
    if not PLACE_PATH.exists():
        return None
    try:
        return json.loads(PLACE_PATH.read_text(encoding="utf-8"))
    except ValueError:
        return None


def main() -> None:
    if sys.argv[1:] not in ([], ["class"]):
        raise SystemExit("인자는 없거나 class 하나다. 공통 놓을 곳은 python save_place.py, 클래스 전용은 python save_place.py class")
    by_class = sys.argv[1:] == ["class"]
    if not BASE_PATH.parent.exists():
        raise SystemExit("../calibration 폴더가 없습니다. src/motion 폴더에서 실행하세요: cd src/motion")
    if not BASE_PATH.exists():
        raise SystemExit("../calibration/base_target.json이 없습니다. 물체를 놓을 곳에 두고 vision, calibration을 먼저 실행하세요.")
    base = json.loads(BASE_PATH.read_text(encoding="utf-8"))
    practice = base.get("practice") is not False
    old = read_old()
    if old is not None and practice and old.get("practice") is False:
        raise SystemExit("그대로 둠: place.json은 실제 장비 값인데 ../calibration/base_target.json은 연습 파일입니다. 덮어쓰려면 place.json을 지우고 다시 실행하세요.")
    spot = {"x_mm": base["x_mm"], "y_mm": base["y_mm"], "z_mm": base["z_mm"]}
    if old is not None and old.get("practice") is not practice:
        old = None  # 연습 값과 실제 장비 값은 섞지 않는다
    if by_class:
        place = old or {"practice": practice, "name": "놓을 곳", **spot}  # 공통 놓을 곳이 아직 없으면 이 자리를 공통으로도 쓴다
        place.setdefault("by_class", {})[base["name"]] = spot
        print(f"저장: place.json by_class[{base['name']}]  X {spot['x_mm']:.1f}  Y {spot['y_mm']:.1f}  Z {spot['z_mm']:.1f} mm  (클래스 {len(place['by_class'])}개: {', '.join(place['by_class'])})")
    else:
        place = {**(old or {}), "practice": practice, "name": "놓을 곳", **spot}
        print(f"저장: place.json  X {spot['x_mm']:.1f}  Y {spot['y_mm']:.1f}  Z {spot['z_mm']:.1f} mm")
    PLACE_PATH.write_text(json.dumps(place, ensure_ascii=False, indent=2), encoding="utf-8")
    if practice:
        print("연습 파일로 계산한 값입니다. 실제 로봇에는 쓰지 않습니다.")
    print("이제 물체를 집을 자리로 옮기고 vision capture_scene.py, pick_target.py, calibration to_base.py를 다시 실행하세요.")


if __name__ == "__main__":
    main()
