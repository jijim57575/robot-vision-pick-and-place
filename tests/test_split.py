"""app.py에서 떼어 낸 세 파일(시간 표, 오류 모음, 옮기기)이 로봇과 앱 없이 혼자 도는지 본다."""

import io
import json
import sys
import tempfile
import time
import unittest
import zipfile
from pathlib import Path

import cv2
import numpy as np

SRC = Path(__file__).resolve().parent.parent / "src"
sys.path[:0] = [str(SRC / "app")]
import error_log  # noqa: E402
import timing_report  # noqa: E402
import transfer  # noqa: E402
from reply import Reply  # noqa: E402


class Split(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name) / "src"
        (self.root / "app").mkdir(parents=True)
        self.scene = self.root / "scene.png"
        cv2.imwrite(str(self.scene), np.full((40, 50, 3), 90, np.uint8))

    def tearDown(self):
        self.tmp.cleanup()

    def test_timing_one_row_per_item(self):
        log = self.root / "timing_log.csv"
        log.write_text("시각,회,항목,초\n2026-12-31 11:39:19,7,경유점 1(물체 위) 이동,2.5\n2026-12-31 11:39:21,7,그리퍼 닫기 신호,0.4\n2026-12-31 11:39:40,8,홈 복귀,5.9\n", encoding="utf-8-sig")
        rows = timing_report.table(log)["rows"]
        self.assertEqual([r["합계"] for r in rows], [2.9, 5.9])
        self.assertEqual(rows[0]["parts"]["집기"], 2.5)
        timing_report.reset(log)
        self.assertEqual(timing_report.table(log)["rows"], [])
        self.assertEqual(len(list(self.root.glob("timing_log_*.csv"))), 1)  # 지우지 않고 이름만 바꾼다

    def test_error_keeps_only_new_photo(self):
        key = error_log.keep(self.root, "찾기", "=못 찾음", self.scene, {}, 0.0)
        error_log.keep(self.root, "찾기", "앞서 찍은 사진", self.scene, {}, time.time() + 60)
        rows = {r["reason"]: r for r in error_log.recent(self.root)["errors"]}
        self.assertTrue(rows["=못 찾음"]["image"])
        self.assertFalse(rows["앞서 찍은 사진"]["image"])
        error_log.fix(self.root, {"key": key, "fixed": True, "note": "고침"})
        self.assertIn("'=못 찾음", error_log.table(self.root).decode("utf-8-sig"))  # 엑셀이 계산식으로 읽지 않게
        with self.assertRaises(Reply):
            error_log.fix(self.root, {"key": "../../job"})

    def test_unpack_refuses_other_files(self):
        with self.assertRaises(Reply):
            transfer.unpack(self.root, b"not a zip")
        (self.root / "app/job.json").write_text(json.dumps({"spots": [], "items": [{"id": "purple", "name": "보라 테이프", "class": 2, "samples": [[24, 14, -6]]}]}), encoding="utf-8")
        out = io.BytesIO()
        with zipfile.ZipFile(out, "w") as z:
            z.writestr("items.json", json.dumps([]))
            z.writestr("../evil.py", "x")
            z.writestr("photos/20261231/113000.jpg", "x")
        transfer.unpack(self.root, out.getvalue())
        self.assertTrue((self.root / "app/photos/20261231/113000.jpg").exists())
        self.assertEqual(list(self.root.rglob("evil.py")), [])


if __name__ == "__main__":
    unittest.main()
