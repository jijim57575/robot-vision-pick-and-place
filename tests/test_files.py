"""기록 파일 보기: 목록에 적은 자리만 열리고, 다른 자리는 열리지 않는다."""

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "app"))
import files


class Files(unittest.TestCase):
    def setUp(self):
        self.repo = Path(tempfile.mkdtemp())
        for name, text in {"src/app/orders/orders.csv": "번호,이름\n1,가\n2,나\n", "src/app/status_log.jsonl": '{"a": 1}\n{"a": 2, "b": [1]}\n{"a"', ".env": "비밀", "src/app/errors/20261231/105425_0.json": "{}"}.items():
            path = self.repo / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")

    def test_only_listed(self):
        self.assertIsNotNone(files.find(self.repo, "src/app/orders/orders.csv"))
        for bad in (".env", "../.env", "src/app/orders/../../../.env", "", "/etc/passwd"):
            self.assertIsNone(files.find(self.repo, bad))

    def test_new_rows_first(self):
        d = files.read(files.find(self.repo, "src/app/orders/orders.csv"))
        self.assertEqual((d["head"], d["rows"][0], d["total"]), (["번호", "이름"], ["2", "나"], 2))

    def test_broken_line_is_skipped(self):
        d = files.read(files.find(self.repo, "src/app/status_log.jsonl"))
        self.assertEqual((d["head"], d["total"]), (["a", "b"], 2))

    def test_shot_label(self):
        self.assertIn("12/31 10:54:25 #0", [f["label"] for g in files.listing(self.repo) for f in g["files"]])


if __name__ == "__main__":
    unittest.main()
