"""앱을 켜고 끌 때 멈추지 않는지 본다. 로봇과 카메라는 쓰지 않는다."""

import os
import subprocess
import sys
import textwrap
import unittest
from pathlib import Path

APP = Path(__file__).resolve().parent.parent / "src" / "app"


class Start(unittest.TestCase):
    def test_child_programs_do_not_get_our_pipe(self):
        """앱이 띄운 프로그램은 부모와 이어진 통로가 아니라 빈 입력을 받는다."""
        code = textwrap.dedent("""
            import subprocess, sys, threading
            import app
            threading.Thread(target=app._watch_parent, args=(app._keep_stdin(),), daemon=True).start()
            print(subprocess.run([sys.executable, "-c", "import sys; print(len(sys.stdin.read()))"], capture_output=True, text=True, timeout=20).stdout.strip(), flush=True)
            threading.Event().wait()
        """)
        p = subprocess.Popen([sys.executable, "-c", code], cwd=APP, env={**os.environ, "PYTHONPATH": str(APP)}, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        try:
            self.assertEqual(p.stdout.readline().strip(), "0")
            p.stdin.close()
            self.assertEqual(p.wait(10), 0)  # 부모가 사라지면 앱도 끝난다
        finally:
            p.kill()
            p.stdout.close()


if __name__ == "__main__":
    unittest.main()
