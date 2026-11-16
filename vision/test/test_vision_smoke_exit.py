import os
from pathlib import Path
import shutil
import subprocess
import unittest


SOURCE = Path(__file__).resolve().parents[2] / "scripts" / "wsl_vision_smoke.sh"


@unittest.skipUnless(shutil.which("bash"), "bash is required")
class TestVisionSmokeExit(unittest.TestCase):
    def run_check(self, status):
        source = SOURCE.read_text(encoding="utf-8")
        marker = 'echo ">> grabbing one detection message ..."'
        self.assertEqual(source.count(marker), 1)
        check = source.split(marker, 1)[1]
        script = 'set -uo pipefail\ncleanup() { return 0; }\npython3() { return "$CHECK_STATUS"; }\n' + check
        environment = dict(os.environ, CHECK_STATUS=str(status))
        environment.pop("BASH_ENV", None)
        return subprocess.run(
            ["bash", "--noprofile", "--norc", "-c", script],
            env=environment, capture_output=True, text=True, timeout=5,
        )

    def test_success_reports_pass(self):
        result = self.run_check(0)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("PASS: /vision/detections verified", result.stdout)
        self.assertNotIn("FAIL:", result.stdout)

    def test_failure_preserves_status_and_never_reports_pass(self):
        for status in (1, 2, 124, 130):
            with self.subTest(status=status):
                result = self.run_check(status)
                self.assertEqual(result.returncode, status, result.stderr)
                self.assertNotIn("PASS:", result.stdout)
                self.assertIn("FAIL: detection message verification failed", result.stdout)


if __name__ == "__main__":
    unittest.main()
