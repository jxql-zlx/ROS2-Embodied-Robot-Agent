import os
import signal
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "scripts" / "wsl_vision_smoke.sh"

@unittest.skipUnless(os.name == "posix" and shutil.which("setsid"), "Linux/WSL with setsid is required")
class TestVisionSmokeCleanup(unittest.TestCase):
    def run_case(self, body, timeout=8):
        script = SOURCE.read_text(encoding="utf-8-sig")
        block = script.split('LAUNCH_PID=""', 1)[1].split('echo ">> launching sim', 1)[0]
        prelude = 'set -uo pipefail\nLAUNCH_PID=""\nVISION_PID=""\n'
        with tempfile.TemporaryDirectory() as temp:
            sentinel = Path(temp) / "sentinel"
            env = dict(os.environ, SENTINEL=str(sentinel))
            env.pop("BASH_ENV", None)
            proc = subprocess.run(["bash", "--noprofile", "--norc", "-c", prelude + block + body], env=env, capture_output=True, text=True, timeout=timeout)
            return proc, sentinel.exists()

    def test_no_processes_and_sentinel_untouched(self):
        proc, exists = self.run_case('trap cleanup EXIT\necho keep > "$SENTINEL"\nexit 0\n')
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertTrue(exists)

    def test_business_failure_preserved(self):
        proc, _ = self.run_case('trap cleanup EXIT\nexit 7\n')
        self.assertEqual(proc.returncode, 7, proc.stderr)

    def test_unknown_pid_fails_closed(self):
        proc, _ = self.run_case('LAUNCH_PID=99999999\ntrap cleanup EXIT\nexit 0\n')
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("ownership unknown", proc.stderr)

    def test_partial_start_cleanup(self):
        proc, _ = self.run_case('setsid sleep 20 &\nLAUNCH_PID=$!\nlaunch_scoped "$LAUNCH_PID" || exit 9\ntrap cleanup EXIT\nexit 3\n')
        self.assertEqual(proc.returncode, 3, proc.stderr)

    def test_term_exit_code(self):
        proc, _ = self.run_case('trap cleanup EXIT\ntrap \'exit 143\' TERM\nkill -TERM $$\n')
        self.assertEqual(proc.returncode, 143, proc.stderr)

    def test_signal_failure_propagates(self):
        proc, _ = self.run_case('''kill() { return 1; }
ps() { printf '99999999 99999999 S\\n'; }
LAUNCH_PID=99999999
OWNED_GROUPS[$LAUNCH_PID]=1
trap cleanup EXIT
exit 0
''')
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("scoped cleanup incomplete", proc.stderr)


    def test_exited_leader_descendant_and_unrelated_process(self):
        unrelated = subprocess.Popen(["sleep", "30"], start_new_session=True)
        child_pid = None
        try:
            with tempfile.TemporaryDirectory() as temp:
                child_file = Path(temp) / "child"
                body = f"""
setsid python3 -c 'import os, signal, time
child = os.fork()
if child:
    time.sleep(0.4)
    os._exit(0)
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
open("{child_file}", "w").write(str(os.getpid()))
time.sleep(20)
' >/dev/null 2>&1 &
LAUNCH_PID=$!
launch_scoped "$LAUNCH_PID" || exit 9
wait "$LAUNCH_PID"
exit 0
"""
                try:
                    proc, _ = self.run_case(body, timeout=12)
                finally:
                    if child_file.exists():
                        child_pid = int(child_file.read_text())
                self.assertEqual(proc.returncode, 0, proc.stderr)
                self.assertIsNotNone(child_pid)
                status = Path(f"/proc/{child_pid}/stat")
                if status.exists():
                    self.assertEqual(status.read_text().rsplit(")", 1)[1].split()[0], "Z")
                self.assertIsNone(unrelated.poll())
        finally:
            unrelated.terminate()
            unrelated.wait(timeout=3)
            if child_pid is not None:
                try:
                    os.kill(child_pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    def test_cleanup_failure_prevents_pass(self):
        source = SOURCE.read_text(encoding="utf-8")
        check = source.split('echo ">> grabbing one detection message ..."', 1)[1]
        env = dict(os.environ)
        env.pop("BASH_ENV", None)
        proc = subprocess.run(
            ["bash", "--noprofile", "--norc", "-c",
             'python3() { return 0; }; cleanup() { return 9; };\n' + check],
            env=env, capture_output=True, text=True, timeout=5,
        )
        self.assertEqual(proc.returncode, 9, proc.stderr)
        self.assertNotIn("PASS:", proc.stdout)

    def test_session_mismatch_never_signals(self):
        proc, exists = self.run_case("""LAUNCH_PID=99999999
OWNED_GROUPS[$LAUNCH_PID]=1
ps() { echo '99999999 123 S'; }
kill() { touch "$SENTINEL"; }
exit 0
""")
        self.assertNotEqual(proc.returncode, 0)
        self.assertFalse(exists)

    def test_already_exited_owned_group(self):
        proc, _ = self.run_case("""LAUNCH_PID=99999999
OWNED_GROUPS[$LAUNCH_PID]=1
ps() { return 0; }
exit 0
""")
        self.assertEqual(proc.returncode, 0, proc.stderr)

    def test_cleanup_failure_preserves_business_failure(self):
        proc, _ = self.run_case('LAUNCH_PID=99999999\nexit 7\n')
        self.assertEqual(proc.returncode, 7, proc.stderr)
        self.assertIn("scoped cleanup incomplete", proc.stderr)

    def test_no_global_cleanup(self):
        source = SOURCE.read_text(encoding="utf-8")
        self.assertNotIn("wsl_cleanup.sh", source)
        self.assertNotIn("pkill", source)

if __name__ == "__main__":
    unittest.main()
