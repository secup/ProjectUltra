"""pi_render_run.sh against stand-in tools (Codex on #351): VALID on a clean control, void on a
failed worker, a failed or malformed reading, a throttle flag set only in the last interval, and an
existing runs/ directory."""

import os
import stat
import subprocess
import tempfile
import unittest

RUNNER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pi_render_run.sh")

# Long enough for the 0.2 s sampler to read twice before the run ends.
RENDER = "#!/bin/bash\nsleep 0.6\necho rendered\nexit {rc}\n"
# The throttle word before the run ends, and after (the final reading's); fails=1: the final
# reading fails, the sampler's succeed.
VCGENCMD = """#!/bin/bash
[ "{fails}" = 1 ] && [ -e "{root}/runs/done" ] && exit 1
case "$1" in
  measure_temp) echo "{temp}" ;;
  get_throttled) if [ -e "{root}/runs/done" ]; then echo "throttled={after}"; else echo "throttled={before}"; fi ;;
esac
"""


def executable(path, text):
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR)


class RunnerTest(unittest.TestCase):
    def run_case(self, rc=0, before="0x0", after="0x0", fails=0, existing=False,
                 temp="temp=50.0'C"):
        with tempfile.TemporaryDirectory() as root:
            tools = os.path.join(root, "tree", "build-rel", "tools")
            bin_dir = os.path.join(root, "bin")
            os.makedirs(tools)
            os.makedirs(bin_dir)
            executable(os.path.join(tools, "render_bound"), RENDER.format(rc=rc))
            executable(os.path.join(bin_dir, "vcgencmd"),
                       VCGENCMD.format(fails=fails, root=root, before=before, after=after,
                                       temp=temp))
            if existing:
                os.makedirs(os.path.join(root, "runs"))
            env = dict(os.environ, PATH=bin_dir + os.pathsep + os.environ["PATH"],
                       RENDER_ROOT=root, RENDER_INTERVAL="0.2")
            done = subprocess.run(["bash", RUNNER], env=env, capture_output=True, text=True,
                                  timeout=60)
            valid = done.returncode == 0 and "VALID" in done.stdout.splitlines()
            return valid, done.stdout

    def test_a_clean_run_is_valid(self):
        valid, out = self.run_case()
        self.assertTrue(valid, out)

    def test_a_failed_worker_voids(self):
        self.assertFalse(self.run_case(rc=3)[0])

    def test_a_flag_set_in_the_last_interval_voids(self):
        self.assertFalse(self.run_case(after="0x50000")[0])

    def test_a_failed_reading_voids(self):
        self.assertFalse(self.run_case(fails=1)[0])

    def test_a_malformed_reading_voids(self):
        self.assertFalse(self.run_case(temp="temp=?")[0])

    def test_an_existing_run_directory_voids(self):
        self.assertFalse(self.run_case(existing=True)[0])


if __name__ == "__main__":
    unittest.main()
