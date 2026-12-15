"""Live S5b gate. Supply the hold build, the commands build and a fresh output path."""

from pathlib import Path
import subprocess
import sys


def exercise(hold_build, commands_build, root):
    root.mkdir()
    # On a strong path, give the controller several turns before the file ends.
    # Rung 4 is the floor, so automatic sender fallback cannot cause the split.
    for arm, program in (("hold", hold_build), ("commands", commands_build)):
        subprocess.run([program.resolve(), "--arm", arm, "--rung", "4", "--snr-db", "25",
                        "--file-bytes", "8192", "--timeout-s", "240", "--seed", "1021",
                        "--seeds", "5", "--jobs", "5", "--out", root / arm], check=True)
    checker = Path(__file__).with_name("paired_calls.py")
    subprocess.run([sys.executable, "-I", "-B", checker, root / "hold", root / "commands",
                    root / "comparison", "--require-command"], check=True)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: test_rate_commands.py HOLD_EXE COMMANDS_EXE NEW_DIR")
    try:
        exercise(*(Path(arg) for arg in sys.argv[1:]))
    except subprocess.CalledProcessError as error:
        sys.exit(error.returncode)
    except OSError as error:
        sys.exit(f"test_rate_commands: {error}")
