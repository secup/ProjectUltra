"""Check the unchanged default and explicit zero settings on one stationary channel."""

import csv
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_call_pair import check_pair, require, rows


def check_unity(fixed, gain):
    reference, = rows(fixed / "summary.csv")
    measured, = rows(gain / "summary.csv")
    require(measured.pop("rx_gain_db") == "0" and reference == measured, "wrong gain summary")
    calls = rows(gain / "calls.csv")
    for call in calls:
        require(call.pop("a_clipped_samples") == call.pop("b_clipped_samples") == "0",
                "unexpected clipped sample")
        name = f"{call['cell']}-{call['seed']}.csv"
        require((fixed / name).read_bytes() == (gain / name).read_bytes(), "gain changed " + name)
    require(calls == rows(fixed / "calls.csv"), "gain changed calls")


def exercise(before, after, root):
    require(not before.samefile(after), "supply the two builds")
    root.mkdir()
    left, right, zero = (root / name for name in ("before", "after", "zero"))
    unity = root / "unity"
    # A whole call over Watterson, with nonzero dial and clock errors.
    # Changing any random stream or either direction's gain can change the trace.
    common = ["--arm", "hold", "--rung", "4", "--fading", "poor", "--snr-db", "8",
              "--dial-hz", "7.3", "--clock-ppm", "100", "--file-bytes", "2048",
              "--seed", "1071", "--seeds", "8", "--jobs", "5", "--timeout-s", "60"]
    for program, out, options in ((before, left, []), (after, right, []),
                                  (after, zero, ["--levels", "0,0,60,0"]),
                                  (after, unity, ["--rx-gain-db", "0"])):
        subprocess.run([program.resolve(), *common, *options, "--out", out], check=True)
    files = {"summary.csv", "calls.csv"} | {f"0-{s}.csv" for s in range(1071, 1079)}
    for folder in (left, right):
        require({p.name for p in folder.iterdir()} == files, "unexpected stationary output")
    for name in files:
        require((left / name).read_bytes() == (right / name).read_bytes(), "changed " + name)
        if name != "summary.csv":
            require((left / name).read_bytes() == (zero / name).read_bytes(), "zero " + name)
    check_pair(left, right)
    check_unity(left, unity)
    fixed, = rows(left / "summary.csv")
    explicit, = rows(zero / "summary.csv")
    require(fixed["channel"] == "poor" and explicit.pop("channel") == "poor/levels" and
            explicit.pop("snr_reference") == "pep_over_noise_3khz", "wrong profile")
    require(fixed == dict(explicit, channel="poor"), "zero level changed outcomes")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: test_level_control.py BEFORE_EXE AFTER_EXE NEW_DIRECTORY")
    try:
        exercise(*(Path(p) for p in sys.argv[1:]))
    except (OSError, KeyError, ValueError, csv.Error, subprocess.CalledProcessError) as error:
        sys.exit(f"level control: {error}")
