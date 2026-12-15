"""Synthetic decision-reader test with no inputs from a study directory.

Write fabricated counts into a new temporary directory. No trial, signal, seed
stream, study output or journal is used. SEED0 here is a dummy label range.
Run with python -I -B -O test_decision.py (add --compare for the old reader).
"""
import contextlib
import io
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import decision

FIRST = 910000
RULES = ("decode", "top7", "veto", "glrt")
SPECS = {"none": None, "300_2700_150": "300:2700:150", "300_2700_300": "300:2700:300",
         "p6": "300:2700:150:6", "m6": "300:2700:150:-6"}
TAPS = {"300:2700:150": 1181, "300:2700:300": 619, "300:2700:150:6": 1549,
        "300:2700:150:-6": 1551}
PINS = """# thresholds exact: Z 61.5 Z_c 67.203182285922168
# glrt margins: delta_7 30.500000 delta_13 42.100000 (alpha 0.0001 over 48 hypotheses)
# pins Z 61.500000 delta_7 30.500000 delta_13 42.100000 (given)
# reference local87 (law n 87)
"""
NULL = "local87-none_null.txt"
NEAR = "local87-none_near_awgn_random_real.txt"
PD = "local87-none_pd_awgn_genie.txt"


def require(ok, info):
    if not ok:
        raise ValueError(info)


def null_table(windows=72, accepted=0):
    lines = ["# per-seed counts only"]
    for i in range(400):
        lines.append(f"{FIRST+i} {windows} 1 0 0 0 1 0 0 0 0 0 0 {accepted if i == 0 else 0}")
    lines.append("# sums of per-seed counts (not independent trials): windows "
                 f"{400*windows}; own>z 400 0 0 0; winner>z 400 0 0 0; "
                 f"accepted decode 0 top7 0 veto 0 glrt {accepted}")
    return "\n".join(lines) + "\n"


def table(test, ch):
    if test == "null":
        return null_table()
    if test == "near":
        grid = list(range(-12, 11, 2)) + [25]
    else:
        grid = ([-20 + i*.5 for i in range(15)] if ch == "awgn" else list(range(-14, -3))) + [10, 25]
    rows = ["# snr rule trials"]
    for i, snr in enumerate(grid):
        count = 0 if test == "near" else min(i * 40, 400)
        eps = -1 if test == "pd" else .025
        for rule in RULES:
            rows.append(f"{snr:.2f} {rule} 400 0 {count} {count} {count} 0 0 0 0 0 0 "
                        f"{count/400:.4f} 23.00 0 {eps}")
    return "\n".join(rows) + "\n"


def make(root, tag, test, ch="awgn", sync="genie", pair=""):
    stem = ("check-tilt" + tag + "-300_2700_150_" if tag in ("p6", "m6")
            else "local87-" + tag + "_")
    name = test
    if test != "null":
        name += "_" + ch + ("_" + pair if pair else "") + "_" + sync
    extra = {"random": ", random pair", "worstpair": ", worst pair",
             "clustered": ", random pair, clustered address", "": ""}[pair]
    if ch == "goodworst":
        extra = ", clustered address"
    header = (f"# call_study {test} {ch.removesuffix('worst')} {sync} sync, lead noise "
              f"(464 lead bins): Z 61.5000, Z_c 67.2032, seeds {FIRST}+400{extra}\n" + PINS)
    spec = SPECS[tag]
    if spec:
        header += f"# if {spec}: {TAPS[spec]} taps\n"
    (root / (stem + name + ".txt")).write_text(header + table(test, ch), encoding="ascii")


def populate(root):
    for tag in ("none", "300_2700_150", "300_2700_300"):
        for sync in ("genie", "real"):
            for ch in ("awgn", "good", "moderate", "poor"):
                for pair in ("random", "clustered", "worstpair"):
                    make(root, tag, "near", ch, sync, pair)
                make(root, tag, "pd", ch, sync)
            make(root, tag, "pd", "goodworst", sync)
        make(root, tag, "null")
    for tag in ("p6", "m6"):
        make(root, tag, "pd", "good", "real")
        for pair in ("random", "worstpair"):
            make(root, tag, "near", "awgn", "real", pair)
        make(root, tag, "null")
    require(len(list(root.glob("*.txt"))) == 113, "fixture inventory")


def run(reader, root):
    stream = io.StringIO()
    with patch.object(reader, "SEED0", FIRST), patch.object(sys, "argv", ["reader", str(root)]):
        try:
            with contextlib.redirect_stdout(stream):
                reader.main()
        except reader.Malformed as error:
            return "invalid", str(error)
    output = stream.getvalue()
    return ("advance" if "decision: PASS ->" in output else "hold"), output


def replace_rows(text, snr, changes, only=None):
    rows = text.splitlines()
    count = 0
    for i, row in enumerate(rows):
        if not row.startswith(snr + " "):
            continue
        values = row.split()
        if only is not None and values[1] != only:
            continue
        for pos, value in changes.items():
            values[pos] = str(value)
        rows[i] = " ".join(values)
        count += 1
    require(count == (1 if only else 4), "fixture mutation")
    return "\n".join(rows) + "\n"


def cases(root):
    null = (root / NULL).read_text()
    prefix = null[:null.index("# per-seed")]
    near = (root / NEAR).read_text()
    pd = (root / PD).read_text()
    yield "one window", NULL, prefix+null_table(1), "invalid"
    yield "no totals", NULL, null[:null.index("# sums")], "invalid"
    yield "totals mismatch", NULL, null.replace("glrt 0\n", "glrt 1\n"), "invalid"
    yield "lead count", NULL, null.replace("464 lead", "465 lead"), "invalid"
    yield "missing leakage", NEAR, replace_rows(near, "10.00", {16: -1}), "invalid"
    yield "all real misses at loud", NEAR, replace_rows(near, "25.00", {3: 400, 14: 0, 16: -1}), "invalid"
    yield "quiet miss", NEAR, replace_rows(near, "-12.00", {3: 400, 14: 0, 16: -1}), "advance"
    yield "rule disagreement", NEAR, replace_rows(near, "25.00", {16: .15}, "veto"), "invalid"
    yield "genie miss", PD, replace_rows(pd, "-20.00", {3: 1}), "invalid"
    yield "wrong p_success", PD, replace_rows(pd, "-20.00", {13: .5}), "invalid"
    yield "nonfinite mean", PD, replace_rows(pd, "-20.00", {14: "nan"}), "invalid"
    yield "audit changed without beat", PD, replace_rows(pd, "-20.00", {12: 1}), "invalid"
    yield "nonfinite leakage", NEAR, replace_rows(near, "-12.00", {16: "inf"}), "invalid"
    yield "boundary leakage", NEAR, replace_rows(near, "10.00", {16: .1}), "hold"
    yield "null false acceptance", NULL, prefix+null_table(72, 1), "hold"
    yield "unsafe class", PD, replace_rows(pd, "-13.00", {6: 399, 7: 1, 13: .9975}, "glrt"), "hold"
    yield "near false acceptance", NEAR, replace_rows(near, "10.00", {4: 1, 5: 1}), "hold"
    yield "missing seed", NULL, null.replace(f"{FIRST} 72", f"{FIRST+1} 72"), "invalid"


def main():
    compare = "--compare" in sys.argv
    if compare:
        import original
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        populate(root)
        clean = run(decision, root)
        require(clean[0] == "advance", clean)
        if compare:
            require(run(original, root) == clean, "valid output changed")
        total = caught = 0
        for title, file, contents, expected in cases(root):
            path = root / file
            old = path.read_text()
            require(old != contents, title)
            path.write_text(contents, encoding="ascii")
            actual, detail = run(decision, root)
            require(actual == expected, (title, expected, actual, detail[:200]))
            if compare:
                previous = run(original, root)[0]
                if previous == "advance" and actual == "invalid":
                    print("old reader advanced:", title)
                    caught += 1
            path.write_text(old, encoding="ascii")
            total += 1
        print("PASS original-shaped 113 tables and", total, "mutation/edge cases")
        if compare:
            print("additional invalid advances prevented:", caught)


if __name__ == "__main__":
    main()
