"""Synthetic test of confirm3.py: fabricated counts in a temporary directory, no study output.
A planned, all-passing directory must PASS; each mutation must FAIL or be refused as malformed.
Run with python -I -B test_confirm3.py (also under -O)."""
import contextlib
import io
from pathlib import Path
import shutil
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import confirm3 as c

TAPS = {"300:2700:150": 1181, "300:2700:300": 619, "300:2700:150:3": 1389,
        "300:2700:150:-3": 1405, "300:2700:150:6": 1549, "300:2700:150:-6": 1551}
PINS = "".join(line + "\n" for line in c.PINS)


def head(test, ch, sync, extra, spec):
    seed0, n = (c.NEAR_SEED0, c.NEAR_TRIALS) if test == "near" else (c.PD_SEED0, c.PD_TRIALS)
    s = ("# call_study %s %s %s sync, lead noise (464 lead bins): Z 61.8000, Z_c 67.2032, "
         "seeds %d+%d%s\n" % (test, ch, sync, seed0, n, extra)) + PINS
    if spec:
        s += "# if %s: %d taps\n" % (spec, TAPS[spec])
    if extra.endswith(", clustered address"):
        s += c.CLUSTER + "\n"
    s += (c.NULL_COLUMNS if test == "null" else "\n".join(c.COLUMNS)) + "\n"
    return s


def rows(grid, near):
    n = c.NEAR_TRIALS if near else c.PD_TRIALS
    out = []
    for i, snr in enumerate(grid):
        k = 0 if near else min(i * 40, n)
        eps = 0.025 if near else -1
        for rule in c.RULES:
            und = 0
            out.append("%.2f %s %d 0 %d %d %d 0 0 %d 0 0 0 %r %r 0 %r" % (
                snr, rule, n, k, k, 0 if near else k, und, (0 if near else k) / n, 0.5 if near else 100.0 * k / n, eps))
    return "\n".join(out) + "\n"


def null():
    lines = []
    for i in range(c.PD_TRIALS):
        lines.append("%d %d 1 0 0 0 1 0 0 0 0 0 0 0" % (c.PD_SEED0 + i, c.WINDOWS))
    lines.append("# sums of per-seed counts (not independent trials): windows %d; own>z %d 0 0 0; "
                 "winner>z %d 0 0 0; accepted decode 0 top7 0 veto 0 glrt 0" %
                 (c.PD_TRIALS * c.WINDOWS, c.PD_TRIALS, c.PD_TRIALS))
    return "\n".join(lines) + "\n"


def build(o):
    chains = [("local87-%s_" % ch, None if ch == "none" else ch.replace("_", ":")) for ch in c.CHAINS]
    chains += [("tilt%s-300_2700_150_" % t, spec) for t, spec in c.TILTS]
    extras = {"random": ", random pair", "clustered": ", random pair, clustered address",
              "worstpair": ", worst pair"}
    for prefix, spec in chains:
        for ch in c.CHANNELS:
            for pair in extras:
                for s in c.SYNCS:
                    (o / ("%snear_%s_%s_%s.txt" % (prefix, ch, pair, s))).write_text(
                        head("near", ch, s, extras[pair], spec) + rows(c.GRID_NEAR, True))
        for ch in c.CHANNELS + ("goodworst",):
            for s in c.SYNCS:
                grid = (c.GRID_AWGN if ch == "awgn" else c.GRID_FADE) + list(c.CONTROLS)
                (o / ("%spd_%s_%s.txt" % (prefix, ch, s))).write_text(
                    head("pd", "good" if ch == "goodworst" else ch, s,
                         ", clustered address" if ch == "goodworst" else "", spec) + rows(grid, False))
        (o / ("%snull.txt" % prefix)).write_text(head("null", "awgn", "genie", "", spec) + null())


def run(o):
    out, err = io.StringIO(), io.StringIO()
    code = 0
    sys.argv = ["confirm3.py", str(o)]
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            code = 0 if c.main() else 1
        except (c.Malformed, OSError, ValueError) as error:  # what confirm3 exits 2 on
            code = 2
            print(error)
    return code, out.getvalue()


def edit(o, name, old, new):
    p = o / name
    t = p.read_text()
    if old not in t:
        raise SystemExit("test setup: %r not in %s" % (old, name))
    p.write_text(t.replace(old, new, 1))


def change(text, snr, fields, only=None):
    result = []
    for line in text.splitlines():
        cols = line.split()
        if cols and cols[0] == snr and (only is None or only == cols[1]):
            for i, value in fields.items():
                cols[i] = str(value)
            line = " ".join(cols)
        result.append(line)
    return "\n".join(result) + "\n"


def invalid_inputs(o):
    near = "local87-none_near_good_random_real.txt"
    tilted = "tiltm3-300_2700_150_pd_poor_real.txt"
    pd = "local87-none_pd_poor_real.txt"
    cases = [
        ("wrong tap count", tilted, lambda s: s.replace("1405 taps", "1391 taps")),
        ("late IF", near, lambda s: s + "# if 300:2700:150:6: 1549 taps\n"),
        ("late pins", tilted, lambda s: s + "# pins Z 61.500000\n"),
        ("cluster header", "local87-none_pd_goodworst_genie.txt",
         lambda s: s.replace("181090 deaf", "181091 deaf")),
        ("all miss with eps", near, lambda s: change(s, "25.00", {3: c.NEAR_TRIALS, 14: 0})),
        ("all miss with mean", near, lambda s: change(s, "-12.00", {3: c.NEAR_TRIALS, 16: -1})),
        ("missing eps", near, lambda s: change(s, "-12.00", {16: -1})),
        ("top7 ties", pd, lambda s: change(s, "-4.00", {9: 1}, "top7")),
        ("decode ties", pd, lambda s: change(s, "-3.00", {9: 1}, "decode")),
        ("veto overlap", pd, lambda s: change(s, "-3.00", {9: 1}, "veto")),
        ("mean", pd, lambda s: change(s, "6.00", {14: 0})),
        ("trial count", near, lambda s: s.replace("2995 0", "2_995 0", 1)),
        ("null seed", "local87-none_null.txt", lambda s: s.replace("67201 72", "67_201 72", 1)),
        ("unfinished last table", "tiltm6-300_2700_150_null.txt", lambda s: s.rstrip()),
    ]
    for what, name, mutate in cases:
        path = o / name
        saved = path.read_text()
        try:
            modified = mutate(saved)
            if modified == saved:
                raise SystemExit("missing fixture: " + what)
            path.write_text(modified)
            code, out = run(o)
            if code != 2 or "PASS" in out:
                raise SystemExit("expected rejection before verdict: %s\n%s" % (what, out))
        finally:
            path.write_text(saved)
    return len(cases)


def endpoints():
    for counts, expected in [((361, 375, 380), "< -4"), ((360, 370, 380), "unresolved"),
                             ((361, 352, 378), "unresolved"), ((330, 335, 340), "unresolved"),
                             ((350, 370, 380), "-3.50")]:
        if c.point(list(zip((-4, -3, -2), counts)), 0.9) != expected:
            raise SystemExit("crossing: %s" % (counts,))


def main():
    endpoints()
    base = Path(tempfile.mkdtemp())
    try:
        build(base)
        code, out = run(base)
        if code != 0 or "confirmation: PASS" not in out or "FAIL" in out:
            raise SystemExit("planned directory did not pass:\n" + out)
        extra = invalid_inputs(base)
        near = "tilt%s-300_2700_150_near_poor_worstpair_real.txt" % c.TILTS[-1][0]
        n = c.NEAR_TRIALS
        nearline = "%.2f {rule} " + str(n) + " 0 0 0 0 0 0 0 0 0 0 0.0 0.5 0 0.025"
        cases = [
            # A near acceptance: every rule's row detects it (the shared counts agree), glrt accepts.
            ("a near acceptance", near, [(nearline.format(rule=r) % -12.0,
                                          nearline.format(rule=r).replace(" 0 0 0 0 0 0 0 0 0 0 0.0",
                                          " 0 1 %d 0 0 0 0 0 0 0 0.0" % (r == "glrt")) % -12.0)
                                         for r in c.RULES], "fail"),
            ("loud leakage", "local87-none_near_awgn_random_real.txt",
             [(nearline.format(rule=r) % 25.0, nearline.format(rule=r).replace("0.025", "0.2") % 25.0)
              for r in c.RULES], "fail"),
            ("an unsafe class", "local87-300_2700_150_pd_poor_real.txt",
             [("-3.00 glrt 400 0 40 40 40 0 0 0 0 0 0 0.1 ", "-3.00 glrt 400 0 40 40 39 1 0 0 0 0 0 0.0975 ")],
             "fail"),
            ("a null acceptance", "local87-none_null.txt",
             [("%d %d 1 0 0 0 1 0 0 0 0 0 0 0\n" % (c.PD_SEED0, c.WINDOWS),
               "%d %d 1 0 0 0 1 0 0 0 0 0 0 1\n" % (c.PD_SEED0, c.WINDOWS)),
              ("glrt 0\n", "glrt 1\n")], "fail"),
            ("an inconsistent null summary", "local87-none_null.txt",
             [("%d %d 1 0 0 0 1 0 0 0 0 0 0 0\n" % (c.PD_SEED0, c.WINDOWS),
               "%d %d 1 0 0 0 1 0 0 0 0 0 0 1\n" % (c.PD_SEED0, c.WINDOWS))], "malformed"),
            ("screen seeds", near, [("seeds 64201+2995", "seeds 63001+400")], "malformed"),
            ("screen pins", near, [("Z 61.799999999999997", "Z 61.5")], "malformed"),
            ("wrong tilt", near, [("300:2700:150:-6: 1551", "300:2700:150:6: 1549")], "malformed"),
            ("a short near cell", near, [("-12.00 glrt %d" % n, "-12.00 glrt 400")], "malformed"),
            ("a rule disagreement", near, [(nearline.format(rule="glrt") % -12.0,
                                            nearline.format(rule="glrt").replace(" 0 0 0 0 0 0 0 0 0 0 0.0",
                                            " 0 1 1 0 0 0 0 0 0 0 0.0") % -12.0)], "malformed"),
        ]
        for what, name, edits, want in cases:
            o = Path(tempfile.mkdtemp())
            try:
                shutil.copytree(base, o, dirs_exist_ok=True)
                for old, new in edits:
                    edit(o, name, old, new)
                code, out = run(o)
                got = "malformed" if code == 2 else ("fail" if "confirmation: FAIL" in out else "pass")
                if got != want or (got == "fail" and code != 1) or (code == 2 and "PASS" in out):
                    raise SystemExit("%s: %s, expected %s\n%s" % (what, got, want, out))
            finally:
                shutil.rmtree(o)
        o = Path(tempfile.mkdtemp())
        try:
            shutil.copytree(base, o, dirs_exist_ok=True)
            (o / near).unlink()
            if run(o)[0] != 2:
                raise SystemExit("a missing table was not refused")
        finally:
            shutil.rmtree(o)
        print("PASS a planned %d-table directory and %d mutations" % (
            len(list(base.iterdir())), len(cases) + 1 + extra))
    finally:
        shutil.rmtree(base)


if __name__ == "__main__":
    main()
