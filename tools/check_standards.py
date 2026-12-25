#!/usr/bin/env python3
"""The machine-checkable rules of docs/SPEC.md (Engineering standards), run on every PR.

Function size, nesting and parameter counts are clang-tidy's (readability-function-size,
.clang-tidy); formatting is clang-format's. This script checks what neither does:

  file-length     a C++ file is at most 400 lines                          (standard 9)
  pragma-once     every header starts with #pragma once
  layering        a module includes only the modules cmake/modules.txt allows it
  unknown-module  every src/ directory is a module listed in cmake/modules.txt
  wall-clock      no wall-clock time outside audio, app, rig, sim and tools       (standard 8)
  env-switch      no environment reads in src/ or tests/                     (standard 2)
  experiment-if   no #if on an ULTRA_ macro in src/                          (standard 2)
  banned-word     no legacy/hack/kludge, TODO/FIXME/XXX in src/ or tests/    (standards 13, 4)
  history         no dates or bug IDs in src/: history lives in git          (standard 14)

Usage: check_standards.py [--root DIR]   |   check_standards.py --self-test
"""

import argparse
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
CPP_SUFFIXES = {".cpp", ".hpp", ".h"}
MAX_FILE_LINES = 400
WALL_CLOCK_ALLOWED = {"audio", "app", "rig", "sim", "tools"}

WALL_CLOCK = re.compile(r"\b(system_clock|steady_clock|high_resolution_clock|sleep_for|"
                        r"sleep_until|gettimeofday)\b")
ENV_READ = re.compile(r"\b(getenv|_wgetenv|secure_getenv|_dupenv_s)\b")
EXPERIMENT_IF = re.compile(r"^\s*#\s*(if|ifdef|ifndef|elif)\b.*\bULTRA_")
BANNED_WORD = re.compile(r"(?i:\b(legacy|hack|hacky|kludge)\b)|\b(TODO|FIXME|XXX)\b")
DATE = re.compile(r"\b20\d\d-\d\d-\d\d\b")
# Who found it and in which PR or commit: git has both, a comment states the reason alone.
REVIEW_NOTE = re.compile(r"(//|^\s*\*).*(\b(Codex|win dev|mac dev)\b|\(Mac\b|\bMac on\b|[( ]#\d{2,4}\b)")
BUG_ID = re.compile(r"\bBUG-[A-Z0-9][A-Z0-9-]*")
QUOTED_INCLUDE = re.compile(r'^\s*#\s*include\s+"([a-z_]+)/')


def read_module_table(path):
    """{module: set of modules it may depend on}, from cmake/modules.txt."""
    deps = {}
    for line in path.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        name, _, rest = line.partition(":")
        deps[name.strip()] = set(rest.split())
    return deps


def module_of(rel_path):
    """The module a src/ file belongs to, or None outside src/."""
    parts = Path(rel_path).parts
    return parts[1] if len(parts) > 2 and parts[0] == "src" else None


def check_file(rel_path, text, deps):
    """Every violation in one file: a list of (rule, line number, message)."""
    found = []
    lines = text.splitlines()
    top = Path(rel_path).parts[0]
    module = module_of(rel_path)

    if len(lines) > MAX_FILE_LINES:
        found.append(("file-length", len(lines), f"{len(lines)} lines (max {MAX_FILE_LINES})"))
    if Path(rel_path).suffix in {".hpp", ".h"} and top in {"src", "tests"}:
        code = [l for l in lines if l.strip() and not l.strip().startswith("//")]
        if not code or code[0].strip() != "#pragma once":
            found.append(("pragma-once", 1, "a header starts with #pragma once"))
    if module is not None and module not in deps:
        found.append(("unknown-module", 1, f"src/{module} is not in cmake/modules.txt"))

    for number, line in enumerate(lines, start=1):
        found.extend(check_line(top, module, line, number, deps))
    return found


def check_line(top, module, line, number, deps):
    found = []
    include = QUOTED_INCLUDE.match(line)
    if module in deps and include and include.group(1) in deps:
        target = include.group(1)
        if target != module and target not in deps[module]:
            found.append(("layering", number, f"{module} may not include {target}"))
    if module is not None and module not in WALL_CLOCK_ALLOWED and WALL_CLOCK.search(line):
        found.append(("wall-clock", number, "the modem's clock is the sample count"))
    if top in {"src", "tests"} and ENV_READ.search(line):
        found.append(("env-switch", number, "no environment reads"))
    if top == "src" and EXPERIMENT_IF.search(line):
        found.append(("experiment-if", number, "no #if on an ULTRA_ macro"))
    if top in {"src", "tests"} and BANNED_WORD.search(line):
        found.append(("banned-word", number, BANNED_WORD.search(line).group(0)))
    if (DATE.search(line) or BUG_ID.search(line)):
        found.append(("history", number, "dates and bug IDs belong in git, not code"))
    if REVIEW_NOTE.search(line):
        found.append(("review-note", number, "say why, not who found it or in which PR"))
    return found


def scan(root, deps):
    """Every violation under root's src/, tests/ and tools/."""
    found = []
    for top in ("src", "tests", "tools"):
        for path in sorted((root / top).rglob("*")):
            if path.suffix in CPP_SUFFIXES and path.is_file():
                rel = path.relative_to(root).as_posix()
                found += [(rel, *v) for v in check_file(rel, path.read_text(errors="replace"), deps)]
    return found


# Each planted breach must be caught by its rule; the clean file must pass.
SELF_TEST_CASES = [
    ("src/rx/clean.cpp", '#include "rx/pipeline.hpp"\n#include "phy/ofdm.hpp"\n', None),
    ("src/base/long.cpp", "int x;\n" * (MAX_FILE_LINES + 1), "file-length"),
    ("src/rx/no_guard.hpp", "// a header\nint f();\n", "pragma-once"),
    ("src/phy/up.cpp", '#include "rx/pipeline.hpp"\n', "layering"),
    ("src/widgets/w.cpp", "int w;\n", "unknown-module"),
    ("src/link/timer.cpp", "auto t = std::chrono::steady_clock::now();\n", "wall-clock"),
    ("tests/rx/env.cpp", 'const char* v = std::getenv("ULTRA_X");\n', "env-switch"),
    ("src/rx/exp.cpp", "#ifdef ULTRA_NEW_SYNC\n#endif\n", "experiment-if"),
    ("src/rx/old.cpp", "void decodeLegacyPath();  // legacy path\n", "banned-word"),
    ("src/rx/todo.cpp", "int n;  // TODO tune\n", "banned-word"),
    ("src/rx/hist.cpp", "// fixed 2026-12-12 (BUG-RX-FOO)\n", "history"),
    ("tests/rx/credit.cpp", "// A late chirp counts (Codex on #133).\n", "review-note"),
    ("src/rx/number.cpp", "// place 3 of 14, bit #2\n", None),
]


def self_test(deps):
    failures = 0
    for rel, text, expected in SELF_TEST_CASES:
        rules = {rule for rule, _, _ in check_file(rel, text, deps)}
        ok = (not rules) if expected is None else (expected in rules)
        failures += not ok
        print(f"{'PASS' if ok else 'FAIL'} {rel}: expected {expected or 'clean'}, got {sorted(rules)}")
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=REPO)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    deps = read_module_table(REPO / "cmake" / "modules.txt")
    if args.self_test:
        return 1 if self_test(deps) else 0
    found = scan(args.root.resolve(), deps)
    for rel, rule, number, message in found:
        print(f"{rel}:{number}: [{rule}] {message}")
    print(f"{len(found)} violation(s)")
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
