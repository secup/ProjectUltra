#!/usr/bin/env python3
"""Generate the Q3/Q4 paired message grid or a Q5 transfer phase, one phase per invocation."""
import argparse
import contextlib
import hashlib
import io
import json
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import short_call as study  # noqa: E402
import short_manifest as manifest  # noqa: E402
import short_plan as plan  # noqa: E402


def commands(blocks, tool, jobs):
    """One writer per file. A batch of many single trials uses parallel processes."""
    for block in blocks:
        arms, _ = manifest.layout(block.file_bytes, block.cell)
        for arm in arms:
            path = f"{block.start}-{arm[0]}{arm[1]}.csv"
            yield path, [str(tool), *plan.command(block, arm, jobs, path)]


def invoke(args, root, output):
    with output.open("xb") as log:
        subprocess.run(args, cwd=root, stdout=log, stderr=subprocess.STDOUT, check=True)


def collect(blocks, tool, jobs, root, run):
    workers = min(jobs, sum(len(manifest.layout(b.file_bytes, b.cell)[0]) for b in blocks))
    batch = list(commands(blocks, tool, min(blocks[0].count, jobs // workers)))
    # Record the commands before submitting them. One failure invalidates the batch.
    with (root / "commands.jsonl").open("a", encoding="utf-8") as log:
        for _, argv in batch:
            print(json.dumps(argv), file=log)
    with ThreadPoolExecutor(max_workers=workers) as executor:
        futures = [executor.submit(run, argv, root, root / (name + ".log"))
                   for name, argv in batch]
        for job in futures:
            job.result()
    return [root / name for name, _ in batch]


def drive(phase, tool, jobs, root, run=invoke):
    """Write each independent plan before its trials. Never append to an earlier run."""
    generator = plan.messages(phase) if phase in plan.MESSAGES else plan.transfers(phase)
    blocks = next(generator)
    paths = []
    with (root / "manifest.csv").open("x", newline="", encoding="utf-8") as roster:
        while True:
            lines = plan.roster(blocks)
            roster.write(lines.partition("\n")[2] if paths else lines)
            roster.flush()
            batch = collect(blocks, tool, jobs, root, run)
            paths.extend(batch)
            rows = study.read(batch)
            try:
                blocks = generator.send(rows)
            except StopIteration:
                return paths


def analyze(phase, root, paths, state):
    """Read back saved data and require the full manifest before printing a verdict."""
    rows = study.read(paths)
    with (root / "manifest.csv").open(encoding="utf-8", newline="") as roster:
        manifest.check(roster, rows)
    with contextlib.redirect_stdout(io.StringIO()) as output:
        if phase in plan.MESSAGES:
            result = study.code_choice(rows)
            print("Q3", result)
            if result == study.PASS:
                paired = study.paired([r for r in rows if not study.top_up(r)])
                print("Q4", study.delivery(paired, iter(range(state, state + 25))))
        else:
            paired = study.paired(rows)
            if phase == "after_margin":
                print("Q4 first message", study.first_message(paired))
            print("Q5", study.first_burst(paired, iter(range(state, state + 4))))
    return output.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--phase", required=True, choices=[*plan.MESSAGES, *plan.TRANSFERS])
    parser.add_argument("--tool", type=Path, required=True, help="transfer_sweep binary")
    parser.add_argument("--out", type=Path, required=True, help="new output directory")
    parser.add_argument("--commit", required=True, help="full commit of this build")
    parser.add_argument("--state", type=int, required=True, help="next unused bootstrap seed")
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args()
    n = 25 if args.phase in plan.MESSAGES else 4
    if not 1_093_000 <= args.state <= 1_100_000 - n:
        parser.error("insufficient bootstrap seeds in the registered range")
    if not 1 <= args.jobs <= 64 or not re.fullmatch("[0-9a-f]{40}", args.commit):
        parser.error("expected 1 to 64 jobs and a full commit")
    try:
        root = args.out.resolve()
        tool = args.tool.resolve(strict=True)
        with tool.open("rb") as source:
            digest = hashlib.sha256()
            for piece in iter(lambda: source.read(1 << 20), b""):
                digest.update(piece)
        root.mkdir()
        data = dict(phase=args.phase, commit=args.commit, state=args.state,
                    tool=str(tool), sha256=digest.hexdigest(), jobs=args.jobs)
        (root / "build.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        paths = drive(args.phase, tool, args.jobs, root)
        report = analyze(args.phase, root, paths, args.state)
        (root / "report.txt").write_text(report, encoding="utf-8")
    except (ValueError, OSError, OverflowError, subprocess.CalledProcessError) as error:
        print(f"short_run: {error}", file=sys.stderr)
        return 1
    print(report, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
