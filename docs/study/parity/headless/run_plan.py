"""Run a frozen parity CSV in row order. See ../README.md for pins and resumption."""

import argparse
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
import csv
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from threading import Event

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from compare import plan
import compare_batch
from evidence import HZ, read, read_pair, regular, require
from v1_evidence import ledger

ADAPTER = {"win32": "v1_adapter.dll", "darwin": "libv1_adapter.dylib"}.get(
    sys.platform, "libv1_adapter.so")
GENERATIONS = ("v1", "v2")


def arguments(argv):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    for name in ("plan", "results", "logs"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--binary", required=True, type=Path)
    for name in ("binary", "adapter", "plan"):
        parser.add_argument(f"--{name}-sha256", required=True, type=str.lower)
    parser.add_argument("--jobs", type=int, default=1, help="maximum concurrent pairs")
    parser.add_argument("--resume", action="store_true", help="verify and skip completed pairs")
    parser.add_argument("--batch", action="store_true", help="v2 status first then status last")
    args = parser.parse_args(argv)
    require(args.jobs > 0, "jobs must be positive")
    for name in ("binary", "plan", "results", "logs"):
        path = getattr(args, name)
        require(not path.is_symlink(), f"unexpected link: {path}")
        setattr(args, name, path.resolve())
    require(args.results != args.logs and args.logs not in args.results.parents and
            args.results not in args.logs.parents, "use separate result and log trees")
    for path in (args.results, args.logs):
        require(HERE.parents[3] not in path.parents, "keep outputs outside the source tree")
    args.adapter = args.binary.with_name(ADAPTER)
    return args


def arms(args):
    return compare_batch.ARMS if args.batch else GENERATIONS


def digest(path):
    regular(path)
    checksum = hashlib.sha256()
    with path.open("rb") as data:
        for block in iter(lambda: data.read(1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


def pins(args):
    for name in os.environ:
        require(not name.upper().startswith(("ULTRA_", "DYLD_", "LD_LIBRARY_PATH",
                                              "LD_PRELOAD", "LD_AUDIT")),
                "remove modem and shared library overrides")
    for name in ("plan", "binary", "adapter"):
        require(digest(getattr(args, name)) == getattr(args, name + "_sha256"),
                f"wrong {name} SHA-256")


def metadata(path, data, verify=False):
    encoded = (json.dumps(data, sort_keys=True) + "\n").encode()
    if verify:
        regular(path)
        require(path.read_bytes() == encoded, f"mismatched record: {path}")
    else:
        with path.open("xb") as out:
            out.write(encoded)


def inventory(folder):
    regular(folder, directory=True)
    return {p.name: inventory(p) if p.is_dir() else digest(p) for p in folder.iterdir()}


def command(args, index, case, generation):
    mode = "v2-" + generation if args.batch else generation
    return [str(args.binary), mode, case.kind, str(case.size), str(case.seed),
            case.band, case.fading, str(case.snr_db), str(case.dial_hz), case.if_filter, case.costs,
            str(case.limit // HZ),
            str(args.results / str(index) / generation)]


def record_pair(args, index, case, verify):
    folder, logs = args.results / str(index), args.logs / str(index)
    results, records = inventory(folder), inventory(logs)
    require(set(results) == set(records) == set(arms(args)), f"incomplete pair {index}")
    for generation in arms(args):
        require(set(records[generation]) == {"stdout", "stderr", "exit.json"},
                f"missing or unexpected logs for {index}/{generation}")
        argv = command(args, index, case, generation)
        metadata(logs / generation / "exit.json", {"argv": argv, "exit": 0}, verify=True)
    if args.batch:
        compare_batch.pair(args.results, index, case)
    else:
        read_pair(folder / "v1", folder / "v2", case)
    metadata(args.logs / f"{index}.json", {"results": results, "logs": records}, verify)


def prepare(args, rows):
    if not args.resume:
        for path in (args.results, args.logs):
            require(not path.exists(), f"already exists: {path}")
        args.results.mkdir()
        args.logs.mkdir()
    for path in (args.results, args.logs):
        regular(path, directory=True)
    inputs = {name: str(value) for name, value in vars(args).items() if name != "resume"}
    for name in ("run_plan.py", "compare.py", "compare_batch.py", "evidence.py", "v1_evidence.py"):
        inputs[name] = digest(HERE / name)
    metadata(args.logs / "inputs.json", inputs, args.resume)
    present = {path.name for path in args.results.iterdir()}
    count = len(present)
    require(count <= len(rows) and present == {str(i) for i in range(count)},
            "expected a complete prefix of planned pairs")
    expected = {"inputs.json"} | present | {f"{i}.json" for i in present}
    require({p.name for p in args.logs.iterdir()} == expected, "incomplete or unexpected logs")
    for index, case in rows[:count]:
        record_pair(args, index, case, verify=True)
    return count


def invoke(argv, folder):
    folder.mkdir()
    # Ctrl+C stops dispatch. Let every process already in its pair finish.
    group = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt"
             else {"start_new_session": True})
    code = None
    try:
        with (folder / "stdout").open("xb") as out, (folder / "stderr").open("xb") as err:
            process = subprocess.run(argv, stdin=subprocess.DEVNULL, stdout=out, stderr=err,
                                     cwd=folder, **group)
            code = process.returncode
    finally:
        metadata(folder / "exit.json", {"argv": argv, "exit": code})
    require(code == 0, f"process exited {code}, see {folder}")


def run_pair(args, index, case, failed):
    folder, logs = args.results / str(index), args.logs / str(index)
    try:
        for generation in arms(args):
            pins(args)
            if failed.is_set():
                return
            invoke(command(args, index, case, generation), logs / generation)
            if generation == "first":
                compare_batch.read_arm(folder / generation, generation, case)
            elif generation == "v1":
                # Stop before launching the second process on bad baseline evidence.
                first = read(folder / "v1", "v1", case)
                ledger(folder / "v1", round(first.elapsed_s * HZ), first.delivered,
                       case.band)
        pins(args)
        record_pair(args, index, case, verify=False)
    except Exception as error:
        failed.set()
        raise ValueError(f"pair {index}: {error}") from error


def run(args, stopped):
    pins(args)
    rows = sorted(row for cell in plan(args.plan).values() for row in cell.values())
    if args.batch:
        require(all(c.kind in ("file", "log") and c.size <= compare_batch.MAX_FILE for _, c in rows),
                "file or log must fit with status")
    pins(args)
    index = prepare(args, rows)
    pending, failed = set(), Event()
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        while True:
            while (len(pending) < args.jobs and index < len(rows) and
                   not stopped.is_set() and not failed.is_set()):
                (args.results / str(index)).mkdir()
                (args.logs / str(index)).mkdir()
                pending.add(pool.submit(run_pair, args, *rows[index], failed))
                index += 1
            if not pending:
                break
            done, pending = wait(pending, return_when=FIRST_COMPLETED)
            for future in done:
                future.result()
    pins(args)
    return index == len(rows)


def main():
    stopped = Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopped.set())
    try:
        if not run(arguments(sys.argv[1:]), stopped):
            sys.exit("paused after active pairs finished, use --resume")
    except (OSError, ValueError, csv.Error) as error:
        sys.exit(f"plan halted: {error}")


if __name__ == "__main__":
    main()
