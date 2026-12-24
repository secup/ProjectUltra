"""check_false_answer.py FOLDER CALLS: the evidence reader on every call test_false_answer saved."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v1_evidence as v1

folders = [p for p in Path(sys.argv[1]).iterdir() if p.is_dir()]
sessions = set()
for folder in folders:
    v1.ledger(folder, 10**9, False, "narrow")
    rows = list(v1.records(folder / "v1_data.csv", v1.DATA))
    sessions |= {(r["waveform"], r["modulation"], r["session_rate"]) for r in rows}
    # Nothing at a rate outside v1's table reaches a peer.
    if any(r["station"] == "A" and r["session_rate"] in v1.UNLISTED for r in rows):
        try:
            v1.ledger(folder, 10**9, True, "narrow")
        except ValueError:
            continue
        sys.exit(f"a receipt accepted: {folder}")
print(len(folders), "calls,", len(sessions), "sessions with DATA")
if len(folders) != int(sys.argv[2]):
    sys.exit("missing calls")
