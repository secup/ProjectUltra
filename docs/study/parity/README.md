# Comparing messages and files on the wideband and the 500 Hz channel

Use this study to compare the same message or file on two pairs of stations.
Both generations use the simulator's channel clock at 48 kHz. The frozen v1
station runs synchronously behind a shared library. The v2 station uses the
simulator's processing delays, its provisional automatic rate policy, one short
attempt per end and the uncapped window of the band. Record those differences
with any results. This setup does not measure native CPU timing, connection
teardown or repeated items on an open link.

## Build and test

Use a separate, clean v1 checkout at
`c683e31b24c18728726695bb05504a27a95aa70a`. The build verifies its station
sources and headers after normalizing line endings. Supply an absolute path
to that tree and a fresh build directory outside both source trees. Run these
commands from the root of v2 with a C++20 compiler, Ninja and Python 3.

```sh
cmake -S . -B ../parity-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TRY_COMPILE_CONFIGURATION=Release -DULTRA_V1_SOURCE_DIR=/path/to/v1
cmake --build ../parity-build --target parity_call test_adapter test_v1_card test_v1_ledger test_v1_receipt test_verdict test_observed test_case_contract test_parity_v2_audit --parallel 3
ctest --test-dir ../parity-build -C Release -R '^(adapter_clock|v1_card_clock|v1_ledger|v1_receipt|parity_[a-z0-9_]+)$' --no-tests=error --output-on-failure
```

The executable and its shared adapter are in
`../parity-build/docs/study/parity/headless/`. Keep both together.
Omitting `ULTRA_V1_SOURCE_DIR` leaves this study out of a normal v2 build.

## Prepare and run a comparison

Before collecting results, freeze the source revisions, binary hashes,
compiler settings, cell plan, acceptance criteria and stop rules. Use a clean
environment without `ULTRA_*` overrides. Record both processes' exit status
and keep their logs outside the results tree.

Use a separate UTF-8 CSV plan. Each row requests a pair. The header is

```csv
kind,bytes,band,fading,snr_db,dial_hz,if_filter,costs,timeout_s,seed
```

Use at least five distinct seeds for each combination of the first nine fields.
Seeds are positive unsigned 64-bit integers. The range 54201 through 55400 is
reserved. Each profile is its own comparison cell. The two generations
receive identical application bytes within a pair. `costs` is what v2's own
computing takes: `slowest`, the slowest supported station's decode and render
costs, or `free`, none, as for the synchronous v1 station. Both v2 records name
the profile its stations ran at (`none` in a v1 record) and the readers check
each against the plan. Message sizes range
from 1 to 256 bytes. Both file profiles use the name `sample.bin` and
allow 1 to 16,777,188 bytes.

| Kind | Sent as | Synthetic content |
| --- | --- | --- |
| `message` | Message | A repeating weather report |
| `status` | Message | A prefix of one 256-byte field update, independent of seed |
| `file` | File | Seeded binary data |
| `log` | File | Seeded text reports with time, receiver, frequency, SNR and offset. The last row can be partial. |

Compare profiles at the same application size and channel seeds. A file
name adds 20 bytes of v2 metadata. Both item types have an eight-byte
header. A successful short setup or a first burst adds 18 bytes of caller identification.
For example, a raw 20-byte message takes 46 stream bytes on a short call.
The same content as a named file takes 66, crossing the 50-byte robust
frame boundary. Keep these effects distinct from waveform speed.

Report compressibility alongside the application size. Use equal forward
and reverse SNR from −30 to 40 dB, dial offset from −100 to 100 Hz, zero
clock offset and a timeout of 1 to 86,400 whole seconds.

`band` is `wide` or `narrow`, the 500 Hz channel. Every record names it and the
readers check it against the plan. Both v2 stations run at the band. In v1 only
the caller chooses 500 Hz, with the two settings behind the Bandwidth selector
and the TNC's `BW500`, and the answerer follows the chirp it hears. v1 picks and
changes its rate as shipped. A plan from before the column ran `wide`.

`if_filter` is the radio both stations of either generation receive through:
`LOW/HIGH[/SKIRT[/TILT]]`, the −6 dB edges and skirt in Hz and the tilt in dB
([sim](../../design/sim.md)), or `none`. The noise passes it too. The wide mode
requires 2.8 kHz, for example `100/2900`. A 500 Hz filter is `1250/1750`. There is no transmit filter.

Choose two fresh sibling directories outside both source trees and substitute
the three independently recorded SHA-256 values. Use the executable from the
original build directory (`parity_call.exe` on Windows), with its adjacent
`libv1_adapter.so` on Linux,
`v1_adapter.dll` on Windows or `libv1_adapter.dylib` on macOS. Remove library
search and preload overrides. The runner checks files on disk and relies on
the build's original loader paths.

```sh
python -I -B docs/study/parity/headless/run_plan.py PLAN.csv ../RESULTS ../LOGS \
  --binary ../parity-build/docs/study/parity/headless/parity_call \
  --binary-sha256 "$CALL_SHA" --adapter-sha256 "$ADAPTER_SHA" --plan-sha256 "$PLAN_SHA" --jobs 2
```

The runner dispatches rows in CSV order, one pair at a time by default.
`--jobs` bounds concurrent pairs. Within each pair it runs v1 then v2.
It saves each command, exit status, stdout and stderr under `../LOGS/0/v1`
and corresponding directories. Pair checks and file hashes cover both the
results and logs. Ctrl+C stops dispatch and lets active pairs finish.
Repeat the same command with `--resume` to check every completed pair and
continue at the first unstarted row. The runner refuses changed inputs,
partial pairs and unexpected records. Preserve a failed run for review.
There are no retries or overwrites.

The runner creates the parent `../RESULTS/0` for the first row, then
`../RESULTS/1` and so on. Each child process receives its own fresh path
ending in `v1` or `v2` and the seed immediately after the byte count.

```text
parity_call v1|v2 file|message|status|log BYTES SEED wide|narrow awgn|good|moderate|poor SNR_DB DIAL_HZ IF_FILTER slowest|free TIMEOUT_S FRESH_DIR
```

A failed delivery is a valid observation. Keep it. A nonzero exit, incomplete
record, mismatched receipt or missing pair invalidates the experiment.
The final `call.csv` records the station events and verdict in samples.
A delivery requires sender confirmation and matching bytes at the receiver
by the cutoff. The later of the two events ends a successful call.
The caller must connect before the peer can receive the item, except from a v2 first
burst: DATA straight behind the answer signature, whose answer connects the caller.
`first_data` is that burst's start. The connection then ends and the transfer begins there.
The v1 application can report receipt after sender confirmation. Its DATA
transmissions must start at or after queueing and cannot overlap on the
same radio. Members of one transmission share its time span.

For each v2 item confirmed by the cutoff, the peer must have keyed an ACK
between the item's receipt and its confirmation. One ACK can cover several
items. During full setup the answerer can already be listening for DATA while
the caller is still repeating CONNECT. An empty ACK then cannot confirm a
later item. The peer must have identified the caller before it receives an item.
An ACK before that asks for the name again.

## Read the paired records

```sh
python -I -B docs/study/parity/headless/compare.py PLAN.csv ../RESULTS ../NEW.csv
```

The reader checks both generations against the independent plan, requires
the exact set of pair directories and creates a new summary file.

* For v1, `v1_data.csv` and `levels.csv` record the actual transmit modes and
  playout. A 500 Hz v1 session sends DATA as OFDM only. A lone OFDM frame may use different coding from the session.
  Padding and unfinished transmissions add no delivered capacity.
* For v2, `v2.csv` includes setup (`burst`: a first burst made the call; `burst-short`: frame 4
  after one; `burst-fallback`: a full Connect after one), fallback, encoded stream size, the selected
  and first transmitted rungs and completed DATA bursts by rung.
* Check the reported physical limits before interpreting goodput. The channel is
  as wide as the band's OFDM, 2766 or 492 Hz, which holds its robust waveforms. Capacity
  includes repeated transmissions. Application bytes count each delivered
  item once, after decompression. Neither quantity measures unique coded
  bytes on the air.

Whole-call goodput divides delivered application bits by total elapsed air
time, including failed attempts. The rate difference uses a paired
delete-one-seed jackknife. The connection and transfer clocks use joint
connections and joint deliveries respectively. Differences are v2 minus v1.
An empty estimate lacks observations or replicates. Inspect delivery changes,
timeouts and individual cells before applying the registered decision rule.

For the operator's wait, `charged_s` counts the later of confirmation and
receipt on success and the entire deadline on failure. This keeps an early
failure from looking like a quick delivery. Whole-call goodput still uses
actual airtime. Neither measure includes preparation or teardown.

Across connected v2 calls, `v2_compressed` counts items that shrank and
`v2_saved_bytes` totals their net savings after the four-byte length.
The `v2_picked_*` counts separate the negotiated robust and OFDM starts.
The `v2_first_*` counts use the first completed DATA burst. Calls with no
completed burst contribute to neither first-burst count. `v2_changed_first`
counts differences between negotiated and observed rungs among those with a
completed burst. The policy is provisional. A comparison between generations
alone cannot tell whether forcing a particular waveform would improve a call.

## Compare two v2 builds

When testing a change to v2, run the same plan twice. Use the same v1 build
inputs as a control. Keep the two result trees and process logs separate.
After both runs finish and their exit records pass, run

```sh
python -I -B docs/study/parity/headless/compare.py --builds PLAN.csv ../BASE ../CANDIDATE ../DELTA.csv
```

The reader checks both generations in both trees against the plan. It also
requires identical bytes in the v1 call, DATA and level CSVs for each seed.
A changed control invalidates the comparison even if its timing is unchanged.
Use a fresh output path. Keep each generation's ordinary summary for the
physical limits, raw rates and comparison against v1.

The new summary compares v2 with v2. A positive `charged_s_delta` means the
candidate took longer on average, counting the full deadline on failure.
`loss_seeds` lists deliveries that only the base completed. `gain_seeds`
lists deliveries that only the candidate completed. `first_changes` records
the seed and both first transmitted rungs. For example, `23=3>4` means
seed 23 went from robust R3 to OFDM R4. Zero means no completed DATA burst.
Check the per-build negotiated and transmitted counts as well as retries
and compression before interpreting a change. Apply the study's registered
decision rule separately.

## Send a status and a file on one v2 call

A station with a short update and a large attachment can queue both before
dialling. To see how soon the update gets through, reverse the queue and
compare the two calls. The stations use the same settings and seeded channel
as the single-item v2 study. This comparison covers one outbound queue per
dial. Separate calls, a reply from the other operator and v1 are outside it.

Use the plan format above with only `file` or `log` rows. The byte count
refers to the named file alone. Allow 1 through 16,777,160 bytes so that
the raw file, its 28 bytes of overhead and the 28-byte status item fit in
one stream. Both arms use the same first 20 application bytes of the
`status` profile. Each item is compressed independently. The caller's
identification appears once at the start of the stream on short setup or after a first burst.
The station uses a full Connect if that prefix would exceed the limit.

Freeze the plan, binary, adapter, analysis, decision and stop rules as
above. Use new output directories for this study. The runner checks the
same binary and adapter pins even though both calls use v2.

```sh
python -I -B docs/study/parity/headless/run_plan.py PLAN.csv ../ORDERS ../ORDER_LOGS \
  --batch --binary ../parity-build/docs/study/parity/headless/parity_call \
  --binary-sha256 "$CALL_SHA" --adapter-sha256 "$ADAPTER_SHA" --plan-sha256 "$PLAN_SHA" --jobs 2
python -I -B docs/study/parity/headless/compare_batch.py PLAN.csv ../ORDERS ../TIMES.csv
```

Keep `--batch` when verifying a complete run or resuming a clean prefix
with `--resume`. Row zero runs `v2-first` then `v2-last`, each in a fresh
process. Its records are `0/first/batch.csv` and `0/last/batch.csv`.
Each file has one row per item in transmission order. Call-wide fields,
including DATA counts, repeat on both rows. Count them once. Encoded sizes
are per item, excluding any caller prefix. The receiver checks content,
type, name, stream end and peer. Sample times start at dial. A missing
receipt or confirmation reads −1. Events beyond the limit earn no credit.

Read the status, file and whole-call columns together. A short status
may share its ACK with the file, or it may be confirmed much sooner.
A negative `status_charged_s_delta` means putting the status first was
faster on average. Each item needs both receipt and confirmation by the
deadline. A missed item and an incomplete batch each cost the full deadline
in their respective timing columns. The reader keeps credit for an earlier
item even if the rest of the call fails. Goodput uses those confirmed
application bytes over actual elapsed time across all calls. Report gains
and losses by seed alongside paired mean differences and standard errors.
The raw rates describe the first completed DATA burst only.
