# TNC host compatibility

The test driver speaks the host protocol to simulated stations. Its reference is the main branch at `c683e31b24c18728726695bb05504a27a95aa70a`, especially `src/tnc/tnc_session.cpp`, `tnc_server.cpp`, `tnc_bridge.cpp` and their tests. These expectations come from reading the source. They cover the host connection independently of the radio wire format.

## Run the checks

The CTest job `tnc_transcripts` checks the driver offline with scripted byte streams. It opens no ports. A pass checks the reader, framing and assertions. It cannot establish compatibility of a running TNC.

The CTest jobs `tnc_live_*` run every example below over TCP against `tnc_pair`, two whole stations of this build on one simulated channel, through `run_pair.py`. `tnc_0` to `tnc_3` test the same session without the driver, and `tnc_program` the program itself with no sound card.

By hand, `tnc_pair` prints its two command ports and runs until its input ends. For any other TNC, start fresh, isolated simulator fixtures with no radio or physical keying. Use an unused command port and the next port for binary data. A command connection can replace the previous host. The pair and cancellation tests request transmissions. Never use an operator's running station. The driver connects only to IPv4 loopback and has no default target.

```sh
python -I -B tests/tnc/loopback.py 18300
python -I -B tests/tnc/loopback.py 18300 --cancel
python -I -B tests/tnc/loopback.py 18300 --peer 18310 --bandwidth 2300
python -I -B tests/tnc/loopback.py 18300 --peer 18310 --bandwidth 500 --ask
python -I -B tests/tnc/loopback.py 18300 --peer 18310 --bandwidth 2750
python -I -B tests/tnc/loopback.py 18300 --peer 18310 --listen-after-abort
python -I -B tests/tnc/loopback.py 18300 --peer 18310 --listen-after-abort --bandwidth 500 --ask
```

Use one idle station for the first two tests, with no answering peer. For the other tests use two stations on the same simulated channel. Each test starts with a fresh command owner. The driver expects a response to VERSION before opening the data port because a connection becomes the host with its first command, which clears the old host's data socket. Its timeouts bound the test process. Modem timing stays on the audio clock.

The idle check splits and joins commands, checks the 4096-byte boundary and requires one refusal for a longer line, then a valid reply to the following command. CR ends a command. The input reader ignores LF. Replies end in a single CR. The pair checks the initiator first on both CONNECTED lines, manual or automatic answer order, one host byte, a 4097-byte body containing every octet, short replies in both directions, drain and disconnect. The data port carries no framing or compression markers.

To test an abort with a nonempty queue, configure the simulated peer to answer the call but withhold data acknowledgements. Run `python -I -B tests/tnc/loopback.py 18300 --peer 18310 --abort-queued`. After the first byte is counted, the caller must acknowledge ABORT, report zero and emit one DISCONNECTED. Reset both fixtures afterwards. The peer need not observe a normal disconnect. `tnc_pair` needs no such peer: its host's ABORT comes seconds of air time before the first acknowledgement could.

After the final VERSION the driver checks control replies it has already buffered and both ports for immediately available bytes. It allows telemetry, finishes a partial control line within the host deadline and rejects an extra terminal event or any trailing data. It cannot rule out an event arriving later. A simulator must also exercise redial with delayed events from the first call.

The last two examples keep both hosts connected to their stations. BRAVO sets LISTEN once and aborts the first incoming call. ALPHA waits for link loss, which can take several minutes, then calls BRAVO again. ON must answer automatically both times. ASK must offer the second call and wait for a second ACCEPT. Neither host repeats MYCALL, bandwidth or LISTEN. The second call ends with a normal disconnect.

A host ABORT ends one session. The TNC restores the standing listen policy after the abort and any separate identification attempt has finished or been deferred. An operator stop at the station leaves answering off. The transcript checks the next call. It cannot establish timing of the Ident or prove that a station stopped by its operator stays silent.

## Command decisions

The right column is the target contract. A command that needs an unavailable operation must return `WRONG`. Do not replace an operation with an acknowledgement. Invalid arguments and commands in the wrong state also get `WRONG`. The exceptions for compatibility below keep their diagnostics local. The controller owns station state and reports the actual result. Only the host adapter formats lines.

| Command | Original host reply | Target and effect |
| --- | --- | --- |
| `VERSION` | `VERSION <build>` | Same prefix with this build, no banner |
| `MYCALL <primary> [aliases]` | `OK` for one to five valid calls | `OK` once the station runs on it, or at once when it must wait for a call's end or an owed ID. Reject extra calls until aliases actually work. The original bridge applies only the first name. |
| `BW500` | `OK` when idle | Select narrow through settings before `OK`, likewise |
| `BW2300` | `OK` when idle | Select wide and retain the 2300 host label |
| `BW2750` | `OK` when idle | Select wide and retain the 2750 host label |
| `LISTEN OFF` | `OK` with a local name | Stop answering, the initial setting |
| `LISTEN ON` | `OK` | Answer automatically, resume listening after a call |
| `LISTEN CQ` | `OK` | Same as ON |
| `LISTEN ASK` | `OK` | Offer one call via `INCOMING <caller>`, preserve the offer identity |
| `ACCEPT` | `OK`, `PENDING` | Accept only that offer, then `CONNECTED` or `CANCELPENDING` |
| `REJECT` | `OK` | Refuse only that offer. Reject stale decisions. |
| `CONNECT <src> <dst>` | `OK` on dial request | Select a valid local source and dial with the shared keep-open setting enabled. Report the actual outcome separately. |
| `DISCONNECT` | `OK`, then `DISCONNECTED` | Cancel setup or close the call normally. One terminal event. |
| `ABORT` | `OK`, `BUFFER 0` if previously positive, `DISCONNECTED` | Immediately abort locally and unkey. A cleared queue conveys no delivery receipt. Restore the host's standing listen policy. |
| `BUFFER` | `BUFFER <n>` | Count original host bytes staged or awaiting peer acceptance, independent of compression. Report zero promptly on drain. |
| `SN` | `SN <dB>` to one decimal | Use the controller's measured value |
| `BITRATE` | `BITRATE (0) <n> BPS` | Use the controller's rate |
| `STATS` | `STATS` and named fields | Same field names, sources and idle semantics, including no invented measurements |
| `SENDMSG <text>` | `MSG QUEUED <id>` | Connected only. Shared message queue, then `MSG DELIVERED` or `MSG FAILED` with that ID. |
| `SENDFILE <path>` | `FILE QUEUED <bytes> <name>` | Connected only. Shared file handling, then `FILE SENT` or `FILE FAILED`. |
| `MONITOR ON` | `OK` when idle | Enter passive monitoring and inhibit calls |
| `MONITOR OFF` | `OK` when idle | Restore the standing listen policy |
| `MONITOR SAVE <dir>\|OFF` | `OK` if accepted | Require the shared save policy and actual ability to save |
| `COMPRESSION [ON\|OFF\|TEXT\|FILES]` | `OK`, omitted means OFF | `OK` for compatibility, local notice that compression is automatic. The link chooses compressed or raw per chunk. |
| `CHAT ON\|OFF` | `OK`, no effect | Same, local notice |
| `CWID ON\|OFF` | `OK`, no effect | Same, local notice that no CW ID is sent |
| `PUBLIC ON\|OFF` | `OK`, no effect | Same, local notice |
| `P2P [SESSION]` | `OK`, no effect | Same, local notice |
| `WINLINK [SESSION]` | `OK`, no effect | Same, local notice |
| `IGNOREKISSDCD` | `OK`, arguments ignored | Same, local notice |
| `RETRIES <nonnegative integer>` | `OK`, no effect | Same, local notice. The link owns retries. |
| `CALLINT <nonnegative integer>` | `OK`, no effect | Same, local notice. The link owns call timing. |
| Unknown command | `WRONG` | `WRONG` |

## Further integration coverage

Check controller events against the transcript as the corresponding operations become available. An accepted command alone cannot prove a changed band, a working alias, actual keying or the receipt of data by the peer. Test offer withdrawal, owner replacement, redial after abort, crossed calls, stalled readers and acknowledgements lost across turns. Keep unsupported extensions explicit. Test the station's PTT edges and host heartbeat separately from command replies. The driver tolerates telemetry interleaved with replies, `BUSY ON` and `BUSY OFF` of a station that listens first included. It does not prove the timing of telemetry, or that a queue drained only after a peer ACK.
