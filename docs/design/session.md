# session

The CONNECT exchange's timing in samples, and what `rx` listens for in each call state. The session owns the exchange and the receiver reports when it has decided each frame.

All times are air times on the acting station's clock (docs/design/engine.md): when a sample is on
the air at its radio, never when a callback handled it.

## Airtimes (wideband)

The dual chirp lasts 57,600 samples. Each spread block adds 3,072 samples and
peak control adds one 1,024-sample tail. The payload contains whole 14-bit blocks
and whole bytes. The smallest common unit is 56 bits.

| Frame | Info bits | Air bits | Blocks | Samples | Seconds |
| --- | --- | --- | --- | --- | --- |
| CONNECT or CONNECT_ACK | 320 | 1,344 | 96 | 353,536 | 7.3653 |
| DISCONNECT | 160 | 672 | 48 | 206,080 | 4.2933 |

`tx::controlCode` supplies the code and `tx::robustFrameSamples` the air time.
Five rounds of both shapes in `frame_probe make` with the default gaps should
last 71.2933 s (4 s lead and tail combined, nine 1 s gaps).

## The exchange

A calls B. All times are in the sample count of the station that acts.

1. **A keys its Connect.** The frame's last sample is on the air at `e_A` on A's clock
   (`KeyDownReport::frame_end`). A announces its deaf-after `d_A = hears_again - frame_end` in the
   Connect, rounded up to 10 ms (480 samples): its PTT tail, its radio's release or VOX hang, and
   its T/R recovery, all from `audio::Playout`.
2. **B decides it.** B's receiver demodulates each expected shape once its last symbol is in
   the history. The frame ends at `e_B = start + length(shape)` on B's clock, where `start` is
   `FrameEvidence::start`, the chirp's up sweep. B's decision comes at most one receiver step
   (1024 samples), plus the analytic filter's delay (`dsp::AnalyticFilter::delaySamples()`), plus
   what a spread read needs past the frame (`rx::frameDecisionLag`), plus the decode's compute `C`,
   after that. The simulator holds a robust frame's event until its
   reads end at the station's declared costs, any other for `decode_bound` = `C_max`
   (`Threading::Inline`, engine.md, Threads), so a margin too tight for the slowest host fails in
   simulation first.
3. **B replies.** B submits its ConnectAck with `not_before = e_B + d_A + G`: the frame starts on
   the air no earlier than A hears again. `G` (480 samples) covers B's error on `e_B` and the clock
   offset. `audio::Playout` keys B's radio ahead of `not_before` when it can (PTT lead, VOX
   lead-in), and starts the frame later only when the decision itself comes late. B's deaf-after
   rides in the ConnectAck.
4. **A waits.** The ConnectAck's chirp starts by `D = max(hears_again, e_A + d_A) + 2G + L + 2τ` on
   A's clock (B's `e_B` may be `G` late, so its `not_before` is up to `2G` past `e_A + d_A`, and the
   path delays the Connect and the answer by up to τ each, `link::kRoundTrip`), where
   `L` = `session::kMaxAnswerLateness` (1.5 s, a wire-level constant in SPEC) is the protocol's answer
   envelope: every
   station starts its answer's chirp on the air no later than `L` after the answer's earliest
   start. A decides the answer missing when `rx`'s `decidedThrough()` (converted to air time)
   passes `D` with no event for it, and its retry then waits for a back-off slot. An ACK whose
   chirp starts at or before `D` wins over the timeout, however late its decode:
   - A caller cannot know its peer's timing, so the bound is a protocol constant and each station
     keeps its own lateness within it: its capture latency, the receiver's decision lag, its
     decode bound `C_max`, a control period and an output period, its key-up (the PTT command and
     T/R, or the VOX lead-in before the chirp) and its output latency (`engine::answerLateness`).
     The slowest supported station - 500 ms CAT, 200 ms card buffers each way - needs 1.47 s
     wideband. At 500 Hz, whose reads reach further, it passes the envelope by 7 ms with PTT and is
     refused (engine.md, The budget).
   - `C_max` is the decode compute on the slowest supported host. It still has to be measured on
     a Pi 5. On an Apple M-series machine the receiver runs about 230 times faster than real time,
     so an 8 s frame decodes in about 35 ms.
   - The ConnectAck's own length is not in `D`: `decidedThrough()` waits for its decode.
   - Clock offsets add nothing that matters: 100 ppm over 20 s is 2 ms.

## Retries

A ConnectAck carries its Connect's seq: A accepts only the answer to its current call
(docs/design/wire.md), so a late ConnectAck to an earlier call opens no session.

- **A retry is the identical frame:** the same seq, the same fields, so the same codeword. A new
  call (after the last retry, or the operator's next attempt) takes a new seq, the next in a
  count from a random start, past the last exchange's own: a running station draws at least 32,768
  before one comes back. A peer may hold an earlier call for 180 s, so a repeat it could meet takes
  over 180 dials a second, each cancelled before it is sent. A
  receiver can then add the LLRs of failed copies. In v1, joint combining of 16-FSK copies moved
  the CONNECT floor from -11 to -16 dB. Anything that would change between attempts stays out of
  the Connect.
- **Back-off:** two stations that call at the same moment key together and hear nothing
  (half-duplex). Draw the retry's start among N slots of one exchange each: two colliders meet
  again with probability 1/N. The slots count from the end of every hold on this station's air
  (Air time still owed to the previous call), never through it: two callers that failed the same
  short call hold for the same Ident, and their slots stay a whole exchange apart.
- **Never into a missed answer's hang:** an answer the caller found but failed to decode (or never
  found) may have just ended, and its sender is deaf for a deaf-after the caller never heard. The
  retry keys no earlier than `D + L_long + 2550 ms + G`: the latest such an answer can end (it
  started by `D`, a long frame at most) plus the wire's largest deaf-after. Air time, not decision
  progress: `decidedThrough()` is the earliest pending start and jumps as chirps resolve. Only
  slot 0 pays it; slot 1 already waits a whole exchange.
  - With listen-before-talk (M7), a station that hears a Connect addressed to it during its
    back-off answers it instead (the call-collision rule).
  - Listen-before-talk on every key-up (M7), DATA bursts and ACKs included, protects a station's
    own reception of its peer too, not only third parties (Mac): a sender keyed its next burst
    while its peer's Disconnect still had ~1 s on the air, deafening itself for 28 % of the frame,
    and decoded the rest on margin.
  - With no collision, the back-off is pure loss, so N stays small (2).
- **The limit:** after n failed exchanges the call fails, with probability (1 - p)^n where p is
  one exchange's success. The operator's patience sets n, not the modem.

## The first Connect's modulation

CONNECT, CONNECT_ACK, their retries and DISCONNECT all use spread. A repeated
answer preserves its codeword so that the caller can combine copies. The tone ACK
for a data burst remains separate. A control frame received on a different
modulation cannot start, change or close a call.

On 2026-12-16 the owner chose one call waveform after the paired study in #266.
The study's decision remains HOLD. On fading paths the average gains at 10 % frame
error were 0.701 dB for CONNECT and 0.729 dB for CONNECT_ACK. DISCONNECT gained
0.047 dB on average but lost 0.310 dB on Moderate. The lower bounds for both
DISCONNECT checks missed the registered limits. The original two-modem experiment
remains at `67f2b434` with the protocol at `3fb0cbbc`.

### Earlier first-call experiments (retired)

There is no PING, so the caller has no reading of the channel before its first frame.

- **Expected time.** A DBPSK exchange that succeeds saves `S` against 16-FSK first; one that
  fails costs `L` more, its frames plus the caller's wait and back-off before the 16-FSK retry. So
  DBPSK first pays only when `p > L / (L + S)`, where `p` is the chance that the DBPSK exchange
  succeeds. Measured (connect A/B, below): `S` = 6.9 s (9.88 s against 16.74 s with PTT,
  10.17 s against 17.04 s with VOX), and `L` = 16.5 to 35.8 s, so `p` must exceed about 0.71 to
  0.84. Pricing a failure at the DBPSK exchange alone (`p > E_d / E_f`, about 0.59) leaves out
  the wait and back-off.
- **Floors through `sim::Air`** (`frame_probe sim`, peak control on, 10 frames per point):

  | Channel | DBPSK connect | 16-FSK connect |
  | --- | --- | --- |
  | AWGN -12 dB | 0/10 | 10/10 |
  | AWGN -6 dB | 10/10 | 10/10 |
  | Good -8 dB | 4/10 | 10/10 |
  | Good -4 dB | 8/10 | 10/10 |
  | Good 0 dB | 10/10 | 10/10 |

  The on-air paths this modem was first used on read -12 to -16 dB.
- **Earlier selection proposal**
  - Send 16-FSK first.
  - Send DBPSK first only on a recent reading of the target's own signal, that is the channel
    SNR of a decoded frame from it, at or above the DBPSK connect's floor plus a margin. The margin
    covers fading (2-4 dB between AWGN and Good) and the two directions: the path loss is
    reciprocal, but each end's noise floor and TX power are not.
  - Retries are always 16-FSK.
  - The ConnectAck takes the Connect's modulation, and a repeated answer the retry's: a caller
    whose DBPSK Connect went unanswered hears the answer to its 16-FSK retry in 16-FSK.
- **Measured, reading-gated DBPSK first** (exploration, not shipped; 22 cells of AWGN, Good and
  Moderate from -12 to +20 dB, PTT and VOX, 20 matched seeds each; the gate frozen at 0 dB chirp
  SNR on a decoded 16-FSK Connect from the same peer, on a separate realisation of the same path):
  - All 440 calls connected in both arms; both floor cells (AWGN -12, Good -8) unchanged.
  - Where it pays: of the 236 admitted calls, 233 connected about 6.9 s faster (9.88 s PTT,
    10.17 s VOX) and met the SPEC's 11.0 s. Of these gains, 69 followed readings below +2 dB and
    164 at or above it (all 164 admissions there were faster). These splits describe the 0 dB
    trial; no other cut was declared before it or tested.
  - The tail near the gate: at Good -2 dB, 3 admitted calls failed in DBPSK and took 33.2 to
    52.8 s against 16.7-17.0 s; the mean saving there was +0.55 s (PTT) and -1.95 s (VOX), both
    intervals spanning 0.
  - Symmetric paths and fresh readings only: unequal directions and stale readings were not
    tested.

## What rx listens for

`ControlCheck` checks each candidate during decoding. Every key binds the called station's full
callsign (`wire::callPairKey`, wire.md: a station whose callsign shares the callee's 24-bit hash
fails every check of the call): a call request to this station under its own callsign key, every
other frame under the call's callee's (`CallControl::keys`: this station's own when it answered,
the called station's when it called; the caller also refuses a ConnectAck whose answerer is not
the callsign it called). First contact requires a valid Connect to this station on its full code.
From a peer, the call's key must pass and the control must parse; a Connect from the peer (crossed,
or the peer calling anew) passes only under this station's own key. In both cases the information length and transmitted length
must agree with `tx::controlCode` for that kind. The same rule applies during DATA.
The live session passes no short-call selection to the transmitter or receiver. This
keeps the two study kinds outside the full exchange, even under the right pair key.

The receiver knows both spread control lengths. The state determines which
frames it can accept and which key it uses.

| State | Shapes | InfoCheck |
| --- | --- | --- |
| Idle, taking calls | Connect on spread, 320/1344 | `wire::firstContactAccepts` (context: my hash and callsign key) |
| Connected | the peer's control frames, 320/1344 and 160/672 (Disconnect) | `callPairKey(peer, me, callee)` |
| Idle, not taking calls | none (rx only listens) | — |
| Calling B | ConnectAck from B under B's key; B's Connect (a collision) under mine | `callPairKey(B, me, B)`, `callPairKey(B, me, me)` |
| Answered A (ConnectAck sent) | A's Connect again (its retry: answer again), then A's first session frame | `callPairKey(A, me, me)` |
| Monitor (its own module, no session) | every shape | monitor.md, How a call opens to a listener |

## The state machine

`session::CallControl` is a pure step machine: no audio, no threads, no clock of its own. The
engine's control step feeds it and carries out what it asks.

- **Inputs** include the operator's `call(peer, stream_bytes)`, `hangUp()`,
  `takeCalls(Answering)`, `acceptCall(caller, seq, band)` and `refuseCall(caller, seq, band)`.
  The engine passes each decoded control frame and its chirp start to `heard(Heard)`, and the
  frame end and hears-again from each `audio::KeyDownReport` to `sent(Sent)`. Session has no
  audio dependency. Its only clock is `rx`'s `decidedThrough()`, via `advance(decided_through)`.
- **Settings:** the station's callsign, the back-off seed, the attempts per call (6), its own
  deaf-after (Playout's bound, announced in its frames) and the reply slack
  (`kMaxAnswerLateness`, from the engine).
- **Out:** `tx::TxJob`s to submit, each a `tx::controlTxFrame` with its `not_before`;
  `acceptance()`, what `rx` should accept (none, first contact, or the peer's pair key);
  `CallEvent`s for the operator. The engine gives `rx` both spread control shapes and lets
  the acceptance decide, so a short Disconnect can be heard in every state.
- **Deterministic:** the back-off slot comes from a `SplitMix64` seeded by the station, so a
  simulated run replays exactly.

`CallControl::call` returns true when the dial starts and its first job is queued. Only then
does the engine commit the stream to that call. A busy station ignores the dial and returns
false. An equal address, a stream beyond `wire::kStreamLimit` or an immediate encoding failure
returns false and reports CallFailed.

The caller freezes the accepted dial's exact encoded `stream_bytes` before any callsign item.
Each new dial supplies its own count, defaulting to zero for no known content. A ShortConnect
with content includes the 18-byte callsign item in `payload_bytes` on every attempt. A stream
that fits only without the item goes straight to a full call. Connect carries the unprefixed
count, including on fallback after a lost short frame. Each request saturates its own count
at 65535 (wire.md, Control frames).

Both ends publish that request's `payload_bytes` in `DataSetup`. Values from 1 through
65534 give the exact stream length. Zero and 65535 leave the end unknown. The caller
derives it from the frozen dial and the request type the peer answered.
The answerer keeps the first accepted count for the sequence across repeated answers.
A renewed sequence supplies its own count. When calls cross, both setups use the
higher hash's request even if the lower hash also had data queued.

| State | On | Then |
| --- | --- | --- |
| Idle | `call(B)` with this station's own 24-bit hash | CallFailed, stay Idle without keying. Stations with equal hashes cannot open a call in either direction. |
| Idle or awaiting short frame 3 | Full Connect from this station's own hash | Ignore it, preserving the current state and any pending reply window. |
| Idle | `call(B)` with a distinct hash | start the configured call series with a new seq, Calling |
| Idle, answering at once | Connect to me from A with a distinct hash | send ConnectAck (A's seq) at `e + d_A + G`, Answered |
| Idle, asking | Connect to me from A with a distinct hash | IncomingCall; answered as above only if the operator accepted A before it was heard |
| Calling B | ConnectAck from B, my seq | Connected; a retry waiting for its slot is cancelled |
| Calling B | `decidedThrough() > D`, no ACK | a retry timer in a back-off slot, or CallFailed after the last |
| Calling B | the retry timer is due | the identical Connect, at the slot's start |
| Calling B | Connect from B (both called) | the lower hash answers it (Answered), the higher keeps Calling (see Crossed calls) |
| Answered or Connected, A | A's Connect again, same seq, a later chirp | the identical ConnectAck after it (A missed it), unless one waits to be sent |
| Answered or Connected, A | A's Connect, a new seq, after its last frame | a new call: answer it |
| Answered A | its ConnectAck has left the air | Connected |
| any but Idle | Disconnect from the peer, the call's seq | Disconnected, Idle |
| any | `hangUp()` | Disconnect (when Connected) once the peer hears again, Idle (M3: acknowledged) |

**The operator accepts** (`Answering::Ask`). No operator can answer inside the reply window, so an
accept answers the caller's next Connect. Each Connect heard from an idle station gives an
`IncomingCall` with the caller's callsign, its signal and `next_call_at`, the earliest its next
Connect can start: the end of this one plus its reply window, a missed answer's length and the
wire's longest deaf-after, as its back-off counts it. The operator has until that next Connect has
ended. The station keys nothing before that.

- An accept stands until the caller is gone: until its last possible start after one more Connect
  lost on the way. `IncomingGone` tells of it, so an accept never answers a later call.
- A refusal keys nothing and is told once. It lasts as long as the caller goes on calling. The
  wire's ConnectNak is not sent.
- Each caller waits by its callsign, for one call: a Connect with another seq, or on the other
  band, is a new dial. The old wait ends, and the operator is asked anew. Their word names the
  call's seq and band, so a late click cannot decide the next call: a caller that starts again may
  repeat its seq. Answering one, a call of the station's own or a change of `takeCalls` ends every
  other wait.
- A short call's signature names no caller, so an asking station leaves it unanswered and the
  caller's full Connect follows: asking costs one lost short attempt.
- A renewed call from the peer of a live call, and a crossed call, are answered without asking: the
  operator is already in a call with that station, or calling it.

An internal encoding failure ends the exchange with CallFailed. A job that never entered
the queue cannot report back to start the next deadline.

Every call and every answer starts a new exchange. Queued jobs carry its generation. A late
report cannot connect an ended exchange, but still records callsign debt and reserves the
possible reply turn. Let `end` be the later of the actual and planned frame ends. The
caller's deadline is `D = max(hears_again, end + d_A) + 2G + slack + 2τ`, with `d_A` the
deaf-after it announced, since the peer waits for that one. One reception delivered twice is
answered once, and a Connect older than the exchange's latest frame from the peer reopens nothing.
Nor does one from another callsign once the peer's is known: another station can share its address.

When the lower hash's full Connect crosses a short attempt, the higher hash retires that
attempt before starting its full series. It drops queued short frames, closes the signature
window and clears the expected short code. A late playout report still reserves the peer's
reply turn and possible closing Ident. The full Connect carries the original payload count
under a fresh sequence. Only the full retry limit now applies.

The lower hash can answer a crossing only if the reply turn is free. A short
callee may still have to identify, even when the caller hears a full Connect
from the same address. A short report still due can extend that reservation.
If the turn is uncertain or held past the ordinary reply start, leave the full
reply allowance intact. Withhold the answer: the higher never answers a crossed
call, so there is nothing to wait for. The lower keys its Connect no earlier than
the higher's could-have-heard limit (the Connect heard's end plus `G + slack +`
the round trip) plus `G`, and its own held turn, where the higher takes it as a new
call and calls again at once. That holds only if the higher hears all of it before its
own retry may key: `missedAnswerOver` of the higher's answer deadline. A Connect that
cannot end, plus the round trip and `G`, by then would cross that retry on the air; the
lower keys nothing, answers the retry once its turn is free, and, with no retry by the
end of the last back-off slot's frame (the higher out of attempts), retries as any
caller does. A later Connect is considered afresh.

A call crosses only if the caller heard is the station called, by its callsign: another station can
share the address, and its call changes nothing. Two calls on different bands never hear each other.
One heard before this station's own first frame goes out is answered on its band, whichever hash is
lower; heard later (an event from before the dial), no answer could be in time, and it is ignored.

Crossed calls: on hearing the lower's Connect, the higher drops any Connect of its own still
queued (an untaken one gives its attempt back) and cancels a pending retry. Then:
- **The lower could have heard ours** - its Connect started no later than `G + slack +` the
  round trip after our latest Connect ended (an answer would have come by then), or a Connect of
  ours is on the air now (taken, not yet reported: it began after the lower's): the lower is
  answering. Wait for that answer with
  no retry before it: from the heard Connect's end plus `G + slack`, or, while ours is on the air,
  from our report (a deadline running out during our own key-down would fail or re-send the call
  over the answer).
- **It could not have** - it started later than an answer could: it called instead of answering, so
  it missed ours. Ours goes again once the lower hears again, if the attempts allow; with none
  left, wait as above, so the call still ends.

A second Connect from the higher while the lower answers would key on top of the answer; the cost
of waiting is one exchange when the lower's answer is lost.

The answerer reports Connected once its ConnectAck is on the air: A may not have heard it, and A's
retry (answered again) or A's first session frame settles that. A session that hears nothing from
its peer within the link timeout ends (M3).

**The call's data setup** (`DataSetup`, `takeSetup()`; engine.md, The data path). The data path
needs the call before DATA can come, and the answerer's Connected is too late for that: it comes on
the ConnectAck's report, a period or more after the audio, while A may key its first burst as soon
as the ConnectAck ends and B hears again. So the setup is published once per call: by the answerer
when it takes its first ConnectAck (taken is on the air; a repeated answer publishes nothing new),
by the caller when it accepts the ConnectAck. It carries the role, the peer, the seq and the
exchange's generation (a renewed call has a new one), the first data rung (the connect pick, below),
both announced
deaf-afters, `peerFreeAt()` and the air start of the peer frame it rests on (the engine attaches
the CFO rx measured on that frame, `evidence.cfo_hz`): the accepted ConnectAck at the caller, at
the answerer the Connect its first committed answer replied to (a later retry does not move it). A
setup not yet taken ends with its exchange. `setupGeneration()` is the published setup's generation
while its exchange stands: a renewed call while Answered ends the exchange with no Disconnected
event, so the engine compares the generation after every step and drops what it installed for an
older one (Codex on #143). A take is the irrevocable hand-off to the transmitter: exactly one
report follows it, in order; nothing revokes a taken job.

**The call's band.** A call runs on its caller's band, Connect to closing Ident. A station calls on
its own (`CallSettings::band`); an answerer takes the band of the chirp that called it (`Heard::band`:
the call signature's, or the Connect's) until its next call (`CallControl::band`). Every length, wait,
rung and price of the exchange reads that one band; the engine's price functions take it as their
first argument.

**The connect pick.** The answerer names the call's first data rung in its ConnectAck, always a
rung the caller receives (the Connect's waveform mask): the first of the caller's forced rung
(its `data_rung`, riding the Connect), this station's own `data_rung`, and, when this station is
left to pick (`data_rung` kNoRung, the default), rate's `connectPick` on the Connect's chirp channel
SNR (rx's `evidence.channel_snr_db`, the one reading of the channel before the first burst; rate.md,
The crossing and the connect pick) over every rung's full rate at the caller's announced deaf-after
(the engine's, `CallSettings::full_rate`), none for a rung the mask leaves out. Where none of them
is offered (no reading, say), the most robust rung the mask holds; a Connect whose mask holds no
rung of the band is not answered. A Connect offers every waveform its band carries
(`catalogWaveformMask(band)`: at 500 Hz no DPSK), and the answerer reads the offer through its own
band's mask: a call has no type. A caller ignores an answer that names a rung its band lacks: the
exchange goes on as if it had not been heard. The rung is chosen once a call, on the Connect that
opens it; a repeated answer repeats it, the same frame, so its copies still combine. A caller whose
answer names no rung of the catalog keeps its own (`kFirstDataRung` when it picks). Both setups
then start the call at the named rung. A configured `data_rung` is kNoRung or a rung of the catalog
(`validStationSettings`).

On both calls the automatic pick is the reference. For an exact nonzero `payload_bytes`,
`connectRung` compares it with offered rungs that can finish in one burst (link.md, The first
rung). The engine's `CallSettings::delivery_cost` uses the same frame capacity, effective window,
tail floor and air lengths as the sender. The caller's announcement is the sender's deaf-after,
the answerer's rounded announcement the receiver's. Keep the reference on a tie, when the count
is saturated or unknown, or when there is no geometry to price. Manual choices never enter the
comparison. A repeated answer keeps the original choice even if the next chirp sounds different.

## A short call

On by default: one short attempt, then the full Connect series (`engine::StationSettings::
short_attempts`, 1; the user's decision. `CallSettings` keeps 0, the full exchange alone, for
session's own tests). The short-call study's questions (#279) are acceptance checks on the built
link, not a gate on the default.

1. **Call signature** (caller): one spread frame behind the chirp, an RS(14, 7) code over GF(16)
   with each symbol sent as a 14-bit simplex word: 196 air bits, 101,632 samples. Its info is
   the callee's hash and the caller's deaf-after class (170 ms steps). No callsign, seq or CRC:
   the code and the pinned hash are the check (rx's KnownBlock).
2. **Answer signature** (callee): the same frame at RS(14, 8), with the callee's own hash, its
   class, and the code frame 3 must use (rate's pick on the call's reading). Calls and answers
   are disjoint codes (fec's cosets: any call differs from any answer in at least 6 symbols).
3. **ShortConnect** (caller): a control frame at the named code, CRC under the pair key bound to the
   callee's callsign (a twin of its hash, which answered the signature too, fails it), naming
   frame 4's code from the answer's reading and carrying the caller's `payload_bytes`.
4. **ShortConnectAck** (callee): at frame 4's code, naming the first DATA rung: the long call's
   pick (`connectRung`, rate's `connectPick` on frame 3's chirp SNR) within the ShortConnect's
   mask, which offers every rung's waveform as the Connect does. A short call starts its DATA on
   OFDM when the reading allows it. Both are connected.

**Frames 3 and 4's chirps** (wire.md, Chirp length requests): the station that will receive
each names it, in the same frame that names its code: the callee frame 3's in the answer
signature, the caller frame 4's in the ShortConnect (`CallControl::nameChirp`). Short where
rate's verdict pays (`rate::shortChirpPays`) for the frame's shape (spread at its
named code) at the station's reading of the signature it answers (`HeardSignature::channel_snr_db`, rx's chirp SNR), what a missed frame
costs (the sender's wait for the reply that never comes, `missedAnswerOver` past the latest
start, then the full Connect's first exchange) and what the short chirp saves (the two chirps'
difference). Without a reading, or for a shape rate has not measured, Full. Frames 3 and 4
are measured at both codes: at the full Connect's cost they go Short from a reading of about +2 dB
at 224 bits and -1 dB at 336 wideband; at 500 Hz both take 336 bits (rate.md, The short call's
codes and Short chirps). A peer's request is kept. The sender keys the named length
(`tx::TxJob::chirp`); the receiver searches for the Short chirp only while it awaits that frame
(`acceptanceChirp`, read at the CFO of the frame it named it from: the engine's
`shortChirpPrior`), its Full detector always. A lost frame 3 or 4 is never resent: the full
Connect series follows, all Full.

A measurement override, like a forced data rung (`CallSettings::named_chirp`, the engine's
`StationSettings::named_chirp`, unset by default): set, the station names frames 3 and 4 the given
chirp whatever rate would pick, still Full on a band without the short chirp (`requested`). It is
for measuring frames 3 and 4 behind each chirp on station pairs, not for operation; the first
DATA anchor stays rate's.

**The first DATA burst's anchor** is named the same way, by the answerer in its ShortConnectAck
(`data_short`, `CallControl::nameDataChirp`): on frame 3's reading, for the first rung's frame
shape (`rx::robustDataShape`, an OFDM rung's modulation and data code; each
modulation has its measured losses behind the short chirp, `rate/chirp_choice.hpp`: spread's from
-6 dB, DQPSK's from -3 dB and OFDM's from +3 dB; below them the anchor is Full), and what a
lost first burst costs (`CallSettings::first_burst_retry`, the engine's `missedTurnSamples`:
the sender keeps the bound for an ACK it could not read, one started at the window's latest
whose sender is deaf past its end, `SenderTurns::missed`, then sends the full burst again behind
the Full anchor). Both setups carry it (`DataSetup::first_chirp`); a full Connect's is Full.
Every naming site applies one rule (`session/chirp_naming.hpp`, `chirpFor` and `dataChirpFor`):
Short where the band has a short chirp and rate's verdict pays.

**Every later DATA burst's anchor** is named by the tone ACK that answers the burst before it
(`AckWord::next_short`, set in the engine's `DataReceiver::close`): the same rule at the rung
the ACK commands (the sender's own without a command), on the acknowledged burst's chirp
reading (a burst found without a chirp has none and names Full), at `missedTurnSamples`. A
Close names nothing. The sender keys Short only after applying that ACK (link.md, The anchor's
length): a missed, unusable or own-rung answer leaves the name clear, so every retry and RTO
resend goes Full.

The caller can accept frame 4 only after taking frame 3 for transmission. If the
answer arrives before the local playout report, record it on that outstanding
request. Its report still accounts for identification. The answer supplies the
peer's actual recovery time, so the report adds no wait for a missed answer.
An abandoned request with no answer retains the ordinary guard for a late report.

**The full Connect after a failed short call** starts as soon as the reply the caller missed must be
over: after an unheard answer, that signature at its latest and the longest deaf-after; after a lost
frame 3 or 4, the longer short frame at its latest and the callee's announced deaf-after. It does
not wait for the callee's Ident, because the callee still listens for it.

The callee waits for frame 3 from any caller and still takes a full Connect. Past frame 3's latest
start it listens on until that Connect could have started (`CallControl::connectPatience`). On the
wide band that is two short frames (2.76 s each), two reply slacks and round trips, three guards and
both deaf-afters: 9.3 s at 100 ms deaf-afters and the protocol's 1.5 s slack, 14.2 s at the longest
ones, 2 s more on the narrow band. Meanwhile it takes no other call signature, so a second caller
gets through on its full Connect, which the callee does take. A callee that receives neither
returns to Idle and identifies to every station. Another short attempt, and every Connect after the
first, leaves room for a missed reply and for that Ident.

### A first burst

A caller with content can skip frames 3 and 4: its DATA opens the call, right after the answer
signature. On both bands, each at its own burst lengths and `rate`'s rows for it.

- **The offer.** The callee's answer signature names a cap, the fastest OFDM rung the first burst
  may take (`rate::firstBurstCap` on the call signature's chirp reading, at this call's own times:
  `engine::firstBurstTimes`), or an ordinary code for frame 3. From then on it expects a burst from
  a caller it cannot name yet (rx.md, A burst from a new caller).
- **The caller's choice.** It takes the slowest rung up to the cap that needs no more members than
  the cap does (`engine::firstBurstRung`). The cap is priced for a lone frame, two members when it
  goes again (`engine::loneFrameSlots`; one at 500 Hz, link.md, The tail). A caller whose burst is longer runs the same rule at its own length and its own
  reading of the answer's chirp (`engine::chosenFirstBurst`): a lower rung than the cap wins, and
  with none it declines. A lower rung can need more slots, so each is checked at its own length.
  With no content, or a rung its operator chose, it declines: frame 3 goes behind the full chirp
  in the other order (DownUp), so neither end can take one for the other.
  The choice does not price the rest of the stream. Tried: decline where the first burst and the
  rest at the connect pick would take longer than frames 3 and 4 and the whole stream at that pick.
  In whole calls (10 paired seeds a point, AWGN, Good and Poor, 1 and 8 KB) it saved 15 % at 500 Hz,
  AWGN -3 dB, 1 KB, and cost 3-11 % on Poor at -3 to 3 dB and 17-30 % wideband on AWGN at 12-20 dB,
  8 KB: the call climbs past the pick after its first answer, sooner with a first burst.
- **Measured** at 500 Hz on 8,192 bytes, the short setup with its first burst against the long
  connect (`--short-attempts 1,1` against `0,0`): 5.3 % less call time, standard error 1.1 over ten
  seeds; AWGN 6.1, Good 4.5, Moderate 7.2, Poor 3.2. The mean of the paired log ratios, 240 pairs,
  every call complete, 224 with a first burst. It is the whole setup's worth, not the first burst's
  alone. Commit f386079b, each channel: `transfer_sweep --arm commands --rung auto --geometry narrow
  --if-filter 1250,1750 --snr-db -3,0,5,10,15,20 --dial-hz 7.3 --clock-ppm 50 --file-bytes 8192
  --seeds 10 --seed 27200001 --timeout-s 2400`.
- **The burst.** Its descriptor's place carries a CallBurst (wire.md): both stations, the call's
  seq, the members, the rung, the caller's deaf-after and the bytes it announces, sealed to the
  callee's callsign as a Connect is. The members are ordinary DATA under the call's key, and the
  stream begins with the caller's callsign item.
- **The callee** makes the call when it reads the header, before the members come, and answers with
  the ordinary tone ACK. A header it cannot read gets no answer.
- **The wait for the answer.** The caller waits only for an answer timed from the burst's own
  length. A callee that read the header knows the length; one that did not has no call and answers
  nothing.
- **Unanswered,** the caller asks with frame 3 under the same seq (Frame 3 after an unanswered
  first burst, below), then the full Connect follows, still under that seq. A callee that had read
  the burst takes this Connect as a repeat of its own call and keeps what it received; one that
  never heard it starts the call from the Connect, whose `callsign_item` flag says what its stream
  begins with. Nothing is delivered twice inside the call. If the Connects fail as well, the caller's content is reported failed and
  not queued again: it may have arrived (engine.md, The data path).

### Frame 3 after an unanswered first burst

**Why.** Sent again and then replaced by the full Connect, an unanswered first burst cost 42 s for a
40-byte message that needs one more burst after it, 11.7 s of it before the second burst and 15.6 s
on the Connect and its answer. Frames 3 and 4 do the Connect's work in about 6 s.

**The rule.** The first burst goes once. Unanswered, the caller keys frame 3 (ShortConnect) at the
same seq. Unanswered too, the full Connect series follows at that seq. Nothing goes twice.

**Two callees can hear frame 3,** and each has one answer:

- **It read no header.** It is still Answering: it takes frame 3 as from a caller that declined the
  offer, and answers with frame 4. It holds nothing, so the caller's stream starts at seq 0 as after
  any frame 4, its opening allowed (`DataSetup::restarts` false). The new setup replaces the first
  burst's: the dial's batch goes in it whole (`CallControl::resumes`), and no failure is reported.
- **It read the header,** and its ACK was lost. It is in the call and never sends frame 4: it keys
  its last tone ACK again (`askedAfterBurst`), once, timed from frame 3's end. That word already
  says which frames it holds, the rung it wants and whether the item is complete. The caller applies it to the same turn, so the call ends there or
  goes on with the frames missing. Its requests for the next burst's chirp are cleared, since they
  rested on a reading now old. No new field, and one path for what an ACK means. A callee that read
  the header and no member made no ACK: it stays silent and the full Connect follows. One that hung
  up since, or holds a corrupt file, answers with Close instead, once.

So the caller waits for either. Both start in one reply window after frame 3, and different
detectors read them. The first burst's turn stays open meanwhile (`asksAfterBurst`, then
`DataSender::asked` for the second window): no DATA is planned, and the full Connect waits until both
the tone window and frame 4's have closed empty. A word that decodes but answers nothing the caller
sent goes to the full Connect at once.

**Who keys when,** at the slowest station's times:

| Step | Starts | Why |
| --- | --- | --- |
| Frame 3 | the ACK window's latest start, plus an ACK, plus the callee's deaf-after and guard | a callee that answered as late as allowed hears nothing earlier |
| Its answer | frame 3's end, plus the caller's deaf-after and guard, within the reply slack | as any reply |
| The full Connect | that window's latest start, plus frame 4 (the longer answer), plus the callee's deaf-after and guard | as after a lost frame 4 |

The callee's patience after an answer that named a cap becomes one lost first burst **and then**
`connectPatience`. `calleeIdentOver` counts the same.

**The dead air stays.** The first of those rows is about 2 s after a 1.8 s window. A callee that
answered at once ends its ACK and hears again about 0.1 s after the window closes, but one that used
all its slack needs all of it, and the caller cannot tell them apart. Nothing in it is spare at the
slowest station's times.

**Frame 3** goes behind the Full chirp in the DownUp order, at the declining code, as from a caller
that declines. A callee may still be reading the places of a burst whose header it lost: that read
must not hold frame 3 back or delay frame 4. Inside a call the receiver refuses frame 3
(`ControlCheck`). A callee whose call came by burst accepts it, at that one code and from its
caller, until DATA of a second burst shows the caller had its answer (a burst that proves nothing
does not); session takes it once, at the call's seq and byte count, and ignores any other. A callee
still Answering takes frame 3 only while it takes calls.

**A crossed call.** The peer's own full Connect, by its callsign, may come while this station asks. The short attempt
ends as any does, and this station's Connect goes under a new seq with no bytes announced: what the
burst carried may have arrived, so the engine reports it failed and it goes in no other call.

**The rung afterwards.** After frame 4 it is the four-frame call's pick on frame 3's own chirp
reading, a second reading of the channel. That one burst was lost is not used. After the repeated
ACK it is what the ACK commands.

**Longer streams.** A stream whose first burst is an opening of two frames takes the same steps.
No first burst has a late window (`DataSender::lateBy`): a callee that read no header answers
nothing, and one that read it knows the length.

**Frame 3 or its answer lost.** The Connect keeps the seq, the byte count and the `callsign_item`
flag. A callee in the call by either way takes it as a repeat, keeps what it holds and answers with
a ConnectAck. The stream then starts over with `restarts` set, since the callee may hold frames.

**Hanging up** from the first burst until an answer sends a Disconnect, during frame 3 as well: the
callee may be in the call. As after any abandoned short attempt it waits for the Ident of a callee
that is not.

**Expected,** from one traced call and the frames' lengths, not measured: 42 s becomes about 24 s
where the header was lost, and 20 s about 16.5 where only the ACK was. A call whose second burst
would have been read, 20 s then, takes about 24. Over the 66 calls of 217 whose first send went
unanswered in the threshold run (29 later, 37 by the full Connect) that is about 8 s each.

**Tests** (`test_ask_after_burst.cpp`, `test_first_burst_restart.cpp`, session's
`test_first_burst.cpp`): header lost, with two items queued; ACK lost, one frame and several; the
ACK and frame 3 both lost; frame 4 lost; a hang-up during frame 3; a callee holding 0 to 12 members;
a copy of frame 3 and another seq's. Each item arrives once and no failure is reported.

### Identification

Connect and ConnectAck each carry their sender's callsign. The short frames carry neither.
A received file is delivered only once the peer has proven its callsign.

- **Short call with content.** A nonzero ShortConnect count sets `DataSetup::callsign_item` at
  both ends on every rung. The caller identifies at stream offset zero (link.md, The stream).
  DATA retries carry the item while it is due, without a separate initial or repeated Ident.
  The callee holds DATA provisional, and its ACK owns to the missing item, until the engine
  parses it and `identifyCaller(generation, caller)` accepts it (link.md, The callsign item). Session checks the live answer's
  setup generation, the caller's hash and any full name already known. A repeated proof of the
  same name succeeds and counts once. A public Ident can constrain that name but cannot release
  provisional DATA. A conflicting item fails the call.
- **Short call with zero announced bytes.** The caller keys a public Ident after frame 4.
  The callee withholds DATA ACKs until it hears that Ident. An unanswered turn before the first
  ACK keys the Ident again ahead of the next burst. The first heard ACK confirms the Ident.

**At the end of a contact** every station that keyed since its callsign was last on the air names
itself before it leaves the frequency. A whole Connect, ConnectAck or Ident clears the closing
duty. Signatures, short frames, DATA (including the first callsign item) and ACKs leave it due.
Session reads the reports in air order, with the engine reporting DATA and ACK key-downs via
`keyedWithoutCallsign`. The Ident names both ends
("VE2ABC TO W1AW") once known and is public (wire.md, An Ident is public). Frame 3 gives
the callee the caller's address. If the caller's name is lost, the callee still addresses
its Ident to that hash and leaves the peer name empty. Only a callee without the address
identifies to every station. Session checks the sender against the full peer callsign once
known, and any named recipient against its own callsign. A conflicting Ident cannot refresh
the link timer.
An Ident heard before the peer's callsign is known can only be checked against its hash, the
call addresses and the sequence. The public frame does not authenticate its sender.

- **The closer** keys its Ident on the Disconnect's own key-down, right behind it: one key-down,
  no extra turnaround, and a Disconnect never leaves without it.
- **The station that hears the Disconnect** identifies once the closer hears again after its
  Ident (`disconnectKeyDownEnd`, the closer's deaf-after, the guard), if it owes it. A receiver
  closing in its ACK turn hears the sender's Disconnect through the engine, which drops its own
  held Disconnect (`dropDisconnect`); that queues its Ident the same way.
- **A call that ends without a heard Disconnect** (the full Connect series or a short callee's
  wait ran out, the peer gave up a closing call, a hang-up before connecting): the station
  identifies when it gives up, if it owes it, after any reply it may have missed has ended. Link
  loss hangs up, and its Disconnect carries the Ident.
- A station that never keyed in the call owes nothing, and neither does one whose last frame
  carried its callsign (a caller whose Connects went unanswered). Only a whole frame counts
  (`Sent::whole`: no sample missing, no stop short): a Disconnect whose key-down was cut, its
  Ident perhaps lost, keys the Ident once more alone; a closing Ident cut short is not retried (a
  fault that persists would loop), and the station owes it at its next end.
- **An aborted call** keys nothing more, its Ident included. The operator stops
  the transmitter because something is wrong, or the frequency is in use, and a station that keys
  again by itself a moment later has not stopped. So it takes no calls either, the stopped caller's
  next one included, until the frontend says so again (`takeCalls`); the status tells which
  answering is in force. It still owes the Ident: the status says so, the
  operator can send it (`sendOwedIdent()`) or name the station by voice or key, and the station's
  next Connect, ConnectAck or Ident clears it as always. Asked for, it is a key-down of its own,
  once the peer hears again and no frame is being heard, both judged as it keys, never into a
  call; after a minute without its chance, stopped again, or cut short, it stays owed. The
  station's IdentSettled event tells the frontend which, once the wish is over.
  - **The peer** is told nothing. It frees itself at link lost, 180 s after the last it heard, on
    every band and rung: at most one key-down more (20.5 s) where a burst of its own is on the air
    then. Whatever it still sends meanwhile gets no answer.
- A closing Ident is a teardown, like a Disconnect: it survives its exchange's end. A Connect or a
  ConnectAck queued while one waits replaces it (it carries the callsign, and the Ident ahead of
  an answer would push it past the caller's reply window), and one already queued means none is
  queued (a receiver that hung up and redialled at once, its Connect behind its held Disconnect).

**Air time still owed to the previous call.** Session keeps the latest end of these reservations
in sample time. Both the advertised job time and the job handed to playout respect it. Replacing
an Ident with a full Connect, changing peers and starting another signature all preserve it.

- Hearing a Disconnect reserves its trailing Ident through the closer's recovery and guard.
  Sending one reserves the possible return Ident through its latest start, one long frame and
  the longest recovery and guard. A missed ACK may have left the peer owing an Ident. Even
  when playout cuts the key-down, the peer may use its planned end, so the retry waits too. That
  peer's own Connect ends the wait: it carries the callsign in the Ident's place. So does the
  Ident itself, started inside the reply window: later, that station is naming itself in a call it
  still believes in. An idle station therefore accepts an Ident from that peer while it waits
  (`ControlCheck`'s `ident_from`). A Grant from it ends the wait too, since it did not hear the
  Disconnect: the held one can then answer in time. Either is known by its callsign, since another station can share
  the address. A short call's signature ends no wait: it names no caller. One heard behind the Ident
  finds the air free and is answered, so a station can be called back at once; if the Ident was
  missed, the signature is refused as before.
- A Connect or a signature cut before its chirp was over leaves no reply to wait for: no station can
  have read it (`mayHaveBeenRead`). Any later cut counts as read, since a callee knows most bits of a
  signature to it.
- A grant whose call this station left holds the air to the end of its span, or until the peer gives
  the turn back or leaves too (link.md, Turn hand-over).
- Leaving an exchange with a reply pending reserves through `missedAnswerOver` of the reply's
  deadline. An outstanding report supplies that deadline even after hang-up. A whole callsign
  clears the debt, while an unreported signature can still require an Ident.
- A short caller uses the answer signature's end and deaf-after class to find the last possible
  start of frame 3. For an unheard answer it uses the latest answer start plus the signature
  length and the largest class. The callee listens `connectPatience` longer, then waits through
  `missedAnswerOver` of that deadline. A callee that offered a first burst listens for the
  burst too (A first burst), and a caller that heard the offer counts that, taken or declined. An
  offer in an answer it never heard it cannot count: allowing for the longest would hold every second
  Connect tens of seconds, so there an Ident can meet a later Connect. From there allow a reply window for keying its Ident, one
  long frame, its recovery and the guard. Frame 3 and the first full Connect after the attempt go
  before that; everything later waits for it.

An idle station takes a call only if these reservations end by its answer's first legal start
(`airFreeBy`) and nothing already committed goes first: a Disconnect, a closing Ident ahead of an
answer signature (a ConnectAck replaces it), or a key-down not yet reported. Else the answer could
pass the caller's reply window. The call opens nothing
then, and a retry heard once the air is free is answered.

A call placed while these reservations stand waits for them, up to 42 s behind a stopped short call
(52 s at 500 Hz): the callee may have answered it and will name itself. `StationStatus::call_waits`
has the reason and the time it is over.

This bound assumes a station meeting the reply envelope. Before setup, a candidate at the
deadline can need at most one long frame to read. The short-call detector's `maxReportLag`
fits within that read. The remaining decision and output costs fit the answer envelope and
the maximum deaf-after already allowed after that frame exceeds the envelope. A stalled
receiver can advance its decision cursor arbitrarily late. These timing rules cannot bound
such a stall or detect an unrelated transmission; the channel sensor does the latter (next).

**Listening before transmitting.** Before it keys what no other station waits for, a call's first
Connect or signature, each one sent again, or a lone Ident, a station that listens first asks whether
the frequency is in use: engine.md, Listening first. Session marks each job with its `AirUse`
(`Expected`, `Opens`, `Repeats`), and its deadlines count from the frame's report, so a wait costs an
attempt nothing. Never asked: an answer, an ACK, a DATA burst, a turn, a Disconnect with its Ident,
and an Ident in a place the peer keeps free for it (behind the peer's Disconnect, at the end of a
short call this station answered, by a grantee's `start_by`): the peer's own signal is what would be
heard, and the place would be lost. Not keying over a peer's frame still on the air inside a call
(Retries, above) is a separate question, for the receiver, which knows its peer's frames.

**A retry is not delayed.** One sent again needs `Clear` alone, whatever its age. After our own
key-down the sensor is Unknown for 1.39 s of hearing, on both bands, inside the 1.5 s of `L` that every caller waits
anyway: the earliest key-up after an unheard Connect is a long frame and 2.55 s past `D`, after an
unheard signature a short frame and 2.55 s. So a retry on a free frequency is never delayed. If the
missed answer was on the air, Busy ends up to 2.35 s after it, inside the 2.55 s. Only after a lost
frame 3 or 4, whose wait ends on the peer's announced deaf-after, can the sensor hold the next
Connect: by up to 2.3 s, when that frame was sent as late as the protocol allows.

Why the closer's Ident rides its Disconnect: the Disconnect is sent once and never acknowledged,
so the two frames cost one transmission, and the station that heard it identifies alone after it;
the two Idents never race. On the robust spread code the key-down is long (the Disconnect's
206,080 samples and a long frame), which a `duty_limit` longest under about 12 s reports.

When the Disconnect is acknowledged (M3), the rule changes, so that the retried frame stays
short: the disconnector keys its Ident alone, once, as soon as the teardown resolves (its
DisconnectAck heard or its retries spent; nothing waits on it), and the responder's Ident rides its
first DisconnectAck's key-down, once a call (a repeated DisconnectAck carries none). Each
station still identifies once, at its last transmission of the call.

**Inside a long contact** a station's callsign goes out at least every ten minutes of its
transmissions (`kNamingEvery`). The interval is the same for every station and has no setting, so
neither end needs to know the other's. A station bound to name itself more often than that is not
served.

- The interval counts from the end of the station's first key-down since its callsign was last on
  the air. The DATA's sender keys a public Ident ahead of a burst when its next chance could come
  too late: three turns ahead of the due time, for this burst's turn and one more unanswered.
- The callee keys its own Ident in answer, in the reply window (link.md, Periodic
  identification). Its interval began no earlier than the caller's: it keys only in reply, and
  both ends of a full call are named as it opens. So the caller's due time holds for both.
- **An answer not heard.** The callee may have missed the Ident, and would go on keying ACKs
  unnamed. The caller asks again ahead of every burst until it hears the answer. It asks only
  while its bursts are answered: in a fade the time to link loss belongs to the data, and a callee
  that hears nothing keys nothing. So a callee is past its interval only for as long as it reads
  bursts and misses every Ident between them. Its Disconnect or closing Ident names it at the end.
- **The call's clocks.** An Ident is shorter than the longest burst. An unheard exchange and two
  lost bursts, at the longest recoveries, fit inside the 180 s to link loss on every rung of both
  bands. The duty meter counts an Ident as any key-down.
- The callee answers only an Ident heard `kNamingAfter` (180 s) into the call. Before that one may
  be the Ident of a caller whose first burst went unanswered, which expects an ACK. A caller still
  unanswered by then has lost the link.
- Cost: two long frames and their turnarounds per interval, some 15 s in ten minutes.

## Duty: the operator's, with a meter and an optional warning

A transmitter's duty is the operator's to set, through power, as on other digital modes; the
station never holds the sender for it. It always shows a meter: the running key-down duty over the
thermal window (minutes: junctions settle in milliseconds, a heatsink over tens of seconds to
minutes, which is how rigs are rated, "X % duty" or "full power for N minutes"). The meter is
information, not an alarm. A warning is off by default and turns on only when the operator enters
a limit for the rig: `f`, the largest key-down fraction, the window it is averaged over, and `L`,
the longest single key-down (StationSettings, beside the keying timing). With a limit set, the
station emits an event the GUI and the TNC show when the duty crosses it, and another when it falls
back.

No limit by default, because the operator's power setting is the real control: operators run data
at about half power, and a PA rated 50 % duty at full power runs near continuously at half. A 50 %
default would fire on every file transfer (a full burst runs at about 92 %) and teach operators to
ignore it. The help text says where the setting lives, to run long transfers at about half power,
and to enter a limit only if the rig's rating calls for one. `L` bounds every burst regardless
(link's 19 s, `engine::kMaxBurstSamples`, v1's bound, kept until measured; link.md, Open). Not
built yet: the meter, the limit settings and the events.

**Why not enforce it.** The session could meet `f` only through burst length or rest it adds. Rest
after an ACK breaks the peer's timed search (the next burst starts within the answer envelope, at
most 72,000 samples late), so per turn the only rest is the turn itself: the peer's ACK and the
turnarounds. A burst of a head `H` and `n` members of airtime `M`, with the turn's rest `R`, holds
`f` over one turn iff `H + n M <= f R / (1 - f)`. `R` at its shortest is the rendered ACK and two
reply guards (`tx::ackShapeFor(rung).rendered_samples + 2 wire::kReplyGuard`) with both
deaf-afters at 0: 1.60 s on every rung (1.67 s at the gate stations' deaf-after). The smallest `f`
that lets one member through is `(H + M) / (H + M + R)`.

Computed from the code (`dataBurstSamples`, `dataWindow`, `ackShapeFor`, `anchorSamples`;
wideband, v2 at 2e803411). Members per burst at each `f` over one turn, capped at the window `W`;
"none" means not even the head fits:

| Rungs | Head `H` | Member `M` | `W` (full burst) | Smallest `f` for 1 member | `f` 0.3 | 0.5 | 0.6 | 0.8 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| robust 1 | 1.221 s | 10.240 s | 1 (11.46 s) | 0.878 | none | 0 | 0 | 0 |
| robust 2 | 1.221 s | 5.120 s | 3 (16.58 s) | 0.799 | none | 0 | 0 | 1 |
| robust 3 | 1.221 s | 2.581 s | 6 (16.71 s) | 0.704 | none | 0 | 0 | 2 |
| OFDM 4-13, chirped head | 1.453 s | 1.272 s | 13 (17.99 s) | 0.630 | none | 0 | 0 | 3 |
| OFDM 4-13, chirpless head | 0.253 s | 1.272 s | 13 | 0.488 | 0 | 1 | 1 | 4 |

A full burst runs at about 92 % duty on every rung (17.99 s against 1.60 s). The OFDM rungs share
one member length, so their rows are one; 500 Hz is M5 S6's geometry. At `f` = 0.5 no rung sends a
member with its chirp anchor, so per-turn sizing cannot serve a 50 % rig. And on a window of
minutes, per-turn rest is the wrong granularity: it would pay the peer's timed search every turn
for cooling a heatsink takes in one block. Enforcing a minutes window would instead end the
sender's turn when its duty would cross `f` and resume both ends at a time both know: a link and
protocol change, declined. The operator sets power for the rig's duty; the meter shows what the
station is doing, and a limit, where the rig calls for one, says when the setting is not enough.

## Open

- A hang-up while the answer is on the air (Codex on #143): the Disconnect waits only for the peer's
  last Connect to end, so it may key while the caller, now connected, keys its first burst, and
  neither hears the other. The caller ends on link lost; a protected slot or an acknowledged
  Disconnect (with link) would end it sooner. To settle with the M3 engine test that queues data
  before the ConnectAck and hangs up after the answer is taken.

- Two long spread frames alone take 14.731 s, before turnaround and processing.
  An 11 s exchange requires a shorter call procedure. The full exchange remains
  the fallback for any future short call.
- `C_max` measured on a Pi 5 (until then the simulator's `decode_bound` is a placeholder).
- The VOX attack bound in `K_max`.
- 500 Hz: the narrow chirp is 2.2 s.
