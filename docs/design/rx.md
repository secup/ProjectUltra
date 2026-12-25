# rx

## Purpose

The receiver pipeline: from received audio to `RxEvent`s, every frame through the same steps
(SPEC, The receiver pipeline): acquire, slice, demodulate, measure, decode, recover (bounded),
emit. It makes no protocol decision: what a frame means is `wire`'s and `link`'s. M2 builds the
robust receiver; OFDM members (M4) join the same steps.

## Interface (M2)

- `rx/rx_event.hpp`:
  - `FrameEvidence {start, end, cfo_hz, channel_snr_db, carrier_snr_db, chirp_strength,
    chirp_order, bit_information, clock_ratio, data_evidence, reread_attempted,
    reread_accepted}`, one per demodulated frame,
    decoded or not. For a robust chirp's own frame, `cfo_hz` includes the payload's residual
    only when the frame is accepted. A refusal reports the chirp's CFO even when another
    shape has the strongest carrier. See [DATA measurements](#data-measurements-and-cost-m5-s5a) for the
    OFDM member summary. `end` is one past
    the frame's last symbol in the stream (a member's own place; a failed frame as the shape its
    event reports), as the receiver's card heard it: the frame's, not the burst's end on the air
    (Bursts, below); `carrier_snr_db` is -inf when no payload symbol was heard; `chirp_order` is
    the frame's chirp's mark (`sync::ChirpOrder`), read on a failed frame too; `bit_information`
    is its soft bits' mean information per coded bit as first read, before decoding
    (`phy::bitInformation`; rate reads its codes' thresholds in it, docs/design/rate.md);
    `clock_ratio` is the drift model's ratio when rx found the frame's chirp, the one every place of
    its burst was laid with: link converts the burst's nominal length with it, never with a later
    `clockRatio()` the burst's own members may have moved (#141); `reread_attempted` and
    `reread_accepted`, only on OFDM DATA members, say whether the member's soft re-read ran and
    whether it was accepted (Soft re-read, below);
  - `RxEvent {kind, modulation, code, info, evidence, outcome, copies, member, last, tried}`, kind
    `FrameDecoded` or `FrameFailed`; `last` marks the chirp's final event (a lone frame's, or its
    burst's last place), the one link answers a burst on; `tried`, a chirp's own failed frame's
    `ShapeReading {modulation, code, carrier_snr_db, bit_information}` at each shape (Emit).
- `rx/data_shape.hpp`: `robustDataShape(rung)`, a data frame's shape on a robust rung
  (`kDataInfoBits` = 480 at the rung's rate; Data shapes, below).
- `rx/robust_receiver.hpp`: `RobustShape {modulation, code}`, a frame the receiver may meet after
  a chirp. `Acceptance(info, code)` judges the block with the decoding codec's own
  `CodeSpec`. This applies to every iteration, including known bits, retries, joins and
  soft rereads. Refusal leaves longer shapes in the search. The receiver exposes
  `RobustReceiver(band, shapes, accepts)`: the band's full chirp and its robust modems;
  `push(audio, events)`; `finish(events)` when a recording ends; `bufferedSamples()`;
  - `setExpectation({accepts, known}, from)`: frames whose chirp starts at or after stream sample `from` are
    judged by `accepts`. Each frame takes the acceptance in force at its chirp's start when
    detected, and a pending one is re-targeted until its first shape is tried, its burst
    included: a burst named after its chirp was found (link sets it when its ACK leaves, and the
    peer's chirp may be found first) reads every member, and a burst withdrawn reads none (Codex
    found the burst's places kept from detection). Re-trying a tried one would join its held
    reception with itself, so set it before the frame can arrive: a
    station sets its reply's acceptance when it sends. Each call opens an epoch: refused
    receptions join only within theirs (below). An OFDM burst expectation's decoder takes its
    rungs' tables and codes from the receiver's formats (`FormatCache`), each built the first time
    a call asks for it: rebuilt on every call, the data rungs' codes were ~92 ms of each call on
    the Mac (Codex measured 170-215 ms on Windows); from the cache a call takes under 0.1 ms on
    the Mac, and a geometry's first call builds them (95-113 ms).
    The station supplies one `KnownBlock {code, values, mask, scope}` per expected code.
    `wire::knownBlock` lays out the pins as fec sees them (whitened content, then the CRC,
    MSB-first, mask 1 = known). `CodeSpec` equality requires both lengths and the family to match. A
    shape whose code cannot decode with nothing known (`fec::decodesWithoutKnownBits`: a short
    call's signature, fec.md) is read only while the expectation carries a block for its code.
    Outside those windows the receiver never demodulates it, and every other session's decode time
    and report lag stay as they were. The other control codes are the expectation's to list
    (`Expectation::controls`, `engine::controlCodes`: the ordinary two, and the short call's frame 3
    or 4 while its code is named); `rx::decodable` is the one test, for the reads and for the time
    kept for them. No setup frame can pass in a session, so none is read there. With the default scope `Hypothesis`, decode first with
    the known bits pinned, then free, so a crossed Connect can decode while a ConnectAck is
    awaited. Use `Required` only when every acceptable frame of a single-pass turbo control
    code must share those bits. In the short-call study the caller knows the 88 bits of
    frame 4's header and padding for its selected code. Each reading, including a join,
    runs one constrained decode through the same acceptance check. A refusal ends that
    reading. Signatures and DATA keep the default behavior regardless of scope.
    Pinned bits are certain, so acceptance tests only the free ones. The check (wire's CRC)
    must lie among them. A block
    known in full would pass any frame of its size (the long DBPSK attempt took a long 16-FSK
    frame's template at -12 dB, and a stale template's bytes won over the frame sent), so
    `setExpectation` drops it. A caller awaiting its ConnectAck knows 248 of 320 bits. Half of 20
    such 16-FSK frames decode at -12.7 dB free and -14.1 dB with them: 1.4 dB, 1.2 to 1.5 over
    seeds 1-6 (interpolated between the 0.5 dB points bracketing 10 of 20, every decode matched to
    its frame; no join). fec alone gains 2.6 dB (docs/design/fec.md): the chirp's detection runs
    out near -15 dB. `rx` stays plain bytes: neither session nor engine sees fec.
  - `work()` reports the last push or finish. Count each detector report as a chirp
    and each shape actually tried on its first frame as a candidate. One push can
    report work while another gives the frame verdict. Each pinned RS16 search
    records its code and signed margin in nats (score minus threshold, zero passes).
    A search without a score has an empty margin. The free read after a refusal has
    no hash to pin and counts only as a read.
    At a station a chirp can open at most `sum(2 + residual_rule)` signature readings,
    summed over the RS16 shapes. Each gets its first CFO reading, at most one alternate
    if the modem supports it, and at most one join. There is one pinned chain per
    reading and no later passes for signatures. The budget can only reduce the count.
    The receiver reserves that much once and keeps the storage across pushes.
    A push can cover several chirps and the vector can grow to retain all readings.
  - `decidedThrough()`: every frame whose chirp starts before this stream sample has had its
    event, so a frame expected by then with no event is missing, not late. It is the earliest
    pending chirp, or the last decided step less the detection span: a chirp is reported within
    the detector's report lag of its start, 2.7 s wide and 5.8 s narrow (was a fixed two dual
    chirps, 2.2 / 4.2 s: pairs now compete for their sweeps, docs/design/sync.md). A station that
    takes short calls builds a faster detector: 2.05 s wide, and at 500 Hz 4.45 s, or 3.46 s under
    an expectation with a frame that ends sooner (`needsEarlyReport`). It never decreases.
  - `decisionLag()`: a frame accepted, and not read behind a control frame (below), as a shape whose last symbol ends at stream sample e has had
    its event by the push that takes the stream to e + decisionLag(): the analytic filter's delay,
    one 1024-sample decision step, and a sample for the frame's fractional start (about 1.7k
    samples), plus its read's tail (`RobustReader::tailSamples`: 0 for DQPSK, the
    search's reach past the frame for the spread modem; rx reads a shape only once its tail has
    arrived). Three different promises: an accepted frame's event by its end + decisionLag(); a
    refused frame's `FrameFailed` only once its longest shape has been tried (with only the two
    control shapes, a short frame waits another 48 blocks or 147,456 samples); and whether a frame is missing,
    which only `decidedThrough()` says. Stream samples only: the decode's CPU time is the caller's
    bound.
  - `closureLag(burst)` (M3): every chirp found ends in exactly one event marked `last`, a burst
    nothing decoded included (a chirp inside a decoded frame, its own payload, ends in none). A
    burst of that geometry whose chirp starts at stream sample s (`evidence.start`) has its last
    place end at E = s + (chirp + W member spans) x its `clock_ratio`; its `last` event comes by
    the push that takes the stream to E plus closureLag(burst). The lag is decisionLag() plus what
    can come later than E: the first frame tried as a longer shape than the burst (it is refused
    only once every shape has been), and the step that takes the chirp's report (longestReportLag()
    after its start), both bounded over every ratio the drift model accepts (500 ppm); the chirp's own
    stretch, since rx lays the members from the chirp's nominal span (C x 500 ppm, 29 samples on
    the wide chirp: Codex on #144, a slow card's event came 9-10 samples past the bound without
    it); 2 samples for a place's fractional start and its span's ceiling; and the widest read's
    tail over the receiver's shapes, every span at its bound (the lock spread, 500 ppm over the
    whole burst, the phantom CFO): 0 unless a shape's read searches. The robust bursts
    link sends run past the first two (the shortest full one, rung 1's single member, is the
    longest frame itself), so on them it is decisionLag() + 31. Link adds it, and its own push
    cadence, to its answer deadline.
  - `clockRatio()` (M3): receiver samples per sender sample, the session's drift model as the
    decoded burst members taught it (below, Drift); `newSession(from)`: a new peer, whose sound
    card is another, so the model starts again (the engine calls it when a session opens, `from`
    the chirp of the frame that opened it). A burst whose chirp starts before `from` never teaches
    the new model, wherever it is when the call comes: still being read (a window's empty last
    place), or found later (Codex found an old burst's line committed after the reset).
  - `restartClock(from)`: that model alone starts again; the paths' evidence, the acceptance and the
    held receptions stay. A listener between two stations calls it when the sender changes.
- `rx/member_timing.hpp` (M3): `measureFrame(analytic, reference, {first, stride, cfo_hz,
  reach})`, a decoded frame's place against its own bits modulated again: `FrameTiming {at,
  lag}`, its sender sample `at` heard `lag` samples after where it was read.
- `rx/band_receiver.hpp` (M6): `BandReceiver`, one `RobustReceiver` per band a station may be
  called on (Two bands, below). Every event's `evidence.band` is its receiver's.

## Two bands (M6)

A `RobustReceiver` is one band's: its chirp, its robust modems, its OFDM geometry. A station that
answers on either band runs one per band on the same audio.

- **Which band a caller is on is what its chirp says.** Neither band's chirp fires the other's
  detector: rung 2's frame on each band at -10, 0, 20 and 60 dB in 3 kHz, 20 seeds each, was found
  160 times of 160 by its own detector and never by the other's.
- **`follow(band)`** from the call's first frame to its end: that band alone is read. The others are
  given silence for the call's audio, so every stream counts the same samples and a chirp found
  later has its true place. Their events are dropped. A band heard again gives no frame that
  started before it was: one under way when its band was left would otherwise be reported behind
  `decidedThrough` (Codex).
- **With none followed** an expectation goes to every band. It is of first contact: a burst, a short
  chirp, an ACK or a clock are a call's, and need its band.
- **Cost, idle in noise** (Apple M4, Release, the default report lag): 0.66 % of a core wideband,
  0.68 % at 500 Hz, most of it the chirp search. Not measured on the Pi5.

## The robust receiver

One object per received stream. Each `push`:

1. **Acquire.** The audio goes to the `sync::ChirpDetector` and through one analytic filter (100
   Hz transition, 60 dB) into a history of analytic samples.
2. **Slice.** A detected chirp becomes a candidate frame. The robust receiver currently places
   the first symbol two nominal sweep spacings after the detected start, including its fraction
   and adding the analytic filter delay once.

   **Clock model for the payload origin (M5).** In samples let D be the sweep spacing,
   T the duration of one sweep, and `ρ = 1 + ε` the receiver samples per sender sample.
   The [raw detector start](sync.md#clock-bias-in-chirp-cfo-and-timing) is late by
   `(D + T) ε / 2` to first order because the matched peaks follow the sweep centres.
   The true payload starts `2 ρ D` after the transmitted start in receiver samples.
   With a certified ratio the first symbol's origin (the first LTS CP for OFDM) is therefore

       detected start + fraction + 2 D + (1.5 D - T/2) ε + analytic filter delay

   Keep the chirp meter at its original coordinate. With no ratio estimate, using ρ = 1
   at an actual +200 ppm puts the origin 6.24 samples early wideband and 11.04 early at
   500 Hz. Correcting just the spacing with `1.5 D ε` instead leaves the origin **late** by
   2.40 and 4.80 samples respectively. All signs reverse at -200 ppm. These are clock terms
   alone. At the design delay the wideband window allows 8 samples early and 24 late.
   A +200 ppm card therefore consumes 6.24 of the 8 early samples at the origin. A
   nominal stride loses another 0.2304 sample per 1152-sample symbol. A certified clock
   estimate must enter the origin as well as the stride.
3. **Demodulate**, as each expected shape, shortest on the air first, once that shape's last
   symbol and its read's tail have arrived: the shape's reader (`phy::RobustReader`, from its
   modem's entry in the robust-modem table, phy.md) at the chirp's CFO. DPSK removes the residual
   CFO its symbols show when it stands out of its noise (`ResidualCfo::Significant`,
   docs/design/phy.md). Every read carries the spans a search may take (`frameRead`): the chirp's
   timing lock error, three of its geometry's lock spreads (sync.md, Chirp lock error: 81 samples
   wideband) plus the drift model's ratio span over the members before it; the chirp's phantom CFO
   (`sync::phantomBoundHz`, 4.8 Hz wideband); and the drift model's ratio span
   (`ClockTracker::ratioSpan`: the whole 500 ppm until the model has an interval, then the
   slope's interval about wherever `ratio()` stands). DQPSK reads at the given place and
   ignores these spans; the spread read searches them.
4. **Measure.** The carrier SNR is the frame's own (signal per used bin over its noise bins): its
   quality, the transmitter's distortion included. The channel SNR is the chirp's power
   (`sync::chirpPower`) over the channel's noise in 3 kHz, read in the chirp's silent gaps
   (`sync::chirpGapNoise`): one scale whatever the modulation, and blind to the frame's own
   distortion. An FFT bin of N samples holds N times one sample's noise variance.
5. **Decode.** `fec::Codec::decode` with the caller's `InfoCheck` on the soft bits as read; a
   DATA frame it refuses is decoded again by iterative demapping (Decode: iterative demapping,
   below). The first shape it accepts ends the candidate with `FrameDecoded`.
6. **Recover.** Each hypothesis is bounded and stays only while its measured win rate pays its
   CPU (below), in this order:
   1. a refused frame is joined with the earlier refused receptions of the same shape it matches
      (`rx::CopyCombiner`). Where one matches, the frame's own later passes leave time for one more
      decode, the sum's: a burst's last frame, answered a decode bound after its end, has none for
      all of them and a join on the slowest station. Until this the passes took it and the join was
      refused there: a rung 1 frame, whose burst is that frame alone, never joined its
      resend (`test_robust_read_budget.cpp`, AWGN -17 dB, no copy decoding alone: 0 of 6 pairs, now
      5). A joined decode keeps the refused read's CFO and reports its span unknown
      (`FrameEvidence::cfo_span_hz` NaN): the sum confirms the payload, not any copy's CFO
      (rate.md, Short chirps);
   2. a refused frame of a modem whose read follows the residual rule (DPSK, its entry's
      `decode.residual_rule`) is decoded once more at the other CFO: the chirp's own when the
      residual was removed, the residual's when the frame showed one too weak to stand out. A frame
      every hypothesis refused is held for the next ones at once: provisionally, until every shape
      has refused it.
7. **Emit.** A candidate no shape decodes ends with `FrameFailed`. Under a chirp that names a
   burst it carries the attempt at the burst's member shape: link expects that shape there, and
   rate counts every refused frame at the marked rung (Codex on the rate branch). The shape a
   frame most resembles tells modulations apart (DQPSK and 16-FSK each reported as itself down to
   -15 dB) but not two shapes of one modulation: 16-FSK R1/4 and R1/2 (rungs 1 and 2 before the
   spread modem took both, whose two shapes read alike in turn) read alike, so it named either, and
   rate dropped a random share of the failures (`tests/rx/test_burst_joins.cpp`: a rung-2 burst,
   spread R3/7, refused at -17 dB beside rung 1's spread shape, each member reported as rung 2).
   Otherwise it carries the attempt whose
   used bins stood highest over its noise bins: the modulation the frame most resembles. A false chirp
   costs one decode per shape and never a false frame. A chirp's own failed frame also carries
   every shape's reading (`tried`, in the order tried: shortest on the air first, but a DATA frame
   read behind a control frame after it; only those tried before its verdict
   when a later member decoded first): a session weighs which frame it was by them, not by the one
   shape reported. Bit information tells the shapes apart where carrier SNR cannot: DBPSK and DQPSK
   use the same carriers, so a DQPSK frame at 10 dB reads 15.4 dB as itself and 12.6 dB as DBPSK,
   but 0.997 and 0.60 bits per coded bit (0.27 as 16-FSK).

## Bursts (M3)

A data burst is one dual chirp, then up to the window's frames of one shape back to back, each
with its own DPSK reference (`tx::robustBurst`), as v1 sent them: a chirp on every frame would
cost 1.2 s of a 3.46 s 16-FSK frame, 26 % of the air. link names the burst in the expectation
(`BurstExpectation`: the member shape, the most members its window allows).

- **The chirp's mark picks the burst.** `Expectation::burst` is the burst under an `UpDown`
  chirp, `Expectation::down_up_burst` the one under a `DownUp` chirp (the mark, docs/design/sync.md):
  while a rung change is outstanding link names both, the old geometry and the new, and each
  chirp's members are read as the one its order names. A chirp whose order has no burst heads a
  lone frame (its first place, read as every expected shape). rx reads no member as the other
  order's geometry: the mark was never misread in 3905 chirps found at -14 to -8 dB (sync.md), so a
  second read would cost CPU for nothing. Tests `aChirpsOrderPicksItsBurstsGeometry`,
  `aDownUpChirpWithoutItsExpectationIsALoneFrame`.
- **The first frame's decode overrules the mark.** The sender steps down on its own after
  unheard turns (docs/design/link.md), so a burst may come at a rung the mark does not name.
  `Expectation::other_bursts` lists every robust data shape the call may send, each with the
  sender's window at that rung. Every burst named or listed must be of a shape the receiver
  reads (asserted in `setExpectation`: a station built without the data shapes heard every data
  chirp as a lone failed frame, engine #141). The chirp's first frame is tried at every shape
  the receiver holds, so one decoded as a listed burst's shape opens that burst (`burstShaped`: the named one,
  then `other_bursts`, then the other order's), its members at that shape's places and its events
  at that shape: link takes the shape as the sender's rung (`decoded_at`). Members read ahead at
  the named burst's places while the first frame waited for a longer shape are dropped with their
  holds and read again. A first frame nothing decodes leaves the named burst: its members at its
  places, every event at its shape, the end link keys its ACK from. Trying each listed shape's
  places for the members too was weighed and left out: the burst's last event could then come
  only after the longest layout (rung 1's, 10.5 s a member), long past the named burst's end
  where link answers; on link's model (#137) the first decoded frame settling the shape kept every
  run live. Tests `aBurstOpensAtTheShapeItsFirstFrameDecodes`,
  `membersReadAheadAtTheNamedPlacesAreDroppedForTheDecodedShape`.

- **Placed, never re-timed.** Member k's first symbol is the chirp's end plus k member lengths,
  and its symbols are strided by 1024, both on the sender's clock: times the session's clock ratio
  (`clockRatio()`, below), taken when the chirp is found. A member is never re-sliced from its own
  timing (SPEC: per-member re-slicing lost about 50 % of bursts on fading).
- **A member that fails does not end the burst.** The next is read at its place all the same, so
  the end-of-turn member still arrives and the sender gets a selective ACK with the hole (v1's
  fixed-length frames). A first member no shape decodes still opens the burst (v1's lost first
  frame); a first frame decoded as another shape (a control frame) stands alone.
- **A lost first member does not wait for a longer shape.** Once the first frame has been refused
  as the burst's shape, the later members are read as they arrive, even while it waits for a
  longer shape (the long spread control frame lasts 288 symbol times, while two
  rung-3 DQPSK members take 242). A member that decodes shows the burst on the air,
  inside any longer frame's span: the first frame is reported lost at once and the members follow
  in order. Until one does they wait for the first frame's verdict: decoded as a longer frame,
  they lay inside it and are dropped with their held readings.
- **One event per member, in order,** with its index (`RxEvent::member`), the chirp's shared
  evidence, the carrier SNR and end its own. rx reads every place up to the window and marks the
  last place's event `last`: it closes the burst's evidence, and link answers the burst on it.
  It is not the burst's end on the air: `evidence.end` is the reported shape's last symbol,
  without the peak-control tail, and on a burst no member of which decoded that shape is the best
  reading's (a rung-2 reading on a faded rung-1 burst of one ends 245,760 samples early: Codex).
  link computes the end from the chirp, `evidence.start` plus `heard()` of
  `tx::robustBurstSamples` for the rung the mark names, the length the sender rendered (link.md).
  A sender fills
  every place (link.md: places past its due frames repeat its oldest unacknowledged ones), so a
  place with no signal is a lost frame, reported `FrameFailed` with its carrier SNR. A threshold
  on energy would end a burst at a member lost in a fade.
- **A member holds the channel** as a decoded frame does (below).

## Data shapes (M3)

One 480-bit information block (60 bytes, wire's data frame) on every robust rung, at the rung's
code rate (`robustDataShape`), so a frame cut for one rung is resent at any other as it is:

| Rung | Modulation, rate | Shape {info, air} | Symbols | Frame |
| --- | --- | --- | --- | --- |
| 1 | spread R3/14 | {480, 2240} | 160 blocks of 14 bits, 3072 samples each | 10.24 s |
| 2 | spread R3/7 | {480, 1120} | 80 blocks of 14 bits | 5.12 s |
| 3 | DQPSK R1/4 | {480, 1920} | 121 (8 carriers x 2 bits, and the reference) | 2.58 s |

Rung 1 was 16-FSK R1/4 {480, 1920} (480 symbols, the same 10.24 s) until the R1 comparison
(phy.md, R1 verdict), and rung 2 16-FSK R1/2 {480, 960} (240 symbols) until rung 2 took the spread
modem too (phy.md, Rung 2 on the spread modem); the spread modem's FER through this receiver is
phy.md's (Measured through rx). Member FER through this receiver (bursts of three; rung 1 alone,
one member fits 19 s), 30 to 60 seeds per point, channel SNR, a 37 Hz dial, measured 2026-12-12
with a scratch probe over the tests' air (`tests/rx/air.hpp`), rungs 1 and 2 then 16-FSK R1/4 and
R1/2:

| Rung | AWGN | ITU Good |
| --- | --- | --- |
| 1 | 0 % at -12 and -11 dB; 98 % at -13 | 58 % at -12, 42 % at -11, 28 % at -10, 5 % at -8 |
| 2 | 0 % at -10 and -9 dB; 13 % at -10.5, 76 % at -11, 100 % at -11.5 | 63 % at -10, 52 % at -9, 42 % at -8, 31 % at -7, 16 % at -6, 8 % at -4 |
| 3 | 0 % at -3 dB; 57 % at -4, 100 % at -5 | 32 % at -2, 18 % at 0, 7 % at 2, 3 % at 4 |

v1's -10 dB (its file-transfer bar, 41.8 bps) is -9.3 dB on this scale: rung 2 (16-FSK R1/2 then)
held there on AWGN, three frames of 52 payload bytes a 19.6 s turn (about 64 bps). On fading the FER falls slowly with SNR,
so rate chooses on goodput, joined copies included, never on an FER bar.

## Drift (M3)

Two sound cards never share a clock (20-50 ppm apart is common, cheap USB cards 100-200), and one
dual chirp cannot tell the clocks from the CFO. Read at ratio 1 through a card 200 ppm fast, three
16-FSK members at -10 dB decoded 47 of 60 (the third 9 of 20) where read at the true ratio all 60
did; DQPSK at -2 dB, 46 of 60 against 55 (20 seeds each). So the receiver learns the ratio:

- **Each decoded member is timed on its own bits.** rx encodes its block again (fec), modulates it
  (`phy::robustModulate`, the transmitter's frame before peak control) and correlates it with the
  history around where it was read: block by block, four symbols each, coherently within a block
  and in power across blocks, so a residual CFO or a fade's phase does not decorrelate it (four
  symbols turn 0.13 cycle at 1.5 Hz: the chirp's CFO error on fading plus ITU Moderate's Doppler).
  One FFT per block gives every lag; the lag is the power-weighted centre of the main lobe (above
  half its peak), so paths closer than the lobe (about 24 samples: the robust waveforms fill about
  2 kHz) give their mean delay. The search reaches 3 ms (the longest delay spread the earliest-path
  chirp timing leaves) plus 500 ppm of the burst up to the member's end. Measured (a frame read 40
  samples early, 37 Hz dial, 20 seeds): on AWGN at the floors, 16-FSK -10 dB rms 0.30 samples and
  DQPSK -2 dB 0.07; on ITU Good (16-FSK -6 dB, DQPSK +2 dB) the lag sits +11 samples on average
  past the earliest path, half its 24-sample second path, rms 15: the paths' mean delay, which
  wanders from burst to burst and which the model weighs by its spread.
- **sync's `ClockTracker` is the model** (docs/design/sync.md, Sound-card drift): a line through
  each burst's timed members, its residual kept (a switched path moves one member off it), the
  mean over the last 8 bursts, applied only past Student's t at a two-sided 0.27 % against the
  larger of the bursts' spread and the members' pooled timing noise. A burst of two members
  teaches nothing alone. The receiver owns it; a candidate takes the ratio in force
  when its chirp is found, so a burst's members are read at one ratio. It never re-slices: a
  member's timing only teaches the next bursts.

**A decoded frame holds the channel.** A chirp found inside a decoded frame's span (its chirp's
start to its last symbol) is that frame's payload, not a frame, and ends without an event. A strong
16-FSK payload passes the detector's noise-calibrated threshold now and then (its statistic is not
noise's): at 10 dB, three chirps in a 140 s `frame_probe sim` plan, with S·TB 16-19 against ~1140
for real chirps. Each cost a decode per shape, a `FrameFailed`, and a held reception that pushes a
real one out of the combiner. The span's end gives way by `kGapGuardSamples` (the paths' spread and
filter tails), so a job's next frame, whose chirp starts where this frame ends, is never dropped.
A decoded burst member holds its own span the same way. A chirp inside a member not yet read waits
for it without a rule of its own: its candidate decides only once its longest shape has arrived,
and the burst's shape is one of the shapes.

A tone ACK that passes its window's check also holds the channel. Its span starts at the
refined sync time and ends one sample past the last tone, `phy::ackSamples(code.air_bits)`
samples later. The same rule applies to a pending chirp and one found later. Its start must
be strictly inside the span and more than `kGapGuardSamples` from the end. It then gives no
frame event and leaves no copy for combining. The detector still counts the chirp. A
refused ACK claims nothing. End times exclude the transmit filter tail.

At 48 kHz the longest VOX lead test on rung 1 puts the first ACK at air samples
[1,530,784, 1,604,512). A chirp reading at 1,548,279 comes from that word even without
noise. With PTT, a reading begins 11,168 samples **before** the sync. That candidate can
still give a failed frame. Extending the hold back to every overlapping sweep would lose
a real control at that offset. In `tests/rx/test_ack_span.cpp` both that control and the
ACK decode, as does a control starting at the end of a word in a separate trial.

**Decisions on a fixed step.** The receiver advances its candidates only when the stream reaches a
multiple of 1024 samples, counted from its first sample. The detector and the history have then
seen exactly the same samples however the audio was cut into pushes, so the events are the same
for any push size (tested down to 1 sample).

**Bounded memory.** The history keeps what a new chirp may need: a dual chirp, the detector's
latency (within one dual chirp of the chirp's end), the longest shape's frame and a step. It is
trimmed in amortised blocks, so it holds at most twice that: about 12 s with 3.5 s frames.

**No absolute level.** Detection, demodulation and decoding are ratios; the test runs at -40 and
+10 dB receive gain.

## Decode: iterative demapping (DATA frames, M3)

A robust DATA frame that both first decodes refuse (pinned, then free: Interface) is read again by
iterative demapping (`decodeBlock`, `decodeAgain`, `rx/robust_decode.cpp`): the demapper and the
turbo decoder trade extrinsic information over the frame's soft symbols. Receiver only: the
transmitter, the code, the labelling and the wire are unchanged.

- **One loop.** `decodeAgain` is the pass loop of every robust modem: each later pass is the
  reader's `reread` on the chain's a-posteriori LLRs (phy.md, The robust-modem table), then a
  decode. A modem's entry says whether a pass can move its soft bits (`decode.rereads`); the
  joined receptions' chain rereads their summed metrics through the same interface. No modem has
  a loop of its own.
- **Why it gains [C].** A 16-FSK symbol's four bits share one tone. The bitwise demapper
  (`phy::softBits`) marginalises each bit over the 16 tones alone and loses what they share: the
  constellation-constrained limit read bitwise (BICM) is -13.10 dB at R1/4 and -10.96 dB at R1/2,
  read by symbol (coded modulation) -14.64 and -12.19 dB, PEP over noise in 3 kHz (Monte Carlo of
  noncoherent orthogonal 16-ary with the exact ln I0 law: the bottom-rung study, branch
  v2-study-bottom-rung). Given the decoder's beliefs on a symbol's other three bits, the demapper
  weighs the 16 tones by them (`phy::softBits` with a prior, phy.md): with all three known each bit
  reads one pair of tones, binary orthogonal FSK at the symbol's whole energy. A group of one bit
  (DBPSK's) has nothing to learn; Gray DQPSK's two bits little.
- **Pass 1 is today's receiver, bit for bit [M].** The soft bits are the demodulator's as read
  (`llrs_`), the decodes are the same in the same order (pinned, then free), and asking fec for its
  a-posteriori output changes neither its decisions nor its outcome (fec's contract). A frame that
  decodes as read reports that decode: later passes run only after both first decodes refuse, the
  pinned hypothesis's chain first, each from its own posterior. A one-pass build gave rows
  identical to the receiver before the change (decoded, iterations, SNR read) at AWGN -13.5 and
  -13.25 dB and ITU Good -11 and -9 dB, 200 frames each. Rate's `bit_information` stays the first
  read's.
- **The exchange.** The decoder's extrinsic information on air bit a is its posterior there minus
  its actual input there (pass 1: the soft bit as read; later: the demapper's last output), taken
  before damping. The demapper's prior on a is that times kExtrinsicScale. The demapper weighs
  each hypothesis by the a priori log-probabilities of its label's other bits, never the bit it
  reads (phy.md, Soft bits given a prior: each other bit's weight taken relative to its likelier
  value, exact and free of exp and log; the sum over the hypotheses stays the exact log-sum-exp),
  so a bit's own prior does not come straight back. A certain bit (a pinned bit's posterior is
  infinite) rules out the hypotheses it contradicts exactly: no clip is needed and none is
  applied. A repeated slot's posterior holds every copy's reading; the subtraction removes this
  copy's only, so the other copy's reading, from another symbol, reaches this one as the evidence
  it is. Two copies of one slot in the same 16-FSK symbol bring a reading back to its own symbol:
  2 such pairs among the R1/4 frame's 1920 air bits, none at R1/2 (a count of equal posteriors)
  [M]; damped and inside the measured FER.
- **Damping, 0.5 [M].** fec's decoder is max-log-MAP, which overstates its extrinsic information
  (fec damps it by 0.75 between its constituents for that reason), and posterior minus input takes
  a bit's reading out of the direct term only, not out of what it fed the other bits over the
  iterations. Neither is a number to derive, so the scale is frozen at the measured optimum, not
  copied from the study (which used 0.7 after reindexing tones by label). 16-FSK R1/4, 8 passes,
  200 frames, seeds 56401-56600, decoded at AWGN -13.5 / -13.25 dB and ITU Good -11 / -9 dB:

  | Damping | 0.25 | 0.375 | 0.5 | 0.625 | 0.75 |
  | --- | ---: | ---: | ---: | ---: | ---: |
  | AWGN -13.5 dB | 106 | 140 | 150 | 149 | 133 |
  | AWGN -13.25 dB | 172 | 188 | 189 | 188 | 184 |
  | Good -11 dB | 144 | 148 | 147 | 147 | 147 |
  | Good -9 dB | 182 | 184 | 184 | 184 | 183 |

  A damping fitted per frame and pass instead (the maximum-likelihood scale of the extrinsic
  against the next soft bits) gave 0.56 on AWGN and 0.21 on Good at the first pass, then grew to
  8-12 at later passes, inflated by the correlations the iterations build; at 8 passes it decoded
  140 and 186 (AWGN) and 146 and 184 (Good) at the points above, under the fixed 0.5. Rejected.
  The damping and pass sweeps ran on robust_fer before #238's fix (random block content) and with
  the demapper's prior as log-probabilities through softplus, the shipped form's values up to
  rounding: the shipped code decoded the same frames there at those four points (150, 189, 147,
  184).
- **Passes, 8 [M].** Each pass gains less. AWGN -13.5 dB, 200 frames: 1, 23, 67, 93, 124 and 133
  decoded at 1, 2, 3, 4, 6 and 8 passes (damping 0.75); at 0.5, 150 at 8 and 164 at 12, with ITU
  Good -11 / -9 dB the same at 12 as at 8 (147, 184). Twelve buy about 0.06 dB on AWGN and nothing
  on fading for half the worst decode work again (CPU, below).
- **Stopping.** The check (wire's CRC) is asked on every turbo iteration of every pass and the
  first acceptance ends the frame. Otherwise a chain ends after kDemapPasses = 8 passes (the first
  included), on NoEnergy, when the reader has no use for the evidence, or when a reread moves no
  soft bit (the next decode would repeat the last). A modem whose groups hold one bit (DBPSK's
  entry: `decode.rereads` false) takes its first decode only; the spread modem's groups hold one
  bit too, but its reread re-estimates the channel on the decoder's evidence (phy.md, Spread robust
  modem: Passes), so its entry rereads. Its joined receptions decode once: a sum of receptions
  holds no one channel to re-estimate, and a one-bit group reads the same under any prior. A refused frame costs at most 8 x 16
  turbo iterations per hypothesis; the event's `outcome.iterations` sums its reported chain's
  passes. Acceptance is the wire CRC only, as for any frame: no wrong acceptance in any run below.
- **Work.** `RobustReceiver::work()` is all the robust decoding the last push (or finish) ran, in
  the two units a station's decode costs price (its modem's row's read and pass, the
  descriptor of #241): reads, each chain's first decode with the read it decodes, and rereads, each later pass,
  over every shape tried, CFO reading, chain and join, whether or not the push ended a frame. Per
  push, not per event: a push can decode a shorter shape while its frame waits for the longer
  ones, and an event can follow decodes from earlier pushes. A frame refused as two DATA shapes
  with known bits runs 4 reads and 28 rereads; its event reports one chain's iterations (test
  below).
- **Scope.** DATA shapes only (`kDataInfoBits`), the frame it was measured on; control frames
  (Connect, ConnectAck, the descriptor) and the tone ACK keep their single decode until their own
  gain is measured. Every DATA shape a candidate is tried as iterates, so a first frame refused as
  every shape runs the passes on each of the station's three robust DATA shapes, and a DQPSK
  shape's other-CFO read and a join (Recovery, below) each run their own chain.

**CPU [M on this Mac; the Pi 5: Decode costs, below].** One refused 480/1920 decode (16 iterations, posterior
asked) takes 0.78 ms and one prior-aware demap of the R1/4 frame's 480 16-FSK symbols 0.63 ms
(median of 400 on one thread, Apple M4, Release): a pass costs 1.41 ms. Per frame, the longest
single push, which holds a shape's decodes once that shape's span is in (the station's seven shapes,
shortest first, under a named burst), in thread CPU time (robust_fer built with the thread's CPU
clock in place of the wall clock, so other jobs' load drops out: the machine ran at load 12-28 on 12
cores; the tool before #238's fix), seeds 56401, 200 frames (DQPSK after: 100); one pass on one
thread, eight passes on two:

| Point | One pass: mean / p99 / worst ms | 8 passes: mean / p99 / worst ms |
| --- | --- | --- |
| R1/4 AWGN -13.5 dB | 10.8 / 18.3 / 20.5 | 16.9 / 27.2 / 30.4 |
| R1/4 AWGN -13.25 dB | 10.5 / 17.2 / 18.3 | 14.5 / 24.6 / 30.5 |
| R1/4 AWGN -13 dB | 11.5 / 19.7 / 20.4 | 13.9 / 23.9 / 25.5 |
| R1/4 AWGN -12 dB (every frame decodes) | 10.2 / 17.0 / 19.5 | 13.7 / 25.3 / 26.3 |
| R1/4 ITU Good -11 dB | 10.5 / 17.4 / 20.8 | 15.2 / 26.1 / 30.2 |
| R1/2 AWGN -11 dB | 10.4 / 15.4 / 20.0 | 12.9 / 29.0 / 30.0 |
| R1/2 AWGN -10.75 dB | 9.1 / 15.1 / 15.3 | 11.2 / 24.7 / 26.0 |
| DQPSK R1/4 AWGN -4 dB | 8.7 / 19.2 / 20.5 | 16.2 / 30.7 / 31.3 |

The worst push of the whole after set was 35.7 ms (DQPSK -4.5 dB, its own and its other-CFO
chain); the one-pass worst 20.8 ms: 1.7 times. At -12 dB, where every frame decodes in its first
pass or two, the mean still rises 3.5 ms: the shorter DATA shapes (DQPSK R1/4, 16-FSK R1/2) are
tried first and refused after all their passes.

**Decode costs [M: Raspberry Pi 5].** robust_fer at ef5d4757 on a Pi 5 (GCC 14.2.0, Release), seeds
56401, 50 frames a point, one thread per process; cold (one process, the Pi idle) and loaded (four
identical processes at once, every core busy: 2.4 GHz, throttled 0x0, at most 75 C). Three builds:
one pass (kDemapPasses = 1: the read alone), shipped, and shipped with each extra pass timed. The
loaded worsts, in ms:

| Point | Read: worst push | Shipped: worst push | A pass: worst |
| --- | --- | --- | --- |
| R1/4 AWGN -13.5 dB | 46.1 | 77.0 | 4.41 |
| R1/4 AWGN -13.25 dB | 38.4 | 69.4 | 3.99 |
| R1/4 AWGN -12 dB | 33.5 | 68.5 | 3.88 |
| R1/4 ITU Good -11 dB | 37.8 | 71.4 | 4.27 |
| R1/2 AWGN -11 dB | 41.1 | 70.6 | 4.16 |
| DQPSK R1/4 AWGN -4.5 dB | 35.9 | 70.1 | 3.59 |

Cold, the read's worst was 33.3 ms, the shipped build's 64.1 and a pass's 3.42: the loaded worsts are
the costs. Each is taken at 1.6 times, the slowest station's clock factor (2.4 GHz measured, 1.5 GHz
throttled; `kSlowestStationDecodeCosts`, engine.md), at 48 samples a ms, rounded up: the read 46.1 ms
-> 3,541 samples, a pass 4.41 ms -> 339 samples. A frame's worst under the pass cap is the read and
seven passes, 5,914 samples (123 ms; the shipped build's own worst, 77.0 ms, is the same 5,914); with
a join chain in the same push (Recovery: joined receptions; at most a first decode and seven passes,
each within a pass), 8,626 samples (180 ms). A pinned chain would add the same, but no DATA frame has
known bits. Against the slowest station's decode bound, 18,144 samples, the worst fits 2.1 times
over. The timed build's loaded Good -11 dB point read one push of 1.07-1.24 s in all four processes
at once, which neither the shipped build at the same seeds (71.4 ms) nor any timed pass (4.27 ms)
did: it is that build's own output, a line per pass from four processes at once, not decoding, and
is left out. A robust candidate carries an OFDM read only after a lost descriptor: under an OFDM
burst's chirp the receiver reads a robust DATA shape only once the descriptor is lost, and only one
the expectation lists (Robust bursts in the OFDM order, below), so a heard OFDM burst costs none. The two costs join the slowest station's decode
costs (engine), and the passes are capped by work as the OFDM re-read is (Read budget, below): the
first reading always runs; the other CFO's reading (a read), a join's decode and every later pass
(a pass each) run only while what the frame spent and their own cost fit B(m), from settings, never
a clock, so Inline replays exactly. The one pass loop checks it (`RobustReceiver::decodeAgain`).

**Decode costs per modem [M: Raspberry Pi 5].** A station's robust costs are one row per robust
modem (`rx::RobustCostTable`, `rx/read_budget.hpp`, in `phy::kRobustModulations`' order,
DQPSK then spread), and a frame is charged its own modem's row. The rows of the slowest
station (engine.md, Decode costs), each figure x 1.6 (the throttled clock) at 48 samples a ms,
rounded up:

| Modem | read | pass | Measured |
| --- | --- | --- | --- |
| DQPSK | 2,816 | 963 | robust_fer --rung 3 at 6ec79d2f (rung 3 itself), 40 frames a point (seeds 57001-57040): AWGN -5 and -4.5 dB, -4.5 dB at 250 ppm, ITU Good -2 and 0 dB; four processes at once (loaded), never throttled (get_throttled 0, at most 66 C). The read, the deciding push without passes: 36.66 ms loaded worst (cold 33.3). A refused frame's deciding push holds both its CFO readings (the residual rule; one alone is about 16.5 ms cold), so the row bounds two readings and worstWork's 2 x read counts them twice. A pass, a reread and its decode: 12.53 ms loaded worst, one of 7,684 (2.46 mean, 2.65 p99; the next worst 4.53; cold 2.56). |
| spread | 13,838 | 785 | robust_fer --rung 1 --modem spread at 3eb99138 (the spread shape in rung 1's DATA slot), 40 frames a point (seeds 57001-57040): AWGN -16.5 and -16 dB, -16 dB at 250 ppm, ITU Good -13 and -11 dB; four processes at once (loaded), never throttled (get_throttled 0, at most 75 C). The read, the deciding push without passes: 180 ms loaded worst (108 mean; cold 90 / 104). A pass, a reread and its decode: 10.2 ms loaded worst (2.5 mean, 4.0 p99; cold 3.3). phy.md, Pi 5, measured. |

decode_bound stays 18,144 (`kSlowestStationDecodeCosts`' read). A spread frame's worst, its read
and seven passes, is 13,838 + 7 x 785 = 19,333 samples, over the bound: the pass cap by work lets
it run five (17,763). A refused DQPSK
frame, both readings and seven later passes each, is 2 x 2,816 + 14 x 963 = 19,114 at its row, over
the bound by its one worst pass: the cap lets the second reading run five of its seven (17,188; a
sixth would be 18,151); at the pass's p99 (204 samples) all fourteen would run.

Rung 2's spread frame (R3/7, 80 blocks) pays the spread row, rung 1's. Its own costs, measured the
same way: robust_fer --rung 2 on 1622b9b3 merged with this branch at 65d3e1da (before #256's
chirp-detector fix), 40 frames a point (seeds 57001-57040): AWGN -13 and -12.5 dB, -12.5 dB at
250 ppm, ITU Good -11 and -9 dB; four processes at once (loaded), never throttled (get_throttled 0,
at most 74 C), no wrong acceptance. The read, the deciding push without passes: 149.7 ms loaded
worst (cold 100.1), 11,498 samples. A pass: 5.90 ms loaded worst (2.2-2.5 mean, 3.79 p99; cold
3.27), 453 samples. Its worst frame, read and seven passes, is 11,498 + 7 x 453 = 14,669 samples,
under the bound: at its own costs all seven passes would run, where the spread row lets five
(17,763). So the row overcharges a rung-2 frame by 2,340 samples a read and 332 a pass; R2's
read-budget cross-check measures what that costs in frames.

**The cap's cost, measured (the R1 comparison's cross-check, phy.md, R1 verdict).** Each arm at its
own S10 and S50 (rounded to 0.05 dB) on every condition, 500 frames from seed 67801, free and capped
(`robust_fer --read-budget`: spread 18144:13838:785, 16-FSK 18144:3541:339), paired frame by frame.
16-FSK: no frame differs anywhere. Spread: the capped run never decodes a frame the free one did
not; it loses, at S10 / S50, AWGN 3 / 4 frames, Good 0 / 2, Moderate 1 / 0, Poor 0 / 1. The most,
0.80 points of FER at AWGN S50 (the paired tool's interval [+0.02, +1.58]; a whole-seed bootstrap
[0.20, 1.60]; nominal 95 %, not simultaneous), is about 0.01 dB on that slope. A decodability
diagnostic, not part of the switch rule.

**Memory.** The workspace (the free and pinned chains' posteriors, a pass's soft bits and the
next's, and the joined receptions' reread) is reserved when the receiver is built, for the longest
shape whose passes run, and each shape's reader reserves its own reread for its frame, so no
decode allocates (`reserveDemapping`; test below).

**Measured [M].** robust_fer (tools.md) as #238 left it: legal DATA frames (`wire::packData`,
`wire::sealInfoBlock`), each judged on its first wire acceptance, a wrong acceptance counted (and
the tool's exit 3). 200 frames a point, seeds 56401-56600, 7.3 Hz dial, PEP over noise in 3 kHz;
before is this code built with kDemapPasses = 1 (pass 1 is the old receiver, above), after as
shipped. 50 % and 10 % FER points by logit interpolation, with the SNRs where the 95 % Wilson
bounds cross the same level:

| Rung, channel | 50 % before | 50 % after | 10 % before | 10 % after |
| --- | --- | --- | --- | --- |
| 16-FSK R1/4, AWGN | -12.64 (-12.68, -12.60) | -13.66 (-13.70, -13.62) | -12.35 (-12.41, -12.27) | -13.36 (-13.41, -13.28) |
| 16-FSK R1/4, ITU Good | -11.37 (-11.95, -10.88) | -12.29 (-12.81, -11.83) | -8.48 (-8.89, -7.82) | -9.23 (-9.73, -8.48) |
| 16-FSK R1/2, AWGN | -10.77 (-10.83, -10.72) | -11.34 (-11.38, -11.29) | -10.44 (-10.50, -10.33) | -10.97 (-11.03, -10.89) |

Grids: R1/4 AWGN -14 to -12 dB by 0.25, Good -14 to -4 by 1, R1/2 AWGN -11.75 to -10 by 0.25.
Decoded of 200 at R1/4 AWGN -14, -13.75, -13.5, -13.25 and -13 dB: 0, 0, 0, 0, 15 before, 17, 71,
149, 191, 199 after; at R1/2 -11.5, -11.25, -11 dB: 2, 17, 48 before, 53, 126, 175 after. 16-FSK
R1/4 gains 1.0 dB on AWGN and 0.9 (50 %) and 0.75 (10 %) on ITU Good, and its AWGN 10 % point now
lies under the bitwise limit (-13.10 dB), which only a receiver reading the symbol's bits together
can pass; R1/2 gains 0.55 dB. No row had a wrong acceptance, before or after.

The tool before #238's fix (random block content, any decoded event of another block counted)
gave every crossing above within 0.13 dB: R1/4 AWGN -12.67 / -12.33 -> -13.68 / -13.34, Good
-11.46 / -8.35 -> -12.32 / -9.29, R1/2 AWGN -10.79 / -10.41 -> -11.32 / -10.98, none falsely
delivered. Its smoke rows, not re-run (100 frames; Moderate and Poor -12 to -9 dB by 1, DQPSK -5
to -3 by 0.5):

| Rung, channel | 50 % before | 50 % after | 10 % before | 10 % after |
| --- | --- | --- | --- | --- |
| 16-FSK R1/4, ITU Moderate | -11.54 (-11.86, -11.20) | under -12 (35 % there) | -9.13 (-9.76, past the grid) | -9.28 (-10.41, past the grid) |
| 16-FSK R1/4, ITU Poor | -11.28 (-11.49, -11.09) | under -12 (41 % there) | -10.00 (-10.35, -9.51) | -11.18 (-11.44, -10.52) |
| DQPSK R1/4, AWGN | -3.91 (-3.99, -3.82) | -3.98 (-4.06, -3.90) | -3.52 (-3.63, -3.33) | -3.60 (-3.71, -3.40) |

DQPSK gains under 0.1 dB (Gray DQPSK's two bits share little). On Moderate from -10 dB and on Poor
from -10 dB every frame whose chirp was found decodes: the losses left there are sync's (87 of 100
and 98 of 100 chirps found). rate's decode curves are measured with the passes (rate.md, The
curves: 16-FSK R1/2's AWGN carrier x50 0.57 dB under the single decode's, DQPSK R1/4's 0.06 dB).

**Open (no fix in this change).**
- A known DATA block (none today) would run a pinned chain too, doubling the worst decode work.
- The control frames' and the tone ACK's gain are not measured.
- The cost rows (Decode costs per modem) take "read" as the deciding push, and worstWork charges
  2 x read for a frame's two readings. DQPSK's push holds both of a refused frame's readings,
  so its row counts them twice. 16-FSK and the spread modem take one reading (their entries'
  `decode.residual_rule` is false); what else their pushes held is not checked. Follow-up:
  - define read as one reading in every row;
  - check what each row's deciding push held;
  - re-time every row on the Pi the same way.
  Until then the rows are conservative (never under). A row is a modem's, so rung 2's spread frames
  pay rung 1's (a 10.24 s frame's read and passes for a 5.12 s one): conservative too, by 2,340
  samples a read and 332 a pass (measured above).
- A refused frame no burst names is reported as the shape it read with most carrier SNR, but each
  modem reads on its own scale: 16-FSK and the spread modem put the whole signal in one 1024-sample
  bin, DPSK one carrier of 8 (rate's carrier offsets, 16-FSK 17.2 and DQPSK 5.56 dB at 0 dB channel
  SNR, measure the gap: 11.6 dB). A spread read
  of a DQPSK frame can then stand over DQPSK's own (`goldenQuarterRateDqpskOnAwgn`, second air:
  1.69 against 1.64 dB, reported as rung 2's shape), and DBPSK's short control frame takes most
  refused DQPSK frames. Every session data burst is named, so this reaches only frames no
  expectation names. Follow-up: compare the shapes on one scale.
- Rung 2 is the spread modem's (R3/7), and rate's rung-2 curve is still 16-FSK R1/2's: rate fits
  it on the spread modem, the same modulation as rung 1, so 1 to 2 reads the frame's bit
  information (rate.md).

## Recovery: the chirp's CFO

DPSK reads the residual CFO its own symbols show (z^M, docs/design/phy.md): on multipath the
chirp's CFO carries a phantom of up to 2.4 Hz (Moderate) or 4.8 Hz (Poor), which the residual
takes out. At a low SNR the reading is noise anywhere in the unambiguous range (+-5.9 Hz for
DQPSK) and turns every step by up to its decision margin; no gate on the reading alone serves
both cases (phy.md's table). The first reading removes it only when it is significant; the CRC
judges the rest: a refused frame is read once more at the other CFO (`ResidualCfo::Keep` after a
removal, `ResidualCfo::Remove` after a residual the test doubted) and kept only if it decodes.
One extra decode on every refused DPSK frame, as when the residual was always removed and the
retry kept to the chirp. A refused frame is held as first read (Recovery: joined receptions).

Single frames decode exactly as before (DQPSK R1/4 data, 90 frames per point, both ways):
AWGN -4.5 / -4 / -3.5 dB 5 / 39 / 81, ITU Good -4 / -2 / 0 dB 43 / 61 / 74, Moderate
-4 / -2 / 0 / 2 dB 20 / 50 / 74 / 87, Poor -4 / -2 / 0 / 2 dB 10 / 52 / 79 / 90.

When the retry kept to the chirp after an always-removed residual (`frame_probe sim`, 20 frames
per shape and point, seed 5, without and with it):

| Channel | DQPSK | DBPSK fast connect | DBPSK control |
| --- | --- | --- | --- |
| AWGN -1 dB | 2 -> 5 | 1 -> 1 | 20 -> 20 |
| AWGN 0 dB | 9 -> 17 | 19 -> 19 | 20 -> 20 |
| AWGN 1 dB | 17 -> 20 | 20 -> 20 | 20 -> 20 |
| Good 0 dB | 10 -> 12 | 7 -> 8 | 13 -> 14 |
| Good 3, Moderate 3 and 6, Poor 6 dB | unchanged | unchanged | unchanged |

About 1 dB on DQPSK's floor on AWGN, nothing lost anywhere (only failures are retried).

## Recovery: joined receptions

A frame sent again unchanged (a retried Connect, docs/design/session.md) is the same codeword.
Each refused reception keeps its hypothesis metrics (`phy::SoftSymbols`: per 16-FSK symbol the 16
tones', per DPSK carrier step the 2 or 4 steps'), and a new refused reception adds every held one
of the same shape that matches it: the receptions' noise is independent, so their likelihoods
multiply and the metrics add. Adding bit LLRs instead would lose what 16-FSK's four bits share.

- **Match** (`sameCodeword`): with t = tanh(LLR / 2), S = sum(t_a t_b) and M = sum(t_a^2 t_b^2),
  two conditions. z = S / sqrt(M) > 3.72: independent codewords give z ~ N(0, 1), so a 1e-4 tail
  (two receptions each 3 dB under a rate-1/4 code's threshold give z near 6.6 over 1296 bits). And
  S >= f M, an identity test: calibrated soft bits agree with their codeword's bit with probability
  (1 + |t|) / 2, so two receptions of one codeword give E[S] = M, and two of codewords sharing a
  fraction f of their bits give (2f - 1) M; f M is the midpoint.
- **Frames that share structure are not copies** (Codex on #133). Frames of one call with the same
  payload differ in the seq (first) and the CRC (last): their codewords share every air bit that
  carries an information bit and about half the parity, f = s + (1 - s) / 2 with s the code's
  systematic share (`fec::Codec::systematicAirBits`, `relatedAgreement`): 0.747 for the R1/4 data
  frame, 0.750 at R1/2. That holds only on average over differences. Whitening, CRC and code are
  linear, so two such frames share a fraction set by their difference alone, whatever the payload;
  measured through wire's packing and sealing (Codex on #133), seq a/a+1 for every carry length and
  seqs 0-15 pairwise share 0.70-0.74 at both rates, but 63/64 and 16383/16384 share 0.83-0.85:
  their 7 and 14 flipped bits are a pattern one constituent encoder absorbs. Two Connects of one
  pair that differ only in seq agree on 896 of 1296 air bits (0.69). The z test
  alone took them for copies: a seq-differing Connect matched 23 of 200 at mean |LLR| 0.45, 169 at
  1 and all at 4, and the release dropped a same-payload frame's only held copy when its neighbour
  decoded. A foreign copy in a join dilutes it: two true copies at 0.45 decoded 4 of 60, and 0 of
  60 with a seq-differing third. A test of identity against the calibrated mean M alone (S within
  3.72 spreads of M) cost joins on fading, where DPSK's soft bits are overconfident (phy.md,
  Open): ITU Moderate -3 dB 32 -> 30, Poor -3 dB 38 -> 35 of 48; the midpoint passes a copy
  overconfident by up to 1 / f.
- **A join is tentative, a release is proven** (Codex on #133). Under the midpoint, weak
  receptions pass on z alone (M under (3.72 / f)^2, about 25), where a related frame's cannot be
  told from a copy: two Connects sharing 896 bits, read at |LLR| 0.77 and agreeing on 715 bits
  (about 3 % of such pairs), pass both tests; and a 0.85 frame is no further than 2.7 spreads below
  the midpoint at M = 400. A join's mistake costs dilution and the CRC judges it, so the join keeps
  the midpoint. A release cannot be undone, so it takes only a reception proven to be the decoded
  codeword (`provenSameCodeword`): S at least f M + 3.72 sqrt(M), 3.72 spreads past what a
  codeword sharing (1 + f) / 2 of its bits gives, halfway to a copy (0.873; every measured
  frame of one call shares less), and M at least (3.72 / (1 - f))^2 (about 216 at f 0.75), what
  a copy needs to pass on its mean. Every product (t_a t_b)^2 is at most 1, so that much M is
  spread over at least as many bits: a reception whose few informative bits fall where a related
  frame agrees with the codeword passes S / sqrt(M) at any magnitude (Codex on #133: 16 such bits
  at |t| 0.05 passed the S test), never the floor. The receptions a decoded join used go the
  same way, not all at once: one too weak to prove itself stays held until its epoch's capacity
  or its age pushes it out, and answers a later copy (a resend for a lost ACK decodes again). On the join matrix below the release changes
  nothing, kept or forgotten (no frame there comes a third time). The root fix is wire's: a
  whitening that differs with the frame's head makes distinct frames' codewords independent.
- **Held receptions join only within their acceptance.** Each `setExpectation` opens an epoch, and
  a frame takes the epoch of the acceptance in force at its chirp. Its refused readings join, and
  count against the 3 per shape, only within that epoch: frames refused while the station expected
  something else (an ended call) only dilute the next exchange's. A frame refused late, after the
  acceptance changed, still holds under its own epoch (Codex found the call-time cut missed it).
  Naming the peer's next chirp Short (`nameShortChirp(prior, from)`, after an ACK that named the
  next burst's) opens none: it changes only the short chirp's prior in the acceptance in force from
  `from` to the next one scheduled, so a resend after it still joins its first copy. A short
  chirp found there and not yet read is read at the new prior, or dropped without one, as under a
  new expectation.
  An epoch no pending or future frame can belong to is forgotten, and a new session
  (`newSession`) opens one at its start whatever the acceptance: a call renewed by the same peer
  under an unchanged acceptance joins nothing of the call before (Codex on #133). A station that
  stays idle keeps one acceptance, so a failed call's refused Connects meet the same caller's next
  call (a new seq): agreeing on 0.69 of their air bits, under the Connect code's midpoint 0.744,
  they are no longer taken for copies. Measured before the identity test, with two real sealed
  Connects differing only in seq through the idle acceptance (16-FSK long, copies at -16 to -14
  dB, 108 pairs): no join decoded, to either seq (under 2.8 % at 95 %); identical copies, the
  control, 28 of 108.
- **Bounds:** 3 held receptions per shape and epoch (each further copy adds less, and a call not
  through after four Connects is the operator's to retry); under a burst expectation, 3 per member
  the burst may carry under either chirp order (`CopyCombiner::setCapacity`, kHeldCopies x W, W
  the larger of the UpDown and DownUp bursts'): a resent burst repeats every member in one epoch,
  and with 3 the fourth member's reading pushed the first's out, so member 0 never joined (Codex
  on #133: a DownUp burst was sized by the UpDown expectation alone). One extra decode per refused shape, only when something matches. The CRC judges
  every decode.
- **A decoded frame releases its copies.** A frame that decodes re-encodes its codeword and drops
  every held reception proven to be it (`forgetCopiesOf`, the release above, with the codeword as
  a certain reception): a frame the link has acknowledged comes no more, and its readings would only
  push a lost member's out. Another frame's held reception stays, however much the two share.
- **A held reception ages out** (Codex on #135, link's horizon from win dev).
  - **After kMaxSends bursts.** It goes at the `kMaxSends`-th (10, base/arq_limits.hpp) closure
    of a burst of its shape counted from its own burst's, inclusive (a hold is taken before its
    burst closes; `noteBurst`). While a frame is known missing every burst carries it, holes
    first, so a frame sent kMaxSends times has had them all by then.
  - **Only a burst proven its shape counts** (Codex on #140): one a frame of which decoded at that
    shape. A chirp whose frame decoded as a control frame carried no copy of anything, and one
    nothing decoded under may have been anything; counting them, nine control frames pushed a
    lost member's copy out before its retry. A hold from a burst not proven ages from the next
    proven one, one burst longer. Proof is sticky: a burst whose first frame was refused while a
    later member, read ahead of it, decoded stays proven when the refused first frame opens it
    (Codex on #140: opening it cleared the proof, so such a burst aged nothing).
  - **Before the seq wraps.** It goes after half the data seq space of decoded frames (32,768,
    `noteDecoded`). Within a call the seq comes round only after every seq between has been
    acknowledged, so no hold survives the wrap to meet a later frame of its seq: under the head
    whitening that frame shares the head, and a join could decode the old frame as the new.
  - A reception of a shape no burst comes in (a control frame, another station's) is bounded by
    capacity and its epoch alone, as before.
- **Held at the chirp's CFO unless the frame proves otherwise.** DPSK removes a residual CFO only
  when it stands out of its noise (docs/design/phy.md), so a frame at the floor is held as read at
  the chirp's CFO: held at a residual that was noise, a copy joined degraded (34 of 48 joined at
  -5 dB with the capacity fix alone, 48 with both).

A DQPSK R1/4 data burst of four sent twice bit for bit, the second burst's members decoded (of
48, 12 seeds; the first burst's own decodes in brackets), v2 (3 copies per shape, residual always
removed) against capacity, release and the significant residual (z match), and with the
identity test (the midpoint), the release's protection for frames that share a payload:

| Channel | v2 | z match | Identity |
| --- | --- | --- | --- |
| AWGN -5.5 dB (0) | 0 | 48 | 48 |
| AWGN -5 dB (0) | 0 | 48 | 48 |
| AWGN -4.5 dB (1) | 1 | 47 | 47 |
| ITU Good -3 dB (31) | | 33 | 33 |
| ITU Good -1 dB (43) | | 37 | 37 |
| ITU Moderate -3 dB (16) | 26 | 32 | 31 |
| ITU Moderate -1 dB (35) | 34 | 34 | 34 |
| ITU Poor -3 dB (12) | 23 | 38 | 36 |
| ITU Poor -1 dB (34) | 41 | 40 | 40 |

Of the 36 at Poor -3 dB, 13 decoded alone and 23 joined (the 12 first-burst decodes are the
first burst's own). Joining is not better everywhere: Poor -1 dB lost one against v2 (41 -> 40).

Under 3 copies per shape every hold pushed out the copy the next member needed. A frame decoded
alone has no copy to join: at -4.5 dB the 48th was decoded in the first burst. The two-copy floor
on AWGN, 640 members per point: -7 / -6.5 / -6 / -5.5 / -5 dB joined and decoded 1 / 65 / 392 /
624 / 639, none alone; half at -6.1 dB against one copy's -4.0, 2.1 dB of the 3 dB that coherent
combining would give (differential detection's noisy reference loses the rest).
- **Only refused frames stay held.** A frame that decodes as its longer shape was first misread as
  each shorter one, and a chirp found inside a decoded frame is its payload: kept, their readings
  would push real copies out (3 per shape). Measured: a DBPSK control frame at -8 dB, sent again
  after three long 16-FSK frames that decoded, joined its first copy in 5 of 12 seeds, 0 of 12 when
  the misreadings were kept (Codex found it for the interior chirp).
- **A refused reading is offered at once.** A short frame's copy can follow before the first copy's
  longest shape has arrived: two DBPSK 160/648 copies 1 s apart, the second's join tried before
  the first's 16-FSK 320/1296 shape ends. A reading waiting in its candidate until
  every shape refused it was never seen by the copy (Codex found it: two copies at -8 dB joined
  under a DBPSK-only receiver and failed under every shape). So each refused reading is held at once,
  provisionally: it joins later copies but counts against no capacity, and its candidate withdraws
  it when it decodes (or turns out to lie inside a decoded frame) and confirms it when every shape
  refuses it; only confirmed readings push the oldest out. Waiting instead for the first copy to be
  decided would delay a joined decode by up to the longest shape's span past decisionLag(), 5 s and
  more beyond the answer envelope session gives a reply. A provisional misreading can dilute a
  join while its frame is undecided; the CRC still judges.
- A held reception of a refused frame, read as the wrong shape, also matches its own copy (the same
  audio misread the same way): that join costs a decode and fails its CRC.

`frame_probe sim --copies C` (each frame sent C times in a row, `sim::Air`, peak control, 10
frames, seed 5), frames decoded by any reception with 1 / 2 / 3 copies; on AWGN a second
reception almost never decodes alone, so the gain there is the join's:

| Channel | 16-FSK connect | 16-FSK control | DBPSK connect | DBPSK control |
| --- | --- | --- | --- | --- |
| AWGN -8 dB | 10 / 10 / 10 | 10 / 10 / 10 | 0 / 10 / 10 | 0 / 8 / 10 |
| AWGN -9 dB | 10 / 10 / 10 | 10 / 10 / 10 | 0 / 1 / 9 | 0 / 2 / 6 |
| AWGN -13 dB | 3 / 10 / 10 | 3 / 10 / 10 | 0 | 0 |
| AWGN -14 dB | 0 / 10 / 10 | 0 / 9 / 10 | 0 | 0 |
| AWGN -15 dB | 0 / 0 / 8 | 0 / 0 / 7 | 0 | 0 |
| AWGN -16, -17 dB | 0 / 0 / 0 | 0 / 0 / 0 | 0 | 0 |

About 2 dB with two receptions and 2.5-3 dB with three, on 16-FSK and DBPSK alike (coherent
addition would give 3 and 4.8 dB; noncoherent detection loses part of it). On ITU Good a retry
mostly wins by landing in another fade and decoding alone; joins add 1-3 frames of 10 per point
(Good -8 dB DBPSK connect 3 / 6 / 8 with 3 joined; Good -12 dB 16-FSK control 3 / 8 / 8 with 1).
CPU: the runs' time grows with the audio only (11.4, 21.6, 31.8 s for 1, 2, 3 copies).

## OFDM frames (M4, agreed on #160, 2026-12-13; tx.md's OFDM contract is #167's)

M4's gate is the PHY's frame error rate. phy.md measures it with the receiver handed the frame's
start, stride and dial (`ofdm_fer`, a controlled decoder comparison); the gate counts only through
rx: found by sync, sliced by the clock model, read at the chirp's CFO. The smallest air that does
this is a lone OFDM frame after a dual chirp, a burst of one as the robust waveforms send it (the
robust path's own acquisition, so the gate measures the PHY plus sync without the descriptor's
own failures). Bursts, the descriptor, chirpless groups, chase combining, the CFO tracker and
teaching the clock model from OFDM frames are M5's. M4 leaves the engine untouched: the tests run
tx's frames through `sim` into rx. Acquisition (the chirp, below) stays apart from the frame
reader, which takes {origin, ratio, CFO and its state, shape}, so M5's members and the sync cost's
handed arm reuse the reader.

**On the air** (tx, the Windows dev's; its contract is tx.md's, The OFDM frame on the air, #167:
`ofdmKeyDown`, one dual chirp then phy's frame with no gap at any join, the LTS pair untouched by
peak control, the frame's own band filter). The LTS measures the reference's per-bin SNR. The data's
effective SNR also holds the data's gain as sent, tx's distortion and the estimate's error; rx reads
those from the frame (the EVM, the pilots' residuals), never from a calibration sent by the far end.
A gain that depends on the payload gives no absolute reference across jobs: rx's scale at M4 is the
chirp's (the channel SNR), and phy.md's TX-side ratio of data to LTS power is not available to a
remote receiver.

**The shape: a tagged expectation, resolved once.** The robust case stays `RobustShape
{modulation, code}`. The OFDM case is `{RungCode, CodeSpec}`, resolved once with the receiver's
geometry into one validated `phy::OfdmShape` (`phy::ofdmShape(geometry, rung, air_bits)`, the
same call link, tx and phy size and build with), so the pilot spacing comes from the geometry, never
from a reverse lookup of the modulation, the code or a length. One validation point refuses a
rung, geometry and code that do not fit together: `phy::ofdmShape` checks the geometry, the rung
and that the air length lies in its range (`ofdm_frame.cpp`), and rx's resolution checks both
lengths of the `CodeSpec` against the code the expectation names, exactly. A test resolves all ten
OFDM rungs on both geometries and pins each shape, and refuses a wrong information length with
the right air length, and the right information length with an air length in range but wrong.

**The steps** (SPEC, The receiver pipeline), each one function:

1. **Acquire.** The chirp, as now: its start, its fractional part, its CFO and the clock ratio in
   force.
2. **Slice.** `OfdmGridRead.first` is the first LTS symbol's CP start. Let D be the sweep
   spacing in samples, T the duration of one sweep, and `ρ = 1 + ε` the number of receiver
   samples per sender sample. The matched peaks follow the sweep centres. Their midpoint
   less half the nominal spacing gives a detected start late by `(D + T) ε / 2` to first order.
   The CP starts `2 ρ D` receiver samples after the true chirp start. Its estimated origin is

       detected start + fraction + 2 D + (1.5 D - T/2) ε + analytic filter delay

   At +200 ppm a cold receiver using ρ = 1 is early by 6.24 samples wideband and 11.04 at
   500 Hz. Correcting just the spacing by `1.5 D ε` leaves the origin late by 2.40 and 4.80
   samples respectively. All signs reverse at -200 ppm. The fixed placement below leaves the wideband
   window -8 to +24 samples at the design delay. The certified ratio must enter both the origin and
   `stride`, the symbol length times ρ. The filter delay enters once.

   Keep the chirp meter at the detector's coordinate. The robust receiver's `frameFirst`
   (`robust_receiver.cpp`) currently takes no ratio and its caller recovers the meter
   coordinate by subtracting two nominal spacings. When applying the same payload correction
   there, pass the chirp coordinate explicitly so the meter stays fixed.

   **Fixed FFT placement.** The reader uses the same advance for the LTS pair and data
   at both CFOs. In this calculation C is the CP length and D is the
   path delay span in samples (distinct from the sweep spacing above). Let b be the first
   path's true body start and E the predicted body start minus b, positive when late. An
   advance a opens the FFT at w = b + E - a. In the ideal cyclic model the last path needs
   w >= b + D - C to exclude the previous symbol. The first needs w <= b to exclude the next.
   Thus there is no overlap exactly when `a - (C - D) <= E <= a`, before sample rounding.

   For D <= C, equal margins about E = 0 give `a = (C - D) / 2`. At the design span of
   96 samples (2 ms), the centres are 16 wideband (C = 128) and 48 at 500 Hz (C = 192).
   With nominal stride and unknown delay the receiver uses `phy::defaultOfdmAdvance`,
   24 wideband and 48 at 500 Hz. The wideband choice gives -8 to +24 samples of margin
   at the design delay. It is empirical (phy.md, Guard interval). Re-measure with clock
   correction or a first-arrival delay estimate. An explicit zero still opens at the body.
   For a declared timing error interval [L, U], all errors fit if
   `U <= a <= C - D + L`. Its midpoint `a = (C - D + L + U) / 2` balances the two worst
   margins. If U - L exceeds C - D, no fixed advance protects the whole interval. A late
   bias can favour an earlier window. The FER cost also depends on the two paths' powers,
   filtering and the adjoining symbols.

   **Lock measurements.** The strongest detection per frame through `sync::ChirpDetector`
   (200 seeds per point, -6 to +20 dB) gave rms error below one sample on AWGN. The fading
   and two-path cases show why a single lock percentile cannot set the advance.

   - ITU Good: wideband median +0.3 to +0.7 samples, p95 +23; 500 Hz median +12, p95 +29 to
     +35, p5 -9 to -23.
   - ITU Poor: wideband p5 -6 to -10, p95 +46 to +52; 500 Hz p5 -70 to -98, p95 +60 to +72.
     The chirp's timing is Doppler-coupled (fs / k samples per Hz of one peak: 10 wideband, 96 at 500 Hz; the pair's spacing
     moves twice that),
     and Poor's paths differ by up to 1 Hz.
   - Two fixed paths 2 ms apart, the later 10 or 25 dB the stronger: at 500 Hz +84 and +94 at
     every SNR (one lobe holds both paths, pulled to the stronger); wideband +96 at 25 dB, and
     at 10 dB the first path (+1.6) from 10 dB SNR up, the stronger (+96) at -6 dB.

   **Decoder tolerance.** The reported sweep at `13e4c325` used
   `ofdm_fer --noise residual --advance A --lock-error E` at 500 Hz, 200 frames from seed
   1001. At 17 dB on AWGN, 64QAM R3/4 with a = 4 decoded 6/200 at E = +32 and 0/200
   at +48. With a = 48
   it decoded from E = -96 to +64. At +64 the FFT opens 16 samples into the body and runs
   16 samples into the next symbol even on a single path. Decoding there demonstrates FER
   tolerance. Orthogonality has already been lost. On Poor at 30 dB, a = 4 decoded 144/200
   at +48 and 15/200 at the next point. With a = 48 it decoded 121/200 at -96. QPSK R1/2
   decoded throughout that sweep at 2.5 dB on AWGN and 12 dB on Poor.

   At `849be4a1` on Windows Release, `ofdm_fer --geometry narrow --rung 13 --fading awgn
   --snr-db 17 --advance 4 --lock-error 32 --frames 200 --seed 1001` decoded 3/200 with
   the default `--noise truth` and 6/200 with `--noise residual`. The latter estimates
   the noise from the received frame, including distortion from the window overrun.

   **Withdrawn experiment, the Hann delay profile.** The proposed second placement took the
   inverse DFT h(l) of the LTS pair's mean channel with a Hann taper. Over integer lags
   within +-(C + 96), it minimised the sum of `P(l) dist(w, [l-C, l])` with
   `P(l) = max(0, |h(l)|^2 - F)`. Four problems rule out the proposed guarantees.

   - **Coherent paths.** Squaring the sum of two complex lobes includes
     `2 Re(h1 conj(h2))`. This term can push the minimum outside the clean interval.
     Take 500 Hz, N = 2048, exact lock, zero CFO and no noise. Use taps at 0 and 96 with
     gains 1 and -1/sqrt(10) at band centre. For j = -10..10 use
     `H_j = 1 - exp(-i 2 pi j 96 / 2048) / sqrt(10)` and the periodic Hann
     `v_j = sin^2(pi (j+10)/21)`. Sum `v_j H_j exp(i 2 pi j l / 2048)` over j and divide
     by the sum of v. Even with this ideal channel and F = 0, the minimum is w = -111
     relative to the first body. The clean interval is [-96, 0]. The fixed -48 was clean.
     The move admits 15 samples of the preceding symbol on the late path.
   - **Hearing the LTS under H0.** With fixed rotation and known variance F, proper complex Gaussian
     noise gives a single-lag tail `Pr(|h|^2 > t F) = exp(-t)`. The taper correlates lags.
     For m tested lags (449 or 577), a union bound uses a per-lag tail at most 0.05/m.
     The former `1 - 0.95^(1/m)` is the independent-trials Sidak calculation. Here the pair
     difference estimates F, and `readLts` fits the rotation and weights from the same data.
     The exponential tail no longer establishes a 5 % bound for that ratio's maximum.
   - **Clipping the estimate at zero.** Even under the known-F noise law,
     `E[max(0, |h|^2 - F)] = F/e`. That positive background across the finite search
     pulls the expected cost towards the search centre minus half a CP.
   - **Work.** The placement probe used two FFTs on the default windows. Moving them
     would require fresh LTS FFTs before the CFO decision. With M symbols on each of
     two full CFO grids that can cost 2M+2 symbol FFTs, plus profile synthesis.

   **Next experiment, not adopted.** Sweep candidate starts w and measure the LTS pair's
   difference energy after a consistent relative phase correction. Repeated symbols can
   hide interference common to both, and fading can inflate the difference. Score the
   selected w against a simulation-only oracle. For each w measure the rendered FFT error
   on occupied bins against the known transmitted symbols through the same channel without
   neighbour overlap, using a common phase reference. Include LTS2 and the first data
   symbol as well as later data. Truth is used for scoring only. Charge the entire search
   to the experiment, including retention, lookahead, transforms and time to decision.

   Compare against fixed placement on the same received jobs. Before tuning, declare the
   required improvement and per-case noninferiority margins. Start with rungs 4, 5, 9 and
   13 in both geometries near 50 % and 10 % FER on AWGN, Good, Moderate, Poor and the two
   fixed channels. Sweep relative phase, power split and timing errors separately. Use
   real chirp detections for the decision, preserving their joint errors with CFO, fading
   and clock drift. Use the same acceptance and retry policy in both arms. Report both
   discordant counts, misses, wrong accepts, harmful moves and paired one-sided limits
   covering the declared cases. Confirm on held-out whole-seed histories resampled as
   pairs. Keep fixed placement if the evidence is inconclusive.

   At M5 keep member origins, stride, clock model, event ends and ACK timing fixed. In v1,
   re-slicing members from their own timing lost about half the bursts on fading (SPEC,
   Sound-card drift). Test whole bursts with lost first and middle members, path changes
   and drift. Score burst loss and final ACK timing separately from single-frame FER.
3. **Demodulate** at the chirp's CFO: `OfdmFrontEnd::read`, then `readLts` (the LTS probe). The
   rotation's validity is carried apart from its uncertainty (`LtsReading`, `ofdm_rx.hpp`): r is
   valid when both LTS symbols were heard and the pair's resultant is nonzero (a cancelling sum
   has no angle); its standard error is finite and may be 0 (a perfectly coherent pair, or
   roundoff clamped to 0, has a well-defined angle and no scatter). Today `ofdm_front_end.cpp`
   returns error 0 for both a cancelling sum and a coherent pair; M4's code separates them, and
   validity never rests on the error's sign. r is unambiguous within +-1/(2 T) (20.8 Hz wideband, 10.7 Hz at 500 Hz) at the nominal stride,
   which bounds the residual's wrap, not a false lock (a wrong chirp is counted as a wrong lock by
   the sync cost). The chirp's CFO is a fresh, uncertified prior (M4 has no certified one:
   certified steps are M5's tracker). SPEC's rule (CFO tracking) holds as written: r is applied
   when it is significant (`LtsReading::significant`, 3 sigma) and |r| <= B, the phantom bound,
   and the value applied is r. A significant r beyond B is never applied to the primary decode; it
   is a hypothesis for the retry (6) alone. B is sync's, derived once for both geometries
   (`sync::phantomBoundHz(geometry)`, added with M4's code): tau k / 2 at the design delay
   (2 ms) and the chirp's sweep rate k, 4.8 Hz wideband (2400 Hz in 0.5 s) and 0.5 Hz at 500 Hz
   (500 Hz in 1 s). SPEC's 4.9 Hz had no derivation behind it; sync's PR (v2-m4-cfo-bound) sets SPEC
   to this bound and measures the phantom through the detector, and rx's tests pin each bound
   with r equal to it (applied) and the next value above (not). The bound is a hypothesis with a
   derivation: how often it lets a wrong r through on fading is the sync cost's to measure.
   sync.md's 5.8 Hz is a different quantity, the chirp CFO's error on fading (the phantom plus
   the paths' Doppler) that the detector's test allows, and sync's PR states both from the one
   derivation. The 3 sigma test's 0.27 % is its nominal Gaussian tail; how often
   the rule applies a wrong r on fading is measured (Good, Moderate, Poor, at the sync cost's
   points), not claimed. The frame is read again at the applied CFO (the primary decode). The
   pilots' CFO slope (the common-phase trajectory) is M5's. Every CFO decision tests a state,
   never a value: a CFO of exactly 0 Hz is a measured one.
4. **Measure.** `FrameEvidence` (SPEC, Data that crosses modules) on every frame, decoded or not;
   a value that cannot exist is marked so (NaN, or -inf for an SNR with nothing heard), never 0:
   - the channel SNR, the chirp's (one scale);
   - the carrier SNR from the [LTS meter](#what-the-lts-meter-reads), the reference signal
     power summed over the band divided by the summed noise power. It reads −∞ dB if either
     LTS symbol is unheard or the signal estimate is nonpositive.
   - the bit information, the hard-decision EVM SNR (M5 DATA, below) and the CFO the frame was
     read at, all from one decode: the accepted one, else the primary. A retry that succeeds
     reports its own decode's three, never the primary's bit information beside the retry's CFO;
   - the CFO readings, new fields of `FrameEvidence` (`rx_event.hpp` holds one `cfo_hz` today):
     the chirp's, the LTS probe's r with its standard error (NaN when unusable), and the CFO of
     the reported decode;
   - per-carrier SNR, timing offset and the fading measurement (SPEC's list): NaN at M4, marked
     unavailable, not estimated (rate's per-carrier selection, the clock model and the pilots'
     Doppler reading as evidence are M5's).
   Which measurement may move what is decided apart from which exists: at M4 nothing in rx moves
   on any measurement; rate and the clock model take theirs at M5 (rate counts a refused frame at
   the named rung, as for robust bursts). The estimate's noise per carrier, in dependency order:
   the LTS pair's floor first (it needs both LTS symbols heard), then the pilots' residuals
   (`residualNoise`, which needs that full floor vector, `ofdm_rx.hpp`, `ofdm_estimate.cpp`)
   where enough pilots were heard, the floor kept as it is when the residuals are empty; its
   prior the design channel's. Without a heard LTS pair there is no floor: no LLR can be scaled,
   the frame is refused before decoding, its event a failure with the bit information NaN. An
   invalid rotation alone (a cancelling sum) leaves the floor usable: it costs the correction and
   the retry, not the frame.
5. **Decode.** `fec` at the shape's code with the frame's acceptance (the CRC).
6. **Recover.** One hypothesis, as DPSK's: the frame is read once more at the other absolute
   CFO, chirp + r after a primary at the chirp's, the chirp's after a primary at chirp + r, and
   a decode there is kept only if the CRC passes. The alternate is the chirp's, one per chirp: the
   LTS pair, and so r, is common to every OFDM candidate of the geometry. It runs only when the
   alternate is valid and distinct: r valid (3), and |r| above its standard error (closer, the
   two reads differ by less than the reading knows; with an error of 0 any nonzero r is
   distinct). A missing LTS, a cancelling sum or an r of 0 never run a second, identical decode.
   Order, deadlines and budget: the primaries are tried in increasing airtime order, each at its
   own end, and a primary success is published by its own end plus `decisionLag()`
   (`robust_receiver.hpp`): a short accepted shape is never held for a longer one. Only after
   every primary has failed is the alternate read, and the candidates decoded at it in the same
   order, stopping at the first acceptance. A retry success or a total failure is published by
   the longest candidate's end plus `decisionLag()`: a short shape that fails its primary and
   decodes at the alternate is reported later than its own end would allow, by the longest
   candidate's end minus its own (for example, a gap of ten wideband symbols at nominal stride is
   11,520 samples, 240 ms. The rules bound no gap, so each decision is scheduled from the
   candidates' actual ends), because the longer candidates' primaries come first; with one
   candidate the two coincide. A
   retry success keeps the winning shape's own end and that decode's evidence. The alternate needs
   no stream sample beyond the longest candidate's. No candidate consumes the retry for another: a
   short false candidate refused at both CFOs leaves a later one its alternate. With the
   fixed windows of step 2, N candidates and M symbols including the LTS pair and the longest
   candidate's data, the reader extends at most two grids, at the chirp's CFO and at chirp + r.
   Each uses one phase reference and computes each symbol's FFT once. Candidates share prefixes
   and the chirp grid reuses the probe. This fixed placement costs at most 2M symbol FFTs,
   2N FEC attempts and one event, independent of push size. The bound assumes unchanged
   windows throughout the read. Any placement search must account for its own work. The
   deadlines above exclude CPU time. The retry's win rate, its wrong accepts (a CRC pass on wrong
   bits, scored by the truth) and its measured CPU are reported with the sync cost. A failed
   retry changes nothing: the evidence stays the primary decode's.
7. **Settle.** The decoded frame's CFO goes with its event; nothing in rx moves on a refused frame.
8. **Emit** one `RxEvent`, by the deadline step 6 gives it: a primary success by its own end plus
   `decisionLag()`, a retry success or a total failure by the longest candidate's end plus
   `decisionLag()`. On total failure the event carries the OFDM shape the expectation names (link
   expects it there, as a burst's member shape), else the attempt with the highest carrier SNR,
   as now.

**Tests** (rx, tx's frames through `sim`):
- Every rung on both geometries decodes at a high SNR (30 dB), through rx.
- Coordinates, both of them (the chirp's, where its meter reads, and the payload's origin): the
  first and last symbol bodies' error against the truth, both orders, both geometries,
  fractional starts, taps at 0 and 96 samples, ±200 ppm. With the ratio known, the corrected
  origin cancels the first-order clock bias and leaves the chirp meter unmoved. Cold, check
  the origin error `-(1.5 D - T/2) (ρ - 1)` against the CP. Account for path selection,
  interpolation error and FFT window rounding separately. Test robust frames the same way.
- Acquisition across the dial, -100 to +100 Hz.
- CFO: an LTS symbol unheard (no floor: refused before decoding) and a cancelling sum (invalid:
  no correction, no retry, the floor kept); a coherent 0 (valid, error 0: a measured 0, no
  retry); a coherent quarter turn (59 carriers, readings 1 and i: 10.417 Hz, error 0) and its
  slightly perturbed twin, the same eligibility (beyond the wideband bound: the primary at the
  chirp's CFO, no primary correction; a retry);
  a coherent rotation inside the bound (applied). With the chirp read at 7.3 Hz, a +2 Hz
  residual lies inside the wideband bound (4.8 Hz) and corrects the primary. A +6 Hz
  residual exceeds both bounds (0.5 Hz at 500 Hz) while remaining unambiguous. On each
  geometry this frame fails at the chirp's CFO and decodes on the retry. The reported
  CFO and meter must both come from that retry. Also test r at
  each bound and the next value above it; readings near the wrap; a CRC refusal and a failed
  retry (exactly one event, the evidence the primary's, nothing moved).
- Noise: a missing LTS, too few pilots (the floor alone) and a successful retry (one decode's
  evidence), each apart.
- Shapes: several candidates with one accepted, all refused, a spurious chirp, and two candidates
  with only the second recoverable at the alternate (four FEC attempts, two grids, one event;
  all refused: the same counts, one event). Deadlines, shapes S and L ending at eS < eL: pushed
  past eS + lag but short of eL, no event (no premature failure); with only S recoverable at the
  alternate, exactly S's primary, L's primary, S's alternate, then one event by eL + lag with S's
  end and S's alternate decode's CFO, EVM and bit information; an L primary success preempts the
  alternate; an S primary success is published by eS + lag. Every rung of one geometry has the
  same airtime at the production shapes (equal cells, a common pilot spacing), so the test takes
  two legal shapes of different lengths, or a scheduling fixture, to make eS < eL.
- Fixed placement under staggered pushes (1 sample to a whole frame) reuses the probe and
  runs at most 2M symbol FFTs for M symbols across both CFOs.
- Level and pushes: receive gain -40, 0 and +10 dB; push sizes down to 1 sample.

**The sync cost** (tools, mine; a tool of its own, not `ofdm_fer`). One chirp + frame job per trial
is rendered through `sim`, and the same received samples go to both arms. Both arms run rx's frame
reader (steps 2-6) with the same CRC acceptance, retry policy, noise estimate, window rule, prior
and code; the handed arm is given truth's origin, stride and dial in place of acquisition's, and
nothing else differs. `ofdm_fer` cannot be an arm: it accepts on the transmitted bits (it can never
accept wrong ones, and iterates past where a CRC would stop) and takes the noise it is handed. Every
transmission is scored against the truth outside decoding, and counted once: a miss, a wrong lock, a
decode failure, or a wrong accept (a CRC pass on wrong bits: one failed transmission); false events
(an event where nothing was sent) are reported apart. The tool's own tests plant each: a wrong block
that passes the CRC, a miss, an extra event. 200 frames a point at least, refined near the crossing;
no pass by extrapolation. For the grid uncertainty use the levels strictly either side of
50 % fitted success, even for an exact hit. A single measured hit can hide a longer plateau.
Keep the exact hits in the interpolated estimate and bootstrap (tools.md, Interpreting the
paired sweep). The shift is acquired minus handed. A positive shift costs SNR. Each
resample of whole seeds' histories across the sweep refits both arms' 50 % crossings; a resample
whose crossing is not bracketed in an arm is kept as a bound, never dropped, so an unbounded upper
limit cannot pass. The engineering target for the 50 % FER shift is a one-sided 95 % upper
bound of +0.5 dB per rung and geometry on Good, Moderate and Poor. Poor tests the design
delay of 2 ms (96 samples at 48 kHz). Report AWGN and the low-FER point separately.
M4 must still meet v1's anchors through rx, each with its provenance and its scale:
v1's in-band average SNR to per-carrier Es/N0 is +0.35 dB wideband and +7.85 dB at 500 Hz (phy.md);
neither converts a peak-referenced channel SNR to the data's average Es/N0, which tx's
peak-to-average ratio sets and the test states.

The pilots' residuals as the noise reading come from a separate experiment, not this design's
evidence: phy.md's paired table, measured on #155's branch at 93d0f16b914f1e36b6654a4969967decf3961a71
(v2-ofdm-residual; in v2 as 203da0ba), behind a 2.4 kHz filter: 171 frames decoded only with the
residuals and 0 only with the LTS reading of 1600 wideband, 0 and 1 of 600 at 500 Hz. Its
commands, seeds and paired counts are phy.md's, kept with that result.

### An OFDM member's cells

A DATA member's event carries the equalised cells its evidence was read from (`RxEvent::cells`,
phy's `CellStatistic`s in air order): the accepted ordinary attempt's, else the named primary's, so
always those of the EVM and the bit information beside them. A soft re-read or a join that decodes
keeps the primary's. They are moved out of the reading, never copied, and decide nothing. Against
the cells sent, on AWGN of known power at 15 to 25 dB a cell, every modulation and both bands: the
error power is 1.01 to 1.07 of the noise, the noise stated with it 1.01 to 1.10
(`test_ofdm_member_evidence`).

### OFDM DATA evidence

S5 requests one [PHY summary](phy.md#ofdm-data-evidence) per DATA member
alongside its frame evidence. Select the same attempt as the bit information
and CFO. Keep the primary on total failure and replace the whole summary on
an accepted retry. Never add copies or carry one member's readings to another.
A lost descriptor still permits measurements at the settled shape. Rate owns
their eligibility. Descriptor and control events carry no DATA summary.

Use fixed storage owned by the event, or an equivalent preallocated slot
whose lifetime includes all consumers. No view into reused decode scratch.
One float SINR and two 16-bit counts per carrier cost 8 bytes. With 59 slots
and a float hard EVM SNR this is 476 bytes per member before metadata and
padding, 6,188 bytes for 13. At 500 Hz only 21 slots are active. Carry the
active count (zero means unavailable) and mark unavailable EVM with NaN.
A valid all-erased vector has its full active count. A missing LTS floor or
refusal before measurement leaves the summary unavailable.

Check both geometries, alternate success and failure, ownership across the
next push, and absence of evidence on non-DATA events. Measure the change
in event and queue sizes, allocations and CPU time per member, including a
retry. Recheck the burst's ACK deadline. CRC-reference work runs offline.

### Held-out wideband LTS timing experiment

Superseded for the anchored burst's place by sync.md, The burst's place: a rule that fits no path
and moves only a chirp locked later than the window absorbs.

**Keep the chirp-based opening.** Using the two long training symbols (LTS)
to reposition the FFT window failed both the original and amended tests. Good
lost two frames net. Four high-SNR cells also lacked a perfect reference.
This experiment used the proposed 128-sample CP and 24-sample advance. It
makes no decision about the prefix itself.

**The baseline still has a floor on Poor.** When the sweeps lock to
different paths separated by τ = 2 ms, the midpoint is τ/2 late (48 samples).
At sweep rate k = 4800 Hz/s the apparent CFO error is ±kτ/2 = ±4.8 Hz
before Doppler. At 48 dB on Poor 13 the original reader missed 36 UpDown
and 32 DownUp frames decoded by the handed reader, out of 400 trials per
order in the held-out prefix. In a separate development replay of 26 such
losses, the bounded fit from #176 recovered none and picking the chirp
peaks again recovered one. Neither chirp-only rule advances. M5 will test
a channel impulse response fit that accounts for unresolved paths together
with a session CFO reference. Register that joint test before using the
fresh seeds 54201–55400.

**Comparison.** Each simulation fed the same recording to the original
reader and a candidate allowed one timing change after acquisition. The probe
read the LTS pair twice, first at the chirp's carrier frequency offset (CFO),
then corrected by the pair's residual. It used the corrected frequency only
to fit delays. Both decodes started with the same chirp CFO and retry policy.
A third, handed reader got the true origin, stride and dial offset.

One 53-symbol member per trial, 48 kHz, 1024-point FFT, both chirp orders,
rungs 9 and 13, TX peak control 2.1 with four passes, dial +7.3 Hz, zero
clock error. SNR is PEP in 3 kHz. Seeds 53001–54200 each cover all 12
channel, rung and order combinations. The 179 initial SNR points across
those cells plus 12 and then 2 automatic refinements gave 193 points
per history. A win means only the candidate decoded correctly. A loss means
only the original reader did. The 231,600 pairs share histories across
levels. These counts describe the test grid and carry no traffic weighting.

| Channel | Pairs | Wins | Losses | Net |
| --- | ---: | ---: | ---: | ---: |
| Good | 72,000 | 1 | 3 | −2 |
| Moderate | 75,600 | 332 | 7 | +325 |
| Poor | 84,000 | 2,482 | 14 | +2,468 |

The frozen scorer required nonnegative net separately on Good and Moderate.
It accumulated net inside the first-path analysis, which had no path labels
on Poor. The 2026-12-14 amendment additionally required Poor to break even.
It was recorded before inspecting frame outcomes or verdicts. Progress,
hashes and automatically requested levels were visible, so some crossing
locations could be inferred. The independent count agreed on both original
nets. Neither verdict permits a gain on Poor to offset a loss on Good.

**Other tests.** All three readers had zero wrong accepts. Where both chirps
locked to the first path, the candidate lost 1 of 33,295 baseline successes
on Good and 0 of 38,669 on Moderate. The one-sided 95% whole-history bootstrap
uppers were 0.00902% and 0%. The exact uppers for a history with any such
loss were 0.39471% and 0.24933%. Both measures met the 0.5% limit.

Seeds 53001–53400 determined the crossings and floors. All 12 upper bounds
on the 50% FER shift against handed timing, including the grid allowance,
met +0.5 dB. The largest was +0.490 dB on Poor 13 DownUp. At 48 dB the floor
required 400/400 handed successes and a one-sided 95% exact upper of at most
2% on losses against that reference. Eight cells passed. In **each** order
the handed reader decoded only 399/400 on Good 13 and 397/400 on Poor 13.
All four cells remain unjudged.

At 48 dB in that prefix on Poor 13, the candidate missed 11 frames that
the handed reader decoded (8 UpDown, 3 DownUp). In controls run after the
decision, replacing only the CFO prior with truth recovered 7 (5 and 2).
Replacing only timing recovered 4 (3 and 1). The sets were disjoint.
The one Poor 9 miss against handed timing recovered with exact CFO alone.
A session CFO reference is worth testing. Even exact CFO alone left the
four timing cases unresolved.

**Why a precise peak can be wrong.** The three Good regressions were
on rung 13 at 48 dB, beyond the floor prefix. The only win on Good came
on seed 53064 UpDown. All four changes used the one-sided fallback.
In the three losses the window opened 39 samples earlier on seed 53577
DownUp and 52 earlier in both orders on 53796. The handed reader missed
all three too. Each losing fit found three modes spanning 114.05–114.40
samples where the physical separation was 24.

A deterministic example reproduces that signature. Use two equal, in-phase
paths at ±12 samples, with centred carrier indices k = −29,…,29. For the
symmetric Hann weights w of length 59, normalised to sum to one, write

    H[k] = 2 cos(2π k × 12 / 1024)
    W(t) = Σ_k w[k] exp(2π i k t / 1024)
    Z(t) = W(t − 12) + W(t + 12)
    R(t) = Z(t) − Z(0) W(t).

The separation is inside the first null, 24 < 2 × 1024 / 58 = 35.31
samples. Fitting the central maximum as one path leaves a residual R even
without noise. Search integer delays −96…96 outside each fitted main lobe, refine
each power maximum by a three-point parabola and refit all gains by weighted
least squares with the same Hann weights. The next two peaks are at −57.263
and +57.262. They are residuals of an unresolved pair. Neither is an arrival.

For a reproducible control, let b be the weighted analysis row after
projecting out fitted columns. The probe admits a peak when
`|bH|² > ‖b‖² v × 58 expm1(−log(0.01/193)/58)`, with d the difference
of the two channel spectra divided by √2 and
`v = (‖d‖² − |bd|² / ‖b‖²) / 58`. The nominal 0.01 allocation assumes
193 fixed tests and independent proper complex Gaussian noise of equal
variance. It gives no false-alarm guarantee for the adaptive fit.
The first three peaks pass and the fourth fails for a common v between
0.000142863 and 0.003443503. Use their geometric mean, v ≈ 0.00070139,
by putting all of d's energy 58v in a zero-weight end bin. The unchanged
fit returned three modes, span 114.525 samples and local standard deviation
0.157 samples. The span exceeded the design delay of 96, so the fallback
used only the earliest peak. With 200 ppm × 52 × 1152 = 11.9808 samples
of drift allowance and an integer origin, it moved the opening by
`floor(−57.263 − 0.157 − 11.9808) + 24 = −46` samples. Coincident paths
gave one mode and no move. Local curvature measures noise sensitivity
around the fitted peak. It gives no protection against model error.

This is one mechanism consistent with the losses. Vetoing every span over
96 would also discard 90 wins on Poor across both rungs at 48 dB, with no
losses in those 1,203 of 4,800 pairs. A future fit should treat unresolved
paths as a cluster and bound the residual the actual training pulse can
leave before accepting another arrival. The offline probe added four FFTs
before the reader. Real-time cost, clock drift, interference and radio
performance remain unverified.

**Study fingerprints.** These identify the frozen experiment and separate
amendment. The offline binaries and recordings are outside the product tree.

| Artifact | Git object or SHA-256 |
| --- | --- |
| Frozen study | `dde6917b931600442bdd2734c2ef01fad9a7e9de` |
| Amendment | `f58d3143bc721f5cbf6faab6884f08c170005240` |
| Independent count | `ebbc701b673e9611a7366280b6f34fc5281c18f5` |
| Registration | `e883ae6547bfa8c0f97213f1532c39d55b01a57ba06988ab894f210be16f018a` |
| Replay binary | `2f47ed8e209dab9862bce72f0c327001b87fb7824df62d9f3d76761c4353bbe8` |
| Frozen scorer | `be04977675d45f396a6eba3520c5dc2c5682508996aba35ba15b454910e027bb` |
| Original report | `aa87d4369859582ff66aa60901206ea0b645ded306e5cb2acdc5775e323a9f50` |
| Amended report | `635e4271e51ceea0572a9e8c875c3f35dc3858cad517c1373dfe7001b39ad920` |

### Historical C96 nominal-stride evidence for the OFDM clock

The wideband measurements here used a 96-sample CP, zero FFT advance and
1120 samples per symbol. The 500 Hz reference used a 192-sample CP, 48
samples of advance and 2240 samples per symbol. The receiver kept its
nominal stride unless a control explicitly changed it. The measurements
describe those windows only. Repeat the comparison after any change of
prefix or advance. The pilot fit remains an experiment. No cold correction
or certified session update follows from it.

A slow receive card makes nominal slicing late. For a transmit symbol of L
samples including its CP and true ratio ρ, step 2's origin and the CP start
at symbol m have a first-order clock error

    (A + m L) (ρ_hat − ρ),  A = 1.5 D − T/2

in receive samples, with D the sweep spacing and T the sweep duration.
This is the [chirp clock model](sync.md#clock-bias-in-chirp-cfo-and-timing)
used in step 2. The sweep centres shift the detector start by
`(D + T) (ρ − 1) / 2`. Subtracting that bias from two stretched spacings
gives A. Using 1.5 D in place of A leaves a late error of 2.40 samples
wideband and 4.80 at 500 Hz at +200 ppm, even with the correct stride.
Take m = 0 at the first LTS. A is 31200 wideband and 55200 at 500 Hz. With
a 2592-data-cell job the total lengths are 59360 and 338240 samples (53 and
151 symbols). At −200 ppm and ρ_hat = 1 the clock contribution at the frame
end is +18.112 and +78.688 samples. At +200 ppm both signs reverse. The
FFT in the experiment used the nominal CP length, adding C(1−ρ) to the body error.
Keep detector error, propagation and whole-sample placement separate.

**Clock-only pilot.** AWGN, rung 13, PEP dB, +7.3 Hz, TX peak control
2.1 with four passes. Both reads use the same recording, strongest detection,
chirp CFO and frame reader. Compare nominal timing with step 2's origin and
stride at the true ratio. These are simulated changes in the fitted 50% FER
point in dB, nominal minus exact ratio. Positive means nominal costs SNR.
The control still has the chirp's own timing error. No session estimator or
fading is involved. These measurements isolate timing within the sync cost.

| Receive ppm | Wide UpDown | Wide DownUp | 500 Hz UpDown | 500 Hz DownUp |
| ---: | ---: | ---: | ---: | ---: |
| −200 | +3.800 | +3.547 | +0.341 | +0.381 |
| −100 | +0.941 | +0.900 | −0.028 | +0.014 |
| −50 | +0.290 | +0.306 | +0.014 | −0.014 |
| −25 | +0.166 | +0.198 | 0.000 | −0.003 |
| +25 | −0.052 | −0.066 | +0.034 | +0.020 |
| +50 | −0.099 | −0.058 | 0.000 | −0.011 |
| +100 | −0.171 | −0.136 | −0.039 | −0.011 |
| +200 | −0.198 | −0.218 | −0.042 | −0.034 |

Windows Release on the frame reader at `849be4a1` with TX at `48c357fe`.
Consecutive seeds from 4001, 32 per SNR except 40 for 500 Hz at ±200 ppm.
Pool adjacent decreasing success fractions, interpolate in dB and resample
whole seed histories together 10000 times, retaining censored draws.
The PEP levels are 23.2 to 24.4 by 0.3 wide, 16.15 to 17.15 by 0.25 narrow.
Wide exceptions are 23.3 to 25.3 by 0.5 at −100, 23.3, 23.8, 24.3, 26, 27,
28, 29 at −200 and 23.15 to 24.35 by 0.3 at +200. Narrow at ±200 uses
16.25 to 17.25 by 0.25.

Refining wideband over 23.3 to 24.3 by 0.25 with 96 seeds, the shifts
at −15, −20 and −25 ppm were 0.041, 0.095 and 0.150 UpDown and 0.044,
0.106 and 0.160 DownUp. At −20 ppm the paired one-sided 95% upper
estimates were 0.132 and 0.146 dB. At 500 Hz over 16.25 to 17.25 by 0.25
with 64 seeds, −125, −145 and −165 ppm gave 0.044, 0.094 and 0.121
UpDown and 0.083, 0.109 and 0.153 DownUp. At −145 ppm the upper
estimates were 0.137 and 0.154 dB.

The local increases per 10 ppm of slower clock over those brackets are
about 0.11 dB wide and 0.019 or 0.017 dB narrow. A +0.1 dB cost appears
near −20 ppm wide and −145 ppm narrow. No tested positive offset reached
that cost. The wide improvement exceeds 0.1 dB at +100 ppm. A fast clock
moves the nominal window into the clean CP on AWGN. This asymmetric result
cannot set an advance on fading or a hard threshold for applying drift.

**Experimental pilot measurement.** Freeze the certified ratio at acquisition
when available. Use it in both step 2's origin and stride `ρ_hat L`. A robust
handshake can supply it. A single burst with too little timing history cannot.
With no certificate, read pilots first on the nominal grid at the chirp's
CFO over the prefix shared by all candidates. Retain even imperfect windows
in this experiment. A d-sample overrun admits about d/N of a neighbour's
energy (18/1024 is −17.6 dB). Random neighbouring data has zero mean, but
lost samples, correlated pilots and frequency-selective fading need not
leave the slope unbiased. Measure the bias before adding any special grid.
Decide on one ratio and re-slice at most once for the reader.
The experiment keeps a frame estimate local. The chirp meter stays at its
measured coordinate. For M5 evaluate one frozen ratio for the entire burst.

The known pilot signs and positions in `phy::knownCell` and `isPilot`
depend only on carrier and data symbol for a geometry. Divide out the signs.
Use the front end's fractional phase correction for each analysis FFT.
Let k be the carrier index relative to the centre, s the data symbol index
and ρ₀ the ratio used for analysis. For a static channel, small fractional
rate error and clean windows, the pilot phases obey, to first order,

    φ(s,k) = a(s) + b(k) + β s k + noise   modulo 2π
    β = (2π L/N) (ρ₀/ρ − 1)
    ρ_hat = ρ₀ / (1 + β_hat N/(2π L))

A late FFT rotates the higher bins forward. Common phase per symbol a(s)
absorbs CFO and the centre carrier's rotation. The static phase per carrier
b(k) absorbs initial timing and the channel. This removes common rotation
only. CFO leakage between bins still costs SNR.

For spacing d, the pilots form complete rectangles within each residue
`carrier % d = s % d`. For each carrier, multiply a pilot by
the conjugate of the one d symbols earlier. Remove the phase of the sum of
these products across that symbol's pilots and integrate the principal
angles over time within each residue. This subtracts one common phase per
row, which the fit removes anyway. Check the four-corner difference across
s and s+d and two carriers. Its clock term is β d Δk. With ρ₀ = 1 and
±200 ppm its magnitude stays below 0.617 rad wideband and 0.149 at 500 Hz.
Use the complex products to cancel the nuisance phases **before** unwrapping.
Fit the corrected observations jointly, rejecting ambiguous wraps. Adjacent
differences share pilots. Counting them as independent would understate
uncertainty.

**Predicted precision.** For complete rectangles and equal high pilot SNR γ
in linear units, independent circular noise gives phase variance 1/(2γ).
Removing row and column means leaves the interaction column
`x = (s − mean_s)(k − mean_k)`, means within each residue. It is orthogonal
to all row and column offsets. Thus β_hat is `sum(x φ) / sum(x²)` on a
consistent unwrap. With ρ₀ near 1, the standard deviation in ppm is

    10^6 N / (2π L sqrt(2 γ sum(x²)))

For n consecutive members of a residue the sum of squared deviations is
`d² n (n² − 1) / 12`. Multiply the symbol and carrier sums for each
rectangle and add over residues. For unequal noise use weighted least
squares projecting out the same offsets, with a rank check and covariance
for the retained samples. Missing pilots can destroy identifiability.

| Geometry | Clean data symbols | sum(x²) | SD at 15 dB, ppm | Frame-end RMS, samples |
| --- | ---: | ---: | ---: | ---: |
| Wide | 32 | 5447680 | 7.84 | 0.710 |
| Wide | 51 | 24485888 | 3.70 | 0.335 |
| 500 Hz | 72 | 3891888 | 9.27 | 3.649 |
| 500 Hz | 149 | 34992000 | 3.09 | 1.217 |

The last column is the clock contribution after one re-slice at either
±200 ppm endpoint, using the full job length in the first equation.
Scale both error columns by `10^((15 − pilot SNR in dB)/20)`. These are
static-channel predictions conditional on clean observations. They exclude
selection, clipping, intercarrier leakage, fading and the chirp's own error.

**First-pass measurement.** Diagnostic on the same simulator and rung
as the clock-only pilot, 25 dB PEP wide and 18 dB at 500 Hz. Seeds 6101 to
6132 each give both orders with the same path and noise draws. Each recording
is resampled for all seven offsets. Use the strongest detection's nominal
origin, stride, CFO and the advances stated above. Take all 51 or 149 data symbols.
Divide out the pilot signs, remove the common differential phase, integrate
as above and apply the unweighted fit. No rejection, trimming or clipping.
The table gives observed mean error / sample standard deviation in ppm.
Each cell contains 64 observations on 32 independent seeds. The mean is a
sample estimate of bias. Both orders can share the same fading error.

| Channel | −200 ppm | −50 | −20 | 0 | +20 | +50 | +200 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Wide AWGN | 0.2/3.0 | -0.3/2.9 | -0.5/2.9 | -0.5/2.9 | -0.6/2.9 | -0.7/2.9 | -0.5/2.9 |
| Wide Good | 8.2/25.5 | 3.2/20.3 | 3.8/17.3 | 2.6/15.9 | 2.6/15.7 | 2.9/15.8 | -1.9/11.7 |
| Wide Moderate | 15.0/45.7 | 4.0/43.2 | 4.3/43.0 | 4.0/42.8 | 4.4/42.5 | 1.7/41.1 | -3.6/42.7 |
| Wide Poor | 21.3/39.6 | 3.8/36.6 | 1.2/34.8 | -2.6/35.1 | -3.9/33.7 | -6.1/35.3 | -25.6/44.0 |
| 500 Hz AWGN | 0.4/2.8 | -0.5/2.4 | -0.6/2.4 | -0.6/2.4 | -0.7/2.3 | -0.6/2.3 | -0.2/2.2 |
| 500 Hz Good | -44.6/116.2 | -53.6/115.7 | -54.0/121.1 | -50.9/117.3 | -54.5/119.7 | -54.5/120.3 | -45.2/106.3 |
| 500 Hz Moderate | 53.9/310.7 | 26.9/319.5 | 19.6/316.8 | 15.8/320.1 | 19.6/320.4 | 15.7/320.3 | 2.7/325.7 |
| 500 Hz Poor | 45.3/313.3 | 4.8/312.6 | -10.5/300.8 | -15.2/303.7 | -21.4/302.9 | -31.1/300.3 | -56.6/313.5 |

Propagating the measured rate errors through the origin and stride gives
the following RMS clock residuals at the frame end, in samples at −200 and
+200 ppm respectively. Wideband gives 0.27/0.27 on AWGN, 2.41/1.07 on
Good, 4.32/3.85 on Moderate and 4.05/4.58 on Poor. At 500 Hz the results
are 1.11/0.88, 48.62/45.15, 123.13/127.14 and 123.58/124.39. These are
computed timing residuals for applying every estimate. Decoding performance
after re-slicing remains unmeasured. On narrow Moderate and Poor this would exceed
even the cold clock's 78.69 samples of error.

As an interference control, change only the analysis advance to C/2 on
the same frames. At zero ppm the wide standard deviations become 2.94,
18.89, 40.31 and 52.60 ppm in the same channel order. Narrow gives 2.18,
105.26, 323.84 and 306.98. The early grid offers no consistent remedy.
There are only three or four pilots per narrow symbol and a 280 ms
revisit. Changes of channel phase and cycle slips can dominate thermal
noise. These data rule out applying every raw estimate. The nominal grid
is the first experiment. No clock estimate from this fit is certified.

**Fallback experiment only.** If measured bias from intersymbol interference
warrants an earlier analysis prefix, verify its overlap margin. Let [l,u]
bound the predicted body's error across the prefix from
the allowed clock interval and the arrival fit. For path span at most τ and
minimum ratio ρ_min, sufficient bounds on the analysis advance b are

    u + max(0, N (1 − ρ_min)) ≤ b ≤ l + C ρ_min − τ − 1

where N is the FFT length. The left side reserves room for the FFT ending
late on a shorter symbol. The right allows for rounding its start down.
Use the midpoint when feasible. Shorten the prefix if needed. Use only
received evidence for timing and span. With no credible bounds, abstain.
It replaces the nominal analysis grid. The decoder's fixed advance stays
unchanged. With 96 samples of delay and a wideband CP of 96, no uncertain
interval is guaranteed clean. Even the first nominal window can already be
late. Report Poor separately, including guard failures.

**When to abstain.** Reject unsupported or conflicting phase wraps, a
rank-deficient or poorly conditioned fit, too few usable pilots, a deep
fade across the band, and estimates inconsistent across disjoint pilot
groups. Calibrate uncertainty on independent fading trials before use.
For a single non-dispersive ray a delay rate τ′ gives Doppler −f_RF τ′.
One hertz at 3 MHz corresponds to 0.33 ppm. Common Doppler phase cancels.
A change in the relative gains of several rays can still move the phase
slope much faster, even at fixed delays. Near a spectral null the phase
can wind by a full turn. Treat this as a clock measurement with a calibrated
variance and a possible channel bias. At M5 it may be an input to the
session tracker, which retains authority over certification.
Reject a detected cycle slip outright. Increasing the
variance of a phase assigned to the wrong turn does not make it unbiased.

**Shrinkage diagnostic.** Reuse the 3584 first-pass cases above. Estimate
a frame's uncertainty by leaving out each pilot residue in turn. If e_j
is the rate in ppm without residue j and e_bar their mean, the delete-one
jackknife gives `σ_m² = (d−1)/d × sum((e_j − e_bar)²)`. This keeps repeated
observations of a carrier together. A bias shared by several residues may
have little effect on that scatter.

For an unbiased measurement independent of a zero-mean clock prior, the
linear least-squares estimate is

    ε_hat = ε_meas × σ_p² / (σ_p² + σ_m²)

Use σ_p = 50 ppm as a sensitivity assumption. No device population was
measured. Run the reader again on the same input, adjusting both the origin
and stride by this estimate and leaving the CFO and advance alone. For this
diagnostic test the formula without a slip veto so failures remain visible.
As a separate control weight each carrier's phase slope by its mean received
pilot power, centring carrier indices by those weights within each residue.
This approximates inverse phase variance in a static channel at high SNR.

Each row pools seven offsets, both orders and 32 seeds. The two error columns
show mean / SD in ppm. Compare RMS predicted σ_m with the raw measurement's
RMS error. Coverage counts errors within ±1.96 σ_m. The last column shows
correct blocks at nominal timing, then gains and losses from shrinkage
of the unweighted reading, out of 448 trials. No wrong accepts occurred.

| Channel | Raw | Weighted | Predicted / actual RMS | Coverage | Correct + gains − losses |
| --- | ---: | ---: | ---: | ---: | ---: |
| Wide AWGN | −0.41/2.93 | −0.37/2.95 | 3.19/2.96 | 95.1% | 384 + 64 − 0 |
| Wide Good | 3.06/18.02 | 1.58/11.10 | 18.45/18.26 | 91.1% | 122 + 4 − 0 |
| Wide Moderate | 4.25/43.01 | 2.84/31.25 | 33.93/43.18 | 67.4% | 74 + 11 − 4 |
| Wide Poor | −1.68/39.11 | −1.01/37.06 | 44.94/39.11 | 92.9% | 38 + 11 − 0 |
| 500 Hz AWGN | −0.41/2.42 | −0.39/2.41 | 2.39/2.45 | 86.4% | 447 + 1 − 0 |
| 500 Hz Good | −51.04/116.03 | −48.85/113.28 | 53.90/126.64 | 22.1% | 156 + 10 − 0 |
| 500 Hz Moderate | 22.02/317.29 | 25.00/312.05 | 101.85/317.70 | 35.3% | 82 + 5 − 8 |
| 500 Hz Poor | −12.10/306.13 | −19.30/308.61 | 143.54/306.02 | 49.6% | 6 + 0 − 0 |

At zero drift on Moderate, wide decoded the same 11/64 with both reads.
At 500 Hz nominal decoded 13/64 and shrinkage 12/64 with one loss.
The weighting reduces wide Good and Moderate scatter without establishing
calibration. The small number of successes on narrow Poor leaves little
power to detect further harm. The repeats share fades. These single-level
paired counts cannot establish an FER crossing or a gate verdict.

Keep nominal timing when cold at 500 Hz. A cold wideband estimate needs
validated uncertainty and a paired benefit over the selected fixed window
before adoption. Neither raw nor shrunk readings here qualify as certified
session clock updates.

Changing path weights can move the phase slope across many carriers in
the same direction while the first and last path delays remain fixed.
Adding a common error to every e_j cancels exactly in e_j − e_bar. Even
a small jackknife variance can therefore accompany a large clock error.
On 500 Hz Moderate the RMS error was 3.12 times the predicted RMS.
The implied mean-square factor of about 9.7 is specific to this sample.

For M5, validate the tracker on held-out sequences with a fixed card
ratio and evolving fades. Estimate the error shared within a frame and
its correlation between frames before setting the measurement variance.
Count closely spaced reads of the same fade as correlated. Check coverage
and decoded frames against nominal timing and a certified session ratio.
Abstain on a cycle slip.

**Cost and tests for a future experiment.** Use no more data than the shortest candidate
permits. Retain the input until the decision. With P analysis symbols and
M symbols in the longest candidate the budget becomes P + 2M FFTs plus
a bounded fit over the pilots. There are still at most two FEC attempts per
candidate. Recompute the LTS on the chosen grid. Reuse its FFTs whenever the CFO matches.
The bound is 3M FFTs for one full extra pass, with the same 2M bound on
the certified path. No iterative timing search. Count buffering, CPU, lookahead and missed
deadlines explicitly. Preserve step 6's publication deadlines.

Run the sync cost twice against the same handed control, once cold with
the estimator and once with a certified session ratio. Report an exact-ratio
control separately. Include both orders, both geometries, ±200 ppm and the
near-zero region on AWGN, Good, Moderate and Poor. Measure applied and
abstained cases, residual start and end error, wrong accepts and paired
50% shifts. Use the same gate, including all misses. Exercise a common CFO,
a static phase slope, a moving delay, fades, missing pilot groups and
opposite rate signs. Mutants leaving origin or stride nominal, reversing
the slope sign or double-counting the phase correction must be detected.

## OFDM reception under one anchor (M5)

An `Expectation::ofdm_burst` names the geometry, chirp order, window W, last settled
rung, sender and receiver hashes and the call's DATA acceptance. The order alone cannot
identify a burst. A repeated Connect after a lost ConnectAck and a Disconnect can both
carry the same UpDown chirp as DATA. The receiver keeps the robust control shapes eligible
and reads ahead as samples arrive. A valid control CRC releases just that control event.
Otherwise one descriptor verdict precedes W DATA verdicts, numbered from zero. Only the
last DATA slot closes the burst. Repeated sequences occupy their own places and decode
independently.

**Robust bursts in the OFDM order.** A sender that steps down across the boundary on its own after
unheard turns (rate.md, The crossing and the connect pick) flips its mark at each change that
touches a robust rung, so after 4 -> 3 -> 2 with 3 unheard its rung-2 burst arrives in the order
the receiver's OFDM anchor expects. The chirp's own frame is therefore also read as each robust
DATA shape the expectation lists (`other_bursts`, a named or the other order's burst), but only
once the descriptor's verdict is in and lost: a decoded descriptor rules the shapes out, so a heard
OFDM burst pays no robust read, and neither does a returning OFDM burst on the same mark; the
reads wait for the verdict (the descriptor's 47,040 samples and its read). A robust CRC there wins as a control's does: the OFDM readings are dropped and the
burst is read as that shape's (its members at its places). Refused, its readings are held with the
controls' and withdrawn when a member decodes. The burst's events then wait for the longest listed
DATA shape too (decisionLag). With the chirp's own frame refused as every listed shape as well
(the step-down burst's first member lost), two readings stay open: the anchor's members, and the
robust burst the chirp's order names (link names the step-down rung there), its later members read
at its places as a named burst's are after a lost first member. The first member of either that
decodes decides: a robust one drops the anchor's readings and reports the burst as robust, its
first frame lost as the named shape (its readings held for the retry), then its members; an OFDM
one drops the robust readings and their holds. A robust burst read to its last place with none
decoded leaves the anchor's readings, so the anchor's events wait for the robust burst's places,
until a member of either decodes. Those members cost one robust read each, only on a burst whose
descriptor and first robust read were both lost. The robust members are evidence; whether they
deliver or are only staged (their epoch's origin was the lost first frame) is link's and ARQ's
(Codex on #332). `test_ofdm_crossing.cpp` reads a rung-2 burst under the anchor, not
when unlisted; a heard OFDM burst's work and events equal those without the listing; a real
burst whose descriptor is erased keeps every member, with the step-down named or only listed; and a
step-down burst with its first member erased keeps its later members when named (the anchor's
readings when not).

The engine supplies the same descriptor shape and code to the receiver as to the transmitter.
The descriptor is a 160-bit short block coded to 648 bits on QPSK rung 4. The decoder
knows the 72 bits of kind, zero sequence and ordered station hashes.
Acceptance requires the pair CRC, wire's descriptor parse, matching addresses, a full
anchor and W frames. The announced OFDM rung must have a member shape on this geometry
with the expected duration and exactly the announced number of 648-bit codewords.
Each reader selects its own rung from the formats prepared with the expectation.
`DescriptorDecoded` carries the parsed fields, including the window base and move epoch.
A missing or refused descriptor gives `DescriptorLost` and the reader tries only the
settled rung. DATA blocks can still decode under the call key. A member alone never
settles a new epoch.

A refused control reading stays available to matching retries in its acceptance epoch.
The first decoded descriptor or DATA member, including one read ahead, rules out a control
frame and withdraws its readings. If the entire burst fails, the last place confirms the
readings against the usual per-shape capacity. This allows a weak control to combine with
a later copy whether the retry arrives during the possible burst or after it. A new epoch
cannot use the copies. `weakControlCopiesJoinAcrossAnUnprovenBurst` checks both timings
against the robust receiver alone using the same two noisy recordings.

For the clock ratio in force at acquisition, `rho`, `sync::chirpStartAtRatio` removes
the midpoint bias derived above once, giving `s`. The descriptor starts at
`s + rho * places.anchor_samples`. The first LTS CP of member `k` is at
`s + rho * places.memberStart(k)`, including the descriptor's span. The analytic delay
enters only when indexing the filtered stream. Each frame uses the same stride and anchor,
even after an erasure. The receiver captures `ClockTracker::significant()` with the ratio at
acquisition. With no delay reading, a significant clock estimate selects `phy::centredAdvance`
for the whole burst. Otherwise the reader uses `phy::defaultOfdmAdvance`. The gap meter
stays at the raw detection. `clockSignificanceSelectsTheWindowAtUnitRatio` distinguishes
the two windows even when a synthetic drift estimate rounds to unity.

Each event reports the floor of `s` and the ceiling of the next place as its end.
Both descriptor verdicts also carry `burst_end = ceil(s + rho * places.end())`, the last
member's exclusive end. This is known from W and the common duration of all DATA rungs.
The engine accounts for the transmit filter tail when scheduling the reply. Event delivery
also waits for the chirp detector's report, the competing controls and the receiver's
decision step. A member's end names a sample on the air even when several events arrive
together.

### A burst from a new caller

`OfdmBurstExpectation::first_contact` stands in place of `from` and `accepts` when the station does
not know who will send. It opens a descriptor's block, checking its CRC and its parties, to the
descriptor and the acceptance of the members after it (`FirstBurst`). The reader calls it on
candidate blocks, possibly more than once, so it must have no effect of its own. The members are
read with the acceptance the decoded descriptor gave.

The burst's channel evidence, CFO and failed members go to a pool of their own, opened under the
caller's name when its descriptor is accepted: a refused one leaves nothing, and two callers never
share one. The decoded descriptor's event names the burst (`RxEvent::first_burst`), and
`newSession(from, first_burst)` hands that burst's pool, once, to the call it made, so a member that
failed joins its resend. The last four bursts' pools wait: one caller's call takes no other's, nor
an earlier burst's of the same caller.

The descriptor is read with none of its bits known. A lost one opens no member: the burst closes
with one `DescriptorLost` event, whose `burst_end` is the descriptor's own end, not the sender's.
With no chirp order named, a burst under either order is read: a listener cannot predict the sender's
mark. A station in a call always names one.
Such an expectation has no reply window, since a new caller sends a chirp, and never a second
acceptance (`isPreparable`).

### The call's channel evidence

A channel's second-order statistics (its Doppler and delay spreads) hold for minutes, and one
frame's pilots at low SNR cannot resolve a slow channel's Doppler (phy.md, Channel estimate). The
receiver keeps a `PriorPool` per OFDM path: the sender's and receiver's hashes and the geometry's
carriers. Every sender-receiver pair is its own path (its own fading, dial and clock), so an
expectation naming another path starts a new pool. The two latest paths keep theirs: a monitor
hearing both ends of a call resumes each direction's pool when that direction sends again. A new call (`RobustReceiver::newSession`) drops it, as it drops the clock
model: a redial between the same stations may come on another band, and a few frames relearn what
it held. The pool spans a robust-OFDM crossing within the call, since the path is the same.

- Memory: a frame's evidence stays 60 s of stream (`kPriorMemoryS`), every frame weighted alike,
  so the pool's effective count is its frame count. ITU-R F.1487's channels are stationary over a
  measurement's minutes; a change the memory has not yet forgotten is the frame's own evidence's
  to catch, since the pool decides only what a frame cannot (phy.md).
- Snapshot, then one commit: each burst frame's reader takes the pool before the frame's first
  sample and probes every read against that copy (the primary CFO, the other CFO, a retry). The
  prior and DATA evidence come from the accepted read or, if all attempts fail, the named
  candidate's primary read. A wrong CFO can look like Doppler. The burst reader commits it if
  the frame was on the air: decoded (a descriptor that parses, a member that decodes), or a member
  slot below the decoded descriptor's frame count. A failed member counts, since leaving it out
  would keep exactly the frames a too-narrow prior lost from refuting it. A read nothing shows was
  sent never counts: the descriptor read of a chirp that headed a control frame, a slot past the
  burst's last frame, the members of a burst whose descriptor was lost.
- Test (`test_ofdm_prior_pool.cpp`): ten-frame calls on one channel's statistics (independent
  realisations, as the pool assumes), frames 2-10 scored against each frame's choice alone, every
  ITU case at -2, 5 and 20 dB, both geometries; and a fade that starts mid-call, frames 1-5 AWGN
  and 6-10 ITU Poor at the same level.

### Timing of the last OFDM event

The station can answer once it has the **last** DATA verdict. Measure delivery lag as
the input sample count at the first return from `push` carrying that verdict, minus
its `evidence.end`. The latter excludes the transmit filter tail. On a full window,
only the analytic filter, decision step and push cadence were still in the path at
that point. A slow first verdict did not hold up the last one.

| Geometry | W | First DATA lag, samples | Last DATA lag, samples | Last DATA lag, ms | Last lag with 480-sample pushes, ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| Wideband, CP 128 | 13 | 262,845 | 2,237 | 46.60 | 45.25–59.92 |
| 500 Hz | 2 | 2,507 | 2,187 | 45.56 | 35.54–60.21 |

**Method.** Release build at `dd7b56df`, 48 kHz, unit clock ratio. Use
`tests/rx/ofdm_burst_air.hpp` to render an UpDown anchor with a descriptor and one
distinct rung 5 frame repeated through W. Pass it through `test::overTheAir` at
20 dB, +7.3 Hz dial offset, 0 dB gain, seed 52013. Use both lengths of 16-FSK and
DBPSK control, the robust DATA shapes, the pair CRC for control and the call CRC for
OFDM DATA. Push 1,024 samples at a time from stream start to align to the receiver's
decision step. Never call `finish`. Check every DATA block, the single closing event
and the descriptor's predicted end against that event and the rendered last boundary
plus simulated path delay. The end error was zero samples. Erasing just the descriptor
gave the same full-window lags at the settled rung. The final column repeats the
intact runs with 480-sample pushes and 0, 257, 513 or 769 leading zeros on the
received stream. The ranges are observations at those four phases.

**Control arbitration.** The chirp report bounds are 131,353 and 279,313 samples
from the anchor, respectively. The longest competing control takes another 331,776
samples from the end of the anchor. Restricting the measurement to short controls
moves that limit earlier by 165,888 samples. The first wideband DATA verdict moved
earlier by exactly that amount, from 5.476 s to 2.020 s of lag. Neither full-window
last verdict moved. At 500 Hz even the first member extends past the competing
controls. Keep the control check so a retry can still win.

Since 2026-12-18 a decoded frame of the burst ends that check: its descriptor or any member
decoded proves the chirp heads the burst, so no control frame or robust burst shares the chirp
(`readOfdm`; a robust burst's decoded member decides its chirp's frame the same way, `readAhead`).
Its verdicts are then released as they are read, within `decisionLag()` (the analytic filter's
delay plus one decision step) and one push of their frames. A retry still wins whenever its
chirp heads a control: no frame of a burst decodes there. Only a chirp under which nothing of the
burst decodes still waits out the longest control (test
`aDecodedFrameReleasesAShortTailBeforeTheLongestControl`).

**Reply budget.** At zero announced deaf-after the earliest ACK is the last symbol
end plus the rendered tail (886 or 1,768 samples) and the 480-sample guard. With
480-sample pushes, delivery relative to this earliest start ranged from 16.79 to
31.46 ms late wideband and from 11.29 ms early to 13.38 ms late at 500 Hz. Thus the
largest measured wait past the earliest start used 31.46 ms of the 1.5 s answer
allowance. The remaining 1,468.54 ms still has to cover capture latency, CPU work,
scheduling, keying and output latency. Station tests must measure the actual reply.

**Short-window diagnostic.** For this experiment only, set the expectation and
descriptor to the same smaller slot count. Append enough quiet input before channel
simulation to cover the longest competing control. With 1,024-sample pushes the
wideband last verdict missed the zero-deaf-after answer deadline by 189,479, 128,423,
67,367 and 6,311 samples at one through four slots. Five left 54,745 samples.
Six through thirteen gave 1,597–2,493 samples of lag. The one-slot 500 Hz case
gave 2,507. These lags were measured before a decoded frame ended the control check
(Control arbitration, above): with the descriptor decoded, one through four slots now
release within the decision lag and one push (the same test). The short tail's floor (link.md, The
tail) was first set from them, at five wideband members. Without the control wait the slowest
station's CPU sets it: two for one last frame. A short tail's descriptor announces n; the
receiver ends the burst after member n and answers there. Without the descriptor
it cannot see n: it reads every place of the window (the places past n fail) and
answers at the window's end, so the sender listens at both (the tone ACK's late
interval, below). Recheck this budget before changing W or the floor.

### DATA measurements and cost (M5 S5a)

`FrameEvidence::data_evidence` owns one member's measurement. The burst reader
requests it only for DATA. Before decoding, the frame reader checks and
copies the selected grid's LTS meter reading. It keeps the named primary on
failure and replaces the entire result on an accepted retry. A carrier
count of zero means unavailable. Even a completely erased measurement
has the geometry's full count. A symbol on the wrong constellation point can
still have zero nearest-point error. Tests compare it with the transmitted symbol.

Each bin's linear SINR is the estimator's model, the mean of the estimated
channel power divided by the estimated noise over the cells heard. The
pilot residual includes the clipping distortion and intercarrier interference
visible at the pilots. Hard EVM measures the equalised DATA cells separately.
Rate can compare it with the EVM predicted from the carrier model to check
the remaining error. The two readings share a channel estimate.

The nearest-point search tests every point per usable cell. At 64QAM this
costs at most 2,592 × 64 = 165,888 squared distances per member, included
in the timings below. A square-QAM slicer could replace that search for
square constellations if profiling warrants it, preserving ties in label order.

The following baseline predates the optional information calculation.
Windows x64 Release, MSVC 19.44, measured against the S3 layout at
`c9e4da69`. The summary occupies 480 bytes including its count. `RxEvent`
grows from 208 to 688 bytes and the control queue's `RxItem` from 328 to
808. Its 1,024 entries plus the spare slot add 492,000 bytes at construction.
`FrameEvidence` grows from 72 to 552 bytes. The station's `FrameHeard` event
copies it intact. `StationEvent` grows from 104 to 584 bytes. The preallocated
frontend queue still holds 4,096 events, so its 4,097 slots add 1,966,560
bytes (1.88 MiB) per station. The two queues together add 2,458,560 bytes.
Neither queue lives on the audio callback's stack. A frontend poll into
16 events uses 9,344 bytes of event storage.

* With 2,592 usable cells, the reduction alone took about 31 µs of thread
  CPU per member on rung 5 in both geometries and 229 µs wideband or 237 µs
  at 500 Hz on rung 13. Medians of seven batches of 2,048 calls, cycling
  constellation points with gain 1–27 and a 1/16 relative error. A successful
  retry after a measured primary incurs two reductions. A refused retry
  keeps the primary without a second reduction.
* With `tests/rx/ofdm_air.hpp` at 30 dB and seed 3, alternate the request
  off and on for 20 pairs after two warm-ups. At a 7.3 Hz chirp reading
  use a 7.3 Hz dial for primary success and 13.3 Hz wideband or 9.3 Hz at
  500 Hz for retry success. Both rungs gave identical allocation counts
  and bytes in each pair (instrumented C++ new). The reduction itself made
  zero such allocations. The existing decoder still allocates. Median
  paired wall-time differences ranged from −0.10 to +0.48 ms across the
  eight cases. These host timings cannot bound a real-time deadline.
* The three inline station cases from `4ffb2f4f` linked against the new
  receiver still placed the ACK at the exact rendered end plus the peer's
  announced recovery and the guard, including after descriptor loss.
  In each case the monitor returned no DATA summary on the descriptor and
  the full 2,592 coded cells on each DATA slot, including the failed first
  copy. Each decoded slot also had finite hard EVM.
  The thread and platform timing gates remain separate.

#### Optional information per target

`OfdmBurstExpectation` borrows a const `DataReducer`. The engine must keep
it alive for every pending reader, even after a call ends. One immutable
instance per geometry can serve the station's lifetime. The DATA candidate
names the actual rung for the selected format. The receiver worker calls
the reducer on the same soft cells as the bins, including on primary failure.
An accepted retry replaces both together. A null pointer, a control frame
or missing evidence leaves the information entries NaN. See
`test_ofdm_member_evidence.cpp`, `test_ofdm_descriptor.cpp` and
`test_ofdm_burst.cpp` under `tests/rx`.

The member evidence test uses a 13.3 Hz dial and a 7.3 Hz chirp estimate
on both bands. The 6 Hz residual defeats the uncorrected read, yet the
training pair resolves it. Moving the bound from 0 to 10 Hz makes the
same corrected grid win on the second attempt and then on the first.
Refusing both attempts must preserve the original primary's measurements
in each order.

On the same Windows ABI the extra 88 bytes bring the DATA summary to 568,
`FrameEvidence` to 640, `RxEvent` to 776, `RxItem` to 896 and `StationEvent`
to 672 bytes. Both queues together grow another 450,736 bytes per station.
A poll of 16 events now uses 10,752 bytes of event storage.

The [rate reducer](rate.md#reduction-before-enqueue) alone used a median
of 0.57 ms of thread CPU wideband and 0.69 ms at 500 Hz per invocation.
Seven batches each replayed 384 held-power recordings per geometry, targets
9 and 11, holds and climbs on Good, Moderate and Poor. Across a separate
five passes, wall time was 0.73 ms median in both geometries, 1.78 and
1.80 ms maximum observed respectively. Instrumented C++ new recorded no
allocations. A successful retry can incur two calls. These measurements
exclude decoding and cannot guarantee a scheduling deadline.

### An OFDM member's copies (`rx::MemberCopies`)

While the rung stays, a DATA frame sent again is the same codeword: seq, bytes, header and seal
stay, and nothing in it depends on its slot. A member that failed keeps its primary's soft bits
with the call's path state (`PriorPool`), and a later refused member is decoded once more with
every held copy added.

- **Which copy.** No wire field says it. A copy is one whose soft bits agree with the member's as
  two receptions of one codeword do (`sameMember`: the robust combiner's test, over an energy
  floor), of the same rung and move epoch (`rx::FrameCut`; a burst whose descriptor was lost may be of any epoch). The CRC
  judges the join. Every re-cut takes a new epoch, so its frames meet no copy of an older one. The
  exception is a copy whose own epoch was never heard: the first burst that names an epoch may try
  it, and ends it once proven. The floor (`kMemberFloor`, on M = the sum of
  (t_a t_b)^2) is for members misread at a wrong CFO: they share a faint pattern the data does not
  set, and without the floor unrelated ones matched in 49 of 720 tests (0.07 expected of independent
  bits; five members three eighths of a turn a symbol off, 120 noise and data seeds; the matches' M
  at most 0.22). Each such join cost the member an attempt, here its soft re-read. A true copy's S
  has mean M and, over many bits with independent errors, spread sqrt(M): at M 1.93 it passes the z
  test about 1 % of the time and below it less. That share of the faintest joins is the floor's
  price; it is larger if neighbouring bits share their errors (5 % if they do in pairs, Codex). A
  higher floor would refuse joins that may be worth having: by their information alone, no decoder
  run, ten equal sends just under 13.8 carry more than rung 4's rate, and two reads faded in
  different places share little and still complete each other.
- **When.** After the primary, before the alternate CFO. A join decodes soft bits at hand, a part of
  a read's work and of a re-read's, so it is charged the cheaper of the two. A member takes at most
  three attempts: the primary, the alternate and the soft re-read, or a refused join in place of one
  of the last two, so they fit its airtime wherever 2 read + reread does. **With time for one decode
  only, the primary's own is the join**: its soft bits are read, and where a held copy matches, the
  sum is decoded instead of the member alone. That is the last member of every burst on the slowest
  station, whose answer is due one read after it. Without this a last frame that needed its copies
  never got them and cost another burst (AWGN 3 dB, 5,000 bytes, rung 5: nine frames of ten decoded
  from two sends, the tenth went a third time, in each call that took that path). It gives up nothing:
  of 3,157 resends whose copy matched, decoded both ways on the same soft bits (calls held at rungs 4
  to 13, AWGN and the three ITU channels, seeds 23000301-305), 1,827 decoded only as the sum, 1,238
  both ways, 92 neither way and none alone only. The search for the
  copies falls inside that read.
- **What it reports.** `OfdmDecode::Joined`, with the primary's measurements and `RxEvent::copies`,
  the receptions added. The sum confirms the payload, not any copy's CFO: its CFO span is unknown,
  it gives the tracker no reading, and a burst decoded by joins alone teaches it no chirp either.
- **What is held.** Failed members of an announced burst, and of one whose descriptor was lost, at
  most three windows, the oldest dropped first. A burst can be read under two hypotheses at once, so
  each reading keeps its own (`rx::BurstCopies`), and the one that won hands them to the call when it
  closes.
- **One reception a stretch of air.** Every copy keeps where its member was heard, and a join takes
  one from each stretch, its own member's included, whoever read it: the same samples never count as
  two receptions. Two readings place one member a few samples apart, and two members stand a whole
  member apart, so more than half shared is the same air. Both readings' copies stay held: when one
  is withdrawn the other still serves.
- **A burst whose verdict is open.** A burst nothing decoded from closes only once the longest robust
  burst its chirp could head is ruled out, 16.7 s after its start, and a short stream's resend comes
  sooner (link.md, The tail). So a reading done with its last member offers its failed ones at once
  (`MemberCopies::offer`), held provisionally: closing confirms them, a reading dropped for another
  takes them back, and they push no confirmed copy out. Without it one frame at rung 4 and 0 dB AWGN needed a third burst in 31 of 40
  calls, with it in none: 38.2 s a call against 25.2 (transfer_sweep `--rung 4`, 40 bytes, seeds from
  12199301).
- **What drops a copy.** A decoded frame, for the copies proven to be its codeword (re-encoded, the
  robust release's test). A proven burst at another rung or epoch, or a DATA frame on a robust rung (the
  path's CFO and channel history stay): the sender has re-cut every frame in flight.
  The `kMaxSends`-th proven burst from its own, or half the seq space of decoded frames, so no copy
  meets a later frame of its seq. Each member is compared as it is decided, on signs kept with every
  copy, so closing a burst compares nothing. A burst nothing decoded from ages nothing.
- **Rate counts them.** A change of rung is charged the copies it throws away (rate.md, What a
  change costs).

`tests/rx/test_member_copies.cpp`: at 4 dB AWGN no member of twelve bursts decodes alone, with the
call's channel evidence or without, and the second send decodes with the first. `test_copy_limits.cpp`:
a robust DATA frame between the sends leaves nothing to join, and the slowest station, whose answer is
due one read after the burst, joins a tail's last slot in its one decode.

### Soft re-read (M5, agreed 2026-12-15)

The channel estimator's ceiling (phy.md, Data-aided estimate) left one buildable candidate: a
member every ordinary attempt refused, read once more with its own decode's extrinsic
information as soft data symbols. It gains +0.37-0.45 dB at 50 % FER on ITU Poor QPSK R1/4,
+0.2 at R2/3, +0.1-0.2 on Moderate QPSK and about 0 on AWGN and Good, the measured winner the
owner approved building (2026-12-14). Its contract, agreed by rx, fec and Codex:

- **When.** Only an OFDM DATA member, only after the primary and the alternate (if any) are
  refused, only once, and never after a NoEnergy stop. The descriptor and control frames are
  never re-read.
- **Its source.** The named candidate's primary decode, kept together: its input LLRs, its
  posterior (fec's soft output), its grid and CFO, its tables and its known bits. Never a later
  alternate's scratch with the primary's cells.
- **Its data.** Each data cell's symbol from its bits' extrinsic information, A (posterior -
  input), the constellation's mean and variance under the bits' probabilities (phy's
  `ChannelInputs::data`, each cell's own observation left out). A is one global scale picked on
  held-out seeds (ofdm_fer --extrinsic-scale; Codex measured the unscaled extrinsic about 10x
  overconfident at |L| >= 6 on failed frames).
- **Its verdict.** The block passes the same acceptance as any other: nothing reaches link that
  the frame's CRC refused. `FrameEvidence` keeps the ordinary attempt's measurements and says
  only `reread_attempted` and `reread_accepted`; nothing read from unverified data becomes state
  for the next member (the prior pool takes the primary's evidence, as on any refusal).
- **Proof before it ships.** The scale's selection and confirmation in ofdm_fer, the Pi 5's
  worst case of consecutive re-reads against the ACK deadline, then a paired whole-call A/B of
  two receiver builds (the flags without the re-read, and with it) on Poor, Moderate, AWGN and
  Good, scored on every call (tests/tools/compare_receivers.py --require-reread).
- **Where.** `OfdmFrameReader::reread`, the last step before a refusal: the named candidate's
  primary decode keeps its posterior (asked of fec only for a DATA member), its soft bits and its
  noise per carrier; the re-read reuses that grid's cells, the primary's chosen prior and fit and
  that noise, adds the data symbols (`phy::extrinsicSymbols`, scale `kRereadExtrinsicScale` = 1,
  calibrated below) and decodes once more. An accepted block is reported as
  `OfdmDecode::Reread` with the primary's CFO, carrier SNR, bit information, DATA evidence and
  prior; `fec_attempts` counts it.
- **Calibrated (2026-12-15, predeclared).** ofdm_fer, 200 frames per point, `--noise residual`,
  deployed reading against A = 1, 0.75, 0.5, 0.25 on five cells (wide Poor R1/4 and R2/3, wide
  Moderate R1/4, 500 Hz Poor and Moderate R1/4) plus AWGN R1/4 and Good 64QAM. The statistic: the
  mean over the cells of rescued frames over all frames at the points whose deployed FER lies in
  [10 %, 90 %]; A = 1 stays unless another's 95 % seed-block interval lies wholly above its own.
  Selection (seeds 53401-53600): A = 1 4.88 % [4.21, 5.53], 0.75 4.98 % [4.28, 5.67], 0.5
  4.69 %, 0.25 3.33 %; the intervals overlap, A = 1 (Codex's independent scorer agreed on every
  row). Confirmation (untouched seeds 53601-53800, the windows frozen): A = 1 rescues 4.41 %
  (wide Poor R1/4 4.8 %, 500 Hz Poor 10.0 %, wide Moderate 1.7 %), moving the 50 % FER point
  +0.378, +0.215, +0.122, +0.267 and +0.116 dB in the five cells' order, every paired 95 %
  interval above zero (Codex's scorer). No arm lost a frame the deployed reading decoded, in any
  cell, point or seed (none of the confirmation's 4,582 ordinary successes). Generated by ofdm_fer at 5aafd881 (built from
  f687c0c3 plus the diff committed unchanged as 5aafd881); the outcome archives were orphan
  commits fdcc377d (selection) and e21749c2 (confirmation), deleted after Codex's copy.
- **Whole calls (2026-12-15, predeclared on #230 before either arm ran).** Two builds differing
  only by the re-read (the flags-only commit and the re-read, integrated identically with the call
  trace), wide rung 4 fixed, 8 KiB, PTT, 7.3 Hz, 100 ppm, seeds 1301-1320 per cell, each cell's SNR
  frozen from a baseline-only pilot (seeds 1321-1325, hashed before the main runs). Pooled
  delivered bits/s, candidate over baseline, exact paired 95 % interval: Poor +4.5 dB 1.070
  [1.035, 1.114], Poor +6.5 1.063 [1.016, 1.119], Moderate +3.5 1.027 [0.995, 1.060], Moderate +6
  1.011 [0.989, 1.039], Good +3.5 1.032 [0.995, 1.088], Good +6.5 1, AWGN +2.5 1.099 [1.041,
  1.166]; AWGN +25 byte-identical, no re-read attempted. 400/400 files exact, the baseline never
  re-read; the rule's pooled Poor and Moderate 50 % ratio 1.048. Of the 160 paired calls 47 were
  faster, 104 unchanged, 9 slower (the worst by 24.1 s). Run and scored by Codex, audited by the
  Windows owner.
- **Receive level (INV-RX-LEVEL-001).** The receive chain is exactly scale-equivariant: 160 ITU
  Poor -1 dB frames per band read at x2 and x2^-7 (exact in float) give every primary reading and
  every re-read bit for bit as at x1 (a scratch probe in test_rx, not kept); Codex's whole calls at
  x2 and x2^-7 reproduced the 0 dB event files byte for byte, re-reads included. A scale that
  rounds (x0.01, x sqrt(10)) changes every primary reading in its last bits and with it the
  outcome of a few re-reads, both ways (wide 1 and 1 of 95, 500 Hz 2 and 3 of 104), since a
  failed decode's posterior amplifies its input's rounding; the rescue count does not move (wide
  12 to 13, 500 Hz 19 to 18 or 19), nor the whole calls' goodput at -40 and +10 dB (1.070 both).
- **Pi 5 (2026-12-15).** One member per burst is decided after its last sample (Codex, from the
  A/B's 1,820 bursts). ofdm_fer at 31d435cd with scratch timers, Release, one thread, ITU Poor
  rung 13, every first read refused, 400 frames per band on four loaded cores (65 degC, not
  throttled): wide front end 70.5 ms, refused first read 139.7, re-read 249.3 (worst); 500 Hz
  100.9, 134.8 and 222.2; loaded over idle about 1.09; the Mac about 2.7x faster. A refused
  member's three reads (primary, alternate, re-read) take about 0.66 s, inside its 1.27 s airtime,
  but the slowest supported station has 0.42 s of decode time after a burst (test_answer_envelope):
  the last member's alternate and re-read do not fit there. Hence the read budget.
- **Read budget.** The engine gives the expectation the station's decode_bound and its declared
  read costs (`OfdmReadBudget`; engine.md, Decode costs: `read` a front end and one refused decode
  on one grid, `reread` the soft re-read; the Pi 5 profile 1.6 x the loaded worst, the throttled
  clock's ratio). Frame m may spend B(m) = end(last) + decode_bound - end(m) after its own last
  sample, where the last is the burst's last member: the decoded descriptor's n-th (a descriptor
  announces 1 to W members; a short transfer's tail fewer than W, link.md), or the window's last
  place when the descriptor was lost, which the receiver then reads to and answers at. The primary always
  runs; the alternate and then the re-read each run only if what was spent plus its own cost is
  within B(m) (`FrameAllowance::trySpend`); the re-read is charged after any alternate already
  spent. Every member before the last has at least one more member's airtime in its own
  allowance. A late start or work on another hypothesis can consume that time. Exposure (Codex,
  campaign (i) training cells, 16 profiles, 499,200 slots, the fixed window): 43 re-read rescues
  fell on a burst's last place (3 of them its sole acceptance) and all 20 after a lost descriptor
  on earlier places. This is descriptive exposure, not a measured loss: on a slow station earlier
  decisions and alternate reads may change too. Decisions use declared costs and input sample
  positions, so an inline replay is deterministic. Without a budget or at zero cost, every
  read runs. The sweep tools use the slow station's costs. A member's three
  reads must fit its own airtime (2 read + reread <= member samples, asserted in
  prepareOfdmBurst).
- **Under an anchor, one ledger.** Beside the anchor's members the robust reads (the
  chirp's own frame tried as the listed DATA shapes, and the named burst's members while two
  readings stay open) share the station's one CPU with them, and the sum need not fit (Codex on
  #333: on the Pi 5's costs a W13 burst's member 11 re-read beside the hypothesis's third member
  ended the last primary 2.5k samples past its deadline). So a candidate under an anchor with a
  budget keeps one `ReadLedger`, in absolute samples: every read, the anchor's and the robust
  ones, starts once its frame has arrived, its position is known and earlier reads have ended.
  On first access to a frame with nonzero OFDM costs, the ledger advances to the end of
  the available input minus the analytic filter delay. A detector can report an anchor
  after its descriptor has ended. That leaves less time for retries before
  the original deadline. A frame placed early still waits for its own end. The anchor's
  primaries not yet run are reserved (their frames' ends, a read each; the deadline the last
  place's end plus decode_bound, `OfdmBurstReader::pending`); a further read (an alternate, a
  re-read, the other CFO's reading, a join, a pass) runs only if it fits its own frame's budget
  and the reserved primaries after it still end by the deadline, or no later than without it (a
  read in the slack before the next primary's frame arrives delays nothing). A robust frame's
  copies are sought once, after its first refusal. Where one matches, the frame's later passes leave
  a pass for the sum, and the sum's later passes leave the frame's other CFO reading its time. The
  sum goes first: of 3,600 rung 3 pairs on the slowest station's costs (AWGN, also with a chirp 3 or
  5 Hz off, and the ITU channels; 12 cases of 300), the other reading first lost 484 pairs this
  order decodes and gained 11. Leaving the other reading's time gained 24 (23 with the chirp 5 Hz
  off) and lost 5. Only a frame's first reading is held, never a sum or the other reading; a spread
  copy's symbols are as its last reread left them. While the chirp may
  still head a control frame, the first read of each control shape not yet tried is reserved
  against every further read but the descriptor's the same way, due decode_bound after its own frame's end
  (`RobustReceiver::controlReads`): the peer's reply window is planned on that bound, and without it
  a control heard under an anchor waited 82,158 samples at the Pi's costs behind a lost
  descriptor's and two members' eight reads. The descriptor's own reads are not held back: they
  settle whether the chirp heads a control frame at all, and one refused can cost the whole burst
  (one of twelve ITU Poor calls lost 14 s to it). With the setup frames read as well the control
  waited 35,242 samples, past the bound; at the codes a session lists it waits 15,598. The first decoded descriptor or member drops the
  reservation (`decideBurst`), so a burst whose descriptor is heard loses no read. A robust
  DATA frame a lost descriptor opens the chirp to can end just before a control does. Where its
  whole decode would put that control's first read past its time it is read behind it
  (`RobustReceiver::postpones`), with its usual retries as far as its own deadline allows (a
  one-frame rung 1 burst has room for one more pass, not two). Its event then waits for that
  control's samples and tail besides its own: it heads a burst, whose answer is due later. Read
  at once with all its passes it had put the last control of 33 of 36 calls past the bound; read
  at once with the passes the control leaves, rung 3 lost up to 6 of 400 first frames near its
  50 % point. Read behind it, rungs 2 and 3 lose none of 400 at four points each. On fresh
  seeds rung 3 loses none again, and rung 1 loses 3, 2, 2 and 1 of 400: its burst is one frame, so its passes end
  decode_bound after it, and on the slowest station the failed members' further reads
  (55,440 samples in each 61,056) let a read put off by 63,000 samples still queue there. In the
  one traced it began 2,785 samples late and had one pass left. No later member is lost. The first readings stay unconditional: a robust member's first reading beside the anchor can still delay the
  anchor's last primary, by at most that reading. Tests
  (`test_read_ledger.cpp`): the reservation's rule on numbers; Codex's case at seeds 52016 and
  52017 (descriptor and members 0-10 silent, member 11 cut after six symbols, pushes of 480,
  AWGN 15 dB, +7.3 Hz): named, member 11 skips its re-read, listed only it runs it, and member 12
  decodes both ways; with members 0-11 silent too, named and listed leave the same events, last
  push and holds. The five-member case uses a late chirp report followed by a descriptor
  alternate and four failed members. At the Pi's declared costs, the ordinary detector
  leaves room for three soft re-reads before the last primary. With the tighter signature
  bound all four fit. The same deadline holds at −40, 0 and +10 dB receiver gain.
- **The robust frame's budget** (`rx/read_budget.hpp`: one `ReadBudget` per station, on the
  `Expectation`, with the OFDM costs and a row of robust costs per robust modem (`RobustCostTable`,
  the frame's own modem's row charged); `FrameAllowance`, the one affordability rule, which the
  OFDM reader uses too). A robust burst fills its W places as an OFDM one does (link.md), so frame
  m as a shape may spend decode_bound plus the air of the W - 1 - m frames of that shape after it;
  a frame that heads no burst of the shape it is tried as (a control frame) has decode_bound alone
  (`startAllowance`). Charged: the chirp's reading, always (`read`); the other CFO's reading
  (`read`), a join's first decode and each later pass (`pass`), each only if it fits. A member's
  worst decodes, two readings and 3 x passes - 2 passes, must fit its own air, so no member waits
  on the one before (asserted). Tests (`test_robust_read_budget`): a lone refused frame runs the
  passes its budget affords (3, 2, 0, all 7); a station with no time for passes loses the frames
  they decode at -13.25 dB (at most 2 of 10, against 7 or more); in a burst of three under a decode
  bound of one read only the last member runs no pass.
- **When the reads end, on the event.** `RxEvent::read_delay` is how long after the input a push
  had taken the candidate's reads end at the declared costs (`ReadLedger::delay`): each starts once
  its input has arrived and the reads before it have ended, whichever shape's, and an OFDM anchor's
  too. It counts from the push's input, in the order the receiver runs the reads, as a station's one
  CPU does: a push that brings more audio may queue more reads before the event. So a frame decoded
  as the second of two shapes complete at once waits for both, and a refused frame for the last
  shape tried, however the audio was pushed (`test_read_delay.cpp`). Every candidate with a budget keeps the ledger for this;
  without an anchor it records and limits no read (`LedgerEntry::limits`). 0 is not stated, never
  free: an OFDM event, a station that declares no costs, or a frame reported after its reads had
  ended. The engine's Inline then holds the event the whole decode_bound (engine.md, Threads).
  Limit: the ledger is per candidate. Two chirps' reads that overlap in time are each timed as if
  alone, so Inline can then hold an event for less than a real slow station takes.
- **Open.** The scale's calibration on common raw |L| bins ([0, 4), [4, 8), [8, inf) of |posterior -
  input|, shared by every arm); a map of |L| only if no single scale fits.

## OFDM bursts without the anchor (S7)

A warm burst may come without its chirp (link.md, The anchor; sync.md, Structure acquisition). rx
then finds it by `sync::LtsSearch` and reads it as an anchored burst, with three differences: the
origin, the CFO and the candidates.

- **The expectation.** `OfdmBurstExpectation::reply_window`, optional `{from, to}` in stream
  samples: the reply window of the ACK the engine just sent, taken from `link::replyWindow` (one
  definition: `to` is the descriptor's latest start under the whole answer envelope, a VOX render
  wait included). Set, rx searches it at the call's `CfoTracker` prior. The chirp detector keeps
  running on every warm expectation: a sender that missed the ACK sends its next burst anchored, at
  its own retry time and possibly outside the window, and it is found by its chirp as today (a
  test: a missing-ACK anchored burst outside `reply_window` is still read). A chirp armed as an
  OFDM burst only holds its span until one reading is proven (`RobustReceiver::settleSpan`; Codex
  on #360: dropped at the chirp's detection, the warm burst behind a chirp later decoded as a
  control was lost). Meanwhile the window's candidates there wait, neither read nor placed, and the
  chirp's events wait too. A frame decoded under the chirp settles the span as the chirp's, and the
  window drops its candidates there. A robust CRC on the chirp's own frame cancels the burst and
  frees the span. A burst read to its end with none decoded leaves the span to the window when the
  window holds a candidate there, and its own events go unreported (no frame is reported twice);
  otherwise the span is the chirp's.
- **Places.** A structure origin is the descriptor's first LTS CP start (the candidate's first
  arrival), and the burst's places are `ofdmBurstPlaces` with no anchor. The clock ratio, the FFT
  advance and the member slicing are the anchored burst's.
- **Candidates in airtime order.** Every member's LTS pair is a candidate too, so only a candidate
  that starts inside the window is read as a descriptor. Each is read in turn, once: its reader and
  verdict stay with it, so dropping another never makes it read again. The first descriptor the
  call's acceptance passes places the burst and drops every other candidate in its span (it must
  say `full_anchor == false`; one that says true was found late, and its chirp is the origin), but
  only once every chirp that starts before it has been reported and none holds a span over it: a
  chirp there heads an anchored burst, which claims the span, so one burst never has two dispositions (Codex on #360: an anchored
  burst whose descriptor said `full_anchor == false` was read by both, its members twice).
- **The descriptor lost.** With no candidate's descriptor accepted, the burst is read on the
  descriptor-lost path (the settled rung, W) from the earliest candidate under two hypotheses:
  the candidate is the descriptor (member 0 one descriptor later), or the descriptor's LTS was
  lost too and the candidate is member 0. The second needs its descriptor inside the window too
  (the window's start is the earliest a descriptor may start; Codex on #360: a window opening after
  the descriptor backdated the burst before it). Member 0 is read at both; the first CRC decides,
  and the later members follow it. With neither accepted, the members are read under the first. A
  member found with nothing before it in the window stays wire.md's deferred case.
- **CFO.** Every frame of a structure-acquired burst is read at the tracker's value, its bound in
  place of the chirp's phantom bound. The burst's accepted frames update the tracker, each with the
  CFO its accepted decode was read at (the prior's grid, or the retry's when only that passed its
  CRC), as loosely as the frame's own LTS reading puts that grid from the truth (sync.md,
  `CfoTracker`): the prior plus its LTS residual would teach a grid no CRC passed on (Codex on
  #360: frames decoded at 7.3 Hz certified 7.333).
- **A new acceptance.** `setExpectation(e, from)` is a cut: a window keeps only the origins before
  `from` (`ChirplessBurst::endBefore`; a burst it already placed stays, its events out), and the new
  expectation's window starts at `from` at the earliest, so the old key's search never reads the
  new call's burst (Codex on #360). `newSession` goes through it, with the path's pools reset: the
  new call has no prior, so it searches nothing until its first anchored burst.
- **Events.** The descriptor's and members' events carry `acquired`, `Chirp` or `Structure`, so
  link and the traces count structure acquisitions. A window that ends with no candidate and no
  chirp produces no event: link's missing-burst path stands as for a lost chirp.
- **Decision lag.** A candidate is known once the search has decided its peak: a pair, a symbol
  and the design delay after it, at the end of a 1024-sample step; the descriptor's read starts
  there, and it places the burst once the chirp detector has reported past it. The read budget
  (rx.md, Read budget) times the candidates' descriptor reads. `DecodeWork` counts them per push:
  candidates admitted, descriptor reads (at most one each), their FEC decodes (the primary, then
  retries) and second-hypothesis reads.
- **Owners.** sync and rx (Mac): the search, the tracker, the reader taking a structure origin,
  the expectation's window, the events' `acquired`. tx, link and the engine (Windows): a chirpless
  render (the descriptor at the chirp's place in the answer rule, `full_anchor` false), the anchor
  rule (link.md), and setting `reply_window` when an ACK is sent.
- **As built** (`rx/chirpless_burst.hpp`, `RobustReceiver::armChirpless`). `setExpectation` arms one
  `ChirplessBurst` per expectation with a window, only once the path's tracker has a prior (`PriorPool::
  cfo()`): an anchored burst teaches it, its chirp first and then its accepted frames' readings
  (`OfdmBurstReader::close`), so a call's first burst is never searched for. The window is in
  input samples; the search runs block by block on the analytic history (`sync::LtsWindowScan`),
  complete once its peaks are decided through the window's end plus the design delay, and stops
  once the burst is placed.
  The places are `sync::ofdmChirplessPlaces` (`ofdmBurstPlaces` with no anchor). A candidate is read
  as the descriptor at once; the two hypotheses wait until every candidate was refused and the chirp
  detector has reported past the earliest one (a chirp there is an anchored burst, which drops the
  candidates in its span). Under the second hypothesis the descriptor-lost event is moved to the
  burst's start, one descriptor before member 0, so every event of the burst shares its `start`.
  Until a burst is placed, `decidedThrough` holds at the window's start; an empty window ends with
  no event and releases it. Events read without a chirp carry NaN
  `chirp_strength` and `channel_snr_db`, and the expectation's chirp order.
- **Eligibility** (`RobustReceiver::chirplessEligible`, the ACK's `anchor_optional`, link.md, The
  anchor): the receiver lets the sender omit the anchor only for a burst it could read at a CFO
  error the cost study measured. That means an OFDM burst expectation with a reply window, on the wide geometry
  (the only one measured), on a path whose tracker's bound at the window's last start is at most
  `sync::kChirplessPriorBoundHz` (4 Hz, the study's larger prior error). The bound covers how the
  prior was set: a chirp's own phantom bound (4.8 Hz wideband) is past it, so a path known only from
  a chirp keeps the anchor until a CRC certifies, and drift past 4 Hz (80 s at 0.05 Hz/s) takes it
  back. The rung's floor is the sender's. The ACK is decided on the engine's control thread, which
  does not own the receiver: an OFDM burst's last event carries its path's tracker as the burst left
  it (`RxEvent::path_cfo`), and the free `rx::chirplessEligible(expected, path_cfo)` judges the
  next expectation on it (the member does the same on the receiver's own thread).
- **Open.** A monitor sets no `reply_window` (it sends no ACK), so it does not search for chirpless
  bursts and reads only the anchored ones; it needs its own window from the call's turn timing.

## The tone ACK receiver (M3)

`rx/ack_receiver.hpp`. A station that sent a burst knows when its peer's ACK may start: link gives
the window (`AckWindow`: the first and last sample the ACK may start at, 1.5 s apart; the
session's CFO; the block's acceptance; the ACK's one shape, its code, which link takes from the
acknowledged burst's rung). The window's code sets the word's length, the word's noise law and the
decoder, rebuilt only when a window brings another code: a window tries that one length alone, so
an ACK of another length reads as no ACK (the sender always knows its burst's rung; link.md, the
ACK's length). `AckReceiver` keeps the analytic stream for the window,
searches it as the stream arrives, times the ACK on its whole word, and decides at the end of a
word whose sync clears what noise alone reaches in the window, plus `decisionLag()`, when its
block checks; otherwise once the latest ACK the window allows has ended, plus `decisionLag()`.

- **The search.** Every eighth of a symbol (128 samples; every step here is a share of the band's
  symbol, 500 Hz twice the wideband's), one FFT mixed by -CFO reads the 16
  tones, from the window's first start to a quarter symbol past its last (the word timing's reach,
  below), and on to the last start's word end.
- **The sync: the early decision's evidence.** At each start, the Costas tones' energy summed
  over the 12 sync symbols. Its statistic is that energy over the noise per bin, the median of the
  bins between the tones read over the sync's positions, over ln 2 (the median of an exponential
  law), so a strong ACK in the window doesn't raise it. Positions in digital
  silence (every sample exactly zero: a muted input, the peer keyed late) are not noise samples
  and leave the median, which over a mostly silent window was 0 and called a clean late ACK
  silence (Codex, #109). A noiseless ACK's statistic is infinite. On noise alone the statistic is
  Gamma(12, 1), and a 1.5 s window's maximum behaves as that of about 212 independent hypotheses
  a second (`ack_probe noise --trials 20000 --seed 1`: median
  24.5, p99 31.5, p99.9 35.1, max 42.1; the model's p99.9, about 35). The sync decides when an
  early decode may come; it times the ACK only where no word is evidenced (below).
- **Timing: the whole word.** The word's energy at a start is each sync symbol's on its own tone
  plus each data symbol's on its strongest tone (its bits are unknown until decoded: the
  likelihood's maximum over the 16 tones it may be), over the 72 symbols, weighed at each start
  once its word has arrived (`wordEnergy`). The ACK is decoded at the start whose word holds the
  most, when that word is evidenced (below).
  - The mechanism [C]. The Costas property bounds the sync against itself only (phy.md, Tone
    ACK): a start whole symbols off the ACK's own reads the sync's symbols off their tones. The
    ACK's data are not a shifted Costas array: a start whole symbols into them meets the sync's
    tones on Binomial(12, 1/16) symbols (P(>= 2) = 17 %, P(>= 3) = 3.5 % at one alignment, about
    60 alignments an ACK), each at the data's energy. When a fade leaves the 12 sync symbols weaker
    than the data after them, two or three chance matches outweigh the sync.
  - What it cost [M]. The search took the start with the largest sync sum and decoded there: on
    ITU Good, Moderate and Poor every miss at +5 and +15 dB was timed 13 to 60 whole symbols late,
    the same seeds at both SNRs: a floor that did not shrink with SNR (table below). With the window
    cut to 5 ms around the ACK (`ack_probe --window-s 0.005`: the timing given, a diagnosis only, as
    it also changes the starts and the early bound) every one of those points decoded 200 of 200.
  - Why the word is not outweighed by its own data [C]. Read from the ACK's own start, the word
    holds each of the ACK's 72 symbols at its energy. From a start d whole symbols off, each ACK
    symbol it reads, it reads no better (a sync symbol off its tone reads noise; a data symbol at a
    sync position counts only on a chance match; at a data position, the same strongest tone), and
    it loses the |d| symbols it no longer covers. Without noise the difference is the energy of the
    symbols the shift loses or reads off their tone, never negative, whatever gain the channel
    gives each symbol.
  - The starts run a quarter symbol past the window's last [M]. The channel delays the heard word
    (ITU Moderate's second path by 1 ms, Poor's by 2 ms), so an ACK at the window's last start is
    best aligned past it. A search that stopped at the last start compared a word a fraction of a
    symbol off with the word a whole symbol early, aligned on the delayed path, and lost the ACK to
    it: with the ACK at the window's last start, 70 of 200 on Moderate and 122-124 on Poor, at
    +5 and +15 dB. The word timing's reach (256 samples) covers the design channel's 2 ms (96
    samples) and half a search step; the starts it adds count in the early bound's n.
  - Evidenced [C, M]. On noise alone the word's energy over the noise per bin is a sum of 12
    Exp(1) and 60 maxima of 16 Exp(1) (`rx/tone_word_law.hpp`; a maximum of 16 Exp(1) is the sum
    of Exp(1) / j, j = 1..16: mean 214.8, standard deviation 10.3). Its level that noise alone
    clears at one start with probability 0.05 / n (n the window's starts: Bonferroni, so anywhere in
    the window with probability at most 0.05) is the saddlepoint's (Lugannani-Rice), 257.2 for a
    1.5 s window [C]; 40,000 drawn words put the levels for 1 % and 0.1 % within their binomial
    error (`test_tone_word_law.cpp`) [M]. The ACK is decoded at the best word when that word clears
    it, and at the best sync's start otherwise. On noise alone the best word is where the data look
    most like symbols, and the decoder offers the check more blocks there: timed on the best word in
    every window, 200 windows of noise offered 13.0 blocks a window (10.5 distinct 24-bit seeds)
    against 9.8 (8.0) at the sync's best, false accepts 6.3e-7 a window against 4.7e-7 [M]. The
    level decides where the window decodes, never whether: each window still decodes its timing.
  - The early decision decodes at the timing among the starts up to its sync and the word timing's
    reach past it (every start of an ACK whose data could have raised that sync), and the last
    decision at the window's timing. The word timing then refines it within two search steps
    (below). Two timings within that reach of each other are one: a decode refused at one is not
    run again at the other.
- **No threshold.** The receiver always decodes its best timing and lets the block's check
  decide (docs/design/phy.md, Tone ACK). A threshold would only add misses: a strong interferer
  passes any threshold, and noise alone is refused by the CRC.
- **Early decision.** Waiting for the window's latest end cost a prompt ACK the whole window: the
  decision landed at the answer's deadline by construction (G + lag - the peer's deaf_after past
  it), and every sample of the station's own path after it was lateness (Codex, 2026-12-14: a
  default station 68 samples over, a slow one 0.8 s, with nothing rendered). Each start's sync is
  summed as soon as its 12 symbols have arrived, and the best sync so far pends when its
  statistic, on the noise read through its sync, clears the Gamma(12, 1) tail at 0.05 / n (n the
  window's starts: Bonferroni, so noise alone clears it anywhere in the window with probability at
  most 0.05). A pending sync is decoded once the word of the last start it weighs has been read
  (its own word end plus the lag; for a sync in the reach past the window's last start, by the
  window's latest decision), at the timing among the starts up to it, before any start the stream
  completes later, so the decisions are the same whatever the pushes' sizes. `timing` asserts
  that every start it weighs has its word in. A block that checks decides the window; one refused is kept,
  and only a later, higher sync above the bound decodes early again, and only at another timing.
  At the latest end the window's timing is decoded, unless an early decode was refused at it (the
  same decode, not run twice).
  - When the sync of a data alignment pends rather than the ACK's own (the faded sync above), the
    decode comes at that alignment's word end, up to 60 symbols (1.28 s) after the ACK's own end,
    still before the window's latest: the latency's maximum below [M].
  - The check's false accepts [C]. A window decodes once, plus once per sync that clears the bound
    as a new maximum at a timing not yet decoded. Noise alone clears the bound at a start with
    probability 0.05 / n, so the expected number of starts above it, and of extra decodes, is at
    most 0.05 a window (linearity: no independence between neighbouring starts is needed). Each
    decode offers the check at most 16 blocks (the decoder's iteration limit), and wire's 24-bit
    check accepts a block under one key once in 2^24: a false ACK at most 1.05 x 16 x 2^-24 =
    1.0e-6 a turn, as before; measured below. `AckEvent::attempts` counts a window's decodes,
    `early` its path.
  - A working ACK clears the bound by far (the statistic's mean is 12 (1 + SNR per bin), and a
    bin's SNR is the in-band SNR plus 18 dB: about 200 at -6 dB, the bound about 30), so it decides
    about one ACK after it starts. A sync that is not an ACK's costs one refused decode; the ACK
    after it decodes early if its sync is higher, and at the window's latest otherwise when its
    word is the window's best. A weaker word after a stronger refused one is missed: the search
    decodes its best timing only.
- **Word timing.** From the timing on the search grid, the timing that holds the most of the
  word's energy, searched ±256 samples in 16-sample steps, and not past the latest start whose
  word has arrived.
- **Decode.** `Fsk16Demodulator` reads the 60 data symbols at that timing, and fec decodes under
  the window's acceptance. The event carries the block, the timing, the sync statistic and the
  word's carrier SNR. A window whose every position is digital silence is empty: sync 0 and no
  decode.
- **History.** Idle, the receiver keeps `kIdleHistory` (2 s) plus the word timing's reach before
  it, so a window opened up to 2 s back is searched whole, the same whenever `expect` was called.
  Kept to exactly 2 s, the start's first two search steps fell out of a window opened at the
  limit (Codex, #109).
- **The late interval.** A short tail (link.md) is answered after its own last member by a
  receiver that decoded its descriptor, or at the full window's end by one that lost it: the
  window then has two intervals of starts (`AckWindow::late`), armed by one `expect`, so the late
  one never depends on history older than `kIdleHistory` (one W-end interval opened separately
  lies up to 98,976 samples back; Codex). The first interval is searched as above; when its
  decision fails (no block checks, or digital silence) the late one is searched, and that decision
  is the window's one event, flagged `late`. The noise bounds of both searches count both
  intervals' starts: noise alone clears them anywhere in the window with probability at most
  0.05, as in a one-interval window. The gap between them is never searched (an ACK there answers
  no burst the receiver read). Intervals whose starts meet (n = W - 1 wideband: 61,056 samples
  apart, each 86,305 wide) are one search from the first's start to the late one's end, with the
  same events as that one window; `late` then marks a timing past every start of the first.
  Tests: `test_ack_late.cpp` (both intervals' first and last starts, whatever the pushes; meeting
  intervals; a refused first ACK and the late one; noise in both; a window set at the lookback).

Measured before and after [M], with `tools/ack_probe` (docs/design/tools.md), paired by seed
(seeds 57401-57600, 200 ACKs a point; before is the receiver timed on its sync alone, through the
same tool): a 3 Hz dial, the window told the CFO 0.15 Hz off on AWGN and 0.8 Hz on fading, the ACK
at a uniform place in its 1.5 s window, at its first start (`--place-s 0`, the most room for late
alignments) or at its last (`--place-s 1.5`). Decoded of 200, before -> after:

| Channel, SNR | uniform | first start | last start |
| --- | ---: | ---: | ---: |
| Good, +5 dB | 199 -> 200 | 197 -> 200 | 200 -> 200 |
| Good, +15 dB | 199 -> 200 | 197 -> 200 | 200 -> 200 |
| Moderate, +5 dB | 193 -> 200 | 184 -> 200 | 200 -> 200 |
| Moderate, +15 dB | 193 -> 200 | 185 -> 200 | 200 -> 200 |
| Poor, +5 dB | 184 -> 200 | 166 -> 200 | 200 -> 200 |
| Poor, +15 dB | 185 -> 200 | 165 -> 200 | 200 -> 200 |

Every miss before was 13 to 60 whole symbols late. Down the fading curves (uniform):

| SNR dB | Good | Moderate | Poor |
| ---: | ---: | ---: | ---: |
| -12 | 100 -> 103 | 88 -> 104 | 90 -> 111 |
| -10 | 146 -> 149 | 137 -> 157 | 142 -> 166 |
| -8 | 169 -> 171 | 175 -> 187 | 170 -> 192 |
| -6 | 187 -> 190 | 189 -> 197 | 177 -> 198 |
| -4 | 194 -> 195 | 191 -> 199 | 180 -> 200 |
| -2 | 197 -> 198 | 191 -> 200 | 182 -> 200 |
| 0 | 198 -> 199 | 191 -> 200 | 183 -> 200 |
| +2 | 199 -> 200 | 193 -> 200 | 184 -> 200 |

AWGN, the floor (uniform; and at the first and the last start from -13 to -11 dB):

| SNR dB | uniform | first start | last start |
| ---: | ---: | ---: | ---: |
| -15 | 4 -> 6 | | |
| -14 | 33 -> 37 | | |
| -13 | 129 -> 131 | 126 -> 131 | 126 -> 126 |
| -12 | 187 -> 187 | 193 -> 193 | 188 -> 188 |
| -11 | 200 -> 200 | 200 -> 200 | 200 -> 200 |
| -10 | 200 -> 200 | | |

- One ACK of 10,800 decoded before and not after: on Poor at -12 dB (seed 57511) the best word,
  barely evidenced, lay 5.9 symbols early, where the sync's start had decoded. 430 were rescued.
- Latency past the ACK's end: the median is unchanged (40 to 51 ms); the maximum rises to 1.0 to
  1.45 s where an ACK is rescued whose sync a data alignment outscored (it decides at that
  alignment's word end). Decodes a window: 1.000 to 1.010, before and after alike.
- Noise alone (200 windows, 10 ms pushes): false accepts 4.83e-7 a window (8.11 distinct 24-bit
  seeds, 9.88 blocks offered, 1.005 decodes) against 4.75e-7 (7.96, 9.76, 1.000), standard error
  2.8e-8: equal within 0.3 of it; the bound [C] is 1.0e-6 for both. With another call's ACK in
  the window (its key refuses it, 200 a point): Good 6.0e-8 against 6.1-6.3e-8, Moderate 6.0e-8
  against 7.8-8.1e-8, Poor 6.0e-8 against 1.02-1.06e-7 (+5 and +15 dB), AWGN -12 dB 8.9e-8 both:
  decoded at its own timing, the other call's codeword converges, where a late timing wandered.
- Cost [M]. The search reads each start's whole word: 1,133 FFTs a 1.5 s window where the sync
  read 651, plus a maximum of 16 tones per data symbol at each start; the word timing reads its
  2,376 as before. Release on an Apple M4 laptop under other jobs' load, 6 s of audio in 480-sample
  pieces around one window: 17.0 ms against 15.2 ms (median of 32 windows), 0.3 % of real time.

## Is the frequency in use

`rx/channel_sense.hpp`. `ChannelSense` tells a station whether others are on its frequency before it
transmits unasked. One per station, on the control thread, for the band it would send in. The engine
gives it every received sample in order, and whether the radio could hear then
(`StationCore::hears`). `reading()` is `Unknown` (not yet 1.39 s heard, `listeningSamples()`, since
the start or since this station's own transmission), `Clear` or `Busy`, with `clear_for`, the
samples heard since the last sign of a signal, and what made it Busy: the kind, and for a line or
a hump its audio frequency and its power over the noise.

**How it decides.** The audio becomes 43 ms Hann spectra, one every 21 ms, 94-2906 Hz (at 500 Hz the
1250-1750 Hz that the filter passes), and from the same spectra the band's complex baseband, each
sample over its own magnitude. Eight spectra are a block (0.17 s), the shortest look; eight blocks
(1.37 s) are what every test but one works on, so that a caller's 1.5 s answer wait holds them.
After each block, nine tests:

- **Line** (a block, and the last eight): each spectrum over its own mean, so a crash or a gain step
  weighs as one spectrum; each bin against the greater of its two sides' medians, 3 to 10 bins off,
  so that a filter's edge or slope is not a line. Hears carriers, CW, tones, and a voice's pitch.
- **Change**: the block over the seven before it, bin by bin, the rises summed. Hears a voice, which
  is spread over dozens of bins. Bins more than 6 dB under the band's median are past the filter's
  edges and left out.
- **Voice**: the last 13 blocks, 2.2 s, as soon as eight are there. Cells of a block by 164 Hz, a
  syllable by a formant, each over its own mean in the window; the rises summed. Each spectrum is
  first held against the median of its groups, so a crash or a gain step divides out. It finds a
  voice 4 to 6 dB below where Line and Change do. It reports as Change.
- **Hump**: the medians of 187.5 Hz groups against the third lowest, over 6 dB, what a passband may
  do by itself. At 500 Hz the groups in our band against those beside it; over 30 dB it is a 500 Hz
  filter and not a signal.
- **Chirp, spread, OFDM**: this modem's own structure. The chirp's sweep turned into a line; the
  spread signal's square, which has two lines a chip rate apart; OFDM's cyclic prefix, summed over
  the symbol period.
- **Rise**: the whole band's level, a lower quartile of the last two blocks, 3 dB over the noise's
  highest median of the last 11 s and over the two blocks before. The only test that uses the past.
  An AGC creeping back passes neither: a slow one is no step, a fast one is back before the 11 s
  end. After 30 s, longer than any key-down, a rise is the band's new noise.

All but the last compare the band with itself within 2.2 s, so a signal there from the first sample
is found, and no test reads an absolute level. The thresholds come from the noise's law (Gamma and
order statistics; Chernoff's bound for Change and Voice) at one false alarm an hour, shared by the
nine.
Lines get 3 dB more, for a filter's ripple. Digital silence is nothing heard.

**A signal that reaches into our 500 Hz.** With the set's filter wide open, what lies beside our
band is evidence too. The rule: a signal reaches into our band when our 500 Hz and what lies on one
side of it are restless together, whichever side is looked at. Voice is asked for in nine groups,
three in our band and three on each side, twice: without the side above, and without the side below.
Both times the rest has to be restless, even without its strongest group. A signal wholly on one
side is gone in one of the two; a CW or RTTY station on each side is one strong group each time. So
a CW station 800 Hz away, RTTY beside us, or a voice that ends at 1050 Hz or begins at 1950 Hz
leaves the channel Clear, up to 30 dB (tested); a strong voice that ends at 1400 Hz, 150 Hz inside
our band, makes it Busy. Behind a 500 Hz filter the groups beside us are more than 6 dB down, and
only our own band is asked, by the other tests.

**The receiver's own signals.** A line or hump unbroken for a minute, whose power moves only as
noise does, is the receiver's (a birdie, hum, its filter's shape) and stops counting until it has
been gone for a minute. Its power is taken over the band's median, spectrum by spectrum, so gain
changes divide out; it still counts as there at half the threshold. Its variance over its squared
mean is held against the law: for a line, noise's less the square of the line's share; for a hump,
that of a group of bins of noise. Keying, speech and fading vary more. A line too weak for the law
to tell it from a keyed one is not forgiven: at 500 Hz one at -14 dB or below shows for some seconds
in minutes. A station that sends an unmodulated, unfading carrier for over a minute is taken for the
receiver's.

**After our own transmission** the state is Unknown and the spectra start again; only Rise's memory
of the noise is kept. It is safe: it only ever asks whether the band is louder than before we keyed,
and an AGC coming back from 30 dB down (0.3, 1 and 3 s) approaches that level from below.

**Measured** (`tests/rx/test_channel_sense*.cpp`, seeds 81701-81756, 7.3 Hz dial offset; SNR is peak
envelope power over noise in 3 kHz). Every other-mode signal is made up in the test, voice and
Morse included: no recording was used. The lowest level, in 3 dB steps from -15 to 15, from which
at least 15 of 16 were heard, there and at every level above: from the signal's *middle*, a listening
of 1.39 s begun at a random moment inside it (an ACK or a chirp is shorter: begun in its second
quarter, to its end), and from its *start*, at a random moment of the sensor's block after 4 s of
noise, within its first 4 s and never past its end; and the delay from the start to Busy, median /
90 %. A dash: not up to 15 dB, or for a delay fewer than 15 heard.

| Band | Signal | AWGN middle | AWGN start | Good middle | Good start | Delay, AWGN 0 dB | AWGN 9 dB | Good 9 dB |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wide | carrier | -12 | -12 | -3 | -6 | 0.13 / 0.19 | 0.13 / 0.19 | 0.13 / 0.19 |
| wide | CW, 20 wpm | -6 | -9 | 0 | 0 | 0.13 / 0.23 | 0.13 / 0.19 | 0.13 / 0.19 |
| wide | SSB voice | 6 | 3 | - | 6 | - | 0.30 / 0.62 | 0.43 / 1.39 |
| wide | RTTY, 170 Hz | -6 | -9 | 3 | 0 | 0.13 / 0.19 | 0.13 / 0.19 | 0.13 / 0.19 |
| wide | PSK31 | -9 | -9 | 0 | -3 | 0.19 / 0.26 | 0.13 / 0.19 | 0.13 / 0.19 |
| wide | 8 tones, 50 Hz | -9 | -12 | 0 | -6 | 0.13 / 0.19 | 0.13 / 0.19 | 0.13 / 0.19 |
| wide | flat, 500 Hz | 9 | 3 | - | 9 | - | 0.30 / 0.36 | 0.30 / 0.47 |
| wide | flat, 2.4 kHz | - | 12 | - | 15 | - | - | - |
| wide | tone ACK | 3 | -3 | 6 | 0 | 0.13 / 0.23 | 0.13 / 0.19 | 0.13 / 0.19 |
| wide | our chirp | -6 | -6 | -3 | -3 | 0.13 / 0.19 | 0.13 / 0.19 | 0.13 / 0.19 |
| wide | our spread | -3 | -3 | 6 | 3 | 0.43 / 0.60 | 0.13 / 0.19 | 0.15 / 0.26 |
| wide | our OFDM | 3 | 0 | 9 | 6 | 1.30 / 1.43 | 0.30 / 0.36 | 0.36 / 0.81 |
| 500 Hz | carrier | -9 | -12 | 3 | -6 | 0.19 / 0.28 | 0.19 / 0.28 | 0.19 / 0.28 |
| 500 Hz | CW, 20 wpm | -3 | -6 | 6 | 0 | 0.23 / 0.45 | 0.23 / 0.30 | 0.26 / 0.47 |
| 500 Hz | SSB voice | - | 12 | - | 15 | - | - | - |
| 500 Hz | RTTY, 170 Hz | -6 | -9 | 6 | -3 | 0.28 / 0.30 | 0.19 / 0.30 | 0.26 / 0.30 |
| 500 Hz | PSK31 | -9 | -9 | 3 | -6 | 0.28 / 0.30 | 0.19 / 0.28 | 0.26 / 0.30 |
| 500 Hz | 8 tones, 50 Hz | -9 | -12 | 3 | -6 | 0.19 / 0.28 | 0.19 / 0.28 | 0.19 / 0.28 |
| 500 Hz | flat, 500 Hz | 9 | 6 | - | 12 | - | 0.47 / 0.53 | - |
| 500 Hz | flat, 2.4 kHz | - | 15 | - | - | - | - | - |
| 500 Hz | tone ACK | -3 | -6 | 6 | -3 | 0.30 / 0.36 | 0.28 / 0.30 | 0.28 / 0.30 |
| 500 Hz | our chirp | -9 | -9 | -3 | -6 | 0.26 / 0.30 | 0.19 / 0.28 | 0.23 / 0.30 |
| 500 Hz | our spread | -6 | -6 | 6 | 0 | 0.30 / 0.41 | 0.26 / 0.30 | 0.26 / 0.36 |
| 500 Hz | our OFDM | 0 | -3 | 12 | 3 | 0.36 / 0.81 | 0.30 / 0.36 | 0.30 / 0.36 |

The tests check the levels in this table; the sweep that found them ran the same cells at every
level.

**How long to listen before a call.** The chance that a first transmission, at a moment of the
operator's choosing, keys into a signal that has been on the air for 16 s or more, after `clear_for`
has reached the time given; signals never heard count. In per cent, 16 signals of a minute a cell:

| Band | Signal | SNR | 2 s | 3 s | 5 s | 8 s | 15 s |
| --- | --- | --- | --- | --- | --- | --- | --- |
| wide | voice, AWGN | 0 | 22.3 | 14.2 | 5.1 | 0.5 | 0.0 |
| wide | voice, AWGN | 3 | 0.3 | 0.1 | 0.0 | 0.0 | 0.0 |
| wide | voice, AWGN | 6 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | CW, 20 wpm, AWGN | -9 | 0.1 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | CW, 20 wpm, AWGN | -6 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | RTTY, AWGN | -9 | 4.7 | 1.3 | 0.4 | 0.0 | 0.0 |
| wide | RTTY, AWGN | -6 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | flat, 500 Hz, AWGN | 6 | 100 | 100 | 100 | 100 | 100 |
| wide | flat, 500 Hz, AWGN | 9 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | flat, 2.4 kHz, AWGN | 12 | 100 | 100 | 100 | 100 | 98.3 |
| wide | flat, 2.4 kHz, AWGN | 18 | 99.7 | 99.6 | 99.3 | 98.9 | 97.9 |
| wide | voice, Good | 3 | 21.2 | 14.9 | 6.8 | 2.5 | 0.4 |
| wide | voice, Good | 6 | 5.4 | 3.1 | 0.9 | 0.1 | 0.0 |
| wide | voice, Good | 9 | 1.2 | 0.4 | 0.0 | 0.0 | 0.0 |
| wide | voice, Good | 12 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | CW, 20 wpm, Good | -3 | 6.9 | 3.7 | 1.2 | 0.2 | 0.0 |
| wide | CW, 20 wpm, Good | 3 | 0.8 | 0.3 | 0.0 | 0.0 | 0.0 |
| wide | RTTY, Good | -3 | 8.4 | 5.1 | 1.5 | 0.2 | 0.0 |
| wide | RTTY, Good | 3 | 0.4 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | flat, 500 Hz, Good | 6 | 57.4 | 51.4 | 40.7 | 28.7 | 11.4 |
| wide | flat, 500 Hz, Good | 12 | 9.6 | 7.0 | 3.4 | 1.2 | 0.0 |
| wide | flat, 500 Hz, Good | 18 | 0.1 | 0.0 | 0.0 | 0.0 | 0.0 |
| wide | flat, 2.4 kHz, Good | 12 | 53.0 | 44.4 | 32.9 | 20.9 | 7.9 |
| wide | flat, 2.4 kHz, Good | 18 | 21.0 | 12.1 | 4.2 | 0.9 | 0.0 |
| 500 Hz | voice, AWGN | 6 | 96.9 | 95.8 | 93.3 | 89.2 | 80.2 |
| 500 Hz | voice, AWGN | 9 | 42.4 | 31.7 | 17.5 | 6.4 | 0.4 |
| 500 Hz | voice, AWGN | 12 | 7.7 | 3.3 | 0.6 | 0.0 | 0.0 |
| 500 Hz | voice, AWGN | 15 | 1.3 | 0.3 | 0.0 | 0.0 | 0.0 |
| 500 Hz | CW, 20 wpm, AWGN | -9 | 46.4 | 33.2 | 18.1 | 6.9 | 0.1 |
| 500 Hz | CW, 20 wpm, AWGN | -6 | 0.4 | 0.0 | 0.0 | 0.0 | 0.0 |
| 500 Hz | RTTY, AWGN | -9 | 20.0 | 10.4 | 2.8 | 0.1 | 0.0 |
| 500 Hz | RTTY, AWGN | -6 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| 500 Hz | flat, 500 Hz, AWGN | 6 | 100 | 100 | 100 | 100 | 100 |
| 500 Hz | flat, 500 Hz, AWGN | 9 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| 500 Hz | flat, 2.4 kHz, AWGN | 18 | 100 | 100 | 100 | 100 | 100 |
| 500 Hz | voice, Good | 9 | 65.4 | 58.0 | 45.3 | 29.1 | 13.0 |
| 500 Hz | voice, Good | 12 | 40.9 | 32.7 | 20.3 | 10.2 | 2.5 |
| 500 Hz | voice, Good | 15 | 20.2 | 13.8 | 6.2 | 1.8 | 0.0 |
| 500 Hz | voice, Good | 18 | 7.8 | 4.6 | 1.8 | 0.8 | 0.0 |
| 500 Hz | CW, 20 wpm, Good | -3 | 18.7 | 13.7 | 7.1 | 3.5 | 0.3 |
| 500 Hz | CW, 20 wpm, Good | 3 | 4.8 | 3.1 | 1.4 | 0.4 | 0.0 |
| 500 Hz | CW, 20 wpm, Good | 9 | 1.4 | 0.6 | 0.0 | 0.0 | 0.0 |
| 500 Hz | RTTY, Good | -3 | 12.8 | 9.3 | 5.0 | 2.0 | 0.0 |
| 500 Hz | RTTY, Good | 3 | 1.2 | 0.7 | 0.1 | 0.0 | 0.0 |
| 500 Hz | flat, 500 Hz, Good | 9 | 38.6 | 32.8 | 23.4 | 14.6 | 5.1 |
| 500 Hz | flat, 500 Hz, Good | 15 | 5.8 | 3.4 | 1.3 | 0.8 | 0.0 |
| 500 Hz | flat, 2.4 kHz, Good | 18 | 83.8 | 79.2 | 71.1 | 60.3 | 41.5 |

`clearSamples(band)` is 3 s wide and 5 s at 500 Hz. Of these times 5 s is the least that keeps a
500 Hz call out of a voice at 12 dB on AWGN 99 times in 100; wide 3 s does so down to 3 dB, and to
9 dB on Good. A station that has been listening for as long already waits for nothing.
On Good 500 Hz a voice at 12 dB is keyed into one time in five, and 15 s would still leave 2.5 %. Behind
a 500 Hz filter no sensible wait is enough: at 12 dB 36 % after 5 s and 6 % after 15 s.

**A voice in an operator's words.** Peak envelope power over noise in 3 kHz: ITU-R F.339-8 gives
12 dB for a just usable SSB contact on a stable channel (13 fading), 21 dB for a marginally
commercial one. The wide sensor holds a call through a voice from 3 dB on AWGN and 9 dB on Good:
well below what an operator could copy. The 500 Hz one, filter open, does from 12 dB on AWGN and about 18 dB on
Good.

- False alarms: none in 10 hours of white noise on either band (the test repeats two). Set to be wrong
  once in 100 looks, each test is wrong at most half as often as it claims. Ten minutes each through
  an IF filter, through one tilted by 6 dB, with the noise swinging 12 dB in 20 s: none. An hour of
  static crashes of 10 to 30 dB and clicks, 40 of each a minute, through an AGC of 0.3, 1 and 3 s:
  wide three blocks (0.17 s) each, 500 Hz none.
- After a signal's end Busy lasts up to 2.35 s (Voice's window), through a filter and an AGC of 1 s.
- Inside a minute of our own signals at 6 dB and up it never read Clear.
- Cost: 0.92 ms a second of audio wide, 0.70 ms at 500 Hz (Release, Apple M4 under other load).
  Memory is fixed; the vendored FFT and the voice test allocate scratch as they run (README, an
  allocation-free FFT).

**Limits.** Another modem's signal that fills the band evenly and has a structure we do not know can
only be found by its start. One already running is not heard at any level on a steady channel. Its
band's edges cannot tell: a flat 2.4 kHz signal and a receiver's own 2.4 kHz filter have the same
shape. Nor is one heard whose receiver AGC holds noise and signal at the same loudness (none was, up
to 20 dB, with the AGC's ceiling at the noise's peaks). A flat 500 Hz signal is heard from its middle
at either band, but not behind a 500 Hz filter, and one over 30 dB above what lies beside it is taken
for that filter. Behind a 500 Hz filter whose stopband is less than 30 dB down, the channel reads Busy
for the first minute, until the hump counts as the receiver's. The robust modes decode below what the
sensor hears: a call under about -6 dB can go unheard. The operator's ear and the waterfall stay
the last judge. Not verified: real recordings, a real receiver's AGC and noise blanker, a Pi 5's cost.

## Measured (sim, Release, Apple M-series)

One frame of each robust modulation (160 information bits; 648 air bits, 656 for DQPSK) at a
37 Hz dial offset, through the simulated radio, path and receiver:

| Channel SNR | Decoded | Channel SNR read | CFO read |
| --- | --- | --- | --- |
| -10 dB | 16-FSK (DBPSK and DQPSK fail, as expected) | -9.9 dB | 37.02 Hz |
| 0 dB | all three | -0.1 to +0.1 dB | 36.9-37.0 Hz (DQPSK 33.7, its residual) |
| 10 dB | all three | 9.9 to 10.1 dB | 36.93-37.00 Hz |
| 20 dB | all three | 19.9 to 20.0 dB | 37.00 Hz |

With the noise taken from the frames' own bins the reading saturated above about 25 dB (29.3 dB at
30 dB: the PA's intermodulation); read in the chirp's gaps it holds within 0.5 dB at 40 dB, and
at 30 dB with the frames clipped to a fifth of their peak.
The receiver processes 13.7 s of audio in 0.06 s: about 230 times faster than real time.

## Tests

`tests/rx/test_robust_receiver.cpp`, over the simulated air (`tests/rx/air.hpp`), the frames
built by tx as they are shipped (`tx::robustFrame`, peak control included):
every modulation decodes with its timing, CFO and SNR, and so does the long spread Connect; the
channel SNR at -10, 0, 20 and 40 dB on every frame, decoded or not, and at 30 dB behind frames
clipped hard; the same events for pushes of 1, 777 and all samples; -40 and +10 dB receive gain;
a recording that stops early; a frame cut halfway by zeros reads the whole frame's carrier ratio,
and a payload of zeros reads none (-inf, not 0 / 0); noise alone gives no event; memory bounded
over 40 s. A chirp added to a spread frame gives no extra event. Two back-to-back
frames both decode.

`tests/rx/test_receiver_joins.cpp` checks that two or three weak spread copies one
second apart join before the last copy's decision deadline, including when the first
copy's longest DATA hypothesis still lacks samples. Intervening successfully decoded
frames must withdraw their speculative readings. An unproven OFDM burst must not
prevent combining within an acceptance epoch.

`tests/rx/test_iterative_demapping.cpp` and `test_robust_read_budget.cpp` share the
rung-2 golden case. The third frame takes one pass, the fourth needs two. A budget
of exactly one read must lose the fourth. A refused DATA frame runs at most eight
passes. Control runs one. Workspace capacity stays fixed through both spread DATA
sizes. Trying a known block pinned and free on both shapes costs four reads and
28 rereads when every chain runs all passes.

`tests/rx/test_receiver_table.cpp`: every modem in the robust-modem table, each at a 160-bit
block's shape, through rx with nothing but its entry: each decodes at its chirp's start (2 samples)
and CFO (0.1 Hz), with the same events for pushes of 1, 777 and all samples (a read waits for its
tail); a lone frame of each, expected as a burst of one, has its last event by its end plus
closureLag; a fresh receiver decodes rung 1's block on the spread modem (10.24 s) through cards
250 ppm fast and slow (its read searches the whole plausible pair); three spread receptions at
-16 dB, none decoding alone, decode joined.
`tests/rx/test_receiver_golden.cpp` (written before the robust-modem table, phy.md): a station's
receiver, all five shapes, on fixed noisy frames of every robust modem (rungs 1 and 2's on the
spread modem on AWGN, rung 1's on ITU Good, DQPSK R1/4 on two airs, and a rung-1
DATA block sent twice to a receiver that knows part of it: pinned and free chains and a join) gives
its decoded blocks and
copies exactly, its passes where they are stable, and its readings' soft-bit information and
carrier SNR within 1e-4. A frame near its code's threshold decodes on another pass, or not at all,
a rounding apart: a Debug and a Release build read the soft bits equal to 1e-8 and decoded 16-FSK
frames a pass apart, and MSVC, on bit-identical 16-FSK audio, decoded a frame and a join a pass
earlier each and decoded at pass 7 a frame the Mac refuses. So each scenario is also heard with
every sample moved by 1e-5 relative (ten times a float FFT's rounding) and every hearing must give
its pins: its seed is one whose decodes none of 64 such hearings moves, and a frame's passes are
pinned only where none of the 64 moves them (picked on the Mac; the test re-checks four hearings
on every platform, so a grossly fragile pin fails everywhere). Passes, not iterations.
`tests/rx/test_receiver_expectation.cpp`: 20 frames sharing all but a ConnectAck's unknown bytes
decode at -16 dB 18 or more with the known block, 6 or fewer free (without the pinned decode it
fails); two frames of the known size whose known bits are neither's both decode (without the free
decode after the pinned one it fails); a long spread frame expected with a template known in full,
equal or one byte off, decodes nothing by a shorter DQPSK hypothesis's decision and then once, as
itself, at -12 and 10 dB (keeping the full template fails it). Each decode counts for one frame
only, at its chirp, as its shape, with its bytes (`test::score`; `tests/rx/test_air_score.cpp`
checks it refuses a repeat, a misplaced or swapped frame, another modulation, and counts joins
apart).
`tests/rx/test_receiver_progress.cpp`: a short spread frame that both control shapes
refuse has no event while the stream lacks the long spread shape's span, and its `FrameFailed` by
that span's end plus decisionLag() (deciding before the last shape fails it); two frames, B's acceptance set at B's chirp start, before
the stream and again after B's chirp is detected: both decode; set just after it, B is refused.
A frame's event has come by its last symbol's end plus decisionLag(), for both shapes at two
offsets within a step (removing the step from the lag fails it). One spread frame sent three
times under its floor decodes at its second copy joined with the first, and at its third joined with
the first again (too weak to be proven, it stayed held); with a new acceptance from the second
copy's chirp, set before the stream, while the first copy is pending or at the second's chirp, it
decodes at the third only, joined with the second only.
Over random push sizes at -6 and 10 dB, no event comes for a chirp before a decidedThrough()
already reported, it never decreases, and it passes every frame once the stream goes on.
`tests/rx/test_ack_receiver.cpp`: an ACK at six places across its 1.5 s window decodes, timed
within 16 samples; 20 ACKs at random places at -11 dB (AWGN, a 37 Hz dial) all decode; a window
of noise decodes nothing, and one of digital silence gives no sync; a strong ACK the acceptance
refuses (another pair's) is found and not decoded; a clean ACK at the window's last start after
1.5 s of digital silence (no noise, no CFO) decodes, and zeros in its place give no sync, whole
and in 480-sample pushes; a window set 2 s back, wide and narrow, gives the same sync, start and
block as set before the stream (both fail on the receiver before #109's fixes); the event is the same for
pushes of 1, 480 and 4801 samples, and comes in the push that reaches the latest ACK's end plus
decisionLag(), not one sample before. wire to air and back: an ACK word sealed under the call's
ACK key (`wire::ackKey`), coded, modulated and heard at 0 dB decodes under that key to the same
word, and is refused under the bare pair key and under the next call's seq.
`tests/rx/test_ack_timing.cpp` (helpers shared with test_ack_receiver.cpp in `ack_air.hpp`): an
ACK whose sync is 20 dB under its data (10 dB, AWGN) at three places in the first half of its
window decodes at its own start, the same event in 480-sample pieces; ten ACKs at the window's
last start through ITU Moderate at 15 dB decode, timed within a search step; 40 ACKs over ITU Poor
at 15 dB all decode; under wire's check a mismatched call's ACK, its sync faded, is refused at its
own start in one decode, and 100 windows of noise accept nothing in at most 105 decodes; an ACK
whose faded sync leaves the timing to its word gives the same event in pushes of 1, 480 and 4096
samples and all at once, a quarter into its window (AWGN), at its last start through ITU
Moderate, and heard 256 samples past it (on the previous deadline, a sync in that reach decided
early in some push sizes and at the window's latest in others; with the deadline one search step
short, a Debug build stops on the assert); 200
windows of noise offer the check no more blocks searched whole than at one start, paired by noise,
within two standard errors (8.85 against 10.70 a window); at -14 dB AWGN 40 ACKs are each timed
within half a symbol, and at -12 dB 36 or more of them decode. Run once against the receiver timed
on its sync alone, the faded-sync, Poor, mismatched-call and floor tests fail (6 checks, 38 of 40,
the mismatched call's timing, 38 of 40); against the whole-word timing without the evidence level
the blocks test fails (12.54 against 10.54, standard error 0.59); with the starts stopped at the
window's last the delayed-channel test fails (3 of 10). `tests/rx/test_tone_word_law.cpp`: the
word's levels for 1 % and 0.1 % and the sync's for 0.1 % against drawn words, within their
binomial error.
`tests/rx/test_member_timing.cpp`: a frame read 40 samples early is found within a sample (mean
under 0.5, rms under 1) at the floors, 16-FSK -10 dB and DQPSK -2 dB, 8 seeds each; a span that
holds no block over the search gives none.
`tests/rx/test_receiver_drift.cpp`: through a card 200 ppm fast, one burst of three DQPSK members
leaves the ratio at 1 and three give it within 3 ppm, every member decoded; `newSession` forgets
it; four bursts on ITU Good at 15 dB through no drift leave it at exactly 1. An old peer's burst
through a card 200 ppm slow, under a window of four, with the new session started once its third
member is reported (its fourth place still to be read): the new peer's three bursts through a
card 200 ppm fast give the events and bytes a fresh receiver gives, and its ratio after each
burst within 1e-7 (fails when the old line reaches the new model). Four bursts through a card
200 ppm fast, pushed 10 ms at a time: each burst's events carry the ratio read after the burst
before it, though the last two bursts each move the model.
`tests/rx/test_burst_closure.cpp`: the receiver taught a card 200 ppm slow or fast by three
bursts; an erased rung-1 burst of one member (and, slow, rung 2 of three) placed so the last
sample its last place needs falls 4 samples past a decision step, its event then a whole step
later: one refused event marked `last`, decided by E + closureLag, nothing after (the slow card
failed by 9-10 samples before the chirp's stretch was in the lag).
`tests/rx/test_burst_shapes.cpp`: a one-member rung-1 (spread) and a DQPSK burst whose data never
reached the air each end in one refused event marked `last`, at the named shape: not before the
longest shape's frame has arrived, by the last place plus closureLag(), nothing after (rung 1's lag
is decisionLag() + 31 + 1182: the chirp's stretch, the rounding and the spread read's tail at the
widest spans, 24.6 ms). A DQPSK burst under a mark naming 16-FSK R1/2 decodes every member at DQPSK
when other_bursts lists it, and only its first frame without; a rung-1 burst under a mark naming
DQPSK decodes both members at rung 1 after the members read ahead at DQPSK's places are dropped,
nothing left held.
`tests/rx/test_burst_joins.cpp`: a data frame refused at -5.5 dB still joins its retry after nine
decoded control frames or nine decoded one-member data bursts between them, and not after ten
(the old count aged it on every chirp and failed the control frames' case); two-member DQPSK
bursts whose first member is refused at -5.5 dB and second decodes: A's copy joins its retry
after its own burst and eight more, and not after nine, whether the second member was read in
turn or, with a 6.9 s 16-FSK shape also held, ahead of the first's verdict (the proof cleared on
opening failed the read-ahead case); a DQPSK burst of four
sent twice at -5 dB, under an UpDown or a
DownUp chirp, alone or beside the other order's lone frame: every member the first burst lost
joins its first copy and decodes (the members failed under 3 copies per shape), and what stays
held is every copy the second burst refused and at most each joined member's first copy besides.
Not exactly those: a refused DQPSK R1/4 reception proves itself by no stated margin. Refusal caps
its M near 780 (the members refused there read 630-780), where the proof clears its need by at
most (1 - f) sqrt(M) - kMatchZ, 3.3 of its spreads on calibrated soft bits and 1.4-3.0 on DQPSK's
(phy.md); before the 1.2 clip one member passed by 0.1 of S, after it one missed by 5. The proof
is the combiner's test. A first burst 21 dB under the second (-13 dB) is refused and held, and
its copies stay held when the second's members decode alone: each bit's information
1 - h((1 + |t|) / 2) is at least t^2 / (2 ln 2), so M is at most 2 ln 2 N I for the soft bits
held (I the refused event's information), under the proof floor for every member there (checked
per member). With a new session between the two bursts (the acceptance unchanged), no member of
the second joins the first's.
`tests/rx/test_receiver_bursts.cpp`: three DQPSK members decode in turn with their indices,
the same for pushes of 777 samples; a lost middle member, and a lost first one, leave the others
decoding at their places; with the long 16-FSK control shape in the list, a burst of two whose
first member is lost has both events (the hole, then member 1) by member 1's end plus the
receiver's lags, and nothing more, while a real long control frame under the same expectation
decodes alone with nothing held (fails with the members waiting for the longest shape); a burst of two under a window of three reports its empty third place
failed, its carrier SNR more than 10 dB under the members'; a control frame under a burst
expectation stands alone; 16-FSK bursts at 10 dB give exactly their members over
two seeds, and a real chirp 10 dB under member 1 gives no event (both fail when a decoded member
does not mark its span). An expectation set a second after a burst's chirp was found (none of its
shapes tried) gives the events, bytes and pushes of the same expectation set before the stream:
lone to three places, three to one, a burst to none, another member shape (four fail when a
re-target keeps the burst's places from detection); set after the first shape was tried, it
leaves the chirp alone.
`tests/rx/test_receiver_ends.cpp`: a lone DBPSK frame, a DQPSK burst of three and one whose first
member is silenced, under a window of four at 10 dB: every event's `end` is its frame's within 2
samples (a member's own place, the empty fourth place, the lost first member as the shape it is
reported as); each chirp's final event, and no other, is marked `last` (the lone frame's, each
burst's fourth place, read ahead or not), whole and in 777-sample pushes, and with no burst
expectation each frame alone. A burst of one whose member is lost: one failed event, `last`, with
its chirp's start within 1.5 samples (link's end of the burst is counted from it).
`tests/rx/test_data_shape.cpp`: every robust rung's data shape is a code fec builds, in whole
symbols, at exactly the rung's rate, with the table's sizes and lengths.
`tests/rx/test_copy_identity.cpp`: real codewords of frames that share a payload, sealed by wire,
never come halfway to a copy; a decoded frame releases every reading of itself at mean |LLR| 2
and 4 and none of a frame sharing 60 % of its bits, by their ids, and a join takes the frame's own
copies and not that frame's (200 trials each); two weak related receptions agreeing on 715 of 1296
bits pass the join's test and not the release's (714 pass neither), and such a held reception
survives its neighbour's release while a strong copy goes; 16 informative bits where a related
frame agrees, at |t| 0.10, 0.05 or 0.01, are never released, and a copy at mean |LLR| 2 always
is (200 trials).
`tests/rx/test_copy_combiner.cpp`: independent random frames give z with mean 0 and variance 1
and never match; receptions at the two-copy threshold always match; a held reception goes at the
kMaxSends-th burst of its shape counted from its own and not before, bursts of another shape
leave it, and one held later ages from its own burst; none outlives 32,768 decodes; a join takes the matching held
receptions of its shape only, and forget drops them; receptions join only within their epoch,
whose capacity is its own (an epoch keeps the capacity it was given), and forgetEpochsBefore drops
the earlier epochs; a decoded codeword releases its held copies and no other; a provisional hold
joins at once, pushes no confirmed copy out, joins no more once forgotten, and confirmed pushes the
oldest out (confirm without the capacity rule fails it).

### What the LTS meter reads

The reference is the training pair at the reader's FFT opening. Thermal
noise, filter transients and changes in the channel can all contribute to
its difference. A distortion common to both symbols disappears. The data
cells need their own distortion measurement.

**Calibration.** Let a and b be the two vectors of occupied bins, K their
length and φ the rotation fitted between them. Define

    P = Σ (|a|² + |b|²)
    Q = Σ |a − b|²
    D = Σ |a − b exp(−iφ)|² / 2
    d = 2K / (2K − 1).

Use P/Q for the effective per-symbol signal to mismatch ratio before fitting
phase. Independent noise in the two symbols contributes twice one symbol's
noise to Q. Dividing P by 2Q would lower this diagnostic by 3.0103 dB.
The noise N_k per carrier is the fitted difference with its degree of
freedom restored, dD, read by noisePerCarrier. The band's signal
S = Σ |H_k|² is read from the pair's correlation Z = bᴴa, which needs no
rotation: E|Z|² = S² + 2 Σ N_k |H_k|² + Σ N_k², and each carrier's pair
power (|a_k|² + |b_k|²)/2 has mean |H_k|² + N_k, so

    S² = |Z|² − 2 Σ N_k (|a_k|² + |b_k|²)/2 + Σ N_k²,

and the meter is r = S / Σ N_k, −∞ dB where S² ≤ 0 (no signal shown). Until
2026-12-17 it read S as the pair mean's energy at the fitted rotation less
half the noise. A rotation fitted to the pair's own noise aligns that noise,
which read as signal (|Z|/2 at no signal): a floor at −9.3 dB wide and
−6.9 dB at 500 Hz, the S6 curves' LTS floor that refused OFDM to DQPSK
(docs/study/s6_curves/RESULTS.md). The tests recompute the meter from the
pair at the reported rotation and compare S² over (P/2)², where a
near-cancellation stays well conditioned. They fix the grid at the true dial by allowing zero
phantom shift, use the reported rotation, and stop the recording after the
training pair. This isolates the primary meter on a refused frame. The
ordinary frame tests exercise accepted blocks, retuning and retries.

For the thermal check repeat the known symbols with independent CN(0,1)
noise on the carriers. Before fitting, Q/2 has mean K and variance K.
At signal power s per bin, each real cross product has mean s and variance
s + 1/2. Check both moments within five standard errors and the recomputed
meter on each frame. Rungs 4–13, both geometries, −10 to 40 dB per bin
by 10, eight pairs per rung and level, seed 2001 per geometry.

**Noise alone.** For independent proper complex Gaussian vectors with
equal variance, the unweighted phase fit gives D/P = (1−x)/2 where
x = 2 |bᴴa| / P. The energy fraction u = ‖a‖²/P is Beta(K,K). Hence
4u(1−u) is Beta(K,½). Independently, the squared inner product of the two
unit directions is Beta(1,K−1). Multiplying the two gives x² distributed
as Beta(1,K−½). The p quantile of x is √[1−(1−p)^(1/(K−½))]. White noise
reads flat, N_k = dD/K, with |Z| = xP/2 and Σ power = P/2, so

    S²/P² = x²/4 − d(1−x)/(2K) + d²(1−x)²/(4K),   r = 2 (S/P) / (d(1−x)),

increasing in x. No reading where S² ≤ 0: x at or below the root of
(K + d²)u² − 2(K + d)u + K = 0 in u = 1 − x, a chance of 62.7 % wide.
A finite reading alone cannot establish that a frame exists. Check the
share with no reading and the cuts at a quarter, a half and three quarters
of the readings beyond it.

The analytic law assumes white noise and equal weights. Check those counts within five binomial standard
errors on that reference. Apply the same resolution separately to the
weighted reader on those samples and to real noise through the analytic FIR. Seed 2002,
1024 pairs per geometry and source. A separate two-region
case checks the fitted phase when a single interferer turning by π/2 has
more power than all other carriers combined.

**Measured ceiling on the keyed waveform.** One 2592-cell packet on each
rung, seed 2001 reused across conditions, UpDown, +7.3 Hz, 0 ppm. The
entire job sets the gain and filter transients. Compare each received pair
with a direct double-precision DFT. Run with zero thermal noise, then at
−10 to 40 dB PEP in 3 kHz by 10, with the linear transmitter and the
default simulated radio at 0 dB drive, each at its own output PEP.

These are clean means in dB across the ten rungs. TX uses the real waveform
at zero advance. RX uses the analytic waveform with 24 samples of advance
wide and 48 at 500 Hz. Each P/Q is a ratio of sums within one recording.
The last two columns are the fitted reader indications.

| Band | Peak control | TX P/Q | RX P/Q linear | RX P/Q radio | Meter linear | Meter radio |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Wide | off | 39.97 | 35.75 | 35.73 | 35.71 | 35.70 |
| Wide | 2.1 × 4 | 39.88 | 35.77 | 35.74 | 35.74 | 35.71 |
| 500 Hz | off | 29.93 | 35.90 | 35.90 | 35.80 | 35.80 |
| 500 Hz | 2.1 × 4 | 29.88 | 35.85 | 35.86 | 35.75 | 35.76 |

For 2.1 × 4 the individual-bin P/Q measurements below pool 590 or 210
observations across rungs. Bin numbers refer to the passband FFT.

| Band | Window | Worst dB (bin) | p10 / p50 / p90 dB |
| --- | --- | ---: | ---: |
| Wide | TX | 24.56 (61) | 32.84 / 40.43 / 51.96 |
| Wide | RX linear | 22.97 (3) | 31.52 / 40.96 / 45.73 |
| Wide | RX radio | 22.94 (3) | 31.50 / 40.86 / 45.95 |
| 500 Hz | TX | 23.89 (54) | 27.67 / 30.40 / 32.23 |
| 500 Hz | RX linear | 28.95 (54) | 33.08 / 36.90 / 39.53 |
| 500 Hz | RX radio | 28.97 (54) | 33.08 / 36.91 / 39.55 |

Windows Release at `0d60ef5235e8f96e9e84df28a718978e21c54337` with
CP 128/192 and 1773/1795 TX taps. Build the `test_rx` target in Release
and run `ctest --test-dir build -C Release -R "^rx_" -V`.
`tests/rx/test_ofdm_meter_noise.cpp` covers calibration and weak readings.
`tests/rx/test_ofdm_meter_air.cpp` covers the keyed waveform.
The output includes the per-bin summaries with peak control off too.
These sample ceilings depend on the neighbouring data and filtering.
They set no per-frame threshold, FER bound or on-air performance claim.

### A high training-pair noise reading

`tests/rx/test_ofdm_training_noise.cpp` replays a 500 Hz rung 4 DATA member
at −5.281818 dB in 3 kHz with seed 1308. The payload goes through the
transmitter's clip rule, band filter and limiter. Timing and the initial
7.3 Hz offset are supplied so this test isolates the reader after acquisition.

The training pair reads nearly twice the injected bin noise. A noiseless
copy of the same waveform gives the channel power reference from the pilots.
Using the training noise to weight the first estimate must leave its fitted
power within the frame's mean interpolation error power of that reference.
The first Wiener weights must explain more power than they leave unexplained.
Repeat with the injected noise to separate the fit from the choice of weights.
Hold the design prior fixed across these two measurements.

For the reader replay, call `phy::choosePrior` once on the received grid
with the training noise. Use that prior for every residual pass and the
final channel estimate. On this draw the residuals read under the training
pair, too close to be told apart from it, and the two are pooled. Check that every
pass lands between the added noise and the pair's reading. Recompute
the bit information on that grid and require the primary to deliver the
original bytes in one attempt, within the reference decode's five iterations.

The iteration bound belongs to a specific coded frame. For the reference replay,
wire format 1, pair (1, 2) and call 11 give DATA key `0xFA6F4AED`. Check CRC-32C
`0xB10FB09D` over the 5184 coded air bits before comparing iterations. A different
wire version changes the block CRC, coded symbols and clipping even with identical
payload and noise. A second test uses the current wire key on the same draw and
checks the estimates, residuals and byte-exact primary decode in one attempt.
