# session

The CONNECT exchange's timing in samples, and what `rx` listens for in each call state. Drafted by
rx's owner, taken over by session's. Nothing here is built yet.

All times are air times on the acting station's clock (docs/design/engine.md): when a sample is on
the air at its radio, never when a callback handled it.

## Airtimes (wideband)

A robust frame is the dual chirp (57,600 samples: two 0.5 s sweeps, each followed by a 0.1 s
gap), then its symbols of 1024 samples, then peak control's faded tail (1024 samples).

| Frame | Symbols | Samples | Seconds |
| --- | --- | --- | --- |
| 16-FSK connect, 320/1296 | 324 | 390,400 | 8.133 |
| DBPSK connect, 320/1296 | 163 | 225,536 | 4.699 |
| DBPSK fast connect, 320/648 | 82 | 142,592 | 2.971 |
| 16-FSK short control, 160/648 | 162 | 224,512 | 4.677 |
| DBPSK short control, 160/648 | 82 | 142,592 | 2.971 |
| DQPSK short control, 160/656 | 42 | 101,632 | 2.117 |

These are checked against `frame_probe make`: five rounds of the six frames, plus 4 s of lead and
tail and 29 s of gaps, make 160.84 s. One function should give a shape's length, so `session`
never recomputes it: `tx`'s, since `tx` makes the frame.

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
   the decode's compute `C`, after that. The simulator holds every event `decode_bound` = `C_max`
   (`Threading::Inline`), so a margin too tight for the slowest host fails in simulation first.
3. **B replies.** B submits its ConnectAck with `not_before = e_B + d_A + G`: the frame starts on
   the air no earlier than A hears again. `G` (480 samples) covers B's error on `e_B` and the clock
   offset. `audio::Playout` keys B's radio ahead of `not_before` when it can (PTT lead, VOX
   lead-in), and starts the frame later only when the decision itself comes late. B's deaf-after
   rides in the ConnectAck.
4. **A waits.** The ConnectAck's chirp starts by `D = max(hears_again, e_A + d_A) + 2G + L` on A's
   clock (B's `e_B` may be `G` late, so its `not_before` is up to `2G` past `e_A + d_A`), where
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
     The slowest supported station - 500 ms CAT, 200 ms card buffers each way - needs about 1.2 s.
   - `C_max` is the decode compute on the slowest supported host. It still has to be measured on
     a Pi 5. On an Apple M-series machine the receiver runs about 230 times faster than real time,
     so an 8 s frame decodes in about 35 ms.
   - The ConnectAck's own length is not in `D`: `decidedThrough()` waits for its decode.
   - Clock offsets add nothing that matters: 100 ppm over 20 s is 2 ms.

## Retries

A ConnectAck carries its Connect's seq: A accepts only the answer to its current call
(docs/design/wire.md), so a late ConnectAck to an earlier call opens no session.

- **A retry is the identical frame:** the same seq, the same fields, so the same codeword. A new
  call (after the last retry, or the operator's next attempt) takes a new seq. A
  receiver can then add the LLRs of failed copies. In v1, joint combining of 16-FSK copies moved
  the CONNECT floor from -11 to -16 dB. Anything that would change between attempts stays out of
  the Connect.
- **Back-off:** two stations that call at the same moment key together and hear nothing
  (half-duplex). Draw the retry's start among N slots of one exchange each: two colliders meet
  again with probability 1/N.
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
- **Decision (session):**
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

## A short call (design for measurement, not built)

Two 16-FSK frames take 16.3 s before any turnaround, so a robust connect misses the SPEC's 11 s by
construction, and a blind fast first try costs 16-36 s when it fails (`L` above). This section
derives a call whose first frame does only what the callee needs first: detect that a call for
it is on the air. It is a proposal: nothing changes until the measurement below decides it.

### Detection, not decoding

The callee's first question is a hypothesis test, "is my call here?", against a signal it knows
in advance, keyed to its own address. That needs far less energy than decoding the 320 bits of
today's Connect.
- **The test.** A known waveform with unknown phase, split into K segments combined
  noncoherently: under noise the statistic is chi-square with 2K degrees of freedom, under the
  signal noncentral with parameter 2E/N0 (E the signature's total energy). The threshold is the
  noise law's quantile at a false-alarm probability alpha per test; E/N0 follows from the
  detection probability. For alpha = 1e-6 and 99 % detection: 14.5 dB at K = 1, 15.5 at K = 4,
  16.6 at K = 12, 16.7 at K = 13 (checked independently by Codex and Mac to 0.1 dB). This law
  holds for one fixed template with known noise; a selected or fitted word does not follow it
  (the two tests, below).
- **Energy into time.** At full peak power the gate's SNR S (peak power over the noise in 3 kHz)
  gives S/N0 = S + 34.77 dB-Hz. At K = 13 one template needs 0.25 s at -12 dB, 0.62 s at -16 and
  0.78 s at -17 on AWGN.
- **Fading: diversity, not length.** A flat Rayleigh fade over the whole signature needs 31 dB
  mean E/N0 for 99 % detection at K = 1, which no length buys at the floor. With the signature's
  energy over b independent branches (K = 13): 25.6 dB at b = 2, 21.4 at b = 4.
  - **The band gives at most two, and only to some addresses.** The simulator's Good and Poor are
    each two rays tau apart (0.5 and 2 ms): at tone f the channel is a + b e^(-j 2 pi f tau), so
    the band never gives more than two branches. A codeword's share is the eigenvalues of its
    tones' 2 x 2 Gram matrix, sum over k of v_k v_k^H with v_k = (1, e^(-j 2 pi f_k tau)):
    13 +- |sum e^(-j 2 pi f_k tau)|, an effective count 2 / (1 + |c|^2) with c the mean phasor.
    Two equal branches when the phases spread over whole cycles, one when the tones cluster: a
    constant word (one tone throughout) gives 1.01 on Good, 13 spread tones 1.99 (Codex). The
    16 tones span 2.11 kHz, barely one cycle at Good's 0.5 ms, and a code meeting the Singleton
    bound takes every value on any 7 segments, so some addresses cluster whatever fixed hop
    offset is added (Mac). On Good the effective branches are a
    property of each address, between one and two: 0.76 s at -8 dB is the two-branch figure, so
    the 0.832 s signature has 0.4 dB to spare there, before filter and mismatch losses; Good is
    measured on the worst addresses, not the mean.
  - **Time gives the rest.** Over the 0.83 s signature the gain's correlation
    exp(-2 pi^2 sigma^2 t^2) falls to 0.03 on Poor (sigma = 0.5 Hz) and 0.43 on Moderate: their
    extra branches are time, not band. On Good (sigma = 0.05 Hz) a signature is one time branch.
  - **Retries are the time diversity for Good.** Its power correlation is 0.67 at 2 s, 0.20 at
    4 s and 0.08 at 5 s. A retry comes after the call and the answer envelope, at least about
    5 s later: two copies combined are close to independent, twice the branches (22.4 dB in all
    at K = 26, b = 4: 0.18 s each at -8 dB). Which copies may be combined is a question of their
    own (the exchange, below).

### The signature, from the physics

- **Constant envelope.** The transmitter is peak-limited: the call carries the full peak power
  only if its envelope is constant (SPEC; tx.md's controlled 16-FSK PAPR is 0.85 dB).
- **Coherent within the coherence time, noncoherent across it.** ITU Poor's Doppler (2 sigma =
  1 Hz) keeps a segment's correlation at 0.98 over 64 ms (exp(-2 pi^2 sigma^2 t^2)); longer
  coherent segments lose on Poor, shorter ones pay the noncoherent combining loss (1.1 dB from
  K = 4 to K = 12). Segment: 3072 samples, 64 ms.
- **Spread over the band.** Each segment is one tone, its frequency chosen by the address: the
  energy visits the band, which is where Good's up-to-two branches come from (Poor's extra ones
  are time, above).
  Tones 140.625 Hz apart from 468.75 Hz (whole cycles in a segment, so orthogonal), the 16-FSK
  plan, so tx and the filters already carry it. A residual CFO keeps them mutually orthogonal
  but costs the matched bank sinc^2(0.064 df): 0.34 dB at 2.4 Hz, 1.39 dB at 4.8, 6.9 dB at 10;
  the chirp's estimate, the phantom (tested at 0 and +-4.8 Hz), Doppler and clock drift together
  set the bins.
- **A short code with distance.** The call's content, the callee's 24-bit hash and the caller's
  deaf-after (4 bits, below), is seven 4-bit symbols in a (13, 7) Reed-Solomon code over GF(16):
  13 segments, and two calls to different stations share at most 6 tones (minimum distance 7,
  the most a length-13 code of 7 symbols can have).
- **Two tests, not one.** Noise and a call to another station are different alternatives. The
  call is accepted only if both pass.
  - Against another station: a bounded soft-decision decode of the address (not the 16^7
    words exhaustively; it rejects an inconclusive result, and its worst-case time is measured on
    the slowest supported station) must return this station's hash.
  - Against noise: the winning word's own fixed-template statistic clears a threshold set for
    every template it could have been, so the law above holds by a union bound: 16 deaf-after
    values and 3 CFO bins, 48 templates at 2e-8 each for 1e-6 per candidate, 17.3 dB, 0.28 s at
    -12 dB. A threshold on the winning soft score instead has no chi-square law: it would be
    frozen first and its law measured. A score summed over
    its own tones alone does not do it: the per-segment log-odds grow with amplitude, and a
    frequency-selective fade can leave the 6 shared segments strong and the 7 others faded, so a
    loud call to a neighbour would score positive and grow with power (Codex: on two equal static
    rays and 13 segments, 5.2 against 2.0 in relative energy). A faded segment is weak evidence,
    not evidence against. Distance 7 corrects 2 errors plus erasures below 7, and a fade can
    exceed that: a loud call to a neighbour is a population of its own, measured, never assumed
    away.
- **Length.** 13 x 64 ms = 0.832 s. At the union-bound threshold (17.3 dB) it reaches about
  -16.7 dB at 99 % on AWGN, 5 dB below the -12 dB floor. Good -8 dB at 99 % in one shot holds
  only for addresses with two branches, by 0.4 dB; a clustered address leans on the retry. The
  decode's own error rate at these energies, and the false-acceptance rate of calls at distance 7
  under fading, are measured (below), not assumed.

This is orthogonal tone signalling, derived, not defaulted: a coherent spread waveform would gain
up to 2 dB on AWGN (K = 1 against K = 12) but needs phase tracking that Poor's Doppler defeats over
the signature, and loses the constant envelope's peak power unless its own envelope is constant.
The bottom-rung study (coherent phase spreading against 16-FSK, Mac's) will price that trade; a
winner there would be re-derived here.

### Does the call need the chirp?

The dual chirp gives three things: detection of an arrival (100 of 100 at -14 dB AWGN, sync.md),
its timing to a fraction of a sample, and its CFO over +-100 Hz to 0.04 Hz rms at -8 dB.
- **Anchored (proposal A).** Chirp (1.2 s) then the signature: the signature is tested once per
  chirp candidate, at the chirp's time and CFO (plus one CFO bin each side for the phantom). The
  candidates are the chirp detector's noise pairs (sync.md budgets one per hour per geometry and
  saw none in 30 minutes, which bounds nothing below 6 per hour) and every other station's chirp
  heard: a busy frequency gives perhaps one every 10 s, 360 per hour. At 1e-6 per candidate:
  about 4e-4 false answers per hour from that population, by the union bound under its noise
  law. A real call to another station is a different population (the near miss, above). Showing
  1e-3 per hour by counting would take about 3000 hours of silence. Call:
  57,600 + 39,936 + 1,024 (faded tail) = 98,560 samples, 2.053 s.
- **Without the chirp: impossible at this size.** A blind search over +-100 Hz holds CFO
  hypotheses a whole tone spacing (140.625 Hz) apart. A length-n code of k symbols with distance
  n - k + 1 (the Singleton bound, met here) maps any k of its segments one to one onto all
  16^k symbol tuples. So a codeword whose symbols on k segments are all below 15 has a neighbour
  whose symbols there are exactly one tone higher: shifted by one spacing the two agree on k
  segments, so the shifted distance is at most n - k, 6 for the call (Codex). The call keeps its
  chirp, which fixes the CFO to a fraction of a tone before any test.
- The later frames keep their chirp: every robust control frame starts with one, and it gives
  their own timing and CFO.

### The exchange

1. **Call** (caller): the chirp, then the (13, 7) code of the callee's hash and the caller's
   deaf-after (4 bits: 0 to 2550 ms rounded up to 170 ms steps; the answer's `not_before` needs
   it, as it needs the Connect's today). Both sides use the rounded value in their deadlines
   until frame 3 gives the precise one; a deaf-after the decode is unsure of is no answer (a
   class too low would key into a deaf receiver). Nothing else: the bandwidth is the chirp's
   geometry (dual-listen already tells them apart), and the caller is unknown until 3.
   - **Retries and combining.** A retry is the same symbols at a jittered spacing, and two
     callers to one station with one timing class send identical calls: the call carries no
     caller. Combining copies is therefore a rule to specify and measure (which copies, when a
     series resets), not a given; the callee answers each accepted call afresh.
2. **Answer** (callee), at `not_before` from the call's end and the caller's deaf-after: its own
   chirp, then a (14, 8) Reed-Solomon code of its hash, its deaf-after (4 bits) and the rung it
   names for frame 3, picked from its measurement of the call (below). The caller tests chirps in
   the answer envelope (`L`, 1.5 s) only, knowing the hash it expects; every rx candidate that
   started by the deadline is decided before the caller gives up. 2.117 s: 57,600 + 43,008 +
   1,024 samples.
   - **The answer's tones are not the call's.** A different code is no role marker: punctured to
     13 segments, the (14, 8) code and the (13, 7) call code share a subspace of dimension at
     least 8 + 7 - 13 = 2, so at least 256 answers would read as exact calls to some address
     (Codex). The answer's 16 tones sit 62.5 Hz above the call's (531.25 to 2640.625 Hz): 4 whole
     cycles in a 64 ms segment, so on ideal aligned segments each is orthogonal to every call
     tone. Real segments leak: a 4.8 Hz error toward the call bank leaves -23 dB in it, and a
     +25 dB answer then sits 25 dB over the noise in the wrong bank; Poor's Doppler alone puts
     -42 dB there, and filters, peak control, the PA and the delayed ray more. So both banks are
     fitted at every candidate, the role is the bank that wins, an ambiguous candidate is
     rejected, and a failed answer decode never falls back to a call. The last answer symbol is
     verified when it wins.
   - **The chirp is a choice here, not a necessity.** The caller knows the hash, so it tests the
     2^8 answers of one address, not the whole address book: the impossibility above does not
     cover that conditional codebook. A chirpless answer would need a shift-safe conditional
     code, shown, and saves 1.2 s; it is not in this proposal.
3. **Caller's frame** at that rung: a short control frame of a kind of its own (wire.md: 9 header
   bytes with seq and both hashes, 7 bytes of fields): its deaf-after, waveform mask, forced rung
   and codewords, and the rung it names for frame 4 from its measurement of the answer. The
   header carries its hash, and the CRC keeps the usual pair key: the receiver reads the claimed
   sender first, as `firstContactAccepts` already does for the long Connect.
4. **ConnectAck** at the rung the caller named: a short kind of its own with today's five
   fields (rung, codewords, selection SNR, channel verdict, deaf-after) and no callsign.
   - Short control exists today on the 16-FSK and DBPSK shapes only (`StationCore`); a DQPSK
     short shape is added and tested end to end, and the control rung stays apart from the
     negotiated data rung. The known-bit decode is re-derived for the new kinds (88 bits are
     free, never the CRC).
   - Until frame 4 a call is provisional: frames 3 and 4 bind by peer and a fresh seq, as
     call_control does today, and a stale answer can waste time, never bind a caller. Crossed
     calls, a duplicate frame 3, a lost frame 4 and a restart are tested on both roles.

Each receiver picks the rung for its own direction (2 for 3, 3 for 4), as it does in session:
no assumption that the two directions are alike.

- **Air time.** Frames 3 and 4 at DQPSK short control: 2.053 + 2.117 + 2 x 2.117 = 8.41 s, plus
  three turnarounds; at DBPSK 10.11 s; at 16-FSK (the floor) 13.53 s. Today: 16.27 s plus one.
- **Identification.** The callsigns no longer ride the first frames. `Ident` stays a long frame
  (the callsign is 10 bytes beside the 9-byte header; 8.13 s at 16-FSK): the caller sends it in
  its first data turn and the callee in its first reply, each in a turn of its own, and a station
  whose call series ends unanswered keys one after it, so every transmission series identifies
  its station. A session delivers nothing irreversible before the peer's `Ident` verifies its
  hash.

### The rung pick and its margin

The callee picks, for frame 3, the rung r minimising the expected time to a decoded frame 3 (a
first form: the measured objective is the time to an accepted connection, frame 4 and retries
included, with failures and timeouts reported beside the median):
`T_r + (1 - p_r(x)) L_r`, with `T_r` the frame's air time, `L_r` what a failure costs (its
timeout and the retry at the robust rung), and `p_r(x)` the probability that the channel at frame
3 clears rung r's threshold `theta_r` given the call's reading x. With the reading's error
`sigma_m` (the estimator's calibration over a 0.83 s signature) and the channel's change over the
3-5 s to frame 3 (`sigma_c`, per channel class from the simulator's Doppler, the worst class when
the call gives no verdict): `p_r(x) = Phi((x - theta_r) / sqrt(sigma_m^2 + sigma_c^2))`, which
holds for a hard success step and independent Gaussian errors in the same units; each rung's
measured success curve, integrated over the channel's state given the reading, replaces it. The
margin `x - theta_r` at which r takes over from the rung below is then derived, not chosen:
`L_r` against the time saved, as in the DBPSK-first break-even above. `theta_r`, `sigma_m` and
`sigma_c` are measured before the A/B on seeds of their own and frozen.

### Collisions, monitor, 500 Hz, keying

- **Hash collisions.** A given station shares its 24-bit hash with one of 999 others with
  probability 6e-5; some pair among 1000 stations does with about 3 %, as today's addressing
  already does: both answer, the answers collide, the call fails and retries the same way. The
  `Ident` check before anything irreversible (above) catches a collision that gets through.
- **Monitor and callbook.** A monitor sees "call to hash H", the answer, then frames 3 and 4
  (decoded, they give the caller's hash and the session) and the callsigns at the `Ident`s. Its
  address decoder is unconstrained (any hash), so its false-label rate is a budget of its own. A
  callbook of hashes heard with callsigns (from any decoded `Ident` or callsign-bearing frame)
  names a hash before its `Ident` comes.
- **500 Hz.** The narrow chirp (2.2 s) and the signature on 16 tones over 1265.625-1734.375 Hz
  (31.25 Hz apart: two cycles in 64 ms, orthogonal). The energy budget is the same (S/N0 does
  not depend on the band), but 500 Hz fades flat on Good: about one branch, so one shot cannot
  reach 99 % at the floor, and the retries' time diversity carries it, as for every narrow
  robust frame. Call: 2.2 + 0.83 s. The wide answer's 62.5 Hz offset is two narrow spacings and
  would put 14 answer tones on call tones: the narrow answer interleaves at 15.625 Hz (one cycle
  in 64 ms), which leaves 7.8 Hz to the band edges, so its CFO, IF-filter and leakage test is
  separate.
- **VOX and PTT.** The exchange keys four times instead of two, so three gaps instead of one.
  Each gap is the sender's deaf-after plus the answerer's lateness, key-up included
  (`answerLateness` already counts it). With the sweep's stations (PTT 50 + 15 ms, VOX 30 ms
  attack, 500 ms hang, 20 ms recovery) and DQPSK frames: a 500 ms VOX hang gives a 520 ms
  deaf-after, rounded up to 680 ms in the first two gaps, so 8.41 + 2 x 0.69 + 0.53 = 10.3 s
  before startup and final processing; 0.30 s gaps give 9.3 s and 1.2 s gaps (the slowest
  supported station) 12.0 s. Each is a timeline, measured against the SPEC's 11 s, not assumed.

### Measurement, before anything is built into the call path

1. **Detection alone** (frame-level, `sim::Air`): the signature's detection and false-alarm rates
   against the predictions above. AWGN -18 to -10 dB, Good and Poor -12 to -6 dB, +-100 Hz,
   +-200 ppm, Good on the addresses whose Gram matrix gives the fewest branches as well as on
   random ones. False answers on hours of noise, on other stations' chirps and answers, and on
   loud calls to addresses at distance 7 under fading (the near-miss case, measured separately
   from noise), with the address decode's error and the deaf-after's. Role confusion: the
   strongest legal answers with a 13-tone prefix equal to a call, at every CFO bin, +-200 ppm,
   both IF edges, clipped and faded, with both banks' scores logged; weak real calls under strong
   answers, for excessive vetoes; the noise-free projections at TX input, after peak control,
   after the PA and at RX input, to find where leakage enters.
   **Measured (step 1 in part; `docs/study/short_call/RESULTS.md` on the study branch
   `v2-study-short-call-detect`, seeds 56001-56400, 400 trials a point):** no acceptance rule is
   admissible yet, so the neighbour test is open. Calls to a neighbour at distance 7 were
   accepted by `top7` across every fading channel (a notch on the unique tones leaves the six
   shared ones topping), and by `decode` once and `veto` three times, all at -12 dB on Moderate or
   Poor (a weak true sender scores under noise's veto level while the callee's template barely
   clears Z, or a fade makes the callee's own word the decoder's winner). Noise alone: no rule
   accepted, and no excess over the template maximum's union bound was detected. No unsafe
   deaf-after class.
   The template alone reaches 99 % at about -16.1 dB on AWGN and -6.7 dB on Good (predicted -16.7
   and -8); with the address and class, -14.75 to -15 and -4.7 to -6 dB. A rule that weighs the
   callee's template against the strongest rival's evidence, not the rival against noise, needs a
   new plan and new seeds before steps 2 and 3.
2. **The rung pick's inputs**: `theta_r`, `sigma_m` and `sigma_c` per class, on seeds of their
   own, frozen.
   The call inherits the chirp's own misses: on Good, 1.5-2 % of 16-FSK frames' chirps are never
   found even at -5 to -4 dB (`robust_fer`, sync's to investigate), a floor on the call's miss
   rate that no signature length moves.
3. **Connect A/B** (`connect_sweep`, today's handshake against proposal A, matched seeds): the
   SPEC matrix, the floors (AWGN -12, Good -8), PTT and VOX. Rules declared before the run, with
   the number of trials, the margins and their uncertainty: connect rate no worse at the floors
   and every cell, median connect time, the share under 11 s, failures and timeouts, false
   answers per hour of noise. Only after steps 1 and 2 and the exchange's rules are executable.
   The decision goes to the owner.
4. **What the call does not move.** At both gates the tone ACK, not the data frame, is the weaker
   link (`ack_probe`, 400 trials: lost 5 % at -12 dB AWGN, 38 % at -13, 85 % at -14, 14.8 % at
   Good -8; the 16-FSK data frame alone 0.5 % at -12 and 9 % at Good -8). A faster connect does
   not lower the session floor; that is the ACK's work.

## What rx listens for

`rx::RobustReceiver` tries every shape it is given on every chirp it finds, so each extra shape
costs one demodulation and one decode per chirp. The shapes and the `InfoCheck` change with the
state:

| State | Shapes | InfoCheck |
| --- | --- | --- |
| Idle, taking calls | Connect: 16-FSK and DBPSK 320/1296 | `wire::firstContactAccepts` (context: my hash) |
| Connected | the peer's control frames, 320/1296 and 160/648 (Disconnect) | `pairKey(peer, me)` |
| Idle, not taking calls | none (rx only listens) | — |
| Calling B | ConnectAck and Connect (a collision) from B, both modulations, 320/1296 | `pairKey(B, me)` |
| Answered A (ConnectAck sent) | A's Connect again (its retry: answer again), then A's first session frame | `pairKey(A, me)` |
| Monitor | every shape | `keyOfBlock(block) == pairKey(from, to)` for the `from` and `to` it carries |

The DBPSK fast connect (320/648) is in no list: nothing sends it without a PING's reading.

## The state machine

`session::CallControl` is a pure step machine: no audio, no threads, no clock of its own. The
engine's control step feeds it and carries out what it asks.

- **In:** `call(peer)`, `hangUp()`, `takeCalls(bool)` from the operator; `heard(Heard)`, each
  decoded control frame parsed, with its modulation and chirp start; `sent(Sent)`, each
  `audio::KeyDownReport` as its frame end and hears-again (session may not depend on audio); and
  `advance(decided_through)`, `rx`'s `decidedThrough()`, the only clock it reads.
- **Settings:** the station's callsign, the back-off seed, the attempts per call (6), its own
  deaf-after (Playout's bound, announced in its frames) and the reply slack
  (`kMaxAnswerLateness`, from the engine).
- **Out:** `tx::TxJob`s to submit, each a `tx::controlTxFrame` with its `not_before`;
  `acceptance()`, what `rx` should accept (none, first contact, or the peer's pair key);
  `CallEvent`s for the operator. The engine gives `rx` all four control shapes (16-FSK and DBPSK,
  320/1296 and 160/648) and lets the acceptance decide, so a short Disconnect is heard in every
  state.
- **Deterministic:** the back-off slot comes from a `SplitMix64` seeded by the station, so a
  simulated run replays exactly.

| State | On | Then |
| --- | --- | --- |
| Idle | `call(B)` | send Connect (a new seq), Calling |
| Idle, taking calls | Connect to me from A | send ConnectAck (A's seq) at `e + d_A + G`, Answered |
| Calling B | ConnectAck from B, my seq | Connected; a retry waiting for its slot is cancelled |
| Calling B | `decidedThrough() > D`, no ACK | a retry timer in a back-off slot, or CallFailed after the last |
| Calling B | the retry timer is due | the identical Connect, at the slot's start |
| Calling B | Connect from B (both called) | the lower hash answers it (Answered), the higher keeps Calling (see Crossed calls) |
| Answered or Connected, A | A's Connect again, same seq, a later chirp | the identical ConnectAck after it (A missed it), unless one waits to be sent |
| Answered or Connected, A | A's Connect, a new seq, after its last frame | a new call: answer it |
| Answered A | its ConnectAck has left the air | Connected |
| any but Idle | Disconnect from the peer, the call's seq | Disconnected, Idle |
| any | `hangUp()` | Disconnect (when Connected) once the peer hears again, Idle (M3: acknowledged) |

Every call and every answer is a new exchange: the jobs it queues carry its generation, and a
report of an ended exchange's job changes nothing (it only keeps the reports in order). The
caller's deadline is `D = max(hears_again, frame_end + d_A) + 2G + slack`, with `d_A` the
deaf-after it announced, since the peer waits for that one. One reception delivered twice is
answered once, and a Connect older than the exchange's latest frame from the peer reopens nothing.

Crossed calls: on hearing the lower's Connect, the higher drops any Connect of its own still
queued (an untaken one gives its attempt back) and cancels a pending retry. Then:
- **The lower could have heard ours** - its Connect started no later than `G + L` after our latest
  Connect ended (an answer would have come by then), or a Connect of ours is on the air now (taken,
  not yet reported: it began after the lower's): the lower is answering. Wait for that answer with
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
exchange's generation (a renewed call has a new one), the first data rung (`kFirstDataRung`, 16-FSK
R1/4, until a connect-time pick: the ConnectAck's rung word is `kNoRung`), both announced
deaf-afters, `peerFreeAt()` and the air start of the peer frame it rests on (the engine attaches
the CFO rx measured on that frame, `evidence.cfo_hz`): the accepted ConnectAck at the caller, at
the answerer the Connect its first committed answer replied to (a later retry does not move it). A
setup not yet taken ends with its exchange. `setupGeneration()` is the published setup's generation
while its exchange stands: a renewed call while Answered ends the exchange with no Disconnected
event, so the engine compares the generation after every step and drops what it installed for an
older one (Codex on #143). A take is the irrevocable hand-off to the transmitter: exactly one
report follows it, in order; nothing revokes a taken job.

## Open

- A hang-up while the answer is on the air (Codex on #143): the Disconnect waits only for the peer's
  last Connect to end, so it may key while the caller, now connected, keys its first burst, and
  neither hears the other. The caller ends on link lost; a protected slot or an acknowledged
  Disconnect (with link) would end it sooner. To settle with the M3 engine test that queues data
  before the ConnectAck and hangs up after the answer is taken.

- Connect time against SPEC: the SPEC's wideband target is 11.0 s (v1's figure, from a
  DBPSK-first handshake). Two 16-FSK frames take 16.3 s before any turnaround, so the 16-FSK-first
  decision above misses it by construction, and 16-FSK first stays. The DBPSK-first path on a
  reading of the target is not built (`call` always starts 16-FSK). The measured A/B above is the
  evidence on both sides: 233 of 440 calls 6.9 s faster, against a tail of 2-3x the 16-FSK time
  near the gate. The owner decides whether the target
  applies only where that path would be taken, or changes. Any gate would first be judged on new
  seeds with unequal directions and stale readings.
- `C_max` measured on a Pi 5 (until then the simulator's `decode_bound` is a placeholder).
- The VOX attack bound in `K_max`.
- 500 Hz: the narrow chirp is 2.2 s, and the narrow robust modulation is not built yet.
