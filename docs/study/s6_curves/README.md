# S6: the crossing's shifts and the OFDM carrier curves

Registered before any run (README, Seeds; rate.md, The crossing and the connect pick). These are
tuning values for a decided feature, not a decision about it: the shifts that carry a frame's
carrier SNR across the robust/OFDM boundary, and each OFDM rung's carrier curve, fitted as the
robust ones were (rate.md, The curves; Carrying a reading over).

## The runs

Built from v2-s6-crossing (this branch, its commit recorded with the results), Release, on the
Mac, `--jobs 3`. Every frame as the station sends and reads it: OFDM through `--tx-clip station`
(each rung's held clip and limit, `tx::ofdmAirSettings`) and `--noise residual` with the chosen
prior (rx's noise: the pilots' residuals where they cover, the LTS's otherwise); robust frames as
robust_fer renders them, `--tx-label station`. The SNR is the channel SNR (PEP over the noise in
3 kHz) in both tools, 7.3 Hz dial, 90 frames a point (frame f of a point is seed + f).

| Set | Tool, rungs | Channels | Channel SNR dB | Seeds |
| --- | --- | --- | --- | --- |
| Fit | ofdm_fer 4-13 | awgn, good, moderate, poor | -10 to 30 by 2 | 78001-78090 |
| Fit | robust_fer 2 (spread) | the same | -10 to 30 by 2 | 78001-78090 |
| Fit | robust_fer 3 (DQPSK) | the same | -10 to 14 by 2 | 78001-78090 |
| Held out | ofdm_fer 4; robust_fer 2, 3 | the same | as the fit | 78101-78190 |
| Held out (added before it ran, Codex on #328) | ofdm_fer 5-13 | the same | -10 to 30 by 2 | 78101-78190 |

Rung 2 stands for the spread modem (the robust shifts keyed by modem pool both spread rungs; per
rung they predicted held-out frames no better, rate.md). Its grid reaches 30 dB because the connect
pick reads a spread Connect against every OFDM rung.

**The first run, stopped (2026-12-17):** ofdm_fer then wrote no reading (its outcome lines' bit
information and carrier SNR empty, as its own test pinned), so its OFDM frames could not be paired or
fitted; it was stopped after AWGN and Good. The OFDM sets run again on the commit that records rx's
reading (the first read's bit information and the LTS meter, `phy::ltsCarrierSnrDb`), same seeds and
settings. robust_fer did not change: its AWGN and Good fit frames and its AWGN held-out frames are
kept, the rest run on the new commit.

**Cost:** measured on the Mac, 0.085 s an OFDM frame (rung 4) and 0.2 s a DQPSK frame: about
6-7 core-hours with the held-out 5-13, about 3-4 hours at `--jobs 2` beside the Mac's gates.

## What is fitted, and the checks before use

- `rate_curves.py fit` on the fit set: each OFDM rung's carrier curve (x50, width), the four
  channels pooled under the uniform prior, each channel's beside it.
- `rate_curves.py shift` on the fit set's paired frames: shift(DQPSK, OFDM r), shift(spread,
  OFDM r) for every r, and shift(OFDM r, DQPSK), shift(OFDM r, spread) for every r (a drop can
  leave any OFDM rung), each weighted where its target decides, the four channels' mean; a mean
  with a channel missing is refused and each pair's coverage printed. OFDM rungs are keyed one modem each: a rung's held clip
  and limit set where its LTS reads against the PEP.
- `rate_curves.py predict --by carrier` on the held-out set, across the boundary both ways (DQPSK
  to 4, spread to 4, every OFDM rung to DQPSK and to spread, spread to every OFDM rung for the
  connect pick): each channel's and SNR's predicted odds against the
  decoded share within its 95 % Wilson interval. Every pair that reads over or under is reported
  with the values, not hidden; one that reads over or under at more than a third of its points is
  not used until the reading is understood.

Results: `docs/study/s6_curves/RESULTS.md` (tables and the commit; raw files stay off GitHub), then
the values in `decode_odds.hpp`.
