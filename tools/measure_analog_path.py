#!/usr/bin/env python3
"""Measure the ANALOG path between two stations (sender DAC -> channel -> receiver ADC).

WHY THIS EXISTS. On 2026-07-26 a 5.3 dB discrepancy was attributed to "real hardware
loss" purely by subtraction: the OFDM broadband SNR estimator reads 20.1 dB through the
simulated ITU-Good channel at dial 20, but only ~14.7 dB on the rig at the same dial. That
attribution was WRONG, and it was wrong because nobody had ever measured the analog path
directly -- it was inferred. This tool measures it, so the question is settled by data.

METHOD. A 16-tone multitone at irregular bin spacing across ~300-2900 Hz:
  - per-tone amplitude          -> frequency response / BAND TILT
  - energy in the empty bins    -> NOISE + DISTORTION (IMD) floor
  - tone/(non-tone) power ratio -> the analog path's SNDR CEILING
Irregular spacing is essential: with arithmetic spacing, intermodulation products land on
top of other tones and hide. Here they fall into bins we can read.

The measured SNDR is the COMBINATION of the channel simulator's synthesised noise and the
analog path's own noise, so run the simulator at its highest S:N (e.g. WGN S:N=40) and this
script de-embeds it: 1/SNDR_analog = 1/SNDR_measured - 1/SNR_simulator.

Run the simulator in a NON-FADING mode (WGN). Fading modulates the tones and makes tilt
indistinguishable from fades.

USAGE
  # 1) generate the probe and copy it to the sending station
  ./tools/measure_analog_path.py generate --peak 0.38 --out /tmp/probe_multitone.f32
  #    (peak 0.38 put the IONOS at ~650-790 mV p-p GREEN; scale from your own sine
  #     calibration so the probe does NOT clip -- clipping would confound tilt/distortion)
  # 2) loop it on the sender, e.g. on a Pi:
  #    while true; do aplay -D plughw:2,0 -f FLOAT_LE -r 48000 -c 1 probe_multitone.f32; done
  # 3) capture on the receiver:
  #    sox -q -d -t f32 -r 48000 -c 1 rx_capture.f32 trim 0 12
  # 4) analyse
  ./tools/measure_analog_path.py analyze --rx /tmp/rx_capture.f32 --sim-snr-db 40

LEVEL-DEPENDENCE PROBE (2026-12-11): `generate --steps` / `analyze --track`.
  Is the WHOLE chain a fixed noise floor? The channel simulator is (its firmware sets the noise gain
  from the S:N dial alone, HFSim_BFD_2_06.ino AdjustS_N), but a receiving computer's capture path may
  not be: OS audio "enhancements", vendor effects, AGC or noise suppression make the noise follow the
  signal (or vanish in silence), and so does any S:N machine. The steps probe is the multitone above
  (same tone plan) under a stepped envelope: 0 dB, -10 dB, silence, 0 dB, 5 x (0.2 s on / 0.2 s off),
  a 1 s constant-envelope chirp at the peak followed by a quiet multitone 8 dB under it (our chirp ->
  training transition), silence, 0 dB. `analyze --track` finds the probe in the capture, fits the
  capture as a filtered, gain-tracked copy of it (tools/rig_snr_truth.py's fit: complex FIR + one
  complex gain per --win-ms window, the TX->RX clock offset removed) and reports, per window, the
  residual noise (in band: the modem's 50-2950 Hz reference FIR) against the signal level of the same
  window; per segment the mean noise relative to the silences; for every level step the noise's
  exponential settling (attack / decay time constant, size of the change). A clean chain reads flat:
  the same noise in silence, under 0 dB and under -10 dB, no settling after any step.
  --ref takes any other reference instead of the steps probe (e.g. the Windows capture-chain probe's
  probe.f32, tools/wasapi_capture_probe on branch win/wasapi-capture-probe), to re-analyse its capture.
  `selftest-track` proves the analysis on synthetic captures: a one-pole RMS-follower noise source
  (attack 60 ms, decay 300 ms) must read back its noise trajectory and time constants, a fixed floor
  must read flat.

  `analyze --tone HZ` reads one captured sine (the simulator's internal test tone, or a probe's 0 dB
  step, chosen with --skip-s / --use-s): its in-band S/N and the channel SNR a burst of that peak reads.

  ./tools/measure_analog_path.py generate --steps --peak 0.5 --out /tmp/probe_steps.f32
  ./tools/measure_analog_path.py analyze --track --rx capture.f32 [--ref /tmp/probe_steps.f32]

RESULT ON THE IONOS BENCH, 2026-07-26 (Pi5 Fe-Pi/sgtl5000 -> IONOS WGN@40 -> Mac):
  band tilt 486-2859 Hz : 0.7 dB peak-to-peak   (NOT the 14.8 dB an older note claimed)
  measured SNDR         : 30.2 dB
  analog SNDR ceiling   : 30.7 dB  (after de-embedding the simulator's 40 dB)
  cost at dial 20       : 0.36 dB  <- the analog path is CLEAN; it cannot explain 5.3 dB
Capture RMS was 0.0924 vs 0.082 during real transfers, so this was measured at the
operational level rather than an artificial one.
"""
import argparse
import math
import os
import sys

import numpy as np

# The track analysis reuses the session truth tool's alignment and fit (same directory; python3 -I does
# not put the script's directory on the path).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

SR = 48000
NFFT = 8192
BIN = SR / NFFT
LO_HZ, HI_HZ = 300.0, 2900.0
N_TONES = 16
SEED = 12345  # fixed so `generate` is reproducible and `analyze` can re-derive the bins


def tone_bins():
    """The probe's tone bins. Deterministic: analyze() re-derives them without a side file."""
    rng = np.random.default_rng(SEED)
    lo, hi = int(LO_HZ / BIN), int(HI_HZ / BIN)
    bins = []
    while len(bins) < N_TONES:
        b = int(rng.integers(lo, hi))
        if all(abs(b - x) >= 20 for x in bins):
            bins.append(b)
    return sorted(bins), rng


def generate(path, peak, seconds):
    bins, rng = tone_bins()
    n = int(SR * seconds)
    t = np.arange(n) / SR
    x = np.zeros(n)
    for b, p in zip(bins, rng.uniform(0, 2 * np.pi, len(bins))):
        x += np.cos(2 * np.pi * (b * BIN) * t + p)
    x /= np.max(np.abs(x))
    x = (x * peak).astype(np.float32)
    x.tofile(path)
    rms = float(np.sqrt(np.mean(x.astype(np.float64) ** 2)))
    print(f"wrote {path}: {seconds:.0f}s, {len(bins)} tones, peak {peak:.3f}, "
          f"RMS {rms:.4f}, crest {20 * math.log10(peak / rms):.2f} dB")
    print("tone freqs (Hz): " + " ".join(f"{b * BIN:.0f}" for b in bins))
    print("NOTE: scale --peak from your own single-tone level calibration so the probe")
    print("      stays inside the simulator's linear range (no clipping).")


# --------------------------------------------------------------------------- level-dependence probe

RAMP_S = 0.005
QUIET_UNDER_CHIRP_DB = 8.0   # our MC-DPSK training rides ~8 dB under its chirp (snr_scale.hpp levels)


def steps_schedule():
    """(name, seconds, kind, level_db): kind 'mt' multitone at level_db re its 0 dB (peak-normalised),
    'ce' constant-envelope chirp at the peak, 'q' multitone 8 dB under the chirp's power, 'sil'."""
    seg = [("lead", 1.0, "sil", None), ("A 0dB", 3.0, "mt", 0.0), ("B -10dB", 3.0, "mt", -10.0),
           ("C silence", 2.0, "sil", None), ("D 0dB", 3.0, "mt", 0.0)]
    for i in range(5):
        seg += [(f"E{i} on", 0.2, "mt", 0.0), (f"E{i} off", 0.2, "sil", None)]
    seg += [("F chirp", 1.0, "ce", None), ("G quiet", 2.0, "q", None), ("H silence", 2.0, "sil", None),
            ("I 0dB", 3.0, "mt", 0.0), ("tail", 1.0, "sil", None)]
    return seg


def steps_signal(peak):
    """The steps probe (deterministic: the multitone's tone plan and phases are tone_bins()')."""
    bins, rng = tone_bins()
    phases = rng.uniform(0, 2 * np.pi, len(bins))
    sch = steps_schedule()
    n = int(round(sum(d for _, d, _, _ in sch) * SR))
    t = np.arange(n) / SR
    mt = np.zeros(n)
    for b, p in zip(bins, phases):
        mt += np.cos(2 * np.pi * (b * BIN) * t + p)
    mt *= peak / np.max(np.abs(mt))
    mt_pow = float(np.mean(mt ** 2))
    q_gain = math.sqrt((peak ** 2 / 2) * 10 ** (-QUIET_UNDER_CHIRP_DB / 10) / mt_pow)
    x = np.zeros(n)
    nr = int(RAMP_S * SR)
    ramp = 0.5 - 0.5 * np.cos(np.pi * np.arange(nr) / nr)
    pos = 0
    for name, dur, kind, lvl in sch:
        m = int(round(dur * SR))
        if kind == "sil":
            pos += m
            continue
        if kind == "mt":
            seg = mt[pos:pos + m] * 10 ** (lvl / 20)
        elif kind == "q":
            seg = mt[pos:pos + m] * q_gain
        else:  # 'ce': up then down linear chirp, 300-2700 Hz, at the peak
            tt = np.arange(m // 2) / SR
            T = (m // 2) / SR
            up = np.sin(2 * np.pi * (300 * tt + 0.5 * (2400 / T) * tt * tt))
            seg = peak * np.concatenate([up, up[::-1], np.zeros(m - 2 * (m // 2))])
        seg = seg.copy()
        seg[:nr] *= ramp
        seg[-nr:] *= ramp[::-1]
        x[pos:pos + m] = seg
        pos += m
    return x


def generate_steps(path, peak):
    x = steps_signal(peak).astype(np.float32)
    x.tofile(path)
    print(f"wrote {path}: {len(x) / SR:.1f} s, 48 kHz mono float32, peak {np.max(np.abs(x)):.3f}")
    t = 0.0
    for name, dur, kind, lvl in steps_schedule():
        desc = {"sil": "silence", "ce": "constant-envelope chirp at the peak",
                "q": f"multitone {QUIET_UNDER_CHIRP_DB:g} dB under the chirp's power",
                "mt": f"multitone {lvl if lvl is not None else 0:+g} dB re its peak-normalised level"}[kind]
        print(f"  {t:6.2f} s  {dur:4.1f} s  {name:10s} {desc}")
        t += dur
    print("Play it at the production level; capture >= 3 s before and after it.")


def _exp_fit(tt, p):
    """p(t) = p_inf + (p0 - p_inf) exp(-t / tau), least squares over a log grid of tau (linear in p0,
    p_inf for each tau). Returns (tau_s, p0, p_inf, rms residual)."""
    best = None
    for tau in np.geomspace(0.003, 3.0, 160):
        e = np.exp(-tt / tau)
        A = np.stack([1 - e, e], axis=1)  # columns: p_inf, p0
        coef, *_ = np.linalg.lstsq(A, p, rcond=None)
        r = float(np.sqrt(np.mean((A @ coef - p) ** 2)))
        if best is None or r < best[3]:
            best = (float(tau), float(coef[1]), float(coef[0]), r)
    return best


def track(rx, ref, win_ms=20.0, ppm=None, taps=16, quiet=False, freq_translation=False):
    """The level-dependence analysis of a capture `rx` of the reference `ref` (both 48 kHz mono).
    Returns a dict with the per-window track and the per-segment / per-step results; prints a report."""
    import rig_snr_truth as T
    pr = (lambda *a_, **k_: None) if quiet else print
    nzi = np.flatnonzero(np.abs(ref) > T.SILENT)
    if nzi.size == 0:
        sys.exit("reference is silent")
    r0, r1 = int(nzi[0]), int(nzi[-1]) + 1
    span = ref[r0:r1]
    stat = T._block_search(T.to_baseband(rx), T.to_baseband(span))
    if stat.size == 0:
        sys.exit("capture shorter than the probe")
    coarse = int(np.argmax(stat)) * T.BB_DECIM
    n1 = min(len(span), int(1.5 * SR))
    lead = int(0.3 * SR)
    a0 = max(coarse - lead, 0)
    y_bb = T.to_baseband(rx[a0: a0 + n1 + 2 * lead])
    lag, cfo, coh = T._coherent_search(y_bb, T.to_baseband(span[:n1]), (coarse - a0) // T.BB_DECIM,
                                       max_lag=6)
    start = a0 + lag * T.BB_DECIM
    clock_note = ""
    if ppm is None:
        ts, ds, ws = T.span_delays(span, rx, start, cfo)
        if len(ts) >= 3:
            tm, dm = np.sum(ws * ts) / np.sum(ws), np.sum(ws * ds) / np.sum(ws)
            eps = float(np.sum(ws * (ts - tm) * (ds - dm)) / np.sum(ws * (ts - tm) ** 2))
            clock_note = f" (from {len(ts)} delay readings)"
        else:
            eps = None  # a (near) tone: its delay is ambiguous; read the clock from its frequency below
    else:
        eps = ppm * 1e-6
        clock_note = " (forced)"

    def fit_at(e):
        room = min(start / SR, (len(rx) - start - len(span) * (1 + e)) / SR) - 0.05
        if room < 0.05:
            sys.exit("the capture must hold >= 0.1 s before and after the probe")
        f = T.fit_span(span, rx, start, e, taps=taps, block_ms=win_ms, margin_s=min(3.0, room - 0.03))
        if f is None:
            sys.exit("fit failed")
        return f
    if eps is None:
        # A sound-card chain (DAC -> channel simulator at OFFSET 0 -> ADC) translates no frequency: a
        # tone's frequency offset is then the clock offset, -f eps. Left unmodelled, the time scaling
        # puts the tone's phase reference and a wideband sync's apart and the fit reads model error as
        # noise on the sync.
        f0 = fit_at(0.0)
        X = np.abs(np.fft.rfft(span))
        fc = float(np.fft.rfftfreq(len(span), 1.0 / SR)[int(np.argmax(X))])  # the tone
        e_tone = -f0["f_off"] / fc
        if freq_translation or abs(e_tone) > 300e-6:
            eps = 0.0
            clock_note = (" (assumed 0: a tone cannot tell a clock offset from a frequency offset, and this chain "
                          "shifts frequency" + (")" if freq_translation else
                                                f": {f0['f_off']:+.3f} Hz is no sound-card clock; --ppm if known)"))
            fit = f0
        else:
            eps = e_tone
            clock_note = (f" (from the tone's frequency offset {f0['f_off']:+.4f} Hz at {fc:.0f} Hz: the chain "
                          "translates no frequency; --freq-translation if it does)")
            fit = fit_at(eps)
    else:
        fit = fit_at(eps)
    nwin = int(round(win_ms * T.BB_RATE / 1000.0))
    n = fit["n"]
    nw = n // nwin
    valid = fit["valid"][: nw * nwin].reshape(nw, nwin)
    vc = valid.sum(axis=1)

    def wmean(a):
        return (a[: nw * nwin].reshape(nw, nwin) * valid).sum(axis=1) / np.maximum(vc, 1)
    noise = wmean(fit["noise_ps"])
    sig = wmean(fit["sig_ps"])
    txp = wmean(fit["tx_ps"])
    gain = wmean(fit["gpow"])
    ok = (vc >= nwin // 2) & (noise > 0)
    # window centre on the probe's own time axis (s from the reference file's first sample)
    t_w = (fit["a0"] + (np.arange(nw) + 0.5) * nwin * T.BB_DECIM - fit["d0"]) / ((1 + eps) * SR) + r0 / SR
    ref_top = float(np.max(txp[ok])) if np.any(ok) else 1.0
    lvl = np.where(txp > 1e-7 * ref_top, 10 * np.log10(np.maximum(txp, 1e-30) / ref_top), -99.0)
    cls = np.where(lvl < -60, -99.0, np.round(lvl))
    # segments: runs at one programmed level (+-1 dB); runs shorter than 3 windows are transitions
    runs = []
    i = 0
    while i < nw:
        j = i
        while j < nw and abs(cls[j] - cls[i]) <= 1.0:
            j += 1
        runs.append((i, j))
        i = j
    segs = [(i, j) for (i, j) in runs if j - i >= 3]
    sil = ok & (cls <= -99)
    n_sil = float(np.mean(noise[sil])) if np.any(sil) else float("nan")
    loud = ok & (cls > -99) & (sig > 0)
    g_ref = float(np.median(gain[loud])) if np.any(loud) else 1.0
    win_sd = 10 / math.log(10) / math.sqrt(T.REF_NOISE_BW_HZ * win_ms / 1000.0)
    out = {"eps_ppm": eps * 1e6, "cfo_hz": fit["f_off"], "coherence": coh, "t": t_w, "noise": noise,
           "win_cap": fit["a0"] + np.arange(nw) * nwin * T.BB_DECIM, "win_len": nwin * T.BB_DECIM,
           "signal": sig, "gain": gain, "level_db": lvl, "ok": ok, "segments": [], "steps": []}
    pr(f"probe found at {start / SR:.3f} s of the capture (coherence {coh:.3f}); clock offset "
       f"{eps * 1e6:+.2f} ppm{clock_note}; frequency offset {fit['f_off']:+.3f} Hz; window {win_ms:g} ms")
    pr(f"noise in the silences: {10 * math.log10(n_sil):.2f} dBFS in band (50-2950 Hz reference)"
       if n_sil > 0 else "no silence in the analysed span")
    pr("\nSEGMENTS (level re the loudest window; noise_rel = noise re the silences' mean; gain_rel = the "
       "fitted signal gain re the median)")
    pr("   t0_s  dur_s  level_dB  signal_dBFS  noise_dBFS  noise_rel  S/N_dB  gain_rel")
    for (i, j) in segs:
        m = ok[i:j]
        if m.sum() < 2:
            continue
        nz = noise[i:j][m]
        is_sig = cls[i] > -99
        rec = {"t0": float(t_w[i] - win_ms / 2000), "dur": (j - i) * win_ms / 1000,
               "level_db": float(np.median(lvl[i:j])) if is_sig else float("-inf"),
               "noise_db": 10 * math.log10(np.mean(nz)),
               "signal_db": 10 * math.log10(max(np.mean(sig[i:j][m]), 1e-30)) if is_sig else float("-inf")}
        rec["noise_rel_db"] = rec["noise_db"] - 10 * math.log10(n_sil) if n_sil > 0 else float("nan")
        rec["snr_db"] = rec["signal_db"] - rec["noise_db"] if is_sig else float("nan")
        rec["gain_rel_db"] = 10 * math.log10(max(np.mean(gain[i:j][m]), 1e-30) / g_ref) if is_sig else float("nan")
        out["segments"].append(rec)
        lv = f"{rec['level_db']:+8.1f}" if is_sig else " silence"
        sg = f"{rec['signal_db']:11.2f}" if is_sig else "          -"
        sn = f"{rec['snr_db']:6.2f}" if is_sig else "     -"
        gr = f"{rec['gain_rel_db']:+8.2f}" if is_sig else "       -"
        pr(f" {rec['t0']:6.2f} {rec['dur']:6.2f}  {lv}  {sg}  {rec['noise_db']:10.2f}  {rec['noise_rel_db']:+8.2f}"
           f"  {sn}  {gr}")
    pr(f"  (one window's noise reading scatters ~{win_sd:.2f} dB on Gaussian noise; segment means far less)")
    # steps: settling of the noise (and of the signal gain) after every level change >= 6 dB
    pr("\nSTEPS (settling after each level change >= 6 dB: p(t) = p_inf + (p0 - p_inf) exp(-t/tau) fitted to the"
       "\n noise; first100 = the first 100 ms re the segment's second half, flagged beyond 4 sigma)")
    pr("    t_s  from_dB    to_dB  kind    dur_s  noise_first100  tau_ms  gain_first100  verdict")
    for (pi_, pj), (i, j) in zip(segs[:-1], segs[1:]):
        fr, to = cls[pi_], cls[i]
        if abs(fr - to) < 6:
            continue
        m = ok[i:j]
        tt = (np.arange(j - i) * win_ms / 1000.0)[m]
        pp = noise[i:j][m]
        if len(pp) < 8:
            continue
        first, last = tt < 0.1, tt >= tt[-1] / 2
        if not first.any() or not last.any():
            continue
        d_db = 10 * math.log10(np.mean(pp[first]) / np.mean(pp[last]))
        sd = win_sd * math.sqrt(1 / first.sum() + 1 / last.sum())
        settles = abs(d_db) > max(4 * sd, 0.5)
        tau, p0, pinf, _ = _exp_fit(tt, pp)
        gg = gain[i:j][m]
        g_db = 10 * math.log10(max(np.mean(gg[first]), 1e-30) / max(np.mean(gg[last]), 1e-30)) if to > -99 else float("nan")
        g_settles = to > -99 and abs(g_db) > 0.5
        kind = "attack" if to > fr else "decay"
        rec = {"t": float(t_w[i]), "from_db": float(fr), "to_db": float(to), "kind": kind,
               "dur": (j - i) * win_ms / 1000, "first100_db": d_db, "settles": settles,
               "tau_s": tau if settles else float("nan"), "gain_first100_db": g_db, "gain_settles": g_settles,
               "i": i, "j": j}
        out["steps"].append(rec)
        fs = "silence" if fr <= -99 else f"{fr:+.0f}"
        ts_ = "silence" if to <= -99 else f"{to:+.0f}"
        verdict = ("NOISE SETTLES" if settles else "flat") + (", GAIN SETTLES" if g_settles else "")
        taus = f"{tau * 1000:6.0f}" if settles else "     -"
        gs = f"{g_db:+13.2f}" if to > -99 else "            -"
        pr(f" {rec['t']:6.2f}  {fs:>7s}  {ts_:>7s}  {kind:6s} {rec['dur']:5.2f}  {d_db:+14.2f}  {taus}  {gs}  {verdict}")
    seg_sig = [r for r in out["segments"] if math.isfinite(r["snr_db"])]
    if len(seg_sig) >= 2:
        x_ = np.array([r["signal_db"] for r in seg_sig])
        y_ = np.array([r["noise_db"] for r in seg_sig])
        if np.ptp(x_) > 3:
            out["slope"] = float(np.polyfit(x_, y_, 1)[0])
            pr(f"\nnoise vs signal level across the signal segments: slope {out['slope']:+.3f} dB/dB "
               "(0 = fixed noise floor, 1 = noise follows the signal)")
    settling = [s_ for s_ in out["steps"] if s_["settles"] or s_["gain_settles"]]
    rel = [abs(r["noise_rel_db"]) for r in out["segments"] if math.isfinite(r["noise_rel_db"])]
    out["flat"] = not settling and (max(rel) if rel else 0.0) < 1.0
    if out["flat"]:
        pr("VERDICT: FIXED NOISE FLOOR - the same noise in silence and under every level (within 1 dB), "
           "no settling after any step")
    elif settling:
        pr(f"VERDICT: LEVEL-DEPENDENT - {len(settling)} step(s) settle: something in the chain tracks the "
           "level (AGC, noise suppression, a compander)")
    else:
        pr("VERDICT: LEVEL-DEPENDENT WITHOUT SETTLING - the noise under signal differs from the silences' but "
           "moves instantly with the level: distortion (compare with the chain's SNDR ceiling) or a "
           "signal-dependent noise source")
    return out


def tone_snr(rx, f_hz, skip_s=0.0, use_s=0.0, quiet=False):
    """A captured sine's level and in-band noise: per 100 ms block a least-squares sine (+ DC) at the
    tone's measured frequency, removed; the residual through the modem's in-band reference FIR is the
    noise (with any distortion). Reports the sine's S/N in band, (A^2/2) / N_band, and the same on the
    modem's channel-SNR scale (- 1.2869 dB, snr_scale.hpp): the channel SNR a burst whose peak equals
    this sine's would read through the same chain."""
    import rig_snr_truth as T
    i0 = int(skip_s * SR)
    x = rx[i0: i0 + int(use_s * SR)] if use_s > 0 else rx[i0:]
    blk = SR // 10
    nb = len(x) // blk
    if nb < 3:
        sys.exit("need >= 0.3 s of tone")
    x = x[: nb * blk] - np.mean(x[: nb * blk])
    nfft = 1 << int(math.ceil(math.log2(len(x) * 4)))
    X = np.abs(np.fft.rfft(x * np.hanning(len(x)), nfft))
    f = np.fft.rfftfreq(nfft, 1.0 / SR)
    band = np.abs(f - f_hz) < 50.0
    f0 = float(f[band][np.argmax(X[band])])
    amps, res = [], []
    for b in range(nb):
        seg = x[b * blk: (b + 1) * blk]
        tt = (b * blk + np.arange(blk)) / SR
        A = np.stack([np.cos(2 * np.pi * f0 * tt), np.sin(2 * np.pi * f0 * tt), np.ones(blk)], axis=1)
        c, *_ = np.linalg.lstsq(A, seg, rcond=None)
        amps.append(math.hypot(c[0], c[1]))
        res.append(seg - A @ c)
    r = np.concatenate(res)
    rin = np.convolve(r, T.REF_H, mode="valid")
    n_band = float(np.mean(rin ** 2)) * blk / (blk - 3)   # 3 fitted dimensions per block
    amp = float(np.median(amps))
    sn = 10 * math.log10((amp * amp / 2) / n_band)
    out = {"f_hz": f0, "amp": amp, "vpp_fs": 2 * amp, "amp_sd_db": float(np.std(20 * np.log10(amps))),
           "n_band_dbfs": 10 * math.log10(n_band), "sine_sn_db": sn, "channel_db": sn - T.PEP_OVER_CHANNEL_DB}
    if not quiet:
        print(f"tone {f0:.2f} Hz over {nb * 0.1:.1f} s: amplitude {amp:.4f} FS ({20 * math.log10(amp):.2f} dBFS peak, "
              f"block-to-block sd {out['amp_sd_db']:.3f} dB)")
        print(f"noise + distortion in band (50-2950 Hz reference): {out['n_band_dbfs']:.2f} dBFS")
        print(f"sine S/N in band (A^2/2)/N_band: {sn:.2f} dB  ->  channel SNR of a burst of this peak: "
              f"{out['channel_db']:.2f} dB")
    return out


def selftest_track():
    """The track analysis on synthetic captures of the steps probe (30 ppm clock offset, 0.6 gain):
    a fixed noise floor must read flat; a one-pole RMS follower (noise power following the signal's
    power through a 5 ms detector, attack 60 ms, decay 300 ms) must read back its noise trajectory
    (every window of every settling step against the follower's own noise power) and its time
    constants (the same exponential fitted to the follower's own noise power on the same windows; a
    follower driven by a fluctuating multitone rises slower than its nominal attack, as it decays
    between the multitone's peaks). A settling much faster than two windows is resolved only as
    'settles within the first windows': use a shorter --win-ms for it."""
    import rig_snr_truth as T
    rng = np.random.default_rng(5)
    ref = steps_signal(0.5)
    eps = 30e-6
    u = np.arange(int(len(ref) * (1 + eps))) / (1 + eps)
    cap = np.concatenate([np.zeros(int(3.3 * SR)), T.frac_interp(ref, u) * 0.6, np.zeros(int(3.0 * SR))])
    blk = 48  # the follower runs at 1 kHz
    nb = len(cap) // blk
    pb = np.mean(cap[: nb * blk].reshape(nb, blk) ** 2, axis=1)
    p_top = float(np.max(np.convolve(pb, np.ones(100) / 100, "same")))
    inband = T.REF_NOISE_BW_HZ / (SR / 2)  # white noise's in-band share
    snr_db = 20.0                           # in band, under the loudest 100 ms
    sigma0 = math.sqrt(p_top * 10 ** (-snr_db / 10) / inband)
    r1 = track(cap + sigma0 * rng.standard_normal(len(cap)), ref, quiet=True)
    ok1 = r1["flat"] and abs(r1["eps_ppm"] - eps * 1e6) < 1.0
    print(f"selftest-track fixed floor: verdict {'flat' if r1['flat'] else 'LEVEL-DEPENDENT'}, steps settling "
          f"{sum(s_['settles'] for s_ in r1['steps'])}/{len(r1['steps'])}, clock {r1['eps_ppm']:+.2f} ppm "
          f"(true {eps * 1e6:+.2f}) -> {'PASS' if ok1 else 'FAIL'}")
    a5 = 1 - math.exp(-1 / 5.0)
    t_att, t_dec = 60.0, 300.0
    aa, ad = 1 - math.exp(-1 / t_att), 1 - math.exp(-1 / t_dec)
    p1 = p2 = 0.0
    fol = np.zeros(nb)
    for i_ in range(nb):
        p1 += a5 * (pb[i_] - p1)
        p2 += (aa if p1 > p2 else ad) * (p1 - p2)
        fol[i_] = p2
    var = (fol * 10 ** (-snr_db / 10) + p_top * 1e-6) / inband
    sd = np.sqrt(np.repeat(var, blk))
    sd = np.concatenate([sd, np.full(len(cap) - len(sd), sd[-1])])
    r2 = track(cap + sd * rng.standard_normal(len(cap)), ref, quiet=True)
    var48 = sd ** 2
    rows = []
    traj = []
    for s_ in r2["steps"]:
        if not (s_["settles"] and s_["dur"] >= 0.9):
            continue
        if not ((s_["kind"] == "attack" and s_["from_db"] <= -99) or (s_["kind"] == "decay" and s_["to_db"] <= -99)):
            continue
        ks = np.arange(s_["i"], s_["j"])
        m = r2["ok"][ks]
        tt = (np.arange(len(ks)) * 0.02)[m]
        pt = np.array([np.mean(var48[c: c + r2["win_len"]]) for c in r2["win_cap"][ks][m]])
        tau_true = _exp_fit(tt, pt)[0]
        rows.append((s_["kind"], s_["t"], s_["tau_s"], tau_true))
        k_tr = ks[m][: int(4 * tau_true / 0.02) + 1]
        traj += list(10 * np.log10(r2["noise"][k_tr] / (np.array(
            [np.mean(var48[c: c + r2["win_len"]]) for c in r2["win_cap"][k_tr]]) * inband)))
    med = {}
    for kind in ("attack", "decay"):
        rr = [r_ for r_ in rows if r_[0] == kind]
        med[kind] = (float(np.median([r_[2] for r_ in rr])), float(np.median([r_[3] for r_ in rr]))) if rr \
            else (float("nan"), float("nan"))
    errs = [abs(a_ / b_ - 1) if b_ > 0 else 1.0 for a_, b_ in med.values()]
    for kind, t0, ta_, tt_ in rows:
        print(f"  step at {t0:5.2f} s {kind:6s}: tau read {ta_ * 1000:5.0f} ms, follower's own {tt_ * 1000:5.0f} ms")
    n_att = sum(1 for r_ in rows if r_[0] == "attack")
    n_dec = len(rows) - n_att
    win_sd = 10 / math.log(10) / math.sqrt(T.REF_NOISE_BW_HZ * 0.02)
    tb, tsd = float(np.mean(traj)), float(np.std(traj))
    ok2 = (not r2["flat"]) and n_att >= 2 and n_dec >= 2 and max(errs) < 0.2 and abs(tb) < 0.3 and \
        tsd < 1.5 * win_sd
    print(f"selftest-track RMS follower (nominal attack {t_att:.0f} ms, decay {t_dec:.0f} ms): {n_att} attacks from "
          f"silence, {n_dec} decays into silence; median tau read {med['attack'][0] * 1000:.0f} / "
          f"{med['decay'][0] * 1000:.0f} ms vs the follower's own {med['attack'][1] * 1000:.0f} / "
          f"{med['decay'][1] * 1000:.0f} ms (within {max(errs) * 100:.0f} %; one step alone scatters ~+-30 %); "
          f"noise trajectory over the first 4 tau of each ({len(traj)} windows) read {tb:+.2f} dB, sd {tsd:.2f} dB "
          f"(Gaussian scatter {win_sd:.2f}); verdict {'flat' if r2['flat'] else 'LEVEL-DEPENDENT'} -> "
          f"{'PASS' if ok2 else 'FAIL'}")
    ok = ok1 and ok2
    print("SELFTEST-TRACK " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


def analyze(rx_path, sim_snr_db, skip_s, use_s):
    bins, _ = tone_bins()
    rx = np.fromfile(rx_path, dtype=np.float32).astype(np.float64)
    if rx.size == 0:
        sys.exit(f"{rx_path}: empty")
    peak, rms = float(np.max(np.abs(rx))), float(np.sqrt(np.mean(rx ** 2)))
    print(f"capture {rx.size / SR:.1f}s  peak {peak:.4f}  RMS {rms:.5f}")
    if peak < 1e-4:
        sys.exit("SILENT capture -- wrong input device, or no signal reaching the receiver")

    seg = rx[int(SR * skip_s):int(SR * (skip_s + use_s))]
    nseg = len(seg) // NFFT
    if nseg < 4:
        sys.exit("capture too short for a stable average; record >= 12 s")
    w = np.hanning(NFFT)
    acc = np.zeros(NFFT // 2 + 1)
    for i in range(nseg):
        acc += np.abs(np.fft.rfft(seg[i * NFFT:(i + 1) * NFFT] * w)) ** 2
    acc /= nseg

    tone_set = {int(b) for b in bins}
    # +/-2 bins around each tone are excluded from the floor: window leakage lives there
    # and would otherwise be counted as distortion.
    guard = {b + d for b in tone_set for d in range(-2, 3)}
    inband = list(range(int(LO_HZ / BIN), int(HI_HZ / BIN)))
    clean = [k for k in inband if k not in guard]
    tone_p = float(sum(acc[k] for k in tone_set))
    # Scale the clean-bin floor up to the full in-band width so the ratio is a true
    # in-band SNDR rather than a per-bin figure.
    noise_p = float(sum(acc[k] for k in clean)) * (len(inband) / max(len(clean), 1))
    sndr = 10 * math.log10(tone_p / noise_p)

    ref = max(acc[int(b)] for b in bins)
    resp = [(b * BIN, 10 * math.log10(acc[int(b)] / ref)) for b in bins]
    print("\nper-tone response (dB re strongest) -> BAND TILT")
    for f, d in resp:
        print(f"  {f:7.0f} Hz  {d:+6.2f} dB")
    tilt = max(d for _, d in resp) - min(d for _, d in resp)
    print(f"\nBAND TILT {LO_HZ:.0f}-{HI_HZ:.0f} Hz : {tilt:.1f} dB peak-to-peak")
    print(f"measured in-band SNDR       : {sndr:.1f} dB")

    if sim_snr_db is not None:
        # De-embed the simulator's synthesised noise to isolate the analog path.
        inv = 10 ** (-sndr / 10) - 10 ** (-sim_snr_db / 10)
        if inv <= 0:
            print(f"measured SNDR >= simulator S:N ({sim_snr_db:.0f} dB) -- analog path is "
                  "below the noise the simulator itself injects; raise S:N and re-run")
            return
        analog = -10 * math.log10(inv)
        print(f"analog path SNDR ceiling    : {analog:.1f} dB  "
              f"(de-embedded from simulator S:N {sim_snr_db:.0f} dB)")
        print("\ncost of that ceiling at each dial setting:")
        for dial in (10, 14, 20, 24):
            tot = -10 * math.log10(10 ** (-dial / 10) + 10 ** (-analog / 10))
            print(f"  dial {dial:>2} dB -> delivered {tot:5.2f} dB   loss {dial - tot:.2f} dB")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("generate", help="write the multitone probe (or, --steps, the level-dependence probe)")
    g.add_argument("--out", default="/tmp/probe_multitone.f32")
    g.add_argument("--peak", type=float, default=0.38)
    g.add_argument("--seconds", type=float, default=20.0)
    g.add_argument("--steps", action="store_true",
                   help="the stepped level-dependence probe (fixed 23 s; use --peak 0.5, the production peak)")
    a = sub.add_parser("analyze", help="analyse a capture of the probe")
    a.add_argument("--rx", required=True)
    a.add_argument("--sim-snr-db", type=float, default=None,
                   help="the channel simulator's S:N setting, to de-embed its noise")
    a.add_argument("--skip-s", type=float, default=2.0)
    a.add_argument("--use-s", type=float, default=8.0)
    a.add_argument("--tone", type=float, default=None, metavar="HZ",
                   help="a captured sine near HZ (the simulator's test tone, a probe's 0 dB step; "
                        "--skip-s/--use-s select it, --use-s 0 = to the end): its in-band S/N and channel SNR")
    a.add_argument("--track", action="store_true",
                   help="noise vs time against the signal level (the steps probe, or --ref)")
    a.add_argument("--ref", help="--track: the reference signal played (default: the steps probe)")
    a.add_argument("--win-ms", type=float, default=20.0, help="--track: window (ms)")
    a.add_argument("--ppm", type=float, default=None, help="--track: force the clock offset (ppm)")
    a.add_argument("--freq-translation", action="store_true",
                   help="--track: the chain may shift frequency (a radio, a simulator OFFSET): a tone's frequency "
                        "offset is then not the clock offset")
    sub.add_parser("selftest-track", help="prove --track on synthetic captures (fixed floor, RMS follower)")
    args = ap.parse_args()
    if args.cmd == "generate":
        if args.steps:
            generate_steps(args.out, args.peak)
        else:
            generate(args.out, args.peak, args.seconds)
    elif args.cmd == "selftest-track":
        sys.exit(selftest_track())
    elif args.tone is not None:
        rx = np.fromfile(args.rx, dtype=np.float32).astype(np.float64)
        tone_snr(rx, args.tone, args.skip_s, args.use_s)
    elif args.track:
        rx = np.fromfile(args.rx, dtype=np.float32).astype(np.float64)
        ref = (np.fromfile(args.ref, dtype=np.float32).astype(np.float64) if args.ref
               else steps_signal(0.5))
        track(rx, ref, win_ms=args.win_ms, ppm=args.ppm, freq_translation=args.freq_translation)
    else:
        analyze(args.rx, args.sim_snr_db, args.skip_s, args.use_s)


if __name__ == "__main__":
    main()
