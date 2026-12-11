#!/usr/bin/env python3
"""Per-frame TRUTH of the channel SNR from a session's recordings, against the modem's own readings.

WHAT IT MEASURES. The modem certifies one channel SNR per decoded frame (include/ultra/snr_scale.hpp,
INV-SNR-SCALE-001) and logs it as `channel_db` in the receiver's `frame.rx` diagnostics record:

    channel SNR = 10 log10((A^2 / 2) / N_band) - 1.2869 dB

A = the transmitter's audio sample peak for that burst, N_band = the receiver's noise power in band,
referred to the transmitter's scale (divided by the channel's power gain). "In band" is the modem's one
convention (include/ultra/in_band.hpp): power through the 101-tap Blackman-windowed 50-2950 Hz reference
FIR (noise bandwidth 2606 Hz at 48 kHz) - the same filter the simulator's S:N dial is defined on, so on
OTASim the truth IS the dial. This tool measures A, the gain and N_band directly from what was sent and
what was received, with no modem code involved, and compares each decoded frame's channel_db with it.

METHOD (per transmitted burst = non-silent span of the sender's TX recording):
  1. Locate the burst in the receiver's RX recording: a block-coherent search (the sum over 20 ms blocks
     of each block's coherent correlation, so a frequency offset costs nothing) for candidates, then a
     coherent delay x frequency search (the product spectrum of RX and TX, +-250 Hz) that picks the copy
     whose CONTENT matches (identical preambles in other bursts do not) and gives the frequency offset.
  2. Sample clocks: delays along every burst, one per 0.5 s chunk (the cross-spectrum's phase slope across
     frequency, weighted by the chunk's SNR; chunks carrying a chirp or a tone are skipped: a chirp's delay
     moves with any residual frequency error, a tone's is ambiguous), pooled over the session into the
     TX->RX clock ratio (two sound cards differ by tens of ppm; the channel simulator's own resampling is
     inside that ratio). The burst's TX is resampled onto the RX timeline (32-tap Kaiser windowed sinc).
  3. Fit: both signals to the complex analytic baseband of 0-4000 Hz (4 kHz rate), the TX shifted by the
     measured frequency offset, then RX = g_b * (h (x) TX) + residual by least squares: h a complex FIR of
     --taps taps (default 16 = 4 ms; equivalent to an arbitrary real response across the band: channel
     filters, analog tilt, the simulator's band filters, any fractional delay), g_b one complex gain per
     --block-ms block (default 50 ms; slow drift, residual phase). The residual is noise + distortion.
  4. Noise: the residual through the reference FIR's response, power per 10 ms window, corrected for the
     least-squares degrees of freedom: the fit removes (1 + K x the block's share of the fit energy) noise
     dimensions per block, each worth the residual's in-band noise density weighted by the TX spectrum
     (exact for white noise, first-order for coloured). The fitted signal power is corrected by the same
     amount. Samples where the RX is digital silence (a keyed receiver) and windows hit by foreign
     signals (residual > 10x the burst's median) are excluded and counted.
  5. Report per burst: A, crest (the channel simulator's CF convention: voltage peak / RMS normalised so a
     sine = 1, dB = 20 log10), channel power gain |g|^2, N_band, truth; the noise per span type (pre,
     chirp, gap, training, data, post: located from the TX envelope) and per TX level bin (relative to
     A^2/2), each relative to the burst's silent-span noise, so any level-dependent noise anywhere in
     the chain (receive AGC, noise suppression, an S:N machine) shows directly; and across bursts the
     slope of noise (dB) against the received signal level (0 = a fixed noise floor, 1 = noise that
     follows the signal). Per decoded frame: the truth over the stretch of its burst since the previous
     delivered frame of that burst (frames are delivered as they complete), the burst's truth, the
     modem's channel_db (and its status and raw estimate), and the difference.

FRAME PLACEMENT. Since 2026-12-11 frame.rx carries `rx_sample` (the station clock at delivery = an index
of the station's `-rec` RX recording, which holds exactly the samples fed to the modem), and `wf`; an
OFDM burst group's members, which bypass frame.rx, are journaled as phy `burst.frame` records (their
channel SNR, EVM SNR, decoded or not, rx_sample at the group's delivery) and compared with their burst's
truth (on a non-fading channel the burst's members share one SNR). An
older journal has only 1-second UTC stamps: the tool then fits the offset between the journal clock and
the recording (every frame must follow the end of a burst by less than --max-latency-s) and marks the
placement "approx".

SCOPE: NON-FADING channels only (the channel simulator's WGN and frequency-OFFSET modes, OTASim awgn,
with or without a dial offset or a clock offset). A fading channel changes faster than the block gain
can follow at low SNR, so the fit cannot separate fading from noise there; certifying the modem's
estimators on fading is the simulator's job (CTests SnrTruth, SnrTruthOfdm), not this tool's.

INPUTS. Recordings are mono float32 48 kHz: `ultra_gui -rec <base>` writes <base>_tx.f32 (exactly the
samples sent to the DAC, bursts back to back - the silence between transmissions is not recorded) and
<base>_rx.f32 (what the ADC delivered = what the modem was fed, zeros while keyed: one sample per
station-clock tick); with a radio the TX recording is the burst after the drive (tx_drive) and before
the sound card, so the DAC, any OS mixer volume and the analog path are inside the measured gain;
tools/gui_qso_scenario.sh --record writes
OUT/{alpha,bravo}_{tx,rx}.f32 and the journals under OUT/diagnostics/<station>.

USAGE
  # gate run, ALPHA -> BRAVO direction, dial 10 dB
  python3 -I tools/rig_snr_truth.py --tx OUT/alpha_tx.f32 --rx OUT/bravo_rx.f32 \\
      --rx-diag OUT/diagnostics/bravo --tx-diag OUT/diagnostics/alpha --dial-db 10
  # rig: sender Pi5 recording, receiver laptop recording + its diagnostics journal
  python3 -I tools/rig_snr_truth.py --tx pi_tx.f32 --rx laptop_rx.f32 --rx-diag laptop_diag/ \\
      --dial-db 20 --predicted-db 19.4 --json /tmp/truth.json
  python3 -I tools/rig_snr_truth.py --selftest      # synthetic known-truth check of the tool itself

Needs Python 3 + numpy only.
"""
import argparse
import glob
import json
import math
import os
import sys
import tempfile
from datetime import datetime, timezone

import numpy as np

SR = 48000
PEP_OVER_CHANNEL_DB = 1.2869     # snr_scale::kPepOverChannelDb: 10 log10((0.5^2/2)/0.30482664^2)
REF_TAPS, REF_LO_HZ, REF_HI_HZ = 101, 50.0, 2950.0   # in_band.hpp reference FIR
BB_DECIM = 12                    # 48 kHz -> 4 kHz complex baseband
BB_RATE = SR / BB_DECIM
BB_CENTER_HZ = BB_RATE / 2.0     # the 0-4000 Hz band, centred
WIN_BB = 40                      # 10 ms analysis window at the baseband rate
SILENT = 1e-6                    # a TX recording sample at or below this is digital silence
CHIRP_DURATIONS_S = (0.5, 1.0)   # band_plan: wideband 500 ms; narrowband 1 s
TRAINING_SAMPLES = 8192          # MC-DPSK training after the dual chirp (8 x 1024)
LEVEL_BINS = ((-3.0, 99.0, ">-3"), (-6.0, -3.0, "-3..-6"), (-12.0, -6.0, "-6..-12"),
              (-99.0, -12.0, "<-12"))


def db(x):
    return 10.0 * math.log10(x) if x > 0 else float("-inf")


# ----------------------------------------------------------------------------------------- reference

def ref_fir():
    """FIRFilter::bandpass(101, 50, 2950, 48000), the in-band reference (src/dsp/filters.cpp)."""
    n = np.arange(REF_TAPS, dtype=np.float64)
    m = (REF_TAPS - 1) // 2
    fl, fh = REF_LO_HZ / SR, REF_HI_HZ / SR
    x = np.pi * (n - m)
    xs = np.where(n == m, 1.0, x)
    h = np.where(n == m, 2.0 * (fh - fl), (np.sin(2.0 * fh * xs) - np.sin(2.0 * fl * xs)) / xs)
    w = 2.0 * np.pi * n / (REF_TAPS - 1)
    return h * (0.42 - 0.5 * np.cos(w) + 0.08 * np.cos(2.0 * w))


REF_H = ref_fir()
REF_NOISE_BW_HZ = float(np.sum(REF_H ** 2) * SR / 2.0)   # 2606.1 Hz
_REF_GRID = np.abs(np.fft.rfft(REF_H, SR))                # |H| on a 1 Hz grid, 0..24 kHz


def ref_mag(f_hz):
    return np.interp(np.abs(f_hz), np.arange(len(_REF_GRID), dtype=np.float64), _REF_GRID)


def to_baseband(x):
    """Real 48 kHz -> the complex analytic signal of its 0-4000 Hz band, shifted down by 2000 Hz,
    at 4 kHz. mean |bb|^2 = 2 x the real signal's power in that band. Output index m <-> input m*12."""
    n0 = len(x)
    n = -(-max(n0, 1) // (2 * BB_DECIM)) * (2 * BB_DECIM)
    spec = np.fft.rfft(np.asarray(x, dtype=np.float64), n)
    nd = n // BB_DECIM
    band = spec[:nd].copy()
    band[1:] *= 2.0
    bb = np.fft.ifft(np.concatenate([band[nd // 2:], band[:nd // 2]])) * (nd / n)
    return bb[: -(-n0 // BB_DECIM)]


def ref_weight_bb(z):
    """Apply the reference FIR's magnitude response to a baseband signal (zero phase)."""
    nd = len(z)
    nfft = 1 << int(math.ceil(math.log2(max(nd, 2) + 256)))
    f = np.fft.fftfreq(nfft, 1.0 / BB_RATE) + BB_CENTER_HZ
    return np.fft.ifft(np.fft.fft(z, nfft) * ref_mag(f))[:nd]


def frac_interp(x, u, half=16, beta=8.0):
    """x sampled at fractional positions u: Kaiser-windowed sinc, 2*half taps (zero outside x)."""
    i0 = np.floor(u).astype(np.int64)
    frac = u - i0
    out = np.zeros(len(u))
    norm = np.i0(beta)
    for k in range(-half + 1, half + 1):
        idx = i0 + k
        d = frac - k
        t = np.clip(d / half, -1.0, 1.0)
        w = np.sinc(d) * np.i0(beta * np.sqrt(1.0 - t * t)) / norm
        ok = (idx >= 0) & (idx < len(x))
        out[ok] += x[idx[ok]] * w[ok]
    return out


# ----------------------------------------------------------------------------------------- inputs

def load_f32(path):
    x = np.fromfile(path, dtype=np.float32).astype(np.float64)
    if x.size == 0:
        sys.exit(f"{path}: empty")
    return x


def tx_bursts(tx, min_gap_s, min_len_s=0.03):
    idx = np.flatnonzero(np.abs(tx) > SILENT)
    if idx.size == 0:
        return []
    brk = np.flatnonzero(np.diff(idx) > min_gap_s * SR)
    starts = np.concatenate([[idx[0]], idx[brk + 1]])
    ends = np.concatenate([idx[brk] + 1, [idx[-1] + 1]])
    return [(int(s), int(e)) for s, e in zip(starts, ends) if e - s >= min_len_s * SR]


def _journal_files(path):
    if path is None:
        return []
    if os.path.isfile(path):
        return [path]
    top = sorted(glob.glob(os.path.join(path, "sessions", "session-*.jsonl")))
    if top:
        return top
    files = sorted(glob.glob(os.path.join(path, "**", "*.jsonl"), recursive=True))
    return files


def read_journal(path):
    recs, seen = [], set()
    for f in _journal_files(path):
        with open(f, "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                line = line.strip()
                if not line.startswith("{"):
                    continue
                if line in seen:
                    continue
                seen.add(line)
                try:
                    recs.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    return recs


def _utc_seconds(ts):
    try:
        return datetime.strptime(ts, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc).timestamp()
    except (TypeError, ValueError):
        return None


def rx_frames(recs):
    """The receiver's decoded frames: each phy frame.rx, with the protocol frame.rx that follows it,
    and each phy burst.frame (one per member of a delivered OFDM burst group, decoded or not)."""
    frames = []
    for r in recs:
        fields = r.get("fields", {})
        if r.get("event") == "burst.frame" and r.get("component") == "phy":
            frames.append({
                "seq": r.get("seq"), "t_utc": _utc_seconds(r.get("ts_utc")),
                "rx_sample": fields.get("rx_sample"), "wf": "OFDM",
                "snr_source": None, "snr_db": None,
                "channel_db": fields.get("channel_db"), "ch_status": fields.get("ch_status"),
                "ch_est_db": fields.get("ch_est_db"), "cfo_hz": None, "evm_db": fields.get("evm_db"),
                "frame_type": "burst member" + ("" if fields.get("ok") else " (failed)"),
                "group_seq": fields.get("group_seq"), "idx": fields.get("idx"),
            })
            continue
        if r.get("event") != "frame.rx":
            continue
        if r.get("component") == "phy":
            frames.append({
                "seq": r.get("seq"), "t_utc": _utc_seconds(r.get("ts_utc")),
                "rx_sample": fields.get("rx_sample"), "wf": fields.get("wf"),
                "snr_source": fields.get("snr_source"), "snr_db": fields.get("snr_db"),
                "channel_db": fields.get("channel_db"), "ch_status": fields.get("ch_status"),
                "ch_est_db": fields.get("ch_est_db"), "cfo_hz": fields.get("cfo_hz"),
                "frame_type": None,
            })
        elif r.get("component") == "protocol" and frames and frames[-1]["frame_type"] is None:
            frames[-1]["frame_type"] = fields.get("frame_type")
    return frames


def tx_records(recs):
    out = []
    for r in recs:
        if r.get("component") == "phy" and r.get("event") in ("frame.tx", "tone_ack.tx"):
            out.append({"event": r["event"], **r.get("fields", {})})
    return out


# ----------------------------------------------------------------------------------------- location

MIN_FRAME_S = 0.1     # a frame is delivered no sooner than this into its burst
MAX_CFO_HZ = [250.0]  # the search's frequency range (the channel simulator's OFFSET is +-200 Hz)


def _coherent_search(y_bb, x_bb, lag0, max_lag=6, pad=8):
    """Delay x frequency search: for integer lags around lag0 the product y * conj(x) is Fourier
    transformed; returns (lag, cfo_hz, coherence) at the best peak (coherence 1 = noise-free match)."""
    best = (lag0, 0.0, 0.0)
    ex = np.sum(np.abs(x_bb) ** 2)
    if ex <= 0:
        return best
    n = len(x_bb)
    nfft = 1 << int(math.ceil(math.log2(n * pad)))
    freqs = np.fft.fftfreq(nfft, 1.0 / BB_RATE)
    allowed = np.abs(freqs) <= MAX_CFO_HZ[0]
    for lag in range(lag0 - max_lag, lag0 + max_lag + 1):
        if lag < 0 or lag + n > len(y_bb):
            continue
        ys = y_bb[lag: lag + n]
        ey = np.sum(np.abs(ys) ** 2)
        if ey <= 0:
            continue
        spec = np.abs(np.fft.fft(ys * np.conj(x_bb), nfft))
        k = int(np.argmax(np.where(allowed, spec, 0.0)))
        coh = spec[k] / math.sqrt(ex * ey)
        if coh > best[2]:
            f = freqs[k]
            if 0 < k < nfft - 1:  # parabolic refinement of the frequency peak
                a, b, c = spec[k - 1], spec[k], spec[(k + 1) % nfft]
                den = a - 2 * b + c
                if den < 0:
                    f += 0.5 * (a - c) / den * (BB_RATE / nfft)
            best = (lag, float(f), float(coh))
    return best


def _block_search(y, x, blk=80, nblk_max=48):
    """Where x (a burst, baseband) sits in y: the non-coherent sum over up to nblk_max 20 ms blocks of
    x of each block's coherent correlation magnitude^2, normalised to ~coherence^2 (1 = a noise-free
    copy). Short blocks tolerate a frequency offset (+-25 Hz loses < 1 dB); many blocks spread over
    the burst make it match the burst's CONTENT, not only a preamble other bursts share."""
    n = len(x)
    if len(y) < n or n < blk:
        return np.zeros(0)
    nb = n // blk
    e_blk = np.array([np.sum(np.abs(x[b * blk:(b + 1) * blk]) ** 2) for b in range(nb)])
    act = np.flatnonzero(e_blk > 0.1 * np.median(e_blk[e_blk > 0])) if np.any(e_blk > 0) else []
    if len(act) == 0:
        return np.zeros(0)
    pick = act[np.unique(np.linspace(0, len(act) - 1, min(nblk_max, len(act))).round().astype(int))]
    nfft = 1 << int(math.ceil(math.log2(len(y) + blk)))
    Y = np.fft.fft(y, nfft)
    m = len(y) - n + 1
    acc = np.zeros(m)
    ex = 0.0
    for b in pick:
        o = b * blk
        xb = x[o: o + blk]
        c = np.fft.ifft(Y * np.conj(np.fft.fft(xb, nfft)))
        acc += np.abs(c[o: o + m]) ** 2
        ex += e_blk[b]
    # the RX power around each hypothesis (over the burst's length)
    cs = np.concatenate([[0.0], np.cumsum(np.abs(y) ** 2)])
    py = (cs[n:] - cs[:-n])[:m] / n
    py = np.maximum(py, 1e-6 * float(np.median(py[py > 0])) if np.any(py > 0) else 1e-30)
    return acc / (ex * blk * py)


def _fine_lag(y_bb, x_bb, lag0, span=8):
    """Fractional lag of x in y near integer lag0: the integer lag of the complex correlation's peak,
    then the cross-spectrum's phase slope across frequency (weighted by the TX spectrum; the
    estimator that reaches the Cramer-Rao bound, unlike an interpolated correlation peak). Returns
    (lag, peak magnitude) or (None, 0)."""
    n = len(x_bb)
    best, bl = -1.0, None
    for l in range(lag0 - span, lag0 + span + 1):
        if l < 0 or l + n > len(y_bb):
            return None, 0.0
        m = abs(np.vdot(x_bb, y_bb[l: l + n]))
        if m > best:
            best, bl = m, l
    X = np.fft.fft(x_bb)
    f = np.fft.fftfreq(n, 1.0 / BB_RATE)
    w = np.abs(X) ** 2
    keep = w > 1e-3 * w.max()
    S = np.fft.fft(y_bb[bl: bl + n]) * np.conj(X)
    S = S * np.exp(-1j * np.angle(np.sum(S[keep])))
    ph = np.angle(S[keep])
    fk, wk = f[keep], w[keep]
    fm = np.sum(wk * fk) / np.sum(wk)
    slope = np.sum(wk * (fk - fm) * ph) / np.sum(wk * (fk - fm) ** 2)
    return bl - slope / (2 * np.pi) * BB_RATE, float(best)


# ----------------------------------------------------------------------------------------- analysis

def span_delays(tx_span, rx, rx_start, cfo_hz, chunk_s=0.5):
    """Delay readings along one TX span: (t = TX sample index of each 0.5 s chunk's centre, d = RX
    index - TX index there, w = the chunk's SNR, the readings' inverse variance). Chunks carrying a
    chirp are skipped (_sweep_frames). The slope of d over t is the clock offset."""
    chunk = int(chunk_s * SR)
    margin = int(min(0.05, chunk_s / 4) * SR)
    L = len(tx_span)
    ts, ds, ws = [], [], []
    if L < 2 * chunk:
        return np.array(ts), np.array(ds), np.array(ws)
    sweep = _sweep_frames(tx_span)
    p_all = np.mean(tx_span ** 2)
    for c0 in range(0, L - chunk + 1, chunk):
        xc = tx_span[c0: c0 + chunk]
        f0, f1 = c0 // 960, (c0 + chunk) // 960 + 1
        if np.mean(xc ** 2) < 1e-3 * p_all or np.any(sweep[f0:f1]):
            continue
        r0 = int(rx_start) + c0 - margin
        if r0 < 0 or r0 + chunk + 2 * margin > len(rx):
            continue
        x = to_baseband(xc)
        Px = np.abs(np.fft.fft(x)) ** 2
        fx = np.fft.fftfreq(len(x), 1.0 / BB_RATE)
        fbar = np.sum(Px * fx) / np.sum(Px)
        if math.sqrt(np.sum(Px * (fx - fbar) ** 2) / np.sum(Px)) < 100.0:
            continue  # a (near) tone: its delay is ambiguous, its clock offset is a frequency offset
        y = to_baseband(rx[r0: r0 + chunk + 2 * margin])
        tt = np.arange(len(y)) / BB_RATE
        y = y * np.exp(-2j * np.pi * cfo_hz * tt)
        lag, mag = _fine_lag(y, x, margin // BB_DECIM)
        if lag is None or mag <= 0:
            continue
        li = int(round(lag))
        ex = float(np.sum(np.abs(x) ** 2))
        ey = float(np.sum(np.abs(y[li: li + len(x)]) ** 2))
        coh2 = min(mag * mag / max(ex * ey, 1e-30), 0.999)
        ts.append(c0 + chunk / 2)
        ds.append(r0 + lag * BB_DECIM - c0)
        ws.append(coh2 / (1.0 - coh2))  # the chunk's SNR: a delay reading's variance ~ 1/SNR
    return np.array(ts), np.array(ds), np.array(ws)


def fit_span(tx_span, rx, r_tx0, eps, taps=16, block_ms=50.0, margin_s=0.25, edge_s=0.03):
    """Fit RX = g_blk * (h (x) TX) around one TX span placed at RX index r_tx0 (coarse, +-1 ms), with
    the session's clock offset eps. Returns the per-sample (4 kHz baseband) in-band powers of the
    residual (noise, DOF-corrected), the fitted signal and the TX, the validity mask, the block gains,
    the TX on the RX timeline (48 kHz) and the placement; None when the span is too short."""
    margin = int(margin_s * SR)
    edge = int(edge_s * SR)
    L = len(tx_span)
    a0 = max(int(r_tx0 - margin - edge), 0)
    a1 = min(int(r_tx0 + L * (1 + eps) + margin + edge), len(rx))
    y48 = rx[a0:a1].copy()
    if y48.size < 4 * WIN_BB * BB_DECIM:
        return None
    zero = _zero_runs(y48, 48)                       # keyed receiver: digital silence
    dc = float(np.mean(y48[~zero])) if np.any(~zero) else 0.0
    y48[~zero] -= dc
    # fine start: one coherent search on the first ~1.5 s
    n_first = min(L, int(1.5 * SR))
    x_first = to_baseband(tx_span[:n_first])
    pre = int(r_tx0 - a0)
    y_first = to_baseband(y48[: pre + n_first + 2 * edge])
    lag, cfo, coh = _coherent_search(y_first, x_first, pre // BB_DECIM, max_lag=3)
    lagf, _ = _fine_lag(y_first * np.exp(-2j * np.pi * cfo * np.arange(len(y_first)) / BB_RATE),
                        x_first, lag)
    # RX index of TX sample s (the lag is the first 1.5 s's mean delay: back it to the start)
    d0 = a0 + (lagf if lagf is not None else lag) * BB_DECIM - eps * n_first / 2.0
    # TX on the RX timeline
    src = np.zeros(L + 2 * SR)
    src[SR: SR + L] = tx_span
    n_rx = np.arange(a0, a1, dtype=np.float64)
    u = (n_rx - d0) / (1.0 + eps) + SR
    x48 = frac_interp(src, u)
    y = to_baseband(y48)
    x = to_baseband(x48)
    n = min(len(y), len(x))
    y, x = y[:n], x[:n]
    valid = ~_decimate_mask(zero, n)
    ebb = int(edge / BB_DECIM)
    valid[:ebb] = False
    valid[n - ebb:] = False
    t = np.arange(n) / BB_RATE
    # frequency offset: coarse from the search, refined by the block phases' slope
    f_off = cfo
    blk_n = max(int(block_ms * BB_RATE / 1000.0), 8) if block_ms > 0 else n
    cfo_blk = int(0.05 * BB_RATE)  # 50 ms phase blocks, whatever the fit's block
    for _ in range(2):
        z = y * np.conj(x * np.exp(2j * np.pi * f_off * t))
        nb = int(math.ceil(n / cfo_blk))
        idx = np.minimum(np.arange(n) // cfo_blk, nb - 1)
        cb = np.bincount(idx, weights=(z.real * valid), minlength=nb) + \
            1j * np.bincount(idx, weights=(z.imag * valid), minlength=nb)
        wb = np.abs(cb)
        keep = wb > 0.05 * (wb.max() if wb.size else 0)
        if keep.sum() >= 3:
            tb = (np.arange(nb) + 0.5) * cfo_blk / BB_RATE
            ph = np.unwrap(np.angle(cb[keep]))
            ww = wb[keep]
            tk = tb[keep]
            tmw = np.sum(ww * tk) / np.sum(ww)
            slope = np.sum(ww * (tk - tmw) * (ph - np.sum(ww * ph) / np.sum(ww))) / \
                np.sum(ww * (tk - tmw) ** 2)
            f_off += slope / (2 * np.pi)
    xs = x * np.exp(2j * np.pi * f_off * t)
    # ALS fit: y = g_blk * (C h)
    K = taps
    lags = np.arange(-(K // 2), K - K // 2)
    C = np.zeros((n, K), dtype=complex)
    for j, l in enumerate(lags):
        if l >= 0:
            C[l:, j] = xs[: n - l]
        else:
            C[: n + l, j] = xs[-l:]
    nb = int(math.ceil(n / blk_n))
    bidx = np.minimum(np.arange(n) // blk_n, nb - 1)
    g = np.ones(nb, dtype=complex)
    vw = valid.astype(np.float64)
    active = np.zeros(nb, dtype=bool)
    den = np.zeros(nb)
    for it in range(4):
        gv = g[bidx]
        A = C[valid] * gv[valid, None]
        h = np.linalg.lstsq(A, y[valid], rcond=None)[0]
        s0 = C @ h
        num = np.bincount(bidx, weights=(np.conj(s0) * y).real * vw, minlength=nb) + \
            1j * np.bincount(bidx, weights=(np.conj(s0) * y).imag * vw, minlength=nb)
        den = np.bincount(bidx, weights=np.abs(s0) ** 2 * vw, minlength=nb)
        active = den > 1e-3 * (den.max() if den.size else 0)
        if block_ms <= 0 or active.sum() < 1:
            break
        g = np.ones(nb, dtype=complex)
        g[active] = num[active] / den[active]
        ia = np.flatnonzero(active)
        for k in np.flatnonzero(~active):  # nearest active block's gain
            g[k] = g[ia[np.argmin(np.abs(ia - k))]]
        scale = math.sqrt(np.sum(den[active] * np.abs(g[active]) ** 2) / np.sum(den[active]))
        g /= scale
        h = h * scale
    s_fit = g[bidx] * (C @ h)
    res = (y - s_fit) * valid
    # DOF correction: removed dimensions per block, each worth the residual's in-band noise density
    # seen through the TX spectrum (q, per baseband sample, reference-weighted)
    nvalid = np.bincount(bidx, weights=vw, minlength=nb)
    eg = den * np.abs(g) ** 2
    lev_h = np.where(active, K * eg / max(np.sum(eg[active]), 1e-30), 0.0)
    removed = lev_h + (active.astype(float) if block_ms > 0 else 0.0)
    R = np.fft.fft(res)
    X = np.fft.fft(xs * valid)
    fgrid = np.fft.fftfreq(n, 1.0 / BB_RATE) + BB_CENTER_HZ
    Se = np.abs(R) ** 2 / max(np.sum(vw), 1)
    k_sm = max(int(20.0 / (BB_RATE / n)), 1)       # ~20 Hz smoothing of the residual's PSD
    if k_sm > 1:
        Se = np.convolve(np.concatenate([Se[-k_sm:], Se, Se[:k_sm]]), np.ones(k_sm) / k_sm,
                         mode="same")[k_sm:-k_sm]
    Wx = np.abs(X) ** 2
    q = float(np.sum(Wx * ref_mag(fgrid) ** 2 * Se) / max(np.sum(Wx), 1e-30))
    add = np.where(nvalid > 0, removed * q / np.maximum(nvalid, 1), 0.0)[bidx]
    res_ref = ref_weight_bb(res)
    sig_ref = ref_weight_bb(s_fit)
    tx_ref = ref_weight_bb(x * valid)
    noise_ps = (np.abs(res_ref) ** 2 + add) / 2.0         # real in-band power per sample
    sig_ps = (np.abs(sig_ref) ** 2 - add) / 2.0
    tx_ps = np.abs(tx_ref) ** 2 / 2.0
    gpow = np.abs(g[bidx]) ** 2
    return {"a0": a0, "a1": a1, "d0": d0, "n": n, "valid": valid, "noise_ps": noise_ps, "sig_ps": sig_ps,
            "tx_ps": tx_ps, "gpow": gpow, "x48": x48, "f_off": f_off, "dc": dc, "g": g, "eg": eg,
            "nvalid": nvalid, "bidx": bidx, "active": active, "q": q, "L": L}


class Session:
    def __init__(self, args):
        self.args = args
        self.tx = load_f32(args.tx)
        self.rx = load_f32(args.rx)
        self.bursts = tx_bursts(self.tx, args.min_gap_s)
        self.notes = []

    # ---- 1. location
    def locate_all(self):
        a = self.args
        lead = int(0.3 * SR)
        search_from = 0
        found = []
        for bi, (s, e) in enumerate(self.bursts):
            x_all = to_baseband(self.tx[s:e])
            hit = None
            for span_s in (90.0, None):  # the next ~90 s first, then the rest of the recording
                w0 = max(search_from - lead, 0)
                w1 = len(self.rx) if span_s is None else min(len(self.rx), w0 + int(span_s * SR) + (e - s))
                if w1 - w0 < (e - s):
                    break
                y_win = to_baseband(self.rx[w0:w1])
                stat = _block_search(y_win, x_all)
                if stat.size == 0:
                    continue
                top = float(stat.max())
                # local maxima (over +-5 ms) within 80 % of the best: the earliest is the copy (a
                # resend is the same samples)
                k = 20
                padded = np.concatenate([np.full(k, -1.0), stat, np.full(k, -1.0)])
                win_max = np.max(np.lib.stride_tricks.sliding_window_view(padded, 2 * k + 1), axis=1)
                pk = np.flatnonzero((stat >= 0.8 * top) & (stat >= win_max))
                hit = (w0 + int(pk[0]) * BB_DECIM, top)
                # coherent verification on the burst's last (up to) 1.5 s, and the frequency offset
                seg_len = min(e - s, int(1.5 * SR))
                r0 = hit[0] + (e - s - seg_len)
                a0 = r0 - lead
                if a0 < 0 or a0 + seg_len + 2 * lead > len(self.rx):
                    hit = None
                    continue
                x_bb = to_baseband(self.tx[e - seg_len: e])
                y_bb = to_baseband(self.rx[a0: a0 + seg_len + 2 * lead])
                lag, cfo, coh = _coherent_search(y_bb, x_bb, lead // BB_DECIM, max_lag=4)
                if coh >= a.min_coherence:
                    hit = {"rx_start": int(a0 + lag * BB_DECIM - (e - s - seg_len)), "cfo_hz": cfo,
                           "coherence": coh}
                    break
                hit = {"fail": coh}
                if span_s is None:
                    break
            if isinstance(hit, dict) and "rx_start" in hit:
                found.append(hit)
                search_from = int(hit["rx_start"] + (e - s) * 0.9)
            else:
                found.append(None)
                why = f"best coherence {hit['fail']:.3f}" if isinstance(hit, dict) else "no match"
                self.notes.append(f"burst {bi} ({(e - s) / SR:.2f} s): not found in RX ({why})")
        self.loc = found

    # ---- 2. clock ratio
    def clock_ratio(self):
        a = self.args
        if a.ppm is not None:
            self.eps = a.ppm * 1e-6
            self.notes.append(f"clock ratio forced: {a.ppm:+.2f} ppm")
            return
        num = den = 0.0
        npts = 0
        for (s, e), loc in zip(self.bursts, self.loc):
            if loc is None:
                continue
            # 0.5 s chunks; a short burst (a control frame, a tone ACK) in thirds down to 0.1 s, so a
            # direction that sends only short bursts still reads its clock
            chunk_s = max(0.1, min(0.5, (e - s) / (3.0 * SR)))
            ts, ds, ws = span_delays(self.tx[s:e], self.rx, loc["rx_start"], loc["cfo_hz"], chunk_s)
            if len(ts) < 2:
                continue
            tm, dm = np.sum(ws * ts) / np.sum(ws), np.sum(ws * ds) / np.sum(ws)
            num += float(np.sum(ws * (ts - tm) * (ds - dm)))
            den += float(np.sum(ws * (ts - tm) ** 2))
            npts += len(ts)
        if den <= 0:
            self.eps = 0.0
            self.notes.append("clock ratio: no burst long enough to measure; assumed 0 ppm")
        else:
            self.eps = num / den
        self.clock_points = npts

    # ---- 3-5. per-burst fit and noise
    def analyse_burst(self, bi):
        a = self.args
        s, e = self.bursts[bi]
        loc = self.loc[bi]
        eps = self.eps
        L = e - s
        fit = fit_span(self.tx[s:e], self.rx, loc["rx_start"], eps, a.taps, a.block_ms, a.margin_s)
        if fit is None:
            return None
        a0, d0, n, valid, x48 = fit["a0"], fit["d0"], fit["n"], fit["valid"], fit["x48"]
        noise_ps, sig_ps, tx_ps, gpow = fit["noise_ps"], fit["sig_ps"], fit["tx_ps"], fit["gpow"]
        f_off, dc, g, eg, q = fit["f_off"], fit["dc"], fit["g"], fit["eg"], fit["q"]
        nvalid, bidx, active = fit["nvalid"], fit["bidx"], fit["active"]
        # windows and their labels (TX on the RX timeline)
        nw = min(n // WIN_BB, len(x48) // (WIN_BB * BB_DECIM))
        A_pk = float(np.max(np.abs(self.tx[s:e])))
        pep = A_pk * A_pk / 2.0
        x48w = x48[: nw * WIN_BB * BB_DECIM].reshape(nw, WIN_BB * BB_DECIM)
        w_peak = np.max(np.abs(x48w), axis=1)
        w_pow = np.mean(x48w ** 2, axis=1)
        w_valid = valid[: nw * WIN_BB].reshape(nw, WIN_BB)
        w_vcount = w_valid.sum(axis=1)
        w_noise = np.where(w_vcount > 0, (noise_ps[: nw * WIN_BB].reshape(nw, WIN_BB) * w_valid).sum(1)
                           / np.maximum(w_vcount, 1), np.nan)
        w_tx = (tx_ps[: nw * WIN_BB].reshape(nw, WIN_BB)).mean(axis=1)
        w_g = gpow[: nw * WIN_BB].reshape(nw, WIN_BB).mean(axis=1)
        w_ok = w_vcount >= WIN_BB // 2
        labels = _label_windows(w_peak, w_pow, A_pk, s_rel=(d0 - a0) / (WIN_BB * BB_DECIM),
                                e_rel=(d0 - a0 + L * (1 + eps)) / (WIN_BB * BB_DECIM))
        med = np.nanmedian(w_noise[w_ok]) if np.any(w_ok) else np.nan
        foreign = w_ok & (w_noise > 10.0 * med)
        w_ok &= ~foreign
        in_burst = np.array([lab not in ("pre", "post") for lab in labels])
        act = w_ok & in_burst
        # burst-level quantities over the burst's span (pre/post excluded)
        S_rx = float(np.sum(sig_ps[: nw * WIN_BB].reshape(nw, WIN_BB)[act] *
                            w_valid[act]))
        S_tx = float(np.sum(tx_ps[: nw * WIN_BB].reshape(nw, WIN_BB)[act] * w_valid[act]))
        gain = S_rx / S_tx if S_tx > 0 else float("nan")
        N_rx = float(np.nanmean(w_noise[act])) if np.any(act) else float("nan")
        quiet = w_ok & np.array([lab in ("pre", "post", "gap") for lab in labels])
        N_quiet = float(np.nanmean(w_noise[quiet])) if np.any(quiet) else float("nan")
        active_win = act & (w_peak > 1e-3 * A_pk)
        w_sig = (sig_ps[: nw * WIN_BB].reshape(nw, WIN_BB) * w_valid).sum(1) / np.maximum(w_vcount, 1)
        rms_act = math.sqrt(float(np.mean(w_pow[active_win]))) if np.any(active_win) else float("nan")
        crest = (A_pk / rms_act) / math.sqrt(2.0) if rms_act > 0 else float("nan")
        tx_level = db(float(np.mean(w_tx[active_win])) / pep) if np.any(active_win) else float("nan")
        truth = db(pep * gain / N_rx) - PEP_OVER_CHANNEL_DB if gain > 0 and N_rx > 0 else float("nan")
        res_d = {
            "burst": bi, "tx_start": s, "tx_len": L, "rx_start": float(d0), "rx_start_s": d0 / SR,
            "dur_s": L / SR, "peak": A_pk, "crest": crest,
            "crest_db": 20 * math.log10(crest) if crest > 0 else float("nan"),
            "tx_level_db": tx_level, "gain_db": db(gain), "noise_dbfs": db(N_rx),
            "signal_dbfs": db(float(np.mean(w_sig[active_win]))) if np.any(active_win) else float("nan"),
            "quiet_noise_dbfs": db(N_quiet), "truth_db": truth, "cfo_hz": f_off,
            "coherence": loc["coherence"], "dc": dc,
            "gain_wander_db": _gain_wander(g, eg, nvalid, noise_ps, bidx, active, a.block_ms),
            "fit_snr_db": db(S_rx / max(np.sum(w_valid[act]), 1) / N_rx) if N_rx > 0 else float("nan"),
            "foreign_windows": int(foreign.sum()), "dof_q": q,
        }
        # spans and level bins: noise relative to the burst's quiet noise
        spans = {}
        for lab in ("pre", "chirp", "gap", "training", "data", "post"):
            m = w_ok & np.array([x_ == lab for x_ in labels])
            if np.any(m):
                spans[lab] = {"n_win": int(m.sum()), "noise_dbfs": db(float(np.nanmean(w_noise[m]))),
                              "tx_level_db": db(float(np.mean(w_tx[m])) / pep) if lab not in
                              ("pre", "post", "gap") else float("-inf")}
        lvl = {}
        w_lvl = np.array([db(v / pep) if v > 0 else -200.0 for v in w_tx])
        for lo, hi, name in LEVEL_BINS:
            m = act & (w_peak > 1e-3 * A_pk) & (w_lvl > lo) & (w_lvl <= hi)
            if np.any(m):
                lvl[name] = {"n_win": int(m.sum()), "noise_dbfs": db(float(np.nanmean(w_noise[m])))}
        res_d["spans"] = spans
        dmask = np.array([x_ == "data" for x_ in labels]) & (w_pow > 0)
        ce = bool(np.any(dmask)) and float(np.median(w_peak[dmask] ** 2 / w_pow[dmask])) < 2.6
        res_d["shape"] = ("chirp+" if "chirp" in labels else "") + ("const-env" if ce else "multi-carrier")
        res_d["levels"] = lvl
        # per-window arrays kept for frame windows (RX index of window start)
        res_d["_w_start"] = a0 + np.arange(nw) * WIN_BB * BB_DECIM
        res_d["_w_noise"] = w_noise
        res_d["_w_ok"] = w_ok
        res_d["_w_g"] = w_g
        res_d["_act"] = act
        res_d["_pep"] = pep
        res_d["_gain"] = gain
        res_d["rx_end"] = float(d0 + L * (1 + eps))
        return res_d

    def window_truth(self, b, r0, r1):
        """Truth over RX [r0, r1) of burst b (windows inside the burst only)."""
        ws = b["_w_start"]
        m = b["_act"] & (ws >= r0 - WIN_BB * BB_DECIM / 2) & (ws + WIN_BB * BB_DECIM <= r1 + WIN_BB * BB_DECIM / 2)
        if m.sum() < 5:
            return float("nan"), 0.0
        nz = float(np.nanmean(b["_w_noise"][m]))
        gw = float(np.mean(b["_w_g"][m]))
        val = db(b["_pep"] * b["_gain"] * gw / nz) - PEP_OVER_CHANNEL_DB if nz > 0 else float("nan")
        return val, m.sum() * WIN_BB / BB_RATE


def _sweep_frames(x, frame=960):
    """Per 20 ms frame: does it carry a chirp (constant envelope, its frequency moving steadily from
    frame to frame)? A chirp's correlation peak moves with any residual frequency error (delay-Doppler
    coupling: 0.05 Hz moves a 4800 Hz/s chirp's delay by 10 us), so chirp frames are kept out of the
    clock-offset fit. 16-FSK (constant envelope, frequency hopping) is not a sweep."""
    nf = len(x) // frame
    out = np.zeros(nf, dtype=bool)
    if nf < 3:
        return out
    fr = x[: nf * frame].reshape(nf, frame)
    pw = np.mean(fr ** 2, axis=1)
    pk = np.max(np.abs(fr), axis=1)
    ce = (pw > 1e-6 * max(pw.max(), 1e-30)) & (pk * pk < 2.6 * np.maximum(pw, 1e-30))
    fpk = np.argmax(np.abs(np.fft.rfft(fr * np.hanning(frame), axis=1)), axis=1) * (SR / frame)
    d = np.diff(fpk)
    for i in range(1, nf - 1):
        if ce[i] and ce[i - 1] and ce[i + 1]:
            a_, b_ = d[i - 1], d[i]
            if 5.0 <= abs(a_) <= 250.0 and 5.0 <= abs(b_) <= 250.0 and a_ * b_ > 0:
                out[i - 1: i + 2] = True
    return out


def _gain_wander(g, eg, nvalid, noise_ps, bidx, active, block_ms):
    """The sd (dB) of the block gains |g_b|^2 over blocks whose own fit is precise (block energy SNR
    >= 30 dB: noise alone scatters such a gain by <= ~0.2 dB). 0 for a static fit, NaN if none."""
    if block_ms <= 0:
        return 0.0
    nps = np.bincount(bidx, weights=noise_ps, minlength=len(g)) * 2.0  # complex-baseband units
    good = active & (nvalid > 0) & (eg >= 1000.0 * np.maximum(nps, 1e-30))
    if good.sum() < 2:
        return float("nan")
    return float(np.std(10 * np.log10(np.abs(g[good]) ** 2)))


def _zero_runs(x, min_run):
    z = x == 0.0
    if not np.any(z):
        return z
    d = np.diff(np.concatenate([[0], z.astype(np.int8), [0]]))
    st, en = np.flatnonzero(d == 1), np.flatnonzero(d == -1)
    out = np.zeros(len(x), dtype=bool)
    for a_, b_ in zip(st, en):
        if b_ - a_ >= min_run:
            out[a_:b_] = True
    return out


def _decimate_mask(mask48, n_bb, dilate_s=0.02):
    """A 48 kHz invalid mask on the baseband grid, dilated (the band filter rings off a silence edge)."""
    nb = min(n_bb, -(-len(mask48) // BB_DECIM))
    pad = np.zeros(nb * BB_DECIM, dtype=bool)
    pad[: len(mask48)] = mask48[: nb * BB_DECIM]
    m = pad.reshape(nb, BB_DECIM).any(axis=1)
    out = np.zeros(n_bb, dtype=bool)
    out[:nb] = m
    k = int(dilate_s * BB_RATE)
    if k > 0 and out.any():
        c = np.convolve(out.astype(np.float64), np.ones(2 * k + 1), mode="same")
        out = c > 0
    return out


def _label_windows(w_peak, w_pow, A, s_rel, e_rel):
    """pre / chirp / gap / training / data / post per 10 ms window, from the TX on the RX timeline."""
    nw = len(w_peak)
    silent = w_peak <= 1e-3 * A
    labels = ["data"] * nw
    for i in range(nw):
        if i + 1 <= s_rel:
            labels[i] = "pre"
        elif i >= e_rel:
            labels[i] = "post"
        elif silent[i]:
            labels[i] = "gap"
    # active runs between silences inside the burst
    runs, i = [], 0
    while i < nw:
        if labels[i] == "data":
            j = i
            while j < nw and labels[j] == "data":
                j += 1
            runs.append((i, j))
            i = j
        else:
            i += 1
    crest = np.where(w_pow > 0, w_peak ** 2 / np.maximum(w_pow, 1e-30), np.inf)
    last_chirp = -1
    for ri, (i, j) in enumerate(runs):
        dur = (j - i) * WIN_BB / BB_RATE
        if any(abs(dur - c) <= 0.06 * c + 0.02 for c in CHIRP_DURATIONS_S) and \
                np.median(crest[i:j]) < 2.6:
            for k in range(i, j):
                labels[k] = "chirp"
            last_chirp = ri
    if 0 <= last_chirp < len(runs) - 1:
        i, j = runs[last_chirp + 1]
        ntr = int(round(TRAINING_SAMPLES / (WIN_BB * BB_DECIM)))
        for k in range(i, min(j, i + ntr)):
            labels[k] = "training"
    return labels


# ----------------------------------------------------------------------------------------- frames

def place_frames(frames, bursts, max_lat_s):
    """Assign each decoded frame to the burst it came from. Returns the placement method."""
    ends = np.array([b["rx_end"] for b in bursts])
    starts = np.array([b["rx_start"] for b in bursts])
    # A tone ACK carries no frame: a frame decoded late (after the same sender's tone ACK began) came
    # from the burst before it
    carries = np.array([not str(b.get("tx_label", "")).startswith("tone ACK") for b in bursts])
    exact = [f for f in frames if f.get("rx_sample") is not None]
    if exact and len(exact) == len(frames):
        for f in frames:
            r = float(f["rx_sample"])
            k = int(np.searchsorted(starts, r, side="right")) - 1
            # ... and a frame completes no sooner than MIN_FRAME_S into its burst
            while k >= 0 and (not carries[k] or r - starts[k] < MIN_FRAME_S * SR):
                k -= 1
            f["burst_pos"] = k if k >= 0 and r - ends[k] <= max_lat_s * SR else None
            f["deliver_rx"] = r
        return "rx_sample"
    # Fallback: 1 s UTC stamps. Fit t0 so that frame RX time = utc - t0 follows a burst end.
    ts = np.array([f["t_utc"] if f["t_utc"] is not None else np.nan for f in frames])
    ok = np.isfinite(ts)
    if not np.any(ok) or len(bursts) == 0:
        for f in frames:
            f["burst_pos"] = None
        return "none"
    e_s = ends / SR
    best, best_t0 = -1, None
    lo, hi = float(np.nanmin(ts) - e_s.max() - 5), float(np.nanmax(ts) - e_s.min() + 5)
    for t0 in np.arange(lo, hi, 0.05):
        r = ts[ok] - t0  # seconds (frame delivered in [r, r+1))
        k = np.searchsorted(e_s, r + 1.0, side="right") - 1
        good = (k >= 0) & (r - e_s[np.maximum(k, 0)] <= max_lat_s)
        score = int(good.sum())
        if score > best:
            best, best_t0 = score, t0
    for f, t in zip(frames, ts):
        if not np.isfinite(t):
            f["burst_pos"] = None
            continue
        r = t - best_t0
        k = int(np.searchsorted(e_s, r + 1.0, side="right")) - 1
        f["burst_pos"] = k if k >= 0 and r - e_s[k] <= max_lat_s else None
        f["deliver_rx"] = (r + 0.5) * SR
    return f"approx (1 s UTC stamps, {best}/{int(ok.sum())} frames placed)"


def frame_kind(f):
    wf = f.get("wf")
    if wf is None:
        src = f.get("snr_source") or ""
        wf = "MC-DPSK" if src.startswith("mcdpsk") else ("OFDM" if src.startswith("ofdm") else "?")
    elif wf != "OFDM":
        wf = "MC-DPSK " + wf
    return f"{wf} {f.get('frame_type') or '?'}"


# ----------------------------------------------------------------------------------------- report

def fmt(v, w=6, p=1):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "-".rjust(w)
    return f"{v:{w}.{p}f}"


def run(args):
    ses = Session(args)
    if not ses.bursts:
        sys.exit("no bursts in the TX recording")
    ses.locate_all()
    ses.clock_ratio()
    bursts = []
    for bi in range(len(ses.bursts)):
        if ses.loc[bi] is None:
            continue
        b = ses.analyse_burst(bi)
        if b is not None and math.isfinite(b["truth_db"]):
            bursts.append(b)
    bursts.sort(key=lambda b_: b_["rx_start"])  # RX order (a resend can stand in for a lost original)
    out = sys.stdout
    print(f"rig_snr_truth: TX {args.tx} ({len(ses.tx) / SR:.1f} s, {len(ses.bursts)} bursts), "
          f"RX {args.rx} ({len(ses.rx) / SR:.1f} s)", file=out)
    print(f"  bursts located {sum(1 for l in ses.loc if l)}/{len(ses.bursts)}, analysed {len(bursts)}; "
          f"clock TX->RX {ses.eps * 1e6:+.2f} ppm; fit {args.taps} complex taps (4 kHz), "
          f"block {args.block_ms:g} ms; reference noise bandwidth {REF_NOISE_BW_HZ:.1f} Hz", file=out)
    if args.dial_db is not None:
        print(f"  dial {args.dial_db:g} dB" + (f", predicted channel SNR {args.predicted_db:g} dB"
                                               if args.predicted_db is not None else ""), file=out)
    for n_ in ses.notes:
        print(f"  note: {n_}", file=out)
    # sender labels
    labels = {}
    if args.tx_diag:
        labels = _label_bursts(ses.bursts, tx_records(read_journal(args.tx_diag)))
    for b in bursts:
        b["tx_label"] = labels.get(b["burst"], b["shape"])
    print("\nPER BURST (truth = channel SNR from the recordings; noise per span relative to the burst's "
          "quiet noise, dB)", file=out)
    print("  #  rx_s    dur  tx_label                 peak  CF_dB  lvl_dB  gain_dB  cfo_Hz  coh   "
          "N_dBFS  truth   pre  chirp   gap train  data  post  wander", file=out)
    for b in bursts:
        q = b["quiet_noise_dbfs"]
        sp = b["spans"]

        def rel(k):
            return sp[k]["noise_dbfs"] - q if k in sp and math.isfinite(q) else float("nan")
        lab = labels.get(b["burst"], b["shape"])
        print(f"{b['burst']:3d} {b['rx_start_s']:6.1f} {b['dur_s']:5.2f}  {lab[:22]:22s} "
              f"{b['peak']:5.3f} {fmt(b['crest_db'], 6, 2)} {fmt(b['tx_level_db'], 7, 2)} "
              f"{fmt(b['gain_db'], 8, 2)} {fmt(b['cfo_hz'], 7, 2)} {b['coherence']:.3f} "
              f"{fmt(b['noise_dbfs'], 7, 2)} {fmt(b['truth_db'], 6, 2)} "
              f"{fmt(rel('pre'), 5, 2)} {fmt(rel('chirp'), 6, 2)} {fmt(rel('gap'), 5, 2)} "
              f"{fmt(rel('training'), 5, 2)} {fmt(rel('data'), 5, 2)} {fmt(rel('post'), 5, 2)} "
              f"{fmt(b['gain_wander_db'], 6, 2)}", file=out)
    # span/level summary across bursts
    print("\nNOISE BY SPAN TYPE AND TX LEVEL (power mean over bursts of the noise relative to each "
          "burst's quiet noise; a fixed noise floor reads 0 everywhere)", file=out)
    for key, names in (("spans", ("pre", "chirp", "gap", "training", "data", "post")),
                       ("levels", tuple(n for _, _, n in LEVEL_BINS))):
        for name in names:
            vals = [b[key][name]["noise_dbfs"] - b["quiet_noise_dbfs"] for b in bursts
                    if name in b[key] and math.isfinite(b["quiet_noise_dbfs"])]
            nwin = sum(b[key][name]["n_win"] for b in bursts if name in b[key])
            if vals:
                lin = 10 * math.log10(np.mean([10 ** (v / 10) for v in vals]))
                sd = float(np.std(vals)) if len(vals) > 1 else float("nan")
                lv = [b[key][name].get("tx_level_db", float("nan")) for b in bursts if name in b[key]]
                lv = [v for v in lv if math.isfinite(v)]
                lvs = f", TX level {np.mean(lv):6.2f} dB re A^2/2" if lv else ""
                kind = "span " if key == "spans" else "level"
                print(f"  {kind} {name:9s}: {lin:+6.2f} dB (sd {fmt(sd, 4, 2)} over {len(vals)} bursts, "
                      f"{nwin * 10} ms){lvs}", file=out)
    if len(bursts) >= 3:
        sx = np.array([b["signal_dbfs"] for b in bursts])
        ny = np.array([b["noise_dbfs"] for b in bursts])
        if np.ptp(sx) > 0.5:
            slope = float(np.polyfit(sx, ny, 1)[0])
            print(f"  across bursts: noise vs received signal level slope {slope:+.3f} dB/dB over a "
                  f"{np.ptp(sx):.1f} dB signal range (0 = fixed noise floor, 1 = noise follows signal)",
                  file=out)
        else:
            print(f"  across bursts: received signal level spans only {np.ptp(sx):.2f} dB; "
                  f"noise sd {np.std(ny):.2f} dB", file=out)
    # frames
    frames = rx_frames(read_journal(args.rx_diag)) if args.rx_diag else []
    rows = []
    if frames:
        method = place_frames(frames, bursts, args.max_latency_s)
        print(f"\nPER DECODED FRAME (placement: {method}; frame truth = its burst since the previous "
              "frame delivered from it)", file=out)
        print("  rx_s   burst kind                         modem  status    est   truth_f truth_b  "
              "diff_f  diff_b  win_s", file=out)
        last_deliver = {}
        for f in frames:
            k = f.get("burst_pos")
            if k is None:
                continue
            b = bursts[k]
            r_end = min(f["deliver_rx"], b["rx_end"])
            r_beg = max(last_deliver.get(k, b["rx_start"]), b["rx_start"])
            tf, win = ses.window_truth(b, r_beg, r_end)
            if not math.isfinite(tf) or win < 0.2:
                tf, win = b["truth_db"], b["dur_s"]
            last_deliver[k] = max(r_end, last_deliver.get(k, b["rx_start"]))
            cd = f.get("channel_db")
            row = {"rx_s": f["deliver_rx"] / SR, "burst": b["burst"], "kind": frame_kind(f),
                   "channel_db": cd, "ch_status": f.get("ch_status"), "ch_est_db": f.get("ch_est_db"),
                   "truth_frame_db": tf, "truth_burst_db": b["truth_db"], "win_s": win,
                   "diff_frame_db": (cd - tf) if cd is not None else None,
                   "diff_burst_db": (cd - b["truth_db"]) if cd is not None else None,
                   "snr_db": f.get("snr_db"), "snr_source": f.get("snr_source"), "evm_db": f.get("evm_db")}
            rows.append(row)
            print(f"{row['rx_s']:7.1f} {b['burst']:4d}  {row['kind'][:28]:28s} {fmt(cd, 6, 1)}  "
                  f"{(row['ch_status'] or '-')[:8]:8s} {fmt(row['ch_est_db'], 5, 1)}  "
                  f"{fmt(tf, 7, 2)} {fmt(b['truth_db'], 7, 2)}  {fmt(row['diff_frame_db'], 6, 2)}  "
                  f"{fmt(row['diff_burst_db'], 6, 2)}  {win:5.2f}", file=out)
        unplaced = sum(1 for f in frames if f.get("burst_pos") is None)
        if unplaced:
            print(f"  ({unplaced} frame(s) not placed on an analysed burst)", file=out)
    # summary
    print("\nSUMMARY", file=out)
    tb = np.array([b["truth_db"] for b in bursts])
    if tb.size == 0:
        print("  no burst analysed", file=out)
        return bursts, rows, ses
    print(f"  burst truth: mean {tb.mean():.2f} dB, sd {tb.std():.2f}, range {tb.min():.2f}..{tb.max():.2f} "
          f"({len(tb)} bursts)", file=out)
    if args.dial_db is not None:
        print(f"  burst truth - dial: mean {tb.mean() - args.dial_db:+.2f} dB, max |dev| "
              f"{np.max(np.abs(tb - args.dial_db)):.2f} dB", file=out)
    if rows:
        tf = np.array([r["truth_frame_db"] for r in rows])
        if args.dial_db is not None:
            print(f"  frame truth - dial: mean {tf.mean() - args.dial_db:+.2f} dB, max |dev| "
                  f"{np.max(np.abs(tf - args.dial_db)):.2f} dB ({len(tf)} frames)", file=out)
        kinds = sorted(set(r["kind"] for r in rows))
        print("  modem channel_db - frame truth, by frame kind:", file=out)
        for kd in kinds:
            d = [r["diff_frame_db"] for r in rows if r["kind"] == kd and r["diff_frame_db"] is not None]
            st = sorted(set(r["ch_status"] or "-" for r in rows if r["kind"] == kd))
            if d:
                print(f"    {kd:30s} n {len(d):3d}  mean {np.mean(d):+6.2f}  sd {np.std(d):5.2f}  "
                      f"min {np.min(d):+6.2f}  max {np.max(d):+6.2f}  status {','.join(st)}", file=out)
    if args.json:
        js = {"tx": args.tx, "rx": args.rx, "clock_ppm": ses.eps * 1e6, "dial_db": args.dial_db,
              "predicted_db": args.predicted_db, "notes": ses.notes,
              "bursts": [{k: v for k, v in b.items() if not k.startswith("_")} for b in bursts],
              "frames": rows}
        with open(args.json, "w") as fh:
            json.dump(js, fh, indent=1, default=float)
        print(f"  json: {args.json}", file=out)
    return bursts, rows, ses


def _label_bursts(bursts, txr):
    """Sender frame.tx / tone_ack.tx records -> TX bursts, in order, by length (a record's `samples` is
    its burst; a data burst has no record and is skipped over)."""
    out, j = {}, 0
    for bi, (s, e) in enumerate(bursts):
        L = e - s
        for jj in range(j, min(j + 4, len(txr))):
            ns = txr[jj].get("samples")
            if ns and L <= ns + 0.01 * SR and L >= ns - 0.35 * SR:
                r = txr[jj]
                if r["event"] == "tone_ack.tx":
                    out[bi] = f"tone ACK {r.get('symbol_ms', '?')} ms"
                else:
                    out[bi] = f"{r.get('waveform', '')} {r.get('mod', '')} {r.get('rate', '')}".strip()
                j = jj + 1
                break
    return out


# ----------------------------------------------------------------------------------------- selftest

def selftest():
    rc = 0
    for dial, clock_tol_ppm in ((10.0, 5.0), (25.0, 1.0)):
        rc |= _selftest_one(dial, clock_tol_ppm)
    return rc


def _selftest_one(dial, clock_tol_ppm):
    """Synthetic known truth: chirp/gap/chirp/training/data bursts and noise-like OFDM-ish bursts at a
    0.5 peak, through a tilted FIR channel with gain, delay, a 37 ppm clock offset and a 7.3 Hz
    frequency offset, plus white noise sized on the in-band convention. The tool must read the dial
    (each burst's truth within 0.25 dB) and the clock offset (within clock_tol_ppm: the delay readings'
    noise; the noise-like bursts ride ~10 dB under the dial)."""
    rng = np.random.default_rng(7)
    t = np.arange(int(0.5 * SR)) / SR
    chirp = np.sin(2 * np.pi * (300 * t + 0.5 * (2400 / 0.5) * t * t))
    taper = np.minimum(1, np.minimum(t, t[::-1]) / 0.005)
    chirp *= taper

    def bandnoise(n, lo=200, hi=2800):
        X = np.fft.rfft(rng.standard_normal(n))
        f = np.fft.rfftfreq(n, 1 / SR)
        X[(f < lo) | (f > hi)] = 0
        return np.fft.irfft(X, n)

    bursts = []
    for k in range(6):
        if k % 2 == 0:
            tr = bandnoise(8192) * 0.25
            data = bandnoise(int((1.5 + 0.3 * k) * SR)) * 0.6
            b = np.concatenate([np.zeros(int(0.15 * SR)), chirp, np.zeros(int(0.1 * SR)), chirp[::-1],
                                np.zeros(int(0.1 * SR)), tr, data, np.zeros(int(0.05 * SR))])
        else:
            b = np.concatenate([np.zeros(int(0.15 * SR)), bandnoise(int(2.0 * SR)),
                                np.zeros(int(0.05 * SR))])
        b *= 0.5 / np.max(np.abs(b))
        bursts.append(b)
    tx = np.concatenate(bursts)
    # channel: gain, tilt FIR, clock, CFO, placement with gaps
    gain = 0.37
    hch = np.array([0.08, 0.9, 0.12, -0.05])
    eps = 37e-6
    cfo = 7.3
    rx_len = int(len(tx) * 1.6) + 4 * SR
    rx_clean = np.zeros(rx_len)
    pos = int(1.0 * SR)
    for b in bursts:
        y = np.convolve(b, hch)[: len(b)] * gain
        u = np.arange(int(len(y) * (1 + eps)) + 1) / (1 + eps)
        y = frac_interp(y, u)
        n = len(y)
        z = np.fft.fft(y)
        f = np.fft.fftfreq(n, 1 / SR)
        z[f < 0] = 0
        z[f > 0] *= 2
        ya = np.fft.ifft(z)
        y = np.real(ya * np.exp(2j * np.pi * cfo * (np.arange(n) + pos) / SR))
        rx_clean[pos: pos + n] += y
        pos += n + int(rng.uniform(1.0, 2.5) * SR)
    # noise: in-band (reference FIR) power = (0.5^2/2) * gain_inband / 10^((dial+1.2869)/10)
    # the channel's in-band power gain for these signals: measure on the burst content
    g_each = []
    for b in bursts:
        yb = np.convolve(b, hch)[: len(b)] * gain
        g_each.append(np.mean(np.convolve(yb, REF_H, "same") ** 2) / np.mean(np.convolve(b, REF_H, "same") ** 2))
    g_ib = float(np.mean(g_each))
    # each burst's own truth: its in-band gain over the noise sized on the mean gain
    expect = [dial + db(g / g_ib) for g in g_each]
    n_inband = (0.5 ** 2 / 2) * g_ib / 10 ** ((dial + PEP_OVER_CHANNEL_DB) / 10)
    sigma = math.sqrt(n_inband / np.sum(REF_H ** 2))
    rx = rx_clean + sigma * rng.standard_normal(rx_len)
    with tempfile.TemporaryDirectory() as d:
        tp, rp = os.path.join(d, "tx.f32"), os.path.join(d, "rx.f32")
        tx.astype(np.float32).tofile(tp)
        rx.astype(np.float32).tofile(rp)
        ns = argparse.Namespace(tx=tp, rx=rp, rx_diag=None, tx_diag=None, dial_db=dial, predicted_db=None,
                                min_gap_s=0.14, taps=16, block_ms=50.0, margin_s=0.25, ppm=None,
                                min_coherence=0.15, max_latency_s=6.0, json=None)
        bursts_out, _, ses = run(ns)
    dev = [b["truth_db"] - expect[b["burst"]] for b in bursts_out]
    ok = len(bursts_out) == len(bursts) and max(abs(v) for v in dev) < 0.25 and \
        abs(ses.eps - eps) < clock_tol_ppm * 1e-6
    print(f"\nSELFTEST: {len(bursts_out)}/{len(bursts)} bursts, truth - expected {min(dev):+.2f}..{max(dev):+.2f} dB "
          f"(expected = dial {dial:g} + each burst's in-band gain over the mean, "
          f"{min(expect) - dial:+.2f}..{max(expect) - dial:+.2f}), clock {ses.eps * 1e6:+.2f} ppm "
          f"(true {eps * 1e6:+.2f}) -> {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tx", help="sender's TX recording (float32 mono 48 kHz, <base>_tx.f32)")
    ap.add_argument("--rx", help="receiver's RX recording (float32 mono 48 kHz, <base>_rx.f32)")
    ap.add_argument("--rx-diag", help="receiver's diagnostics dir (or session .jsonl) with frame.rx records")
    ap.add_argument("--tx-diag", help="sender's diagnostics dir: frame.tx records label the bursts")
    ap.add_argument("--dial-db", type=float, help="the channel's S:N dial (for the report)")
    ap.add_argument("--predicted-db", type=float,
                    help="predicted channel SNR (rig: dial + 20log10(MAXHOLD_mVpp/1000) - 1.29)")
    ap.add_argument("--taps", type=int, default=16, help="complex FIR taps at 4 kHz (default 16 = 4 ms)")
    ap.add_argument("--block-ms", type=float, default=50.0,
                    help="complex gain block (ms); 0 = one static fit per burst")
    ap.add_argument("--margin-s", type=float, default=0.25, help="noise-only margin each side of a burst")
    ap.add_argument("--min-gap-s", type=float, default=0.14,
                    help="TX silence that separates bursts (every transmission leads with 150 ms)")
    ap.add_argument("--ppm", type=float, help="force the TX->RX clock offset (ppm) instead of measuring it")
    ap.add_argument("--min-coherence", type=float, default=0.15,
                    help="a burst whose best RX match is below this coherence is 'not found' (noise alone "
                         "reaches ~0.05; a burst at -10 dB in band ~0.25)")
    ap.add_argument("--max-cfo-hz", type=float, default=250.0, help="frequency-offset search range (+-Hz)")
    ap.add_argument("--max-latency-s", type=float, default=6.0,
                    help="a frame is delivered at most this long after its burst ends")
    ap.add_argument("--json", help="write the per-burst and per-frame results here")
    ap.add_argument("--selftest", action="store_true", help="synthetic known-truth check of this tool")
    args = ap.parse_args()
    MAX_CFO_HZ[0] = args.max_cfo_hz
    if args.selftest:
        sys.exit(selftest())
    if not args.tx or not args.rx:
        ap.error("--tx and --rx are required (or --selftest)")
    run(args)


if __name__ == "__main__":
    main()
