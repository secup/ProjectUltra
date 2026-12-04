#!/usr/bin/env python3
"""Measure a radio's audio passband (transmit or receive) at the modem's own tone frequencies.

WHY. The rate selector adapts to whatever filter the two radios put in the path (per-carrier
effective SNR, INV-RATE-EVM-004), but to predict a station's speed - and to reproduce it in the
simulator (`tools/gui_qso_scenario.sh --rx-filter LO-HI`) - we need the filter itself, not a
menu value. Radios differ: one rig's DATA mode cuts only the low edge, another's default data
transmit bandwidth is 300-2700 Hz (9 of 59 wideband tones outside it). This tool measures it from
two recordings.

METHOD. White noise has a flat spectrum, so the power spectral density of a recording of noise IS
the shape of the filters it went through (averaged with Welch's method, Hann window).
  RECEIVE shape: record the receiver's own band noise (antenna on a quiet frequency, or a dummy
    load: the receiver's own noise is flat too) in data mode with the filter you will use.
  TRANSMIT shape: play `probe` (band-limited white noise) into the sender's audio input at a level
    that does not move its ALC, transmit into a dummy load, and record the OTHER radio receiving it
    a few metres away. That recording is TX filter x RX filter; give the receiver's band-noise
    recording as --ref and the RX filter divides out.
The analysis reports the response (dB, relative to the 500-2500 Hz median) at each of the 59
wideband OFDM tones (1500 + k x 46.875 Hz, k = -29..30 without 0; the pilot_pattern.hpp contract)
and of the 21 narrowband tones, the -3 / -10 dB edges, and the equivalent simulator filter.

USAGE
  tools/radio_passband.py probe --out probe.wav                    # 60 s, 48 kHz, 16-bit
  tools/radio_passband.py analyze --rx rx_band_noise.wav           # receive shape
  tools/radio_passband.py analyze --rx rx_of_tx_probe.wav --ref rx_band_noise.wav   # transmit shape
Recordings: any sample rate >= 8 kHz, mono or stereo (left channel used), 16/24/32-bit PCM or
32-bit float WAV, at least ~20 s. Keep the receiver's AGC on and the same filter for both
recordings; a band-noise recording with a signal in it is not noise - pick a quiet frequency.
"""
import argparse
import struct
import sys

import numpy as np

WIDE_CENTER_HZ = 1500.0
WIDE_SPACING_HZ = 48000.0 / 1024.0      # 46.875
WIDE_K = [k for k in range(-29, 31) if k != 0]
NARROW_SPACING_HZ = 48000.0 / 2048.0    # 23.4375


def wide_tones():
    return [WIDE_CENTER_HZ + k * WIDE_SPACING_HZ for k in WIDE_K]


def narrow_tones():
    # 21 carriers, 1265.6 - 1757.8 Hz (one more above DC than below, as wideband)
    ks = [k for k in range(-10, 12) if k != 0]
    return [WIDE_CENTER_HZ + k * NARROW_SPACING_HZ for k in ks]


def read_wav(path):
    """Minimal RIFF reader: PCM 16/24/32-bit integer and 32-bit float; returns (rate, mono float)."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"RIFF" or data[8:12] != b"WAVE":
        sys.exit(f"{path}: not a RIFF/WAVE file")
    pos, fmt, payload = 12, None, None
    while pos + 8 <= len(data):
        cid, size = data[pos:pos + 4], struct.unpack("<I", data[pos + 4:pos + 8])[0]
        body = data[pos + 8:pos + 8 + size]
        if cid == b"fmt ":
            tag, ch, rate, _, _, bits = struct.unpack("<HHIIHH", body[:16])
            if tag == 0xFFFE and len(body) >= 26:  # WAVE_FORMAT_EXTENSIBLE: subformat's first word
                tag = struct.unpack("<H", body[24:26])[0]
            fmt = (tag, ch, rate, bits)
        elif cid == b"data":
            payload = body
        pos += 8 + size + (size & 1)
    if fmt is None or payload is None:
        sys.exit(f"{path}: missing fmt or data chunk")
    tag, ch, rate, bits = fmt
    if tag == 3 and bits == 32:
        x = np.frombuffer(payload, dtype="<f4").astype(np.float64)
    elif tag == 1 and bits == 16:
        x = np.frombuffer(payload, dtype="<i2").astype(np.float64) / 32768.0
    elif tag == 1 and bits == 32:
        x = np.frombuffer(payload, dtype="<i4").astype(np.float64) / 2147483648.0
    elif tag == 1 and bits == 24:
        b = np.frombuffer(payload[: len(payload) // 3 * 3], dtype=np.uint8).reshape(-1, 3)
        v = (b[:, 0].astype(np.int32) | (b[:, 1].astype(np.int32) << 8) | (b[:, 2].astype(np.int32) << 16))
        v = np.where(v & 0x800000, v - (1 << 24), v)
        x = v.astype(np.float64) / 8388608.0
    else:
        sys.exit(f"{path}: unsupported WAV format tag {tag}, {bits} bits")
    x = x[: len(x) // ch * ch].reshape(-1, ch)[:, 0]
    return rate, x


def write_wav16(path, rate, x):
    pcm = np.clip(np.round(x * 32767.0), -32768, 32767).astype("<i2").tobytes()
    hdr = b"RIFF" + struct.pack("<I", 36 + len(pcm)) + b"WAVE"
    hdr += b"fmt " + struct.pack("<IHHIIHH", 16, 1, 1, rate, rate * 2, 2, 16)
    hdr += b"data" + struct.pack("<I", len(pcm))
    with open(path, "wb") as f:
        f.write(hdr + pcm)


def welch_psd(x, rate, nfft):
    """Welch PSD (Hann, 50 % overlap), one-sided; returns (freqs, psd)."""
    if len(x) < nfft * 4:
        sys.exit(f"recording too short: {len(x) / rate:.1f} s (need > {4 * nfft / rate:.1f} s)")
    w = np.hanning(nfft)
    step = nfft // 2
    segs = (len(x) - nfft) // step + 1
    acc = np.zeros(nfft // 2 + 1)
    for i in range(segs):
        s = x[i * step: i * step + nfft]
        s = s - s.mean()
        acc += np.abs(np.fft.rfft(s * w)) ** 2
    return np.fft.rfftfreq(nfft, 1.0 / rate), acc / segs


def cmd_probe(a):
    rate, n = 48000, int(a.seconds * 48000)
    rng = np.random.default_rng(1)
    spec = np.fft.rfft(rng.standard_normal(n))
    f = np.fft.rfftfreq(n, 1.0 / rate)
    spec[(f < a.lo) | (f > a.hi)] = 0.0  # brick-wall band limit
    x = np.fft.irfft(spec, n)
    x /= np.sqrt(np.mean(x ** 2))
    x = np.clip(x, -3.5, 3.5)  # crest ~11 dB: a peak-limited transmitter's ALC stays quiet
    x *= a.peak / 3.5
    # 50 ms fades so keying clicks do not splatter
    r = int(0.05 * rate)
    ramp = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, r))
    x[:r] *= ramp
    x[-r:] *= ramp[::-1]
    write_wav16(a.out, rate, x)
    print(f"wrote {a.out}: {a.seconds:.0f} s white noise {a.lo:.0f}-{a.hi:.0f} Hz, peak {a.peak}")


def response_db(path, ref_path, nfft_hz):
    rate, x = read_wav(path)
    nfft = 1 << int(round(np.log2(rate / nfft_hz)))
    f, p = welch_psd(x, rate, nfft)
    if ref_path:
        rrate, r = read_wav(ref_path)
        if rrate != rate:
            sys.exit(f"--ref sample rate {rrate} differs from --rx {rate}")
        _, pr = welch_psd(r, rate, nfft)
        p = p / np.maximum(pr, 1e-30)
    db = 10.0 * np.log10(np.maximum(p, 1e-30))
    mid = (f >= 500.0) & (f <= 2500.0)
    db -= np.median(db[mid])
    return f, db


def edges(f, db, level):
    """Lowest / highest frequency, scanning out from 1500 Hz, where the response is still above level."""
    c = int(np.argmin(np.abs(f - 1500.0)))
    lo = c
    while lo > 0 and db[lo - 1] > level:
        lo -= 1
    hi = c
    while hi < len(db) - 1 and db[hi + 1] > level:
        hi += 1
    return f[lo], f[hi]


def cmd_analyze(a):
    f, db = response_db(a.rx, a.ref, a.resolution)
    at = lambda hz: float(np.interp(hz, f, db))
    what = "TRANSMIT (rx / ref)" if a.ref else "RECEIVE (band noise)"
    print(f"{what} response of {a.rx}, dB re the 500-2500 Hz median")
    for lvl in (-3.0, -10.0):
        lo, hi = edges(f, db, lvl)
        print(f"  {lvl:+.0f} dB passband: {lo:.0f} - {hi:.0f} Hz")
    lo3, hi3 = edges(f, db, -3.0)
    print(f"  simulator equivalent: --rx-filter {lo3:.0f}-{hi3:.0f}")
    for name, tones in (("wideband (59 tones)", wide_tones()), ("narrowband 500 Hz (21 tones)", narrow_tones())):
        r = [at(t) for t in tones]
        n3 = sum(v < -3.0 for v in r)
        n10 = sum(v < -10.0 for v in r)
        print(f"\n{name}: {n3} below -3 dB, {n10} below -10 dB")
        weak = [(t, v) for t, v in zip(tones, r) if v < -1.0]
        if weak:
            print("  weakened tones (Hz: dB): " + ", ".join(f"{t:.0f}: {v:+.1f}" for t, v in weak))
    if a.csv:
        with open(a.csv, "w") as out:
            out.write("hz,db\n")
            for fi, di in zip(f, db):
                if fi <= 4000.0:
                    out.write(f"{fi:.2f},{di:.2f}\n")
        print(f"\nfull response written to {a.csv}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("probe", help="write the white-noise transmit probe")
    p.add_argument("--out", required=True)
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--lo", type=float, default=50.0)
    p.add_argument("--hi", type=float, default=3800.0)
    p.add_argument("--peak", type=float, default=0.5, help="WAV peak (0-1); lower it if the ALC moves")
    p.set_defaults(fn=cmd_probe)
    z = sub.add_parser("analyze", help="response from a recording")
    z.add_argument("--rx", required=True, help="the receiving radio's recording")
    z.add_argument("--ref", help="the same receiver's band-noise recording (makes this a TRANSMIT measurement)")
    z.add_argument("--resolution", type=float, default=11.7, help="analysis bin width, Hz")
    z.add_argument("--csv", help="also write the full response, 0-4 kHz")
    z.set_defaults(fn=cmd_analyze)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
