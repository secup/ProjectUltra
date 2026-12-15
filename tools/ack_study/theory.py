#!/usr/bin/env python3
"""ACK study: the numbers derived rather than measured (docs/study/bottom_rung/ACK.md).

python3 -I tools/ack_study/theory.py

1. Energy: on the PEP-over-noise-in-3-kHz scale, E/N0 = SNR + 10 log10(3000 * E_peak_s), where
   E_peak_s is the body's energy in peak-seconds (ack_study energy, measured).
2. Finite-length limit (normal approximation, Polyanskiy-Poor-Verdu) for k = 56 bits on the
   binary-input AWGN channel at block error 5 %: the least Eb/N0 over n, and at the coded lengths
   the candidates use.
3. The ideal-receiver SNR of each candidate: the code floor measured on ideal metrics (ack_study
   floor) moved onto the SNR scale by its energy and its data fraction.
4. Fading: the two-ray model's time correlation exp(-2 pi^2 sigma^2 t^2) (Doppler spread 2 sigma)
   over an ACK, the frequency-null spacing 1/tau, and the outage multiplier of diversity order L.
5. Acquisition: the energy below which a 1.52 s window cannot be searched at a given false lock.
"""

import math

FS = 48000.0
INFO = 56


def q_inv(p):
    # Inverse of the Gaussian tail by bisection (no libraries).
    lo, hi = -10.0, 10.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if 0.5 * math.erfc(mid / math.sqrt(2)) > p:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def biawgn_cv(snr):
    """Capacity (bits) and dispersion (bits^2) of BPSK on AWGN at Es/N0 = snr (linear)."""
    # Y = 1 + Z / sqrt(2 snr); information density i(x;y) = 1 - log2(1 + exp(-2 y * 2 snr ... ))
    # with LLR L = 4 snr y for x = +1: i = 1 - log2(1 + e^{-L}), L ~ N(4 snr, 8 snr).
    mu, var = 4.0 * snr, 8.0 * snr
    sd = math.sqrt(var)
    n = 1500
    lo, hi = mu - 12 * sd, mu + 12 * sd
    h = (hi - lo) / n
    m1 = m2 = 0.0
    for j in range(n + 1):
        l = lo + j * h
        w = (0.5 if j in (0, n) else 1.0) * h
        pdf = math.exp(-(l - mu) ** 2 / (2 * var)) / math.sqrt(2 * math.pi * var)
        if l > 30:
            soft = math.exp(-l) / math.log(2)
        elif l < -30:
            soft = -l / math.log(2)
        else:
            soft = math.log1p(math.exp(-l)) / math.log(2)
        i = 1.0 - soft
        m1 += w * pdf * i
        m2 += w * pdf * i * i
    return m1, m2 - m1 * m1


def ppv_k(n, snr, eps):
    c, v = biawgn_cv(snr)
    return n * c - math.sqrt(n * v) * q_inv(eps) + 0.5 * math.log2(n)


def ppv_ebn0(n, k, eps):
    lo, hi = 1e-4, 10.0
    for _ in range(80):
        mid = math.sqrt(lo * hi)
        if ppv_k(n, mid, eps) >= k:
            hi = mid
        else:
            lo = mid
    return 10 * math.log10(hi * n / k)


def db(x):
    return 10 * math.log10(x)


def main():
    print("# 1. Energy on the scale (measured E_peak_s, ack_study energy)")
    cands = [
        # name, body_s, E_peak_s, data fraction of the energy, air bits, kind
        ("tone 56/240 (today)", 1.536, 1.3395, 60 / 72, 240, "fsk16"),
        ("tone 56/344", 2.0907, 1.8275, 86 / 98, 344, "fsk16"),
        ("tone 56/160", 1.1093, 0.9862, 40 / 52, 160, "fsk16"),
        ("tone 56/120", 0.8960, 0.7885, 30 / 42, 120, "fsk16"),
        ("DSSS 384 slots 56/336", 1.5365, 1.2958, 7 / 8, 336, "bpsk"),
        ("DSSS 192 slots 56/168", 0.7685, 0.6472, 7 / 8, 168, "bpsk"),
        ("DSSS 128 slots 56/112", 0.5125, 0.4312, 7 / 8, 112, "bpsk"),
    ]
    for name, t, e, frac, air, kind in cands:
        off = db(3000 * e)
        print(f"{name:24s} body {t:.3f} s  E/N0 = SNR + {off:5.2f} dB;  Eb/N0 on its data = SNR + "
              f"{off - db(INFO) + db(frac):5.2f} dB")

    print("\n# 2. Normal approximation, BI-AWGN, k = 56, block error 5 %")
    for n in (1024, 4096):
        print(f"n = {n:4d} (rate {INFO / n:.3f}): Eb/N0 >= {ppv_ebn0(n, INFO, 0.05):.2f} dB (lower rates keep gaining)")
    for n in (112, 168, 240, 336, 344):
        print(f"n = {n:4d} (rate {INFO / n:.3f}): Eb/N0 >= {ppv_ebn0(n, INFO, 0.05):.2f} dB")

    print("\n# 3. Ideal-receiver SNR at 5 % loss: code floors measured on ideal metrics (ack_study floor,")
    print("#    200 trials a point, seeds 56801-57000), placed on the scale by energy and data fraction")
    floors = {  # Eb/N0 at 5 % (dB), log-interpolated from the floor runs in ACK.md section 2
        ("fsk16", 240): 5.80,
        ("bpsk", 336): 1.80,
    }
    for name, t, e, frac, air, kind in cands:
        key = (kind, air)
        if key not in floors:
            continue
        snr = floors[key] - (db(3000 * e) - db(INFO) + db(frac))
        print(f"{name:24s} ideal receiver 5 % at SNR {snr:6.2f} dB")

    print("\n# 4. Fading over one ACK (two equal rays, Gaussian Doppler of spread 2 sigma)")
    for ch, tau_ms, spread in (("Good", 0.5, 0.1), ("Moderate", 1.0, 0.5), ("Poor", 2.0, 1.0)):
        sigma = spread / 2
        rho = lambda t: math.exp(-2 * math.pi ** 2 * sigma ** 2 * t * t)
        t_half = math.sqrt(math.log(2) / (2 * math.pi ** 2 * sigma ** 2))
        print(f"{ch:8s} tau {tau_ms} ms: nulls every {1000 / tau_ms:5.0f} Hz; correlation across 1.536 s "
              f"{rho(1.536):.3f}, across 0.768 s {rho(0.768):.3f}; coherence (rho = 0.5) {t_half:.2f} s")
    print("outage of diversity order L at margin M dB above the AWGN threshold (Rayleigh, equal branches,")
    print("P(sum of L Exp(1/L) < 10^(-M/10))):")
    for m in (5, 10, 15, 17, 20):
        x = 10 ** (-m / 10)
        row = []
        for l in (1, 2, 3):
            y = l * x  # Gamma(L, 1) CDF at L x
            cdf = 1 - math.exp(-y) * sum(y ** i / math.factorial(i) for i in range(l))
            row.append(f"L={l}: {cdf:.2e}")
        print(f"  M = {m:2d} dB  " + "  ".join(row))

    print("\n# 5. Acquisition floor: a window of 1.52 s searched every quarter chip (6 samples) and,")
    print("#    coherently, over +-6 Hz in 1/(2 T) bins; false lock 1 % needs a noise tail of 0.01 / hypotheses")
    for name, t, e in (("DSSS 1.536 s", 1.5365, 1.2958), ("DSSS 0.768 s", 0.7685, 0.6472), ("DSSS 0.512 s", 0.5125, 0.4312)):
        positions = 72960 / 6
        bins = 12.0 * 2 * t
        hyp = positions * bins
        need = math.log(hyp / 0.01)  # Exp(1) tail on the pilots' coherent sum, in units of the noise
        # pilots carry 1/8 of the energy; coherent detection at the 50 % point needs E_p/N0 ~ need
        e_p = need
        snr = db(e_p) - db(3000 * e / 8)
        print(f"{name}: {hyp:9.0f} hypotheses, pilot E/N0 >= {db(e_p):5.2f} dB -> SNR >= {snr:6.2f} dB "
              "from the pilots alone (the data energy adds to it)")

    print("\n# 6. The tone ACK's timing capture (ACK.md section 5)")
    p = 1 / 16
    tail = 1.0
    for m in range(4):
        pm = math.comb(12, m) * p ** m * (1 - p) ** (12 - m)
        print(f"P({m} of 12 sync symbols met by random data at one alignment) = {pm:.4f}; P(>= {m}) = {tail:.4f}")
        tail -= pm
    for ch, spread in (("Good", 0.1), ("Moderate", 0.5), ("Poor", 1.0)):
        sigma = spread / 2
        dt = (0.256 + 0.64) - 0.128  # the sync's middle to the data's middle
        print(f"{ch:8s} correlation from the sync's middle to the data's ({dt:.3f} s): "
              f"{math.exp(-2 * math.pi ** 2 * sigma ** 2 * dt * dt):.3f}")


if __name__ == "__main__":
    main()
