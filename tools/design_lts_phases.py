#!/usr/bin/env python3
"""Design the OFDM LTS cell phases (src/ofdm/lts_sequence.hpp, INV-OFDM-LTS-CREST-001).

The LTS carries one unit-modulus cell on every logical carrier (pilot positions included); the
phases are chosen for the lowest envelope crest, so peak control can leave the LTS unclipped
without it ever setting the burst's peak. Carriers run k = -floor(Nc/2) .. +ceil(Nc/2), skipping
k = 0 (the production carrier ordering, OFDMCarrierOrdering); a symbol's envelope does not depend
on the FFT size or the centre frequency, only on the carrier offsets.

Method: alternating projection - envelope clip at 0.6 dB above RMS on an 8x oversampled grid, back
to unit modulus on the carriers - 600 iterations from each of 64 seeded random starts; the best
start's phases, measured on a 16x oversampled grid, quantized to 1/65536 turn.

  python3 tools/design_lts_phases.py            # prints the tables for 59 and 21 carriers
Result (2026-12-12): 59 carriers 1.300 dB, 21 carriers 1.291 dB.
"""
import numpy as np


def carriers(nc):
    return [k for k in range(-(nc // 2), nc - nc // 2 + 1) if k != 0]


def grid(ks, oversample):
    return 1 << int(np.ceil(np.log2(max(ks) * 2 * oversample * 4)))


def crest_db(phases, ks, oversample=16):
    m = grid(ks, oversample)
    f = np.zeros(m, complex)
    for k, p in zip(ks, phases):
        f[k % m] = np.exp(1j * p)
    p = np.abs(np.fft.ifft(f)) ** 2
    return 10 * np.log10(p.max() / p.mean())


def optimize(ks, seed, iters=600, oversample=8):
    rng = np.random.default_rng(seed)
    m = grid(ks, oversample)
    idx = np.array([k % m for k in ks])
    ph = 2 * np.pi * rng.random(len(ks))
    best = (crest_db(ph, ks), ph.copy())
    for it in range(iters):
        f = np.zeros(m, complex)
        f[idx] = np.exp(1j * ph)
        s = np.fft.ifft(f)
        a = np.abs(s)
        thr = np.sqrt(np.mean(a ** 2)) * 10 ** (0.6 / 20)
        s = np.where(a > thr, s / np.maximum(a, 1e-30) * thr, s)
        ph = np.angle(np.fft.fft(s)[idx])
        if it % 50 == 49:
            c = crest_db(ph, ks)
            if c < best[0]:
                best = (c, ph.copy())
    return best


def main():
    for nc in (59, 21):
        ks = carriers(nc)
        crest, ph = min((optimize(ks, s) for s in range(64)), key=lambda t: t[0])
        q = np.round((ph % (2 * np.pi)) / (2 * np.pi) * 65536).astype(int) % 65536
        print(f"// {nc} carriers: crest {crest:.3f} dB, quantized {crest_db(q / 65536 * 2 * np.pi, ks):.3f} dB")
        print(f"inline constexpr uint16_t kLtsPhase{nc}[{nc}] = {{" + ", ".join(str(int(v)) for v in q) + "};")


if __name__ == "__main__":
    main()
