"""Step (c) of PLAN2's filtered rulings: the modelled pd shift between two noise references, each
at its own pins (Z, delta_7, delta_8..13). distance_model.py's idealised glrt on AWGN for the
(13, 7) code (genie timing and CFO, one bin), with each tone's energies normalised by a local
reference: that tone's mean over `bins` noise bins (Gamma(bins) / bins, shared by every segment
that uses the tone). The sent word is a random codeword, so its tone pattern and its references'
sharing vary as on the air. Paired: both references see the same noise and signal draws.
A model, not a measurement: it prices the pins' cost; the filters' correlation is in the pins.
Usage: python pd_shift.py TRIALS SEED [SNR,...]"""
import sys
import numpy as np
import distance_model as dm

N_, K_ = 13, 7
D_ = N_ - K_ + 1
OPTIONS = {29: (86.6, 39.6, 57.9), 87: (61.5, 30.5, 42.1)}  # Codex 132602, full dial


def random_word(rng):
    coeffs = [int(c) for c in rng.integers(0, 16, K_)]
    return np.array([dm.peval(coeffs, p) for p in dm.points(N_)], dtype=np.int64)


def accept(E, w0, pins, N, O):
    z, dn, dfar = pins
    idx = np.arange(N_)
    z0 = E[idx, w0].sum()
    if z0 < z:
        return False
    near = E[idx[None, :], w0[None, :] ^ N].sum(axis=1).max()
    if z0 - near <= dn:
        return False
    C = np.vstack([dm.decode_candidates(E, N_, K_), w0[None, :] ^ O])
    far = (C != w0[None, :]).sum(axis=1) > D_
    return z0 - E[idx[None, :], C[far]].sum(axis=1).max() > dfar


def main():
    trials, seed = int(sys.argv[1]), int(sys.argv[2])
    snrs = [float(v) for v in sys.argv[3].split(",")] if len(sys.argv) > 3 else \
        [-15.0 + 0.25 * i for i in range(25)]  # the grid PLAN2's step (c) ran
    N = dm.neighbours(N_, K_)
    O = dm.own_others(N_, K_)
    rng = np.random.default_rng(seed)
    counts = {b: [0] * len(snrs) for b in OPTIONS}
    for i, snr in enumerate(snrs):
        s = 10 ** ((snr + 22.83) / 10)
        for _ in range(trials):
            w0 = random_word(rng)
            E = rng.exponential(1.0, (N_, 16))
            h = np.sqrt(s) + (rng.normal(size=N_) + 1j * rng.normal(size=N_)) / np.sqrt(2)
            E[np.arange(N_), w0] = np.abs(h) ** 2
            lead = rng.exponential(1.0, (87, 16))  # the first 29 rows are the 29-bin reference
            for bins, pins in OPTIONS.items():
                ref = lead[:bins].mean(axis=0)
                counts[bins][i] += accept(E / ref[None, :], w0, pins, N, O)
    print("# trials %d a point, seed %d, grid %s" % (trials, seed, ",".join("%g" % v for v in snrs)))
    print("snr " + " ".join("accepted%d" % b for b in OPTIONS))
    for i, snr in enumerate(snrs):
        print("%.2f %s" % (snr, " ".join("%d" % counts[b][i] for b in OPTIONS)))
    for level in (0.5, 0.9):
        at = {}
        for b in OPTIONS:
            p = [c / trials for c in counts[b]]
            at[b] = next((snrs[j - 1] + (level - p[j - 1]) / (p[j] - p[j - 1]) * (snrs[j] - snrs[j - 1])
                          for j in range(1, len(p)) if p[j - 1] < level <= p[j]), float("nan"))
        print("pd %.0f %%: n=29 %.3f dB, n=87 %.3f dB, shift %.3f dB" %
              (100 * level, at[29], at[87], at[29] - at[87]))


if __name__ == "__main__":
    main()
