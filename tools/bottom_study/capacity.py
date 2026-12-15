# Mutual information (CM and BICM) of the bottom-rung candidates on AWGN.
# Noncoherent M-ary orthogonal (16-FSK, M-ary chirp, M-FSK) with known amplitude (ln I0 metric),
# coherent BPSK. Monte Carlo, complex noise of unit variance per dimension pair (N0 = 1).
import numpy as np, sys
rng = np.random.default_rng(52201)

def logi0(x):
    # ln I0(x), stable for large x
    x = np.abs(x)
    small = x < 50
    out = np.empty_like(x)
    out[small] = np.log(np.i0(x[small]))
    xl = x[~small]
    out[~small] = xl - 0.5*np.log(2*np.pi*xl) + np.log1p(1/(8*xl))
    return out

def nc_mi(M, esn0, n=40000):
    """CM and BICM MI (bits/symbol) of noncoherent orthogonal M-ary, known Es/N0."""
    k = int(np.log2(M))
    Es = esn0
    y = (rng.standard_normal((n, M)) + 1j*rng.standard_normal((n, M)))/np.sqrt(2)
    theta = rng.uniform(0, 2*np.pi, n)
    y[:, 0] += np.sqrt(Es)*np.exp(1j*theta)
    lam = logi0(2*np.sqrt(Es)*np.abs(y))  # log-likelihood of each hypothesis (up to a common term)
    # CM: sent symbol is 0
    mx = lam.max(axis=1, keepdims=True)
    lse = mx[:, 0] + np.log(np.exp(lam - mx).sum(axis=1))
    cm = k - np.mean((lse - lam[:, 0]))/np.log(2)
    # BICM: symbol 0 sent; labels are natural binary (labelling is irrelevant for orthogonal sets)
    labels = ((np.arange(M)[:, None] >> np.arange(k)[None, :]) & 1)  # M x k
    bicm = 0.0
    for b in range(k):
        z = labels[:, b] == 0
        l0 = np.log(np.exp(lam[:, z] - mx).sum(axis=1))
        l1 = np.log(np.exp(lam[:, ~z] - mx).sum(axis=1))
        L = l0 - l1  # sent bit is 0
        bicm += 1 - np.mean(np.logaddexp(0, -L))/np.log(2)
    return cm, bicm

def bpsk_mi(esn0, n=200000):
    x = np.sqrt(2*esn0) + rng.standard_normal(n)  # real BPSK, Es/N0 per bit: LLR = 4 Es/N0 * y/sqrt(2Es/N0)...
    L = 2*np.sqrt(2*esn0)*x
    return 1 - np.mean(np.logaddexp(0, -L))/np.log(2)

def solve(f, target, lo, hi, it=22):
    for _ in range(it):
        mid = 0.5*(lo+hi)
        if f(mid) < target: lo = mid
        else: hi = mid
    return 0.5*(lo+hi)

if __name__ == "__main__":
    # Rate per candidate: info bits per symbol at the information rate Rb with symbol time T
    cases = []
    # (name, M (0 = BPSK), symbol seconds, Rb)
    for Rb in (46.875, 93.75):
        cases += [
          ("16-FSK 1024 smp", 16, 1024/48000, Rb),
          ("64-ary (chirp/FSK) B=2000", 64, 0.032, Rb),
          ("128-ary B=2000", 128, 0.064, Rb),
          ("256-ary B=2000", 256, 0.128, Rb),
          ("32-ary B=2000", 32, 0.016, Rb),
          ("coherent BPSK (any spreading)", 0, None, Rb),
        ]
    for name, M, T, Rb in cases:
        if M == 0:
            # per coded bit at code rate r, Es = r Eb; BPSK capacity in Eb/N0 for r=Rb/coded rate
            for r in (0.25, 0.5):
                tgt = r
                es = solve(lambda e: bpsk_mi(e), tgt, 1e-3, 20)
                ebn0 = 10*np.log10(es/r)
                snr = ebn0 + 10*np.log10(Rb/3000)
                print(f"{name:32s} Rb={Rb:6.2f} r={r:.3f}: BPSK-capacity Eb/N0 {ebn0:5.2f} dB -> SNR(3k) {snr:6.2f} dB")
            continue
        k = np.log2(M)
        bits_per_sym = Rb*T  # info bits per symbol
        r = bits_per_sym/k
        if r > 0.95 or r < 1/7:
            print(f"{name:32s} Rb={Rb:6.2f}: code rate {r:.3f} out of range"); continue
        es_cm = solve(lambda e: nc_mi(M, e, 20000)[0], bits_per_sym, 1e-2, 400)
        es_bi = solve(lambda e: nc_mi(M, e, 20000)[1], bits_per_sym, 1e-2, 400)
        for tag, es in (("CM", es_cm), ("BICM", es_bi)):
            ebn0 = 10*np.log10(es/bits_per_sym)
            snr = 10*np.log10(es/(T*3000))
            print(f"{name:32s} Rb={Rb:6.2f} r={r:.3f} {tag:4s}: Es/N0 {10*np.log10(es):5.2f} dB  Eb/N0 {ebn0:5.2f} dB -> SNR(3k) {snr:6.2f} dB")
    sys.stdout.flush()
