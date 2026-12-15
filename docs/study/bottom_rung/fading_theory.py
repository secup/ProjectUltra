# Ideal-CSI MI-outage ("MIESM") prediction of frame error on the sim's ITU channels.
# For each realisation of the two-path Watterson channel (a replica of sim/fading_tap: Gaussian
# Doppler, std sigma_f = spread/2, two equal paths normalised by 1/sqrt(2)), each candidate's
# symbols see an instantaneous SNR; the frame decodes when the mean per-symbol mutual information
# clears the value at which the same code reaches FER 10% on AWGN (code_floor, measured).
import numpy as np, sys, json
from capacity import nc_mi, bpsk_mi
rng = np.random.default_rng(52201)

GRID = np.arange(-20, 30.01, 0.5)  # Es/N0 dB
def table(fn):
    return np.array([fn(10**(g/10)) for g in GRID])
def interp(tab, esn0_lin):
    g = 10*np.log10(np.maximum(esn0_lin, 1e-6))
    return np.interp(g, GRID, tab, left=tab[0], right=tab[-1])

def taps(spread, T, fs=200.0, n=None):
    # complex Gaussian process with Gaussian PSD (std sigma_f), unit power, length T seconds
    L = int(np.ceil(4*T*fs)); L = 1 << int(np.ceil(np.log2(L)))
    f = np.fft.fftfreq(L, 1/fs)
    sig = spread/2
    S = np.exp(-f**2/(2*sig**2))
    w = (rng.standard_normal(L)+1j*rng.standard_normal(L))*np.sqrt(S)
    x = np.fft.ifft(w)
    x /= np.sqrt(np.mean(np.abs(x)**2))
    start = rng.integers(0, L - int(T*fs))
    return x[start:start+int(np.ceil(T*fs))+1]

CH = {"good": (0.0005, 0.1), "moderate": (0.001, 0.5), "poor": (0.002, 1.0)}

def frame_mi(cand, delay, spread, esn0_lin, tables):
    T = cand["airtime"]; fs = 200.0
    g1 = taps(spread, T); g2 = taps(spread, T)
    t = np.arange(cand["symbols"])*cand["tsym"] + cand["tsym"]/2
    i = np.minimum((t*fs).astype(int), len(g1)-1)
    a, b = g1[i], g2[i]
    kind = cand["kind"]
    if kind in ("fsk16", "fsk64"):
        f = cand["f0"] + cand["df"]*rng.integers(0, cand["m"], cand["symbols"])
        h2 = np.abs(a + b*np.exp(-2j*np.pi*f*delay))**2/2
        return np.mean(interp(tables[kind], esn0_lin*h2))
    if kind == "refu":
        h2 = np.abs(a + b*np.exp(-2j*np.pi*1500.0*delay))**2/2
        return np.mean(interp(tables["bpsk"], esn0_lin*h2))
    if kind == "dsss":
        rp = cand["rp"](delay)
        h2 = (np.abs(a)**2 + np.abs(b)**2 + 2*np.real(a*np.conj(b))*rp)/2
        return np.mean(interp(tables["bpsk"], esn0_lin*h2))
    if kind.startswith("chirp"):
        # two resolvable taps, noncoherent: bounded above by their summed energy
        h2 = (np.abs(a)**2 + np.abs(b)**2)/2
        return np.mean(interp(tables[kind], esn0_lin*h2))

def half_sine_rp(delay):
    lag = delay*48000
    T = 24.0
    if lag >= 2*T: return 0.0
    return ((2*T-lag)*np.cos(np.pi*lag/(2*T)) + (2*T/np.pi)*np.sin(np.pi*lag/(2*T)))/(2*T)

if __name__ == "__main__":
    import os
    cache = "/private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/mi_tables.npz"
    if os.path.exists(cache):
        tables = dict(np.load(cache))
    else:
      tables = {
        "bpsk": table(lambda e: bpsk_mi(e, 40000)),
        "fsk16": table(lambda e: nc_mi(16, e, 6000)[1]),
        "fsk64": table(lambda e: nc_mi(64, e, 3000)[1]),
    }
      tables["chirp64"] = tables["fsk64"]
      np.savez("/private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/mi_tables.npz", **tables)
    cands = json.load(open(sys.argv[1]))
    N = int(sys.argv[2]) if len(sys.argv) > 2 else 1000
    for c in cands:
        c["rp"] = half_sine_rp
        tk = {"refu": "bpsk", "dsss": "bpsk"}.get(c["kind"], c["kind"])
        thr = np.interp(c["thr_esn0_db"], GRID, tables[tk])
        tabkey = c["kind"]
        for ch, (delay, spread) in CH.items():
            out = []
            for snr in np.arange(c["snr_lo"], c["snr_hi"]+0.01, 0.5):
                esn0 = 10**(snr/10)*3000*c["tsym"]*10**(-c["papr_db"]/10)
                mis = np.array([frame_mi(c, delay, spread, esn0, tables) for _ in range(N)])
                out.append((snr, np.mean(mis < thr)))
            fer = np.array(out)
            def at(p):
                for k in range(len(fer)-1):
                    if fer[k,1] >= p > fer[k+1,1]:
                        x0, y0, x1, y1 = fer[k,0], np.log(fer[k,1]), fer[k+1,0], np.log(max(fer[k+1,1],1e-9))
                        return x0 + (np.log(p)-y0)*(x1-x0)/(y1-y0)
                return float("nan")
            print(f"{c['name']:28s} {ch:9s} FER10% {at(0.1):6.2f} dB  FER1% {at(0.01):6.2f} dB")
            sys.stdout.flush()
