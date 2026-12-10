#pragma once
// ping_gap_spectral.hpp - does the window after a chirp hold a payload? The PING verdict's noise arm
// (INV-PING-SPECTRAL-001, BUG-PING-CLASSIFIER-CRASH).
//
// A PING is the dual chirp, the training and the reference symbol, then silence on the air. Every frame
// an idle receiver could take for one goes on with a payload that CONCENTRATES its energy: a DPSK
// frame (the DBPSK CONNECT, the fast one-codeword CONNECT, a DQPSK session frame) on the profile's
// carriers, a 16-FSK frame (the CONNECT retry, a 16-FSK session frame) on one of its 16 tones per
// symbol. Noise - an atmospheric crash or a power-line burst included - spreads over every frequency
// of a symbol alike. So each symbol of the window is judged on its own spectrum: the power at the
// payload's frequencies against the power at frequencies no payload uses, in the same symbol. The
// symbol's noise level cancels (level-free, INV-RX-LEVEL-001), and so does a crash's (crash-blind).
//
// Per symbol slot k (rectangular correlators over one symbol - the DPSK matched filter - at the
// frequencies plus the chirp's CFO; at whole-bin spacings their noise is independent, CN(0, s_k)):
//   DPSK:   a = sum of the Nc carrier powers, s = sum of J noise-bin powers (whole bins between the
//           carriers, >= 1 bin from both). Under noise a/(a+s) ~ Beta(Nc, J) whatever s_k is:
//           p_k = P(Beta(Nc, J) >= a/(a+s)), exact (a binomial sum).
//   16-FSK: Fisher's g = max tone power / sum of the M tone powers. Under noise, M iid exponentials:
//           P(g >= x) = sum_j (-1)^(j-1) C(M, j) (1 - j x)^(M-1), exact.
// K slots combine by Fisher's method: X = -2 sum ln p_k ~ chi-square(2K) under noise, exactly. A test
// rejects "noise" when X clears the chi-square quantile of kFalseAlarmProbability (split between the
// tests that apply, the OFDM one below included): the threshold is a false-alarm probability, not a
// tuned number.
//
// A chirp-anchored OFDM burst (a third party's session, heard by an idle station) shares the wideband
// MC-DPSK chirp, so the same lock puts its two identical LTS symbols where an MC-DPSK frame's training
// sits. Its payload concentrates nowhere the tests above look, so the training span is tested for the
// LTS pair itself: the carriers' pair products B_k conj(A_k) share ONE phase (the CFO's over a symbol),
// whatever the channel; noise gives iid uniform phases (Rayleigh's test, ltsPairStatistic). The test
// shares the false-alarm budget and, like the broadband guard below, judges only a frame that does not
// visibly carry the MC-DPSK family (its training, or its window's 16-FSK payload: a 16-FSK frame's
// training does not show below ~0 dB, BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR); a span that reads as an
// LTS pair is a frame, not a PING.
//
// Two things a per-symbol shape test cannot see, handled from the frame's own SILENT spans (the
// inter-chirp gap and the gap after the down chirp, both silence on the air, read by the decoder):
//   - a steady narrowband interferer (a CW signal, a birdie, a power-line harmonic) on a carrier or a
//     tone would read as a payload in every symbol. A frequency the silence shows occupied
//     (sum over its slots of power / slot level against Gamma(K'), kExcisionFalseProbability) carries
//     no evidence and is excised from both tests (one under ~3 dB over the noise in its bin moves
//     neither test by more than its own spread);
//   - a broadband payload (an OFDM frame's chirp anchor, heard by an idle station) fills every
//     frequency alike, and it fills the training span (where an MC-DPSK frame's training sits) ALL the
//     time, where a crash lasts tens of ms. Its QUIETEST kLevelSubSlotMs (in-band, through the
//     signal-band FIR) still stands over the typical (median) kLevelSubSlotMs of each silent span.
//     Noise does so only if it swells over the whole 192 ms against both spans: with sub-slots
//     independent, P = 2^-37 for the 37 sub-slots of a wideband training span. No factor: the
//     threshold is the silence's own typical level. The training span, not the window too: a short
//     OFDM frame (a 1-codeword control frame) ends inside the window, and its quietest 5 ms there is
//     noise (on the beds the training span alone catches a 210 ms broadband frame at 6 dB in-band on
//     90-100 % of frames, with the window 1-7 %, at the same false-trip rate). The guard is for frames
//     that are NOT MC-DPSK frames: a frame whose
//     training span visibly carries the MC-DPSK training (its DPSK statistic over every training
//     symbol clears the same false-alarm quantile) is one - a PING, or a frame whose payload
//     concentrates where the first test looks - and its own training would hold the span's level up;
//     so is a frame whose window's 16-FSK statistic clears its test (a 16-FSK payload).
//     Measured on the recorded beds (their noise swells and ebbs over tenths of a second): on PING
//     frames whose training is not visible it trips on ~1.6 % of 80 m QRN frames, ~0.2 % of 40 m
//     power-line ones, never on stationary noise; a broadband payload 6 dB in-band over the noise
//     trips it on ~90 % of 80 m frames, ~97 % of 40 m ones, 100 % on AWGN.
// Informative (INV-HALF-DUPLEX-REPLY-001): the frame's own training is the yardstick. Its symbols (the
// DPSK carriers, the payload's per-carrier level) with their signal power taken down by
// kPingGapInformativeMarginDb, and by the window's noise rise over the training span's where the noise
// swelled, must carry enough evidence per symbol (the mean Fisher term over all of them) that K window
// symbols at that level clear the DPSK test: a payload at that level could not have read as noise. A
// 16-FSK payload puts a carrier's power times Nc^2 into its tone and is seen sooner.

#include "audio/spectral_carrier_sense.hpp"
#include "gui/modem/handshake_mfsk.hpp"
#include "ofdm/pilot_pattern.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "ultra/dsp.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <utility>
#include <vector>

namespace ultra {
namespace gui {
namespace ping_gap_spectral {

// A PING read as a frame: the noise arm's false-alarm probability (every test together). One PING in a
// thousand goes unanswered on the arm's account and costs the initiator one PING retry.
inline constexpr double kFalseAlarmProbability = 1.0e-3;
// A clean frequency taken for an interferer: excising it costs one bin of the tests' degrees of freedom,
// nothing else. At 6 silent slots (the Gamma(6) 99th percentile is 13.1) an interferer 3 dB over the
// noise in its bin (sum ~ 18 +- 5.5) is excised ~80 % of the time, one 6 dB over it (30 +- 7.3) ~99 %.
inline constexpr double kExcisionFalseProbability = 1.0e-2;
// The silent spans' guard at each end: the chirp's tail (the transmit filter and an echo up to the
// ITU-R F.1487 high-latitude 7 ms delay spread) and the sync's timing error.
inline constexpr double kSilenceGuardMs = 10.0;
// The broadband guard's time resolution: 2 B T ~ 29 independent in-band samples (B = 2900 Hz) per
// sub-slot, its power to ~26 %; 37 sub-slots in a wideband training span, so a crash lifts only the
// few it covers.
inline constexpr double kLevelSubSlotMs = 5.0;

struct Plan {
    double sample_rate = 48000.0;
    int sps = 0;
    std::vector<double> carriers;  // the profile's DPSK carriers (Hz)
    std::vector<double> noise;     // whole bins between them, >= 1 bin from both (Hz)
    std::vector<double> tones;     // the profile's 16-FSK tones (Hz), empty if it sends none
    // The OFDM grid whose chirp anchor is this profile's chirp (the same sweep, so the same lock):
    // its two LTS symbols start where this profile's training would. Empty if no OFDM anchor
    // shares the chirp (the 500 Hz MC-DPSK chirp sweeps 1000 ms, the 500 Hz OFDM anchor 500 ms).
    size_t ofdm_fft = 0;                 // N
    size_t ofdm_symbol = 0;              // N + CP: the LTS pair repeats at this lag
    std::vector<double> ofdm_carriers;   // every carrier of the grid (Hz)
    bool valid() const { return sps >= 16 && !carriers.empty() && noise.size() >= 2; }
    bool ofdmAnchor() const { return ofdm_fft > 0 && ofdm_symbol > ofdm_fft && ofdm_carriers.size() >= 2; }
};

// The frequencies a frame of this MC-DPSK profile puts its payload on, and those it leaves to noise.
inline Plan planFor(const MultiCarrierDPSKConfig& profile) {
    Plan p;
    p.sample_rate = static_cast<double>(profile.sample_rate);
    p.sps = profile.samples_per_symbol;
    if (p.sps < 16 || profile.num_carriers < 1) return p;
    const double bin = p.sample_rate / static_cast<double>(p.sps);
    for (float f : profile.getCarrierFreqs()) p.carriers.push_back(static_cast<double>(f));
    for (size_t c = 0; c + 1 < p.carriers.size(); ++c) {
        const double spacing = (p.carriers[c + 1] - p.carriers[c]) / bin;
        for (int d = 1; static_cast<double>(d) <= spacing - 1.0 + 1e-6; ++d) {
            p.noise.push_back(p.carriers[c] + static_cast<double>(d) * bin);
        }
    }
    if (handshake_mfsk::fits(profile)) {
        for (float f : handshake_mfsk::configFor(profile).getMfskToneFreqs()) {
            p.tones.push_back(static_cast<double>(f));
        }
    }
    // The production OFDM geometries (ModemEngine installs them): an anchor is [up][gap][down][gap]
    // then two LTS symbols, the gap 100 ms in both waveforms, so a chirp of the same sweep and
    // duration puts the LTS at this profile's training start.
    for (const ModemConfig& g : {presets::balanced(), presets::narrowbandOFDM()}) {
        if (g.chirp_f_start != profile.chirp_f_start || g.chirp_f_end != profile.chirp_f_end ||
            g.chirp_duration_ms != profile.chirp_duration_ms ||
            g.sample_rate != static_cast<uint32_t>(profile.sample_rate)) {
            continue;
        }
        p.ofdm_fft = g.fft_size;
        p.ofdm_symbol = g.getSymbolDuration();
        for (size_t c = 0; c < g.num_carriers; ++c) {
            p.ofdm_carriers.push_back(
                static_cast<double>(ofdm_pilots::carrierFrequencyHzForLogical(g, c)));
        }
        break;
    }
    return p;
}

// The OFDM LTS-pair statistic (BUG-PING-OFDM-ANCHOR): a chirp-anchored OFDM burst sends its two
// training symbols identical, CP included, from the training start ts: x[n + L] = x[n] over
// [ts, ts + L), L = N + CP. On every carrier k the correlators A_k over [a, a + N) and B_k over
// [a + L, a + L + N) (a = ts + CP/2: both windows inside their symbols for a timing error up to
// CP/2) then satisfy B_k = A_k e^{j 2 pi cfo L / fs}: ONE phase on every carrier, whatever the
// channel did to each (multipath, a carrier's fade) - the product B_k conj(A_k) carries |H_k X_k|^2.
// The test is Rayleigh's test of uniformity on the unit phasors u_k = B_k conj(A_k) / |B_k A_k|:
// Z = |sum u_k|^2 / n. Under noise (any level, any spectrum smooth over a bin: the correlators at
// whole-bin spacing over N samples are independent and circular) the u_k are iid uniform, and
// P(Z >= z) -> e^-z, an upper bound at the carrier counts used (Monte Carlo, n = 21 and 59:
// 5.5e-4 and 7.9e-4 at z = 7, e^-7 = 9.1e-4). A crash in one window leaves the phases random; a
// steady CW carrier or power-line harmonic adds at most one unit phasor per carrier it covers, each
// at its own advance over L - it cannot outvote the grid. A deterministic multi-tone signal CAN
// line phasors up (the MC-DPSK training's 8 tones, which restart each symbol: a clean PING's span
// reads Z up to ~8 at some lock timings and CFOs), so evaluate() runs the test only on a frame whose
// training does not visibly show. Power: Z grows as the product's SNR, gamma^2 / (2 gamma + 1) per
// carrier - an anchor at -3 dB average in-band (a peak-normalized "0 dB" frame) reads Z ~ 4-14.
// Returns {Z, n}; n = 0 if the span is too short or digital silence.
inline std::pair<double, int> ltsPairStatistic(const Plan& p, double cfo_hz, const float* span,
                                               size_t span_len,
                                               const std::vector<char>* passed = nullptr) {
    if (!p.ofdmAnchor() || !span) return {0.0, 0};
    const size_t cp = p.ofdm_symbol - p.ofdm_fft;
    const size_t a = cp / 2;
    if (a + p.ofdm_symbol + p.ofdm_fft > span_len) return {0.0, 0};
    const int n = static_cast<int>(p.ofdm_fft);
    std::complex<double> sum(0.0, 0.0);
    int used = 0;
    for (size_t c = 0; c < p.ofdm_carriers.size(); ++c) {
        if (passed && c < passed->size() && !(*passed)[c]) continue;  // no noise of its own (binNoiseFor)
        const double f = p.ofdm_carriers[c];
        const double w = -2.0 * M_PI * (f + cfo_hz) / p.sample_rate;
        const std::complex<double> rot(std::cos(w), std::sin(w));
        std::complex<double> z(1.0, 0.0), acc_a(0.0, 0.0), acc_b(0.0, 0.0);
        const float* xa = span + a;
        const float* xb = span + a + p.ofdm_symbol;
        for (int i = 0; i < n; ++i) {
            acc_a += static_cast<double>(xa[i]) * z;
            acc_b += static_cast<double>(xb[i]) * z;
            z *= rot;
            if ((i & 255) == 255) z /= std::abs(z);
        }
        const std::complex<double> prod = acc_b * std::conj(acc_a);
        const double mag = std::abs(prod);
        if (!(mag > 0.0)) continue;
        sum += prod / mag;
        ++used;
    }
    if (used < 2) return {0.0, 0};
    return {std::norm(sum) / static_cast<double>(used), used};
}

// |(1/n) sum_i x[i] e^{-j 2 pi (f + cfo) i / fs}|^2 for every frequency, over one symbol.
inline void slotPowers(const float* x, int n, const std::vector<double>& freqs, double cfo_hz,
                       double fs, std::vector<double>& out) {
    out.assign(freqs.size(), 0.0);
    for (size_t j = 0; j < freqs.size(); ++j) {
        const double w = -2.0 * M_PI * (freqs[j] + cfo_hz) / fs;
        const std::complex<double> rot(std::cos(w), std::sin(w));
        std::complex<double> z(1.0, 0.0), acc(0.0, 0.0);
        for (int i = 0; i < n; ++i) {
            acc += static_cast<double>(x[i]) * z;
            z *= rot;
            if ((i & 255) == 255) z /= std::abs(z);  // keep the rotator on the unit circle
        }
        out[j] = std::norm(acc / static_cast<double>(n));
    }
}

// P(Gamma(k, 1) >= x) for a whole k >= 1: e^-x sum_{i<k} x^i / i!.
inline double gammaUpperTail(int k, double x) {
    if (!(x > 0.0)) return 1.0;
    double term = 1.0, sum = 1.0;
    for (int i = 1; i < k; ++i) {
        term *= x / static_cast<double>(i);
        sum += term;
    }
    return std::min(1.0, std::exp(-x) * sum);
}

// The chi-square(2k) level-alpha threshold: P(chi2_{2k} >= t) = P(Gamma(k) >= t/2) = alpha.
inline double fisherThreshold(int k, double alpha) {
    double lo = 0.0, hi = 400.0;
    for (int it = 0; it < 200; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (gammaUpperTail(k, 0.5 * mid) > alpha) lo = mid; else hi = mid;
    }
    return hi;
}

// DPSK slot: P(Beta(nc, j) >= a / (a + s)) = P(Binomial(nc + j - 1, x) <= nc - 1).
inline double dpskSlotPValue(double a, double s, int nc, int j) {
    if (!(a + s > 0.0) || nc < 1 || j < 1) return 1.0;
    const double x = a / (a + s);
    const int n = nc + j - 1;
    if (x <= 0.0) return 1.0;
    if (x >= 1.0) return 0.0;
    const double lx = std::log(x), l1x = std::log1p(-x);
    double p = 0.0;
    for (int i = 0; i < nc; ++i) {
        const double lc = std::lgamma(n + 1.0) - std::lgamma(i + 1.0) - std::lgamma(n - i + 1.0);
        p += std::exp(lc + i * lx + (n - i) * l1x);
    }
    return std::clamp(p, 0.0, 1.0);
}

// 16-FSK slot: Fisher's g test, P(max / sum >= g) for m iid exponentials.
inline double mfskSlotPValue(double max_power, double sum_power, int m) {
    if (!(sum_power > 0.0) || m < 2) return 1.0;
    const double g = max_power / sum_power;
    double p = 0.0, c = 1.0;  // c = C(m, j)
    for (int j = 1; j <= m && j * g < 1.0; ++j) {
        c = c * static_cast<double>(m - j + 1) / static_cast<double>(j);
        const double t = c * std::pow(1.0 - static_cast<double>(j) * g, m - 1);
        p += (j % 2 == 1) ? t : -t;
    }
    return std::clamp(p, 0.0, 1.0);
}

inline double fisherTerm(double p) { return -2.0 * std::log(std::max(p, 1e-300)); }

struct Verdict {
    bool valid = false;  // the window, the training and the silence were all read
    int gap_slots = 0;
    int silence_slots = 0;
    int excised = 0;          // frequencies the silence showed occupied
    int unpassed = 0;         // frequencies with no noise of their own (outside the receive filter)
    double dpsk_x = 0.0;      // Fisher statistics over the window (chi-square(2K) under noise)
    double mfsk_x = 0.0;
    double threshold = 0.0;   // per test
    double training_x = 0.0;  // the DPSK statistic of the training with its signal at the margin
    double training_visible_x = 0.0;  // ... of every training symbol, as received
    double noise_window_over_training = 1.0;  // the spans' median noise-bin powers
    bool training_visible = false;    // the frame visibly carries the MC-DPSK training
    // The frame visibly carries the MC-DPSK family: its DPSK training shows, or its window's 16-FSK
    // statistic clears the test (BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR). The OFDM-anchor test and
    // the broadband guard judge only a frame where neither shows.
    bool mcdpsk_visible = false;
    double level_ratio = 0.0; // quietest training-span sub-slot over the louder span's median one
    bool concentrated = false;      // a DPSK or 16-FSK payload's energy is there
    double ofdm_z = 0.0;            // the LTS-pair Rayleigh statistic at the training start
    double ofdm_threshold = 0.0;    // ln(tests / alpha)
    bool ofdm_anchor = false;       // the training span starts with an OFDM anchor's LTS pair
    bool broadband_excess = false;  // the training span's quietest sub-slot stands over the silence
    bool gap_is_noise = false;
    bool informative = false;
    // First contact (no CONNECT can be on the air): the payload hypothesis is a payload at this
    // frame's own level, so the DPSK test's threshold rises to what such a payload clears with
    // probability 1 - kFalseAlarmProbability (payload_floor_x, never below `threshold`).
    double payload_floor_x = 0.0;  // the lower 1e-3 prediction bound of a payload's window statistic
    double first_contact_threshold = 0.0;
    bool gap_is_noise_first_contact = false;
};

// The regularized incomplete beta function I_x(a, b) (continued fraction, modified Lentz).
inline double incompleteBetaRegularized(double a, double b, double x) {
    if (!(x > 0.0)) return 0.0;
    if (!(x < 1.0)) return 1.0;
    const double ln_front = std::lgamma(a + b) - std::lgamma(a) - std::lgamma(b) + a * std::log(x) +
                            b * std::log1p(-x);
    auto cf = [](double aa, double bb, double xx) {
        constexpr double kTiny = 1e-300;
        double c = 1.0, d = 1.0 - (aa + bb) * xx / (aa + 1.0);
        if (std::fabs(d) < kTiny) d = kTiny;
        d = 1.0 / d;
        double h = d;
        for (int m = 1; m <= 300; ++m) {
            const double m2 = 2.0 * m;
            double num = m * (bb - m) * xx / ((aa + m2 - 1.0) * (aa + m2));
            d = 1.0 + num * d; if (std::fabs(d) < kTiny) d = kTiny;
            c = 1.0 + num / c; if (std::fabs(c) < kTiny) c = kTiny;
            d = 1.0 / d; h *= d * c;
            num = -(aa + m) * (aa + bb + m) * xx / ((aa + m2) * (aa + m2 + 1.0));
            d = 1.0 + num * d; if (std::fabs(d) < kTiny) d = kTiny;
            c = 1.0 + num / c; if (std::fabs(c) < kTiny) c = kTiny;
            d = 1.0 / d;
            const double del = d * c;
            h *= del;
            if (std::fabs(del - 1.0) < 1e-14) break;
        }
        return h;
    };
    if (x < (a + 1.0) / (a + b + 2.0)) return std::exp(ln_front) * cf(a, b, x) / a;
    return 1.0 - std::exp(ln_front) * cf(b, a, 1.0 - x) / b;
}

// The upper-tail quantile of Student's t with nu degrees of freedom: P(T > t) = p, from
// P(T > t) = I_{nu / (nu + t^2)}(nu / 2, 1 / 2) / 2 (bisection).
inline double studentUpperQuantile(double nu, double p) {
    double lo = 0.0, hi = 1.0e4;
    for (int it = 0; it < 200; ++it) {
        const double mid = 0.5 * (lo + hi);
        const double tail = 0.5 * incompleteBetaRegularized(0.5 * nu, 0.5, nu / (nu + mid * mid));
        if (tail > p) lo = mid; else hi = mid;
    }
    return hi;
}

// The receive chain's noise in each bin a test reads (BUG-PING-SSB-FILTER-TRAINING-UNSEEN). Every
// test here assumes one noise level in every bin of a slot. A receive filter narrower than the
// chirp breaks that: the bins outside it keep no noise of their own, only what the rectangular
// correlator (sidelobes ~ 1 / (pi d)) leaks in from the passband - from the few samples at the
// window's edges, so those bins move together. A phase test reads them as a pair (noise alone
// through a 300-2100 Hz filter: LTS-pair Z > 8 in 41 of 200 windows over every carrier, 0 of 200 over
// the passband's), the excision's median falls among them and excises the passband (10-30 bins at
// 1.8-1.2 kHz), and the PING's own training then hides behind it. So with the receiver's learned
// noise floor F(g) (SpectralCarrierSense: per bin, so a filter's slope IS the floor), a correlator
// of n samples at f reads noise E = sum_g F(g) |D_n(g - f)|^2 (D_n the Dirichlet kernel; the
// negative-frequency image too). Its own noise is the part inside its main lobe (|g - f| < fs / n),
// the rest leakage. A bin whose own noise is under its leakage carries no evidence of its own and is
// left out of every test; the others are read over E, so each one's noise is unit and the laws above
// hold as derived (a filter's slope and an audio chain's tilt included). Ratios only. Without a floor
// (the carrier sense still learning) every bin is read as received.
struct BinNoise {
    std::vector<double> scale;  // 1 / E (1 without a floor)
    std::vector<char> passed;   // the bin's own noise >= its leakage
    int unpassed = 0;
};
inline BinNoise binNoiseFor(const audio::NoiseFloorShape* floor, const std::vector<double>& freqs,
                            double cfo_hz, int n, double fs) {
    BinNoise b;
    b.scale.assign(freqs.size(), 1.0);
    b.passed.assign(freqs.size(), 1);
    if (!floor || floor->floor.empty() || !(floor->bin_hz > 0.0) || n < 2 || !(fs > 0.0)) return b;
    const double lobe = fs / static_cast<double>(n);
    const auto kernel = [&](double nu) {
        const double den = static_cast<double>(n) * std::sin(M_PI * nu / fs);
        if (std::fabs(den) < 1e-12) return 1.0;
        const double r = std::sin(M_PI * nu * static_cast<double>(n) / fs) / den;
        return r * r;
    };
    for (size_t j = 0; j < freqs.size(); ++j) {
        const double f = freqs[j] + cfo_hz;
        double own = 0.0, leak = 0.0;
        for (size_t k = 0; k < floor->floor.size(); ++k) {
            const double g = floor->first_hz + static_cast<double>(k) * floor->bin_hz;
            const double F = static_cast<double>(floor->floor[k]);
            const double d = g - f;
            if (std::fabs(d) < lobe) own += F * kernel(d); else leak += F * kernel(d);
            leak += F * kernel(g + f);
        }
        if (!(own > 0.0) || own < leak) {
            b.passed[j] = 0;
            ++b.unpassed;
            continue;
        }
        b.scale[j] = 1.0 / (own + leak);
    }
    return b;
}

namespace detail {
struct SlotSet {
    std::vector<std::vector<double>> carrier, noise, tone;
    // Each bin read over its own noise (binNoiseFor); null: as received.
    const std::vector<double>* scale_c = nullptr;
    const std::vector<double>* scale_n = nullptr;
    const std::vector<double>* scale_t = nullptr;
    static void scaled(std::vector<double>& v, const std::vector<double>* sc) {
        if (!sc) return;
        for (size_t i = 0; i < v.size() && i < sc->size(); ++i) v[i] *= (*sc)[i];
    }
    void add(const float* x, const Plan& p, double cfo) {
        carrier.emplace_back();
        noise.emplace_back();
        tone.emplace_back();
        slotPowers(x, p.sps, p.carriers, cfo, p.sample_rate, carrier.back());
        slotPowers(x, p.sps, p.noise, cfo, p.sample_rate, noise.back());
        slotPowers(x, p.sps, p.tones, cfo, p.sample_rate, tone.back());
        scaled(carrier.back(), scale_c);
        scaled(noise.back(), scale_n);
        scaled(tone.back(), scale_t);
    }
    size_t size() const { return carrier.size(); }
};
inline double maskedSum(const std::vector<double>& v, const std::vector<char>& keep, int* n = nullptr) {
    double s = 0.0;
    int c = 0;
    for (size_t i = 0; i < v.size(); ++i) {
        if (keep[i]) { s += v[i]; ++c; }
    }
    if (n) *n = c;
    return s;
}
// The in-band power of each whole kLevelSubSlotMs of a span through the signal-band FIR (primed on
// `prime` samples before it, or on the span's own first taps).
inline std::vector<double> inBandSubSlotPowers(const float* x, size_t len, const float* prime,
                                               size_t prime_len, double fs) {
    constexpr size_t kTaps = 101;
    FIRFilter fir = FIRFilter::bandpass(kTaps, 50.0f, 2950.0f, static_cast<float>(fs));
    size_t start = 0;
    if (prime && prime_len >= kTaps) {
        for (size_t i = prime_len - kTaps; i < prime_len; ++i) fir.process(prime[i]);
    } else {
        start = std::min(len, kTaps);
        for (size_t i = 0; i < start; ++i) fir.process(x[i]);
    }
    const size_t sub = static_cast<size_t>(fs * kLevelSubSlotMs / 1000.0);
    std::vector<double> out;
    double acc = 0.0;
    size_t in_sub = 0;
    for (size_t i = start; i < len; ++i) {
        const double y = fir.process(x[i]);
        acc += y * y;
        if (++in_sub == sub) {
            out.push_back(acc / static_cast<double>(sub));
            acc = 0.0;
            in_sub = 0;
        }
    }
    return out;
}
inline double median(std::vector<double> v) {
    if (v.empty()) return 0.0;
    const size_t m = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(m), v.end());
    double hi = v[m];
    if (v.size() % 2 == 1) return hi;
    const double lo = *std::max_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(m));
    return 0.5 * (lo + hi);
}
}  // namespace detail

// training: the frame's training and reference symbols, from the sync; gap: the window after them
// (contiguous with the training); silence: the frame's silent spans (guards already trimmed). Each
// span is cut into whole symbol slots. informative_margin_db: the fade/estimation allowance between
// the training and the window.
inline Verdict evaluate(const Plan& p, double cfo_hz, const float* training, size_t training_len,
                        const float* gap, size_t gap_len,
                        const std::vector<std::pair<const float*, size_t>>& silence,
                        double informative_margin_db,
                        const audio::NoiseFloorShape* noise_floor = nullptr) {
    Verdict v;
    if (!p.valid() || !training || !gap) return v;
    const size_t n = static_cast<size_t>(p.sps);
    const int k = static_cast<int>(gap_len / n);
    const int n_train = static_cast<int>(training_len / n);
    const int k_train = std::min(k, n_train);
    if (k < 1 || k_train < 1) return v;

    // Each bin over its own noise, the bins with none of their own left out (binNoiseFor).
    const BinNoise bn_c = binNoiseFor(noise_floor, p.carriers, cfo_hz, p.sps, p.sample_rate);
    const BinNoise bn_n = binNoiseFor(noise_floor, p.noise, cfo_hz, p.sps, p.sample_rate);
    const BinNoise bn_t = binNoiseFor(noise_floor, p.tones, cfo_hz, p.sps, p.sample_rate);
    v.unpassed = bn_c.unpassed + bn_n.unpassed + bn_t.unpassed;
    detail::SlotSet g, t, s;
    for (detail::SlotSet* set : {&g, &t, &s}) {
        if (!noise_floor) break;
        set->scale_c = &bn_c.scale;
        set->scale_n = &bn_n.scale;
        set->scale_t = &bn_t.scale;
    }
    for (int i = 0; i < k; ++i) g.add(gap + static_cast<size_t>(i) * n, p, cfo_hz);
    // Every training symbol (the last k: nearest the window, the payload's per-carrier level).
    for (int i = 0; i < n_train; ++i) t.add(training + static_cast<size_t>(i) * n, p, cfo_hz);
    for (const auto& [x, len] : silence) {
        if (!x) continue;
        const size_t slots = len / n;
        const size_t lead = (len - slots * n) / 2;  // centred in the span
        for (size_t i = 0; i < slots; ++i) s.add(x + lead + i * n, p, cfo_hz);
    }
    v.gap_slots = k;
    v.silence_slots = static_cast<int>(s.size());
    if (s.size() < 1) return v;

    // Excision: a frequency the silence shows occupied. Each silent slot's level is the median of its
    // bin powers over ln 2 (an exponential's median), robust to the interferers being looked for.
    std::vector<char> keep_c = bn_c.passed, keep_n = bn_n.passed, keep_t = bn_t.passed;
    {
        std::vector<double> level(s.size());
        for (size_t i = 0; i < s.size(); ++i) {
            // Over the bins with noise of their own: a filter's empty bins would pull the median
            // under the passband's noise and excise the passband.
            std::vector<double> all;
            for (size_t b = 0; b < keep_c.size(); ++b) if (keep_c[b]) all.push_back(s.carrier[i][b]);
            for (size_t b = 0; b < keep_n.size(); ++b) if (keep_n[b]) all.push_back(s.noise[i][b]);
            for (size_t b = 0; b < keep_t.size(); ++b) if (keep_t[b]) all.push_back(s.tone[i][b]);
            level[i] = std::max(detail::median(all) / std::log(2.0), 1e-300);
        }
        const int ks = static_cast<int>(s.size());
        auto occupied = [&](const std::vector<std::vector<double>>& set, size_t b) {
            double e = 0.0;
            for (size_t i = 0; i < s.size(); ++i) e += set[i][b] / level[i];
            return gammaUpperTail(ks, e) < kExcisionFalseProbability;
        };
        for (size_t b = 0; b < keep_c.size(); ++b) if (keep_c[b] && occupied(s.carrier, b)) { keep_c[b] = 0; ++v.excised; }
        for (size_t b = 0; b < keep_n.size(); ++b) if (keep_n[b] && occupied(s.noise, b)) { keep_n[b] = 0; ++v.excised; }
        for (size_t b = 0; b < keep_t.size(); ++b) if (keep_t[b] && occupied(s.tone, b)) { keep_t[b] = 0; ++v.excised; }
    }
    int nc = 0, nj = 0, nm = 0;
    for (char c : keep_c) nc += c;
    for (char c : keep_n) nj += c;
    for (char c : keep_t) nm += c;
    const bool dpsk_test = nc >= 1 && nj >= 2;
    const bool mfsk_test = nm >= 2;
    if (!dpsk_test && !mfsk_test) return v;
    // The OFDM test runs where the plan has an anchor sharing this chirp and the span holds its pair.
    const bool ofdm_test = p.ofdmAnchor() &&
                           (p.ofdm_symbol - p.ofdm_fft) / 2 + p.ofdm_symbol + p.ofdm_fft <= training_len;
    // One false-alarm budget for every test that can call a PING a frame (Bonferroni).
    const int tests = (dpsk_test ? 1 : 0) + (mfsk_test ? 1 : 0) + (ofdm_test ? 1 : 0);
    v.threshold = fisherThreshold(k, kFalseAlarmProbability / tests);
    // Concentration in the window.
    for (int i = 0; i < k; ++i) {
        if (dpsk_test) {
            const double a = detail::maskedSum(g.carrier[i], keep_c);
            const double sn = detail::maskedSum(g.noise[i], keep_n);
            v.dpsk_x += fisherTerm(dpskSlotPValue(a, sn, nc, nj));
        }
        if (mfsk_test) {
            double mx = 0.0, sum = 0.0;
            for (size_t b = 0; b < g.tone[i].size(); ++b) {
                if (!keep_t[b]) continue;
                mx = std::max(mx, g.tone[i][b]);
                sum += g.tone[i][b];
            }
            v.mfsk_x += fisherTerm(mfskSlotPValue(mx, sum, nm));
        }
    }
    v.concentrated = (dpsk_test && v.dpsk_x > v.threshold) || (mfsk_test && v.mfsk_x > v.threshold);

    // The training's own DPSK statistic over all its symbols: is this frame visibly an MC-DPSK frame?
    if (dpsk_test) {
        for (size_t i = 0; i < t.size(); ++i) {
            const double a = detail::maskedSum(t.carrier[i], keep_c);
            const double sn = detail::maskedSum(t.noise[i], keep_n);
            v.training_visible_x += fisherTerm(dpskSlotPValue(a, sn, nc, nj));
        }
        v.training_visible = v.training_visible_x >
                             fisherThreshold(static_cast<int>(t.size()), kFalseAlarmProbability / tests);
    }
    // A 16-FSK frame's training is the 8-carrier DPSK training, under its payload's level: below ~0 dB
    // in-band it shows on few frames while the payload (one tone at the full PEP) shows from ~-9 dB.
    // Its statistic, the loudest tone bin over the 16 bins' sum per slot, is scale-free, and an OFDM
    // symbol fills those bins alike at any level: an OFDM anchor's window does not clear it.
    v.mcdpsk_visible = v.training_visible || (mfsk_test && v.mfsk_x > v.threshold);

    // The OFDM anchor test, for a frame that does not visibly carry the MC-DPSK family (as the
    // broadband guard below): a visible training or 16-FSK payload makes the frame an MC-DPSK frame, and the training's
    // own 8 tones - restarting each symbol, the pair windows straddling symbols - leave deterministic
    // phasors in the bins around them (a clean PING's span reads Z up to ~8 at a lock 50 Hz off).
    // Under noise the gate changes nothing (its false-alarm share is the test's own).
    if (ofdm_test) {
        const BinNoise bn_o =
            binNoiseFor(noise_floor, p.ofdm_carriers, cfo_hz, static_cast<int>(p.ofdm_fft), p.sample_rate);
        v.unpassed += bn_o.unpassed;
        const auto [z, used] = ltsPairStatistic(p, cfo_hz, training, training_len, &bn_o.passed);
        v.ofdm_z = z;
        v.ofdm_threshold = std::log(static_cast<double>(tests) / kFalseAlarmProbability);
        v.ofdm_anchor = !v.mcdpsk_visible && used >= 2 && z > v.ofdm_threshold;
    }

    // Broadband excess, for a frame that does not visibly carry the MC-DPSK family: the quietest
    // sub-slot of the training span against the louder silent span's median sub-slot.
    const auto frame_powers =
        detail::inBandSubSlotPowers(training, training_len, nullptr, 0, p.sample_rate);
    double silent_level = 0.0;
    for (const auto& [x, len] : silence) {
        if (!x) continue;
        const auto powers = detail::inBandSubSlotPowers(x, len, nullptr, 0, p.sample_rate);
        if (!powers.empty()) silent_level = std::max(silent_level, detail::median(powers));
    }
    const double frame_quietest = frame_powers.empty()
        ? 0.0 : *std::min_element(frame_powers.begin(), frame_powers.end());
    v.level_ratio = silent_level > 0.0 ? frame_quietest / silent_level : 0.0;
    v.broadband_excess =
        !v.mcdpsk_visible && (!(silent_level > 0.0) || v.level_ratio > 1.0);

    // Informative: the training's symbols, their signal taken down by the margin AND to the window's
    // own noise level, carry enough evidence per symbol that the window's k symbols at that level would
    // clear its DPSK test - the mean of the per-symbol Fisher terms over every training symbol (a
    // steadier estimate than any k of them), times k. The noise levels are each span's median
    // noise-bin power (a crash moves neither); noise that swells from the training to the window
    // lowers a payload's SNR there by as much (80 m bed: a CONNECT whose window sat 6 dB up read as
    // noise under an informative training), a quieter window is not credited.
    if (dpsk_test && !t.carrier.empty()) {
        auto noiseLevels = [&](const detail::SlotSet& set) {
            std::vector<double> lv;
            for (size_t i = 0; i < set.size(); ++i) {
                int c = 0;
                const double sn = detail::maskedSum(set.noise[i], keep_n, &c);
                lv.push_back(sn / static_cast<double>(std::max(1, c)));
            }
            return detail::median(lv);
        };
        const double noise_train = noiseLevels(t);
        const double noise_window = noiseLevels(g);
        v.noise_window_over_training =
            noise_train > 0.0 ? noise_window / noise_train : 1.0;
        const double att = std::pow(10.0, -informative_margin_db / 10.0) /
                           std::max(1.0, v.noise_window_over_training);
        double sum = 0.0, sum_sq = 0.0;
        for (size_t i = 0; i < t.size(); ++i) {
            const double a = detail::maskedSum(t.carrier[i], keep_c);
            const double sn = detail::maskedSum(t.noise[i], keep_n);
            const double noise_in_carriers = sn * static_cast<double>(nc) / static_cast<double>(nj);
            const double a_margin = noise_in_carriers + std::max(0.0, a - noise_in_carriers) * att;
            const double term = fisherTerm(dpskSlotPValue(a_margin, sn, nc, nj));
            sum += term;
            sum_sq += term * term;
        }
        const double n_t = static_cast<double>(t.size());
        v.training_x = sum * static_cast<double>(k) / n_t;
        v.informative = v.training_x > v.threshold;
        // The same yardstick read the other way (first contact): a payload at the frame's own
        // level, down the margin, is k more symbols like the training's at the margin - the same
        // carriers, level and slot alignment (a 16-FSK payload is the 16-FSK test's) - so the
        // window's Fisher sum is a sum of k draws from the distribution the n training terms
        // sample. Its lower prediction bound at kFalseAlarmProbability, with that distribution's
        // mean and variance estimated from the n terms (normal model, Student's t with n - 1
        // degrees of freedom: k m - t s sqrt(k + k^2 / n)), is the least a payload of this frame
        // reads. A window concentrated over the noise quantile but under that bound is neither
        // hypothesis's typical reading; the likelier one at first contact - where no CONNECT can
        // be on the air - is noise.
        const double mean = sum / n_t;
        const double var = n_t > 1.0 ? std::max(0.0, (sum_sq - n_t * mean * mean) / (n_t - 1.0)) : 0.0;
        const double kk = static_cast<double>(k);
        v.payload_floor_x =
            n_t > 1.0 ? kk * mean - studentUpperQuantile(n_t - 1.0, kFalseAlarmProbability) *
                                        std::sqrt(var * (kk + kk * kk / n_t))
                      : 0.0;
    }
    v.valid = true;
    v.gap_is_noise = !v.concentrated && !v.ofdm_anchor && !v.broadband_excess;
    v.first_contact_threshold = std::max(v.threshold, v.payload_floor_x);
    const bool concentrated_first_contact =
        (dpsk_test && v.dpsk_x > v.first_contact_threshold) ||
        (mfsk_test && v.mfsk_x > v.threshold);
    v.gap_is_noise_first_contact =
        !concentrated_first_contact && !v.ofdm_anchor && !v.broadband_excess;
    return v;
}

}  // namespace ping_gap_spectral
}  // namespace gui
}  // namespace ultra
