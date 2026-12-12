// BUG-NB-CHIRP-FALSE-LOCK-FILTERED: the dual-chirp detector's threshold must be
// referenced to the noise actually in the chirp's band.
//
// A normalized matched-filter correlation against noise has a spread set by the noise inside the
// template's band. White noise over the whole 24 kHz stream leaves a 500 Hz chirp's noise peaks
// near 0.03; a radio's 500 Hz IF filter puts all the noise in that band and lifts them to
// 0.16-0.21 (GUI narrowband behind --rx-filter 1250-1750: 16-21 false "anchors" per station per
// 4 KB transfer at the fixed 0.15 threshold, against 0.99 for every real one).
//
// 1. Band-limited noise alone (1250-1750 Hz): the narrowband detector reports no chirp.
// 2. A real narrowband dual chirp in that noise at an in-band SNR of 0 and -6 dB is still found.
// 3. White noise: no chirp for the narrowband or the wideband detector, and the noise-referenced
//    floor stays under the fixed 0.15 - every decision there is the one the fixed threshold made.
// 4. A wideband chirp at an in-band SNR of -4 dB in white noise is still found (the fixed
//    threshold's own reach there: -10 dB in-band is -20 dB over the whole 24 kHz, correlation 0.1).
// 5. BUG-NB-CHIRP-FALSE-LOCK-NONSTATIONARY: a strong real chirp ENTERING the window (its start in
//    the last part of the buffer, its own lag beyond the search) must not lower the floor under the
//    noise-only lags. The normalized correlation of a lag whose window holds the chirp's leading
//    edge is divided by that energy, so those lags read low; with enough of them the buffer's median
//    - the noise reference - fell, and a noise-only lag cleared it (a 500 Hz receiver locked at
//    0.16 on noise while a CONNECT's chirp came in, and PINGed the CONNECT). The floor is now also
//    taken at the peak's own lag.
// 6. BUG-CHIRP-TD-COARSE-GRID: a dual chirp found late in the window leaves its down-chirp search
//    under two templates long. That search ran in the time domain on a 1 ms grid at the fixed 0.15
//    threshold: a -10 dB chirp's down half (correlation ~0.1, floor ~0.04) was refused, and a CFO
//    that moved the down peak between grid points (2 x 10 samples/Hz) read it on the peak's skirt.
//    Every chirp correlation now runs the FFT path: every lag, the noise-referenced floor.
// 7. The detector reuses its correlation buffers from search to search (ARCHITECTURE_PLAN Layer 2
//    slice 4): an instance that searched a window longer than its FFT, then searches a shorter one,
//    returns what a fresh instance returns on it, bit for bit (a stale tail past the shorter input
//    changes the FFT's rounding at every lag).
#include "sync/chirp_sync.hpp"
#include "ultra/dsp.hpp"
#include "ultra/logging.hpp"

#include <cmath>
#include <iostream>
#include <random>
#include <vector>

using namespace ultra;
using namespace ultra::sync;

namespace {
int failures = 0;
#define CHECK(cond, msg)                                         \
    do {                                                         \
        if (!(cond)) {                                           \
            ++failures;                                          \
            std::cout << "FAIL: " << msg << "\n";                \
        }                                                        \
    } while (0)

constexpr float kFs = 48000.0f;
constexpr size_t kWindow = 120000;  // the receiver's 2.5 s full-anchor search window

std::vector<float> whiteNoise(size_t n, uint32_t seed, float sigma) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> g(0.0f, sigma);
    std::vector<float> v(n);
    for (auto& x : v) x = g(rng);
    return v;
}

// White Gaussian noise brick-wall filtered to [lo, hi] Hz (one power-of-2 block, the first n
// samples kept), scaled to unit in-band RMS.
std::vector<float> bandNoise(size_t n, uint32_t seed, float lo, float hi) {
    size_t m = 1;
    while (m < n) m <<= 1;
    const auto w = whiteNoise(m, seed, 1.0f);
    FFT fft(m);
    std::vector<Complex> in(m), spec(m), out(m);
    for (size_t i = 0; i < m; ++i) in[i] = Complex(w[i], 0.0f);
    fft.forward(in, spec);
    for (size_t k = 0; k < m; ++k) {
        const float f = static_cast<float>(k) * kFs / static_cast<float>(m);
        const float f_abs = (k <= m / 2) ? f : kFs - f;
        if (f_abs < lo || f_abs > hi) spec[k] = Complex(0.0f, 0.0f);
    }
    fft.inverse(spec, out);
    std::vector<float> v(n);
    double e = 0.0;
    for (size_t i = 0; i < n; ++i) {
        v[i] = out[i].real();
        e += static_cast<double>(v[i]) * v[i];
    }
    const float rms = static_cast<float>(std::sqrt(e / static_cast<double>(n)));
    for (auto& x : v) x /= rms;
    return v;
}

ChirpConfig narrowConfig() {
    ChirpConfig c;
    c.f_start = 1250.0f;
    c.f_end = 1750.0f;
    return c;
}

// Mean power of the chirp burst while it is on (the in-band signal power the SNR refers to).
float chirpOnPower(const std::vector<float>& chirp) {
    double e = 0.0;
    size_t on = 0;
    for (float s : chirp) {
        if (std::fabs(s) > 1e-6f) {
            e += static_cast<double>(s) * s;
            ++on;
        }
    }
    return on ? static_cast<float>(e / static_cast<double>(on)) : 0.0f;
}

int falseLocks(const ChirpSync& sync, bool band_limited, float lo, float hi, int windows,
               uint32_t seed0) {
    int locks = 0;
    for (int w = 0; w < windows; ++w) {
        const auto noise = band_limited
                               ? bandNoise(kWindow, seed0 + static_cast<uint32_t>(w), lo, hi)
                               : whiteNoise(kWindow, seed0 + static_cast<uint32_t>(w), 1.0f);
        if (sync.detectDualChirp(SampleSpan(noise.data(), noise.size()), 0.15f).success) ++locks;
    }
    return locks;
}

bool findsChirp(const ChirpSync& sync, bool band_limited, float lo, float hi, float snr_db,
                uint32_t seed) {
    const auto chirp = sync.generate();
    auto noise = band_limited ? bandNoise(kWindow, seed, lo, hi) : whiteNoise(kWindow, seed, 1.0f);
    // White noise is scaled so that its power INSIDE the chirp's band sets the SNR.
    const float in_band_fraction = band_limited ? 1.0f : (hi - lo) / (kFs / 2.0f);
    const float noise_in_band = in_band_fraction;  // unit total power
    const float signal_power = chirpOnPower(chirp);
    const float gain = std::sqrt(noise_in_band * std::pow(10.0f, snr_db / 10.0f) / signal_power);
    const size_t offset = 20000;
    for (size_t i = 0; i < chirp.size() && offset + i < noise.size(); ++i) {
        noise[offset + i] += gain * chirp[i];
    }
    const auto r = sync.detectDualChirp(SampleSpan(noise.data(), noise.size()), 0.15f);
    return r.success && std::abs(r.up_chirp_start - static_cast<int>(offset)) < 400;
}
// Windows of band-limited noise into which a strong dual chirp is entering at `chirp_at` (its
// in-band SNR snr_db), past the up search's last lag: how often the detector claims an up chirp
// anyway (every claim is false - the chirp's own lag is not searched).
int noiseLagUpClaims(const ChirpSync& sync, int windows, uint32_t seed0, size_t chirp_at,
                     float snr_db) {
    const auto chirp = sync.generate();
    const float gain = std::sqrt(std::pow(10.0f, snr_db / 10.0f) / chirpOnPower(chirp));
    int claims = 0;
    for (int w = 0; w < windows; ++w) {
        auto x = bandNoise(kWindow, seed0 + static_cast<uint32_t>(w), 1250.0f, 1750.0f);
        for (size_t i = 0; chirp_at + i < x.size() && i < chirp.size(); ++i) {
            x[chirp_at + i] += gain * chirp[i];
        }
        const auto r = sync.detectDualChirp(SampleSpan(x.data(), x.size()), 0.15f);
        if (r.strongest_up_candidate_start >= 0) ++claims;
    }
    return claims;
}

// A wideband dual chirp sent with a dial offset of cfo_hz, its up chirp at up_at in a window of
// white noise, at an in-band SNR of snr_db: found with both halves where they are?
bool lateChirpFound(float snr_db, float cfo_hz, size_t up_at, uint32_t seed, float* down_corr) {
    ChirpConfig tx_config;
    tx_config.tx_cfo_hz = cfo_hz;
    const auto chirp = ChirpSync(tx_config).generate();
    const ChirpSync rx;
    auto x = whiteNoise(kWindow, seed, 1.0f);
    const float in_band_fraction = (2700.0f - 300.0f) / (kFs / 2.0f);
    const float gain = std::sqrt(in_band_fraction * std::pow(10.0f, snr_db / 10.0f) / chirpOnPower(chirp));
    for (size_t i = 0; i < chirp.size() && up_at + i < x.size(); ++i) x[up_at + i] += gain * chirp[i];
    const auto r = rx.detectDualChirp(SampleSpan(x.data(), x.size()), 0.15f);
    if (down_corr) *down_corr = r.down_correlation;
    const size_t gap = static_cast<size_t>(kFs * rx.getConfig().gap_ms / 1000.0f);
    const int down_at = static_cast<int>(up_at + rx.getChirpSamples() + gap);
    return r.success && std::abs(r.up_chirp_start - static_cast<int>(up_at)) < 400 &&
           std::abs(r.down_chirp_start - down_at) < 400;
}
}  // namespace

int main() {
    ultra::setLogLevel(ultra::LogLevel::ERROR);
    const ChirpSync narrow(narrowConfig());
    const ChirpSync wide;  // 300-2700 Hz

    const int nb_locks = falseLocks(narrow, /*band_limited=*/true, 1250.0f, 1750.0f, 30, 100);
    std::cout << "band-limited noise, narrowband detector: " << nb_locks << " false locks in 30 "
              << "windows (floor " << narrow.lastNoiseFloorCorrelation() << ")\n";
    CHECK(nb_locks == 0, "noise filtered to the chirp's band must not read as a chirp");

    for (float snr : {0.0f, -6.0f}) {
        int found = 0;
        for (uint32_t s = 0; s < 6; ++s) found += findsChirp(narrow, true, 1250.0f, 1750.0f, snr, 500 + s);
        std::cout << "narrowband chirp in band-limited noise at " << snr << " dB: " << found
                  << "/6 found\n";
        CHECK(found == 6, "a real narrowband chirp at " << snr << " dB in-band must be found");
    }

    const int nb_white = falseLocks(narrow, false, 0, 0, 10, 200);
    const float nb_white_floor = narrow.lastNoiseFloorCorrelation();
    const int wb_white = falseLocks(wide, false, 0, 0, 10, 300);
    const float wb_white_floor = wide.lastNoiseFloorCorrelation();
    std::cout << "white noise: narrowband " << nb_white << " / wideband " << wb_white
              << " false locks; floors " << nb_white_floor << " / " << wb_white_floor << "\n";
    CHECK(nb_white == 0 && wb_white == 0, "white noise must not read as a chirp");
    CHECK(nb_white_floor < 0.15f && wb_white_floor < 0.15f,
          "in white noise the noise-referenced floor stays under the fixed threshold");

    int wb_found = 0;
    for (uint32_t s = 0; s < 6; ++s) wb_found += findsChirp(wide, false, 300.0f, 2700.0f, -4.0f, 700 + s);
    std::cout << "wideband chirp in white noise at -4 dB in-band: " << wb_found << "/6 found\n";
    CHECK(wb_found == 6, "the wideband chirp's sensitivity in white noise is unchanged");

    {
        // The 500 Hz MC-DPSK handshake chirp (1000 ms sweeps), as in the incident.
        ChirpConfig c = narrowConfig();
        c.duration_ms = 1000.0f;
        const ChirpSync nb_handshake(c);
        int claims = 0, windows = 0;
        for (size_t at : {80000u, 90000u, 100000u}) {
            claims += noiseLagUpClaims(nb_handshake, 20, 900 + static_cast<uint32_t>(at / 1000), at,
                                       14.0f);
            windows += 20;
        }
        std::cout << "a +14 dB chirp entering band-limited noise: " << claims << "/" << windows
                  << " windows claim an up chirp before it\n";
        CHECK(claims == 0, "a chirp entering the window must not lower the floor under noise-only lags");
    }

    {
        // The up chirp at 62000 of 120000: the down search spans 46000 samples (< 2 x 24000).
        constexpr size_t kLateUp = 62000;
        int weak = 0, weak_under_fixed = 0;
        for (uint32_t s = 0; s < 6; ++s) {
            float down_corr = 0.0f;
            weak += lateChirpFound(-10.0f, 0.0f, kLateUp, 1100 + s, &down_corr) ? 1 : 0;
            weak_under_fixed += (down_corr > 0.0f && down_corr < 0.15f) ? 1 : 0;
        }
        std::cout << "a -10 dB chirp late in the window: " << weak << "/6 found, " << weak_under_fixed
                  << " down halves under the fixed 0.15\n";
        CHECK(weak == 6, "a -10 dB dual chirp late in the window must be found");
        CHECK(weak_under_fixed >= 3, "the case under test: down halves the fixed 0.15 refused");
        // Dial offsets that move the down peak 12-36 samples off the old 48-sample grid.
        int offset_found = 0;
        uint32_t seed = 1200;
        for (float cfo : {0.6f, 1.2f, 1.8f, 3.0f, 4.2f, 5.4f}) {
            offset_found += lateChirpFound(-4.0f, cfo, kLateUp, seed++, nullptr) ? 1 : 0;
        }
        std::cout << "a -4 dB chirp late in the window at 0.6-5.4 Hz: " << offset_found << "/6 found\n";
        CHECK(offset_found == 6, "a -4 dB dual chirp late in the window must be found at any dial offset");
    }

    {
        // 7. A search after a longer one: the same result as a fresh instance's, bit for bit.
        ChirpConfig tx_config;
        tx_config.tx_cfo_hz = 3.3f;
        const auto chirp = ChirpSync(tx_config).generate();
        const float in_band_fraction = (2700.0f - 300.0f) / (kFs / 2.0f);
        const float gain = std::sqrt(in_band_fraction * std::pow(10.0f, -4.0f / 10.0f) / chirpOnPower(chirp));
        auto longer = whiteNoise(140000, 1300, 1.0f);  // past the 131072-sample FFT: all of it written
        for (size_t i = 0; i < chirp.size(); ++i) longer[30000 + i] += gain * chirp[i];
        auto shorter = whiteNoise(70000, 1301, 1.0f);
        for (size_t i = 0; i < chirp.size(); ++i) shorter[5000 + i] += gain * chirp[i];
        const ChirpSync reused;
        const auto first = reused.detectDualChirp(SampleSpan(longer.data(), longer.size()), 0.15f);
        const auto again = reused.detectDualChirp(SampleSpan(shorter.data(), shorter.size()), 0.15f);
        const float again_floor = reused.lastNoiseFloorCorrelation();
        const ChirpSync fresh;
        const auto ref = fresh.detectDualChirp(SampleSpan(shorter.data(), shorter.size()), 0.15f);
        const bool same = again.success == ref.success && again.up_chirp_start == ref.up_chirp_start &&
                          again.down_chirp_start == ref.down_chirp_start &&
                          again.strongest_up_candidate_start == ref.strongest_up_candidate_start &&
                          again.cfo_hz == ref.cfo_hz && again.up_correlation == ref.up_correlation &&
                          again.down_correlation == ref.down_correlation &&
                          again.gap_error_samples == ref.gap_error_samples &&
                          again_floor == fresh.lastNoiseFloorCorrelation();
        std::cout << "a search after a longer one: " << (first.success ? "found" : "missed")
                  << " then " << (again.success ? "found" : "missed") << " at " << again.up_chirp_start
                  << " (corr " << again.up_correlation << " / " << again.down_correlation << ", CFO "
                  << again.cfo_hz << " Hz), a fresh instance " << ref.up_chirp_start << " ("
                  << ref.up_correlation << " / " << ref.down_correlation << ")\n";
        CHECK(first.success && again.success, "both dual chirps must be found");
        CHECK(same, "a reused detector must return exactly what a fresh one returns");
    }

    if (failures) {
        std::cout << "ChirpCfar: " << failures << " failure(s)\n";
        return 1;
    }
    std::cout << "ChirpCfar: all checks passed\n";
    return 0;
}
