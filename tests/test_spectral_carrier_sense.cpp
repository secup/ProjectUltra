// INV-CS-SPECTRAL-001: carrier sense with the processing gain of the modem's own signals.
//
// The energy test this replaced (the in-band RMS over twice its floor, until 2026-12-06) read busy
// from ~+5 dB in-band and ran only in OFDM sessions; a DISCONNECT retry keyed over the peer's 5 dB
// tone ACK (TNC sweep 6, Good 5 dB seed 45, BUG-CLOSE-RETRY-BLIND-TO-TONE-ACK). The spectral
// detector tests each 23 Hz bin's averaged power against that bin's own floor, and the passband's
// summed power over its floors, at thresholds derived from the noise statistics for a false-busy
// budget of 6 per hour (half per bin, half over the band).
//
//  1. The statistics: the Welch shape of a 4-periodogram Hann/50 % average - the periodograms' power
//     correlation is the square of the window overlap's 1/6, so 4 / (1 + 2 (3/4) / 36) = 3.84 - a
//     finite threshold for every history depth, and the band sum's law: neighbouring Hann bins'
//     powers correlate 4/9, which with the frames' overlap gives a 115-bin sum the Gamma shape 59.4
//     (one periodogram) and 223.3 (the block) - the eigenvalues of the exact covariance give the same.
//  2. Noise alone - white at three levels 70 dB apart, an SSB filter's skirt, a 500 Hz IF filter -
//     holds the false-busy budget (INV-RX-LEVEL-001: no absolute level is read).
//  3. What the energy test could not hear: a tone ACK (the real encoder) at 0 dB in-band with 50 ms
//     symbols and at -5 dB with 200 ms symbols, 16-FSK-like tones at 0 dB - each read busy within
//     300 ms of its start (the sweep-6 collision keyed 400 ms into the ACK). A chirp alone (+6 dB):
//     its sweep crosses a bin in ~5 ms, so the block average holds ~1/24 of a tone's level; in a frame
//     the training and the body that follow it are read.
//  4. Broadband: band-limited noise and OFDM-like bursts (wideband 59 carriers, 500 Hz 21 carriers)
//     at -2 dB in-band, read within 300 ms. OFDM is flat over its band: no bin stands above the rest,
//     so only the band sum reads it there (a bin from ~+9 dB wideband).
//  5. What the floor must survive (found in review before merge): a strong tone that ducks a rig's
//     AGC is still read busy through it; a weak tone right after a long strong burst is read (the
//     burst never became the floor); a 30 s fixed-carrier burst (DBPSK/DQPSK MC-DPSK) is read to its
//     end; a 20 s OFDM transmission at -3 dB, under every bin's threshold, is read to its end (the
//     band holds every bin's learning); a muted input, a blanked stretch and a 20 dB drop read
//     nothing, during or after; a carrier that stays, and a noise rise, become the floor after the
//     40 s relearn horizon (bounded).
//  7. The single-frame test lets go within 110 ms of a burst's end - broadband noise, fixed carriers,
//     and OFDM (wideband +2 dB, 500 Hz +5 dB) read through.
// The lowest SNR each signal is found at is printed (not asserted).
#include "audio/spectral_carrier_sense.hpp"
#include "sync/chirp_sync.hpp"
#include "waveform/tone_burst_ack/tone_burst_encoder.hpp"
#include "ultra/logging.hpp"

#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <vector>

using ultra::audio::SpectralCarrierSense;
using Clock = SpectralCarrierSense::Clock;

namespace {
int failures = 0;
#define CHECK(cond, ...)                         \
    do {                                         \
        if (!(cond)) {                           \
            ++failures;                          \
            std::printf("FAIL: " __VA_ARGS__);   \
            std::printf("\n");                   \
        }                                        \
    } while (0)

constexpr double kFs = 48000.0;
constexpr double kPi = 3.14159265358979323846;
// The modem's in-band reference: 50-2950 Hz.
constexpr double kInBandFraction = 2900.0 / 24000.0;

// RBJ biquad (2nd order); a cascade of two gives a 4th-order skirt like a radio's filter.
struct Biquad {
    double b0, b1, b2, a1, a2, z1 = 0, z2 = 0;
    static Biquad make(bool highpass, double f0) {
        const double w = 2.0 * kPi * f0 / kFs, q = 0.7071, alpha = std::sin(w) / (2.0 * q);
        const double c = std::cos(w), a0 = 1.0 + alpha;
        Biquad b{};
        if (highpass) {
            b.b0 = (1.0 + c) / 2.0 / a0; b.b1 = -(1.0 + c) / a0; b.b2 = b.b0;
        } else {
            b.b0 = (1.0 - c) / 2.0 / a0; b.b1 = (1.0 - c) / a0; b.b2 = b.b0;
        }
        b.a1 = -2.0 * c / a0; b.a2 = (1.0 - alpha) / a0;
        return b;
    }
    double step(double x) {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// A continuous noise source (white, or through a 4th-order low/high skirt).
struct NoiseSource {
    std::mt19937 rng;
    std::normal_distribution<double> g{0.0, 1.0};
    double sigma;
    std::vector<Biquad> chain;
    NoiseSource(uint32_t seed, double s, double lo_hz = 0.0, double hi_hz = 0.0) : rng(seed), sigma(s) {
        if (lo_hz > 0.0) { chain.push_back(Biquad::make(true, lo_hz)); chain.push_back(Biquad::make(true, lo_hz)); }
        if (hi_hz > 0.0) { chain.push_back(Biquad::make(false, hi_hz)); chain.push_back(Biquad::make(false, hi_hz)); }
    }
    float next() {
        double x = g(rng);
        for (auto& b : chain) x = b.step(x);
        return static_cast<float>(sigma * x);
    }
};

// Feeds `seconds` of audio in 20 ms chunks on a simulated clock; `sample(i)` gives sample i.
// Returns the number of idle->busy transitions and, through first_busy_s, the first busy instant
// at or after `watch_from_s` (-1 if none).
struct Run {
    int episodes = 0;
    double first_busy_s = -1.0;
    double last_busy_s = -1.0;
};
Run feed(SpectralCarrierSense& cs, double seconds, const std::function<float(size_t)>& sample,
         double watch_from_s = 0.0, double count_from_s = 0.0) {
    Run r;
    const Clock::time_point t0 = Clock::time_point{} + std::chrono::hours(1);
    const size_t total = static_cast<size_t>(seconds * kFs), chunk = 960;
    std::vector<float> buf(chunk);
    bool was_busy = false;
    for (size_t at = 0; at < total; at += chunk) {
        const size_t n = std::min(chunk, total - at);
        for (size_t i = 0; i < n; ++i) buf[i] = sample(at + i);
        const double t_s = static_cast<double>(at + n) / kFs;
        const auto now = t0 + std::chrono::microseconds(static_cast<int64_t>(t_s * 1e6));
        cs.observe(buf.data(), n, now);
        const bool busy = cs.busy(now);
        if (busy && !was_busy && t_s >= count_from_s) ++r.episodes;
        if (busy && t_s >= watch_from_s && r.first_busy_s < 0) r.first_busy_s = t_s;
        if (busy) r.last_busy_s = t_s;
        was_busy = busy;
    }
    return r;
}

// Busy at each probe time (seconds), feeding `seconds` of audio in 20 ms chunks.
std::vector<bool> busyAt(SpectralCarrierSense& cs, double seconds, const std::function<float(size_t)>& sample,
                         const std::vector<double>& probes) {
    std::vector<bool> out(probes.size(), false);
    const Clock::time_point t0 = Clock::time_point{} + std::chrono::hours(3);
    const size_t total = static_cast<size_t>(seconds * kFs), chunk = 960;
    std::vector<float> buf(chunk);
    size_t next = 0;
    for (size_t at = 0; at < total && next < probes.size(); at += chunk) {
        const size_t n = std::min(chunk, total - at);
        for (size_t i = 0; i < n; ++i) buf[i] = sample(at + i);
        const double t_s = static_cast<double>(at + n) / kFs;
        const auto now = t0 + std::chrono::microseconds(static_cast<int64_t>(t_s * 1e6));
        cs.observe(buf.data(), n, now);
        while (next < probes.size() && t_s >= probes[next]) out[next++] = cs.busy(now);
    }
    return out;
}

double meanPower(const std::vector<float>& x) {
    double e = 0.0;
    size_t on = 0;
    for (float s : x) {
        if (s != 0.0f) { e += static_cast<double>(s) * s; ++on; }
    }
    return on ? e / static_cast<double>(on) : 0.0;
}

// Noise (white, unit sigma) with `signal` inserted at `at_s` at in-band SNR snr_db; returns the
// detection latency in seconds, or -1.
double latency(const std::vector<float>& signal, double snr_db, uint32_t seed, double at_s = 6.0) {
    SpectralCarrierSense cs;
    NoiseSource noise(seed, 1.0);
    const double gain = std::sqrt(kInBandFraction * std::pow(10.0, snr_db / 10.0) / meanPower(signal));
    const size_t start = static_cast<size_t>(at_s * kFs);
    const double len_s = static_cast<double>(signal.size()) / kFs;
    const Run r = feed(cs, at_s + len_s + 0.5, [&](size_t i) {
        float x = noise.next();
        if (i >= start && i - start < signal.size()) x += static_cast<float>(gain * signal[i - start]);
        return x;
    }, at_s);
    return r.first_busy_s < 0 ? -1.0 : r.first_busy_s - at_s;
}

std::vector<float> toneAck(uint32_t symbol_ms) {
    ultra::waveform::tone_burst_ack::ToneBurstEncoder enc;
    ultra::waveform::tone_burst_ack::ToneBurstAckPayload p;
    p.group_seq = 17;
    p.frame_mask = 0x00F3;
    const auto s = enc.encode(p, symbol_ms);
    return std::vector<float>(s.begin(), s.end());
}

// 16-FSK-like: 1024-sample symbols, one of 16 tones 46.875 Hz apart, continuous phase.
std::vector<float> fskLike(size_t symbols, uint32_t seed) {
    std::mt19937 rng(seed);
    std::vector<float> x;
    double phase = 0.0;
    for (size_t s = 0; s < symbols; ++s) {
        const double f = 1031.25 + 46.875 * static_cast<double>(rng() % 16);
        for (int i = 0; i < 1024; ++i) {
            phase += 2.0 * kPi * f / kFs;
            x.push_back(static_cast<float>(0.5 * std::sin(phase)));
        }
    }
    return x;
}

// OFDM-like: `carriers` carriers fs/fft apart around 1500 Hz (k = -floor(n/2)..ceil(n/2), DC skipped,
// as pilot_pattern.hpp), random QPSK on every carrier each symbol, symbols of fft + cp samples (each
// carrier a whole number of cycles per fft samples, so the prefix is the symbol's own tail).
std::vector<float> ofdmLike(size_t carriers, size_t fft, size_t cp, size_t symbols, uint32_t seed) {
    std::mt19937 rng(seed);
    const double spacing = kFs / static_cast<double>(fft);
    std::vector<double> freqs;
    for (int k = -static_cast<int>(carriers / 2); freqs.size() < carriers; ++k) {
        if (k != 0) freqs.push_back(1500.0 + spacing * k);
    }
    std::vector<float> x;
    x.reserve(symbols * (fft + cp));
    std::vector<double> phase(carriers);
    for (size_t s = 0; s < symbols; ++s) {
        for (auto& p : phase) p = kPi / 4.0 + kPi / 2.0 * static_cast<double>(rng() % 4);
        for (size_t i = 0; i < fft + cp; ++i) {
            const double t = static_cast<double>(i) - static_cast<double>(cp);
            double v = 0.0;
            for (size_t c = 0; c < carriers; ++c) v += std::cos(2.0 * kPi * freqs[c] * t / kFs + phase[c]);
            x.push_back(static_cast<float>(v));
        }
    }
    return x;
}

// A broadband burst: band-limited Gaussian noise 300-2700 Hz.
std::vector<float> broadband(double seconds, uint32_t seed) {
    NoiseSource src(seed, 1.0, 300.0, 2700.0);
    std::vector<float> x(static_cast<size_t>(seconds * kFs));
    for (auto& s : x) s = src.next();
    return x;
}

void scan(const char* what, const std::vector<float>& signal) {
    std::printf("  %s found at:", what);
    for (double snr = 6.0; snr >= -14.0; snr -= 2.0) {
        int found = 0;
        for (uint32_t seed = 0; seed < 4; ++seed) found += latency(signal, snr, 900 + seed) >= 0.0 ? 1 : 0;
        std::printf(" %+.0f:%d/4", snr, found);
        if (found == 0) break;
    }
    std::printf("\n");
}
}  // namespace

int main() {
    ultra::setLogLevel(ultra::LogLevel::ERROR);

    // 1. The statistics.
    {
        SpectralCarrierSense cs;
        std::printf("block shape %.3f, %zu bins, threshold x%.2f at 16 blocks, x%.2f at 48, noise from x%.3f\n",
                    cs.blockShape(), cs.bandBins(), cs.thresholdFor(16), cs.thresholdFor(48),
                    cs.noiseLowerRatio());
        CHECK(cs.noiseLowerRatio() > 0.15f && cs.noiseLowerRatio() < 0.3f,
              "the noise law's 1 %% lower quantile at shape 3.84 is 0.197 (%.3f)", cs.noiseLowerRatio());
        // No latch: a floor dragged down to the lowest level it learns still reads the band's own noise
        // (ratio ~1) under the threshold at every depth.
        CHECK(cs.noiseLowerRatio() * cs.thresholdFor(48) > 1.0 && cs.noiseLowerRatio() * cs.thresholdFor(16) > 1.0,
              "the lowest learnable level times the threshold exceeds 1 (%.2f)", cs.noiseLowerRatio() * cs.thresholdFor(48));
        const double welch = 4.0 / (1.0 + 2.0 * 0.75 / 36.0);
        CHECK(std::fabs(cs.blockShape() - welch) < 0.01,
              "4 Hann periodograms at 50 %% overlap average to a Gamma shape of %.3f (%.3f)", welch,
              cs.blockShape());
        bool finite_falling = true;
        for (size_t d = 16; d <= 48; ++d) {
            const double t = cs.thresholdFor(d);
            if (!(std::isfinite(t) && t > 3.0 && t < 30.0)) finite_falling = false;
            if (d > 16 && !(t <= cs.thresholdFor(d - 1))) finite_falling = false;
        }
        CHECK(finite_falling, "a finite threshold at every history depth 16..48, falling as it grows");
        // The single-frame test: one periodogram is exponential, a heavier tail than the block
        // average's, so the same budget needs a higher threshold (x16.7 at 48 blocks).
        bool single_above = true;
        for (size_t d = 16; d <= 48; ++d) {
            const double t = cs.activityThresholdFor(d);
            if (!(std::isfinite(t) && t > cs.thresholdFor(d) && t < 60.0)) single_above = false;
            if (d > 16 && !(t <= cs.activityThresholdFor(d - 1))) single_above = false;
        }
        std::printf("single-frame threshold x%.2f at 16 blocks, x%.2f at 48; hold %u ms\n",
                    cs.activityThresholdFor(16), cs.activityThresholdFor(48), cs.activityHangMs());
        CHECK(single_above, "the single-frame threshold is finite, above the block test's, falling with depth");
        CHECK(std::fabs(cs.activityThresholdFor(48) - 17.57) < 0.3,
              "the single-frame threshold at 48 blocks for 3 false hits per hour (half the budget) is x17.6 (%.2f)",
              cs.activityThresholdFor(48));
        CHECK(cs.activityHangMs() == 43, "the single-frame test holds two hops, 43 ms (%u)", cs.activityHangMs());

        // The band sum's law. Two neighbouring bins of one Hann periodogram: powers correlated 4/9, so
        // the sum's shape is 4 / (2 + 2 (4/9)). One bin of the block: the Welch shape. The 115-bin
        // band: 59.41 and 223.32, as the eigenvalues of the exact frame and block covariance give.
        std::printf("band sum shape: 2 bins %.4f, frame %.2f, block %.2f (115 bins)\n", cs.bandFrameShape(2),
                    cs.bandFrameShape(cs.bandBins()), cs.bandBlockShape(cs.bandBins()));
        CHECK(std::fabs(cs.bandFrameShape(2) - 4.0 / (2.0 + 8.0 / 9.0)) < 1e-3,
              "neighbouring Hann bins' powers correlate 4/9 (shape %.4f)", cs.bandFrameShape(2));
        CHECK(std::fabs(cs.bandBlockShape(1) - cs.blockShape()) < 1e-6,
              "one bin of the block average has the Welch shape (%.4f)", cs.bandBlockShape(1));
        CHECK(cs.bandBins() == 115 && std::fabs(cs.bandFrameShape(115) - 59.41) < 0.05 &&
                  std::fabs(cs.bandBlockShape(115) - 223.32) < 0.2,
              "the 115-bin sum's shapes match the exact covariance's eigenvalues (%.2f, %.2f)",
              cs.bandFrameShape(115), cs.bandBlockShape(115));
        // Learned on white noise: 3 false hits per hour per test over a ~1.31 / ~1.63 threshold (the
        // floors' spread folded in; the band's measured excess, if any, on top).
        NoiseSource noise(7, 1.0);
        feed(cs, 30.0, [&](size_t) { return noise.next(); });
        std::printf("band thresholds on white noise: block x%.3f, frame x%.3f over %zu bins\n",
                    cs.bandBlockThreshold(), cs.bandFrameThreshold(), cs.passbandBins());
        CHECK(cs.passbandBins() == cs.bandBins(), "white noise: every bin is in the passband (%zu)",
              cs.passbandBins());
        CHECK(cs.bandBlockThreshold() > 1.30 && cs.bandBlockThreshold() < 1.40,
              "the band block threshold on white noise is ~1.31 (%.3f)", cs.bandBlockThreshold());
        CHECK(cs.bandFrameThreshold() > 1.62 && cs.bandFrameThreshold() < 1.75,
              "the band single-frame threshold on white noise is ~1.63 (%.3f)", cs.bandFrameThreshold());
    }

    // 2. Noise alone.
    {
        int total = 0;
        for (double sigma : {1e-3, 1.0, 3e1}) {
            SpectralCarrierSense cs;
            NoiseSource noise(11, sigma);
            const Run r = feed(cs, 600.0, [&](size_t) { return noise.next(); }, 0.0, 3.0);
            std::printf("white noise at sigma %g: %d false busy in 600 s\n", sigma, r.episodes);
            // Budget 6 per hour: 1 expected in 600 s; more than 4 has a Poisson probability of 0.4 %.
            CHECK(r.episodes <= 4, "white noise (sigma %g): %d false busy in 600 s (1 expected)", sigma, r.episodes);
            total += r.episodes;
        }
        struct Band { const char* name; double lo, hi; } bands[] = {{"SSB 300-2700 Hz", 300, 2700},
                                                                     {"IF 1250-1750 Hz", 1250, 1750}};
        for (const auto& b : bands) {
            SpectralCarrierSense cs;
            NoiseSource noise(23, 1.0, b.lo, b.hi);
            const Run r = feed(cs, 300.0, [&](size_t) { return noise.next(); }, 0.0, 3.0);
            std::printf("%s noise: %d false busy in 300 s\n", b.name, r.episodes);
            CHECK(r.episodes <= 3, "%s noise: %d false busy in 300 s (0.5 expected)", b.name, r.episodes);
            total += r.episodes;
        }
        // 2400 s in all: 4 expected at the budget; more than 10 has a Poisson probability of 0.3 %.
        std::printf("noise alone: %d false busy in 2400 s\n", total);
        CHECK(total <= 10, "noise alone: %d false busy in 2400 s (4 expected)", total);
    }

    // 3. Signals the energy test could not hear.
    {
        const auto ack50 = toneAck(50), ack200 = toneAck(200);
        const auto fsk = fskLike(60, 5);
        const auto chirp = ultra::sync::ChirpSync().generate();
        struct Case { const char* name; const std::vector<float>* sig; double snr; } cases[] = {
            {"tone ACK, 50 ms symbols", &ack50, 0.0},
            {"tone ACK, 200 ms symbols", &ack200, -5.0},
            {"16-FSK-like", &fsk, 0.0},
            {"chirp pair", &chirp, 6.0},
        };
        for (const auto& c : cases) {
            int found = 0;
            double worst = 0.0;
            for (uint32_t seed = 0; seed < 8; ++seed) {
                const double l = latency(*c.sig, c.snr, 100 + seed);
                if (l >= 0.0 && l <= 0.3) ++found;
                worst = std::max(worst, l < 0.0 ? 99.0 : l);
            }
            std::printf("%s at %+.0f dB: %d/8 busy within 300 ms (slowest %.3f s)\n", c.name, c.snr, found, worst);
            CHECK(found == 8, "%s at %+.0f dB in-band: %d/8 read busy within 300 ms", c.name, c.snr, found);
        }
        std::printf("sensitivity (4 seeds each, not asserted):\n");
        scan("tone ACK 50 ms", ack50);
        scan("tone ACK 200 ms", ack200);
        scan("16-FSK-like", fsk);
        scan("chirp pair", chirp);
    }

    // 4. Broadband.
    {
        const auto noise_burst = broadband(2.0, 3);
        const auto ofdm = ofdmLike(59, 1024, 128, 84, 4);
        const auto ofdm500 = ofdmLike(21, 2048, 256, 42, 5);
        struct Case { const char* name; const std::vector<float>* sig; } cases[] = {
            {"broadband noise burst", &noise_burst},
            {"OFDM-like, wideband", &ofdm},
            {"OFDM-like, 500 Hz", &ofdm500},
        };
        for (const auto& c : cases) {
            int found = 0;
            double worst = 0.0;
            for (uint32_t seed = 0; seed < 8; ++seed) {
                const double l = latency(*c.sig, -2.0, 200 + seed);
                if (l >= 0.0 && l <= 0.3) ++found;
                worst = std::max(worst, l < 0.0 ? 99.0 : l);
            }
            std::printf("%s at -2 dB: %d/8 busy within 300 ms (slowest %.3f s)\n", c.name, found, worst);
            CHECK(found == 8, "%s at -2 dB in-band: %d/8 read busy within 300 ms", c.name, found);
        }
        scan("broadband noise", noise_burst);
        scan("OFDM wideband", ofdm);
        scan("OFDM 500 Hz", ofdm500);
    }

    // 5. What the floor must survive.
    {
        // A strong tone (+20 dB in-band) that ducks the rig's AGC by 20 dB, 8-11 s: busy through it.
        SpectralCarrierSense cs;
        NoiseSource noise(71, 1.0);
        const double amp = std::sqrt(2.0 * kInBandFraction * 100.0);
        const auto busy = busyAt(cs, 14.0, [&](size_t i) {
            const double t = static_cast<double>(i) / kFs;
            const bool on = t >= 8.0 && t < 11.0;
            const float n = noise.next() * (on ? 0.1f : 1.0f);
            return on ? n + static_cast<float>(0.1 * amp * std::sin(2.0 * kPi * 1600.0 * i / kFs)) : n;
        }, {8.5, 9.5, 10.9, 11.7, 13.5});
        std::printf("AGC-ducked strong tone: busy %d %d %d, after %d %d\n", (int)busy[0], (int)busy[1], (int)busy[2],
                    (int)busy[3], (int)busy[4]);
        CHECK(busy[0] && busy[1] && busy[2], "a strong tone that ducks the AGC reads busy through it");
        CHECK(!busy[3] && !busy[4], "the band reads idle once the tone and the ducking end");
    }
    {
        // A +20 dB broadband burst for 12 s (an OFDM turn), then a tone ACK at -5 dB 2 s later.
        SpectralCarrierSense cs;
        NoiseSource noise(81, 1.0);
        const auto burst = broadband(12.0, 9);
        const auto ack = toneAck(200);
        const double g_burst = std::sqrt(kInBandFraction * 100.0 / meanPower(burst));
        const double g_ack = std::sqrt(kInBandFraction * std::pow(10.0, -0.5) / meanPower(ack));
        const size_t b0 = static_cast<size_t>(8.0 * kFs), a0 = static_cast<size_t>(22.0 * kFs);
        const auto busy = busyAt(cs, 24.0, [&](size_t i) {
            float x = noise.next();
            if (i >= b0 && i - b0 < burst.size()) x += static_cast<float>(g_burst * burst[i - b0]);
            if (i >= a0 && i - a0 < ack.size()) x += static_cast<float>(g_ack * ack[i - a0]);
            return x;
        }, {19.0, 20.5, 22.3});
        std::printf("after a 12 s strong burst: busy late in it %d, quiet after %d, weak ACK %d\n", (int)busy[0],
                    (int)busy[1], (int)busy[2]);
        CHECK(busy[0], "a strong burst reads busy to its end (it never becomes the floor)");
        CHECK(!busy[1] && busy[2], "after it, the band is quiet and a -5 dB tone ACK reads busy");
    }
    {
        // Eight fixed carriers (DBPSK/DQPSK MC-DPSK) at 0 dB for 30 s: read to the end.
        SpectralCarrierSense cs;
        NoiseSource noise(91, 1.0);
        std::vector<double> phase(8, 0.0);
        const double amp = std::sqrt(2.0 * kInBandFraction / 8.0);
        const auto busy = busyAt(cs, 40.0, [&](size_t i) {
            const double t = static_cast<double>(i) / kFs;
            float x = noise.next();
            if (t >= 6.0 && t < 36.0) {
                for (int c = 0; c < 8; ++c) x += static_cast<float>(amp * std::sin(2.0 * kPi * (600.0 + 200.0 * c) * i / kFs));
            }
            return x;
        }, {7.0, 20.0, 35.5, 37.0, 39.5});
        std::printf("30 s of fixed carriers: busy %d %d %d, after %d %d\n", (int)busy[0], (int)busy[1], (int)busy[2],
                    (int)busy[3], (int)busy[4]);
        CHECK(busy[0] && busy[1] && busy[2], "a 30 s fixed-carrier burst reads busy to its end");
        CHECK(!busy[3] && !busy[4], "and idle after it");
    }
    {
        // A 20 s OFDM transmission at -3 dB in-band (6-26 s): under every bin's threshold (each bin
        // ~1.5x its floor), it would be every bin's noise within seconds; the band reads it, so it is
        // no bin's noise, and it is read to its end.
        SpectralCarrierSense cs;
        NoiseSource noise(111, 1.0);
        const auto ofdm = ofdmLike(59, 1024, 128, 834, 6);
        const double g = std::sqrt(kInBandFraction * std::pow(10.0, -0.3) / meanPower(ofdm));
        const size_t s0 = static_cast<size_t>(6.0 * kFs);
        const auto busy = busyAt(cs, 30.0, [&](size_t i) {
            float x = noise.next();
            if (i >= s0 && i - s0 < ofdm.size()) x += static_cast<float>(g * ofdm[i - s0]);
            return x;
        }, {6.5, 15.0, 25.5, 27.0, 29.5});
        std::printf("20 s of OFDM at -3 dB: busy %d %d %d, after %d %d\n", (int)busy[0], (int)busy[1], (int)busy[2],
                    (int)busy[3], (int)busy[4]);
        CHECK(busy[0] && busy[1] && busy[2], "a 20 s OFDM transmission at -3 dB reads busy to its end");
        CHECK(!busy[3] && !busy[4], "and idle after it");
    }
    {
        // A carrier that stays (0 dB from 6 s) and a 10 dB noise rise (from 6 s): the floor after the
        // 40 s relearn horizon.
        for (int kind = 0; kind < 2; ++kind) {
            SpectralCarrierSense cs;
            NoiseSource noise(101 + kind, 1.0);
            const double amp = std::sqrt(2.0 * kInBandFraction);
            const auto busy = busyAt(cs, 56.0, [&](size_t i) {
                const double t = static_cast<double>(i) / kFs;
                float x = noise.next();
                if (t >= 6.0) {
                    if (kind == 0) x += static_cast<float>(amp * std::sin(2.0 * kPi * 1515.0 * i / kFs));
                    else x *= 3.16f;
                }
                return x;
            }, {6.5, 40.0, 52.0, 55.5});
            const char* what = kind == 0 ? "a carrier that stays" : "a 10 dB noise rise";
            std::printf("%s: busy %d %d, after the horizon %d %d\n", what, (int)busy[0], (int)busy[1], (int)busy[2],
                        (int)busy[3]);
            CHECK(busy[0], "%s reads busy at first", what);
            CHECK(!busy[2] && !busy[3], "%s is the floor after the relearn horizon", what);
        }
    }
    {
        // 3 s of exact zeros (this station keyed in the simulator), then noise again.
        SpectralCarrierSense cs;
        NoiseSource noise(41, 1.0);
        const Run r = feed(cs, 20.0, [&](size_t i) {
            const double t = static_cast<double>(i) / kFs;
            return (t >= 8.0 && t < 11.0) ? 0.0f : noise.next();
        }, 0.0, 3.0);
        std::printf("blanked 3 s: %d busy\n", r.episodes);
        CHECK(r.episodes == 0, "a blanked stretch reads no signal (%d busy)", r.episodes);
    }
    {
        // The input 20 dB down for 20 s (a rig muted while it transmits), then back: nothing, during
        // or after.
        SpectralCarrierSense cs;
        NoiseSource noise(51, 1.0);
        const Run r = feed(cs, 40.0, [&](size_t i) {
            const double t = static_cast<double>(i) / kFs;
            return noise.next() * ((t >= 8.0 && t < 28.0) ? 0.1f : 1.0f);
        }, 0.0, 3.0);
        std::printf("20 dB down for 20 s: %d busy\n", r.episodes);
        CHECK(r.episodes == 0, "a muted input reads no signal, during or after (%d busy)", r.episodes);
    }

    {
        // 6. Chunking: a whole recording handed over at once (a tool) reaches the state 20 ms chunks do.
        NoiseSource noise(61, 1.0);
        std::vector<float> audio(static_cast<size_t>(20.0 * kFs));
        for (size_t i = 0; i < audio.size(); ++i) {
            audio[i] = noise.next() + (i > audio.size() - 4800 ? 0.3f * static_cast<float>(std::sin(0.2 * i)) : 0.0f);
        }
        SpectralCarrierSense chunked, whole;
        const Clock::time_point t = Clock::time_point{} + std::chrono::hours(2);
        for (size_t at = 0; at < audio.size(); at += 960) {
            chunked.observe(audio.data() + at, std::min<size_t>(960, audio.size() - at), t);
        }
        whole.observe(audio.data(), audio.size(), t);
        std::printf("chunked vs whole: peak %.3f / %.3f\n", chunked.lastPeakRatio(), whole.lastPeakRatio());
        CHECK(chunked.ready() && whole.ready() && chunked.lastPeakRatio() == whole.lastPeakRatio(),
              "one call and 20 ms chunks process the same frames (the same last peak ratio)");
    }

    // 7. The single-frame test (active()): a signal on the air now, let go once it ends.
    {
        // Noise alone: the same budget, 6 false hits per hour (1 expected in 600 s).
        SpectralCarrierSense cs;
        NoiseSource noise(13, 1.0);
        const Clock::time_point t0 = Clock::time_point{} + std::chrono::hours(4);
        const size_t total = static_cast<size_t>(600.0 * kFs), chunk = 960;
        std::vector<float> buf(chunk);
        int episodes = 0;
        bool was = false;
        for (size_t at = 0; at < total; at += chunk) {
            for (auto& x : buf) x = noise.next();
            const auto now = t0 + std::chrono::microseconds(static_cast<int64_t>((at + chunk) / kFs * 1e6));
            cs.observe(buf.data(), chunk, now);
            const bool a = cs.active(now);
            if (a && !was && static_cast<double>(at) / kFs >= 3.0) ++episodes;
            was = a;
        }
        std::printf("single-frame test, white noise: %d false hits in 600 s\n", episodes);
        CHECK(episodes <= 4, "the single-frame test on white noise: %d false hits in 600 s (1 expected)", episodes);
    }
    {
        // A broadband burst at +10 dB in-band, 8-10 s, and eight fixed carriers at +3 dB, 14-16 s:
        // active through each, and idle once it ends - within a frame span (43 ms), the two-hop hold
        // (43 ms) and one 20 ms chunk: 110 ms - while the block test still holds.
        SpectralCarrierSense cs;
        NoiseSource noise(17, 1.0);
        const auto burst = broadband(2.0, 21);
        const double g = std::sqrt(kInBandFraction * 10.0 / meanPower(burst));
        const double amp = std::sqrt(2.0 * kInBandFraction * std::pow(10.0, 0.3) / 8.0);
        const Clock::time_point t0 = Clock::time_point{} + std::chrono::hours(5);
        const size_t total = static_cast<size_t>(18.0 * kFs), chunk = 960;
        std::vector<float> buf(chunk);
        bool through_burst = true, through_carriers = true;
        double burst_release = -1.0, carrier_release = -1.0;
        bool block_held_after_burst = false;
        Clock::time_point burst_last_active{};
        for (size_t at = 0; at < total; at += chunk) {
            for (size_t i = 0; i < chunk; ++i) {
                const size_t n = at + i;
                const double t = static_cast<double>(n) / kFs;
                float x = noise.next();
                if (t >= 8.0 && t < 10.0) x += static_cast<float>(g * burst[n - static_cast<size_t>(8.0 * kFs)]);
                if (t >= 14.0 && t < 16.0) {
                    for (int c = 0; c < 8; ++c) {
                        x += static_cast<float>(amp * std::sin(2.0 * kPi * (600.0 + 200.0 * c) * static_cast<double>(n) / kFs));
                    }
                }
                buf[i] = x;
            }
            const double t_s = static_cast<double>(at + chunk) / kFs;
            const auto now = t0 + std::chrono::microseconds(static_cast<int64_t>(t_s * 1e6));
            cs.observe(buf.data(), chunk, now);
            const bool a = cs.active(now);
            if (t_s >= 8.1 && t_s < 10.0 && !a) through_burst = false;
            if (t_s >= 14.1 && t_s < 16.0 && !a) through_carriers = false;
            if (t_s >= 10.0 && t_s < 12.0 && !a && burst_release < 0) {
                burst_release = t_s - 10.0;
                block_held_after_burst = cs.busy(now);
                burst_last_active = cs.lastActiveAt();
            }
            if (t_s >= 16.0 && !a && carrier_release < 0) carrier_release = t_s - 16.0;
        }
        const double last_active_s =
            std::chrono::duration<double>(burst_last_active - (t0 + std::chrono::seconds(10))).count();
        std::printf("single-frame test: through burst %d, carriers %d; let go %.3f s / %.3f s after; "
                    "block test still busy %d; last hit %+.3f s from the burst's end\n",
                    (int)through_burst, (int)through_carriers, burst_release, carrier_release,
                    (int)block_held_after_burst, last_active_s);
        CHECK(through_burst, "a +10 dB broadband burst reads active through it");
        CHECK(through_carriers, "eight fixed carriers at +3 dB read active through them");
        CHECK(burst_release >= 0.0 && burst_release <= 0.11, "the burst lets go within 110 ms of its end (%.3f s)",
              burst_release);
        CHECK(carrier_release >= 0.0 && carrier_release <= 0.11,
              "the carriers let go within 110 ms of their end (%.3f s)", carrier_release);
        CHECK(block_held_after_burst, "the block test still holds when the single-frame test lets go");
        CHECK(last_active_s >= -0.03 && last_active_s <= 0.07,
              "the last hit is stamped within a frame span and a chunk after the audio's end (%+.3f s)",
              last_active_s);
    }

    {
        // OFDM-like bursts read by the single-frame test only over the band (a bin from ~+9 dB):
        // wideband at +2 dB in-band and 500 Hz at +5 dB (its 21 carriers in a fifth of the band, so
        // the sum's spread is wider), 2 s each from 8 s: active through it, let go within 110 ms of its
        // end, the last hit stamped at its end.
        struct Case { const char* name; size_t carriers, fft, cp, symbols; double snr; } cases[] = {
            {"OFDM wideband", 59, 1024, 128, 84, 2.0},
            {"OFDM 500 Hz", 21, 2048, 256, 42, 5.0},
        };
        for (const auto& c : cases) {
            for (uint32_t seed = 0; seed < 3; ++seed) {
                SpectralCarrierSense cs;
                NoiseSource noise(300 + seed, 1.0);
                const auto ofdm = ofdmLike(c.carriers, c.fft, c.cp, c.symbols, 40 + seed);
                const double g = std::sqrt(kInBandFraction * std::pow(10.0, c.snr / 10.0) / meanPower(ofdm));
                const size_t s0 = static_cast<size_t>(8.0 * kFs);
                const double end_s = 8.0 + static_cast<double>(ofdm.size()) / kFs;
                const Clock::time_point t0 = Clock::time_point{} + std::chrono::hours(6 + seed);
                const size_t total = static_cast<size_t>((end_s + 2.0) * kFs), chunk = 960;
                std::vector<float> buf(chunk);
                bool through = true;
                double release = -1.0;
                Clock::time_point last_active{};
                for (size_t at = 0; at + chunk <= total; at += chunk) {
                    for (size_t i = 0; i < chunk; ++i) {
                        const size_t n = at + i;
                        float x = noise.next();
                        if (n >= s0 && n - s0 < ofdm.size()) x += static_cast<float>(g * ofdm[n - s0]);
                        buf[i] = x;
                    }
                    const double t_s = static_cast<double>(at + chunk) / kFs;
                    const auto now = t0 + std::chrono::microseconds(static_cast<int64_t>(t_s * 1e6));
                    cs.observe(buf.data(), chunk, now);
                    const bool a = cs.active(now);
                    if (t_s >= 8.1 && t_s < end_s && !a) through = false;
                    if (t_s >= end_s && !a && release < 0) {
                        release = t_s - end_s;
                        last_active = cs.lastActiveAt();
                    }
                }
                const double last_s = std::chrono::duration<double>(
                    last_active - (t0 + std::chrono::microseconds(static_cast<int64_t>(end_s * 1e6)))).count();
                std::printf("single-frame test, %s at %+.0f dB (seed %u): through %d, let go %.3f s after, "
                            "last hit %+.3f s\n", c.name, c.snr, seed, (int)through, release, last_s);
                CHECK(through, "%s at %+.0f dB reads active through it (seed %u)", c.name, c.snr, seed);
                CHECK(release >= 0.0 && release <= 0.11, "%s lets go within 110 ms of its end (%.3f s)", c.name,
                      release);
                CHECK(last_s >= -0.03 && last_s <= 0.07, "%s: the last hit within a frame span of its end (%+.3f s)",
                      c.name, last_s);
            }
        }
    }

    if (failures) {
        std::printf("SpectralCarrierSense: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("SpectralCarrierSense: all checks passed\n");
    return 0;
}
