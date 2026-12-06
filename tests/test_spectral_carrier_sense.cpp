// INV-CS-SPECTRAL-001: carrier sense with the processing gain of the modem's own signals.
//
// The energy CCA reads busy from ~+5 dB in-band and runs only in OFDM sessions; a DISCONNECT retry
// keyed over the peer's 5 dB tone ACK (TNC sweep 6, Good 5 dB seed 45,
// BUG-CLOSE-RETRY-BLIND-TO-TONE-ACK). The spectral detector tests each 23 Hz bin's averaged power
// against that bin's own floor, at a threshold derived from the noise statistics for a false-busy
// budget of 6 per hour.
//
//  1. The statistics: the Welch shape of a 4-periodogram Hann/50 % average - the periodograms' power
//     correlation is the square of the window overlap's 1/6, so 4 / (1 + 2 (3/4) / 36) = 3.84 - and a
//     finite threshold for every history depth.
//  2. Noise alone - white at three levels 70 dB apart, an SSB filter's skirt, a 500 Hz IF filter -
//     holds the false-busy budget (INV-RX-LEVEL-001: no absolute level is read).
//  3. What the energy CCA cannot hear: a tone ACK (the real encoder) at 0 dB in-band with 50 ms
//     symbols and at -5 dB with 200 ms symbols, 16-FSK-like tones at 0 dB - each read busy within
//     300 ms of its start (the sweep-6 collision keyed 400 ms into the ACK). A chirp alone (+6 dB):
//     its sweep crosses a bin in ~5 ms, so the block average holds ~1/24 of a tone's level; in a frame
//     the training and the body that follow it are read.
//  4. A broadband (OFDM-like) signal at +6 dB is read too.
//  5. A carrier that stays is the floor within 6 s; a blanked stretch (this station keyed) and a
//     20 dB drop of the noise read no signal.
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

// A broadband burst (OFDM-like): band-limited Gaussian noise 300-2700 Hz.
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
        std::printf("block shape %.3f, %zu bins, threshold x%.2f at 16 blocks, x%.2f at 48\n",
                    cs.blockShape(), cs.bandBins(), cs.thresholdFor(16), cs.thresholdFor(48));
        const double welch = 4.0 / (1.0 + 2.0 * 0.75 / 36.0);
        CHECK(std::fabs(cs.blockShape() - welch) < 0.01,
              "4 Hann periodograms at 50 %% overlap average to a Gamma shape of %.3f (%.3f)", welch,
              cs.blockShape());
        CHECK(cs.thresholdFor(16) > cs.thresholdFor(48) && cs.thresholdFor(48) > 3.0 &&
                  cs.thresholdFor(16) < 30.0,
              "a finite threshold that falls as the floor's history grows");
    }

    // 2. Noise alone.
    {
        for (double sigma : {1e-3, 1.0, 3e1}) {
            SpectralCarrierSense cs;
            NoiseSource noise(11, sigma);
            const Run r = feed(cs, 600.0, [&](size_t) { return noise.next(); }, 0.0, 3.0);
            std::printf("white noise at sigma %g: %d false busy in 600 s\n", sigma, r.episodes);
            CHECK(r.episodes <= 4, "white noise (sigma %g): %d false busy in 600 s (budget 1)", sigma, r.episodes);
        }
        struct Band { const char* name; double lo, hi; } bands[] = {{"SSB 300-2700 Hz", 300, 2700},
                                                                     {"IF 1250-1750 Hz", 1250, 1750}};
        for (const auto& b : bands) {
            SpectralCarrierSense cs;
            NoiseSource noise(23, 1.0, b.lo, b.hi);
            const Run r = feed(cs, 300.0, [&](size_t) { return noise.next(); }, 0.0, 3.0);
            std::printf("%s noise: %d false busy in 300 s\n", b.name, r.episodes);
            CHECK(r.episodes <= 3, "%s noise: %d false busy in 300 s", b.name, r.episodes);
        }
    }

    // 3. Signals under the energy CCA's reach.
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
        const auto ofdm = broadband(2.0, 3);
        int found = 0;
        for (uint32_t seed = 0; seed < 8; ++seed) found += latency(ofdm, 6.0, 200 + seed) >= 0.0 ? 1 : 0;
        std::printf("broadband burst at +6 dB: %d/8 found\n", found);
        CHECK(found == 8, "a broadband burst at +6 dB in-band: %d/8 found", found);
        scan("broadband", ofdm);
    }

    // 5. What must not hold the channel.
    {
        // A carrier that stays (in-band SNR 0 dB) from 6 s: busy at first, the floor by 12 s.
        SpectralCarrierSense cs;
        NoiseSource noise(31, 1.0);
        const double amp = std::sqrt(2.0 * kInBandFraction);
        const Run r = feed(cs, 20.0, [&](size_t i) {
            float x = noise.next();
            if (i >= static_cast<size_t>(6.0 * kFs)) x += static_cast<float>(amp * std::sin(2.0 * kPi * 1515.0 * i / kFs));
            return x;
        }, 6.0);
        std::printf("steady carrier: busy at %.2f s, last busy %.2f s\n", r.first_busy_s, r.last_busy_s);
        CHECK(r.first_busy_s >= 6.0 && r.first_busy_s < 6.3, "a new carrier reads busy at once");
        CHECK(r.last_busy_s < 12.0, "a carrier that stays becomes the floor within 6 s (last busy %.2f s)", r.last_busy_s);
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
        // The noise falls 20 dB (a rig's receive muted, or the band going quiet), for 20 s.
        SpectralCarrierSense cs;
        NoiseSource noise(51, 1.0);
        const Run r = feed(cs, 40.0, [&](size_t i) {
            const double t = static_cast<double>(i) / kFs;
            return noise.next() * ((t >= 8.0 && t < 28.0) ? 0.1f : 1.0f);
        }, 0.0, 3.0);
        std::printf("20 dB drop for 20 s: %d busy\n", r.episodes);
        // The return to the old level after 20 s is a step UP over a relearned floor: busy until the
        // floor follows (a few seconds), one episode. The drop itself must read nothing.
        CHECK(r.episodes <= 1, "a 20 dB drop reads no signal (%d busy)", r.episodes);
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
              "one call and 20 ms chunks reach the same decision");
    }

    if (failures) {
        std::printf("SpectralCarrierSense: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("SpectralCarrierSense: all checks passed\n");
    return 0;
}
