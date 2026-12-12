// The truth harness against the audio: what Air::truth says a pair did is what the receiving
// software hears. Estimator truth tests rest on this.

#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "sim/air.hpp"

namespace ultra::sim {

namespace {

// Plays `signal(k)` at its card position k and records what it hears; it keys its radio only if
// it has something to send (a keyed radio hears nothing).
class Player : public CardClient {
   public:
    using Signal = double (*)(double);
    explicit Player(Signal signal = nullptr) : signal_(signal) {}

    bool period(std::span<const float> heard, std::span<float> played) override {
        heard_.insert(heard_.end(), heard.begin(), heard.end());
        for (float& sample : played) {
            const double k = k_++;
            sample = signal_ != nullptr ? static_cast<float>(signal_(k)) : 0.0f;
        }
        return signal_ != nullptr;
    }

    const std::vector<float>& heard() const { return heard_; }

   private:
    Signal signal_;
    double k_ = 0.0;
    std::vector<float> heard_;
};

// Two Gaussian-enveloped 1500 Hz pulses (2 ms), centred at 1 s and 4 s of the sender's card.
constexpr double kPulseCentres[] = {48000.0, 192000.0};
double pulse(double t) {
    const double width = 96.0;
    return 0.05 * std::exp(-0.5 * (t / width) * (t / width)) *
           std::cos(2.0 * std::numbers::pi * 1500.0 * t / kSampleRateHz);
}
double twoPulses(double k) {
    return pulse(k - kPulseCentres[0]) + pulse(k - kPulseCentres[1]);
}

// The fractional position where the recording best matches the pulse, within 40 samples of
// `guess`, on a 0.005-sample grid.
double pulsePosition(const std::vector<float>& heard, double guess) {
    constexpr int kSteps = 16000;
    double best = guess;
    double best_score = -1.0;
    for (int step = 0; step <= kSteps; ++step) {
        const double d = guess - 40.0 + 0.005 * step;
        double score = 0.0;
        const auto first = static_cast<std::size_t>(d - 600.0);
        for (std::size_t n = first; n < first + 1200; ++n)
            score += static_cast<double>(heard[n]) * pulse(static_cast<double>(n) - d);
        if (score > best_score) {
            best_score = score;
            best = d;
        }
    }
    return best;
}

double fullPepTone(double k) {
    return 0.5 * std::cos(2.0 * std::numbers::pi * 1500.0 * k / kSampleRateHz);
}

// The SNR the recording carries, on the channel scale: the tone's PEP (a constant envelope, so
// A^2 / 2) over the noise in 3 kHz, from 0.1 s periodograms (10 Hz bins, integer cycles of the
// tone) of noise-only bands away from it.
double measuredSnrDb(const std::vector<float>& heard, double tone_hz) {
    constexpr std::size_t kSegment = 4800;
    const dsp::Fft fft(kSegment);
    double tone_power = 0.0;
    double noise_per_bin = 0.0;
    std::size_t segments = 0;
    std::size_t noise_bins = 0;
    for (std::size_t start = 24000; start + kSegment <= heard.size(); start += kSegment) {
        std::vector<dsp::Complex> x(heard.begin() + static_cast<std::ptrdiff_t>(start),
                                    heard.begin() + static_cast<std::ptrdiff_t>(start + kSegment));
        fft.forward(x);
        auto power = [&](std::size_t k) {
            return 2.0 * std::norm(std::complex<double>(x[k])) / (double(kSegment) * kSegment);
        };
        tone_power += power(static_cast<std::size_t>(tone_hz / 10.0));
        for (std::size_t k = 60; k <= 120; ++k, ++noise_bins)
            noise_per_bin += power(k);
        for (std::size_t k = 180; k <= 270; ++k, ++noise_bins)
            noise_per_bin += power(k);
        ++segments;
    }
    // A tone of amplitude A puts A^2 / 2 in its bin: its PEP on a constant envelope.
    const double pep = tone_power / static_cast<double>(segments);
    const double noise_in_band = noise_per_bin / static_cast<double>(noise_bins) * 300.0;
    return dbFromPowerRatio(pep / noise_in_band);
}

}  // namespace

namespace {

// The two pulses' positions in the receiver's software against the truth's, within 0.02 samples.
void checkPulsesAtTruth(double sender_ppm, double receiver_ppm, std::size_t sender_buffer) {
    StationConfig sender;
    sender.card.clock_ppm = sender_ppm;
    sender.card.output_latency_samples = sender_buffer;
    sender.receiver.noise_sigma = 1e-6;
    StationConfig receiver;
    receiver.card.clock_ppm = receiver_ppm;
    receiver.card.output_latency_samples = 4800;
    receiver.receiver.noise_sigma = 1e-6;
    const std::vector<StationConfig> stations{sender, receiver};
    const std::vector<PairConfig> pairs{{.from = 0, .to = 1, .snr_db = 80.0}};
    Player a(twoPulses);
    Player b;
    std::vector<CardClient*> clients{&a, &b};
    Air air(stations, pairs, clients, 3);
    air.run(samplesFromSeconds(4.6));
    const LinkTruth truth = air.truth(0, 1);
    for (const double centre : kPulseCentres) {
        const double expected = truth.clock_ratio * centre + truth.offset_samples;
        CHECK_NEAR(pulsePosition(b.heard(), expected), expected, 0.02);
    }
}

}  // namespace

ULTRA_TEST(timingTruthLocatesEveryPulse) {
    // Equal cards, and cards 30 ppm fast and 50 ppm slow: positions map by the clock ratio, 3 s
    // apart. The sender's output buffer (0, 1237 and 9600 samples) delays what it plays; the
    // receiver's (4800 samples) moves nothing it hears. At 80 dB the noise's timing error
    // (Cramer-Rao, carrier at 1500 Hz) is ~5e-4 samples, so the bound tests the harness: the
    // resamplers' 1e-3 phase error is 0.005 samples at 1500 Hz.
    for (const auto& [sender_ppm, receiver_ppm] : {std::pair{0.0, 0.0}, std::pair{30.0, -50.0}}) {
        for (const std::size_t buffer : {std::size_t{0}, std::size_t{1237}, std::size_t{9600}})
            checkPulsesAtTruth(sender_ppm, receiver_ppm, buffer);
    }
}

ULTRA_TEST(snrAndDialTruthAreWhatIsHeard) {
    // A full-PEP tone at 0 and 20 dB, the receiver's radio 10 Hz low: the tone arrives 10 Hz up,
    // at the pair's SNR. 4500 noise bins: a 1.5 % standard error, 0.06 dB; the bound is 4 of it.
    for (const double snr_db : {0.0, 20.0}) {
        StationConfig sender;
        sender.receiver.noise_sigma = 0.01;
        StationConfig receiver = sender;
        receiver.dial_error_hz = -10.0;
        const std::vector<StationConfig> stations{sender, receiver};
        const std::vector<PairConfig> pairs{{.from = 0, .to = 1, .snr_db = snr_db}};
        Player a(fullPepTone);
        Player b;
        std::vector<CardClient*> clients{&a, &b};
        Air air(stations, pairs, clients, 8);
        air.run(samplesFromSeconds(3.5));
        const LinkTruth truth = air.truth(0, 1);
        CHECK_NEAR(truth.dial_offset_hz, 10.0, 0.0);
        CHECK_NEAR(measuredSnrDb(b.heard(), 1500.0 + truth.dial_offset_hz), truth.snr_db, 0.25);
    }
}

}  // namespace ultra::sim
