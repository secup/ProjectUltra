#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/air.hpp"
#include "sim/noise.hpp"

namespace ultra::sim {

namespace {

// A station that plays a tone with PTT asserted (or stays silent) and records what it hears.
class ToneStation : public CardClient {
   public:
    ToneStation(double frequency_hz, double amplitude)
        : frequency_hz_(frequency_hz), amplitude_(amplitude) {}

    bool period(std::span<const float> heard, std::span<float> played) override {
        heard_.insert(heard_.end(), heard.begin(), heard.end());
        for (float& sample : played) {
            const double phase =
                2.0 * std::numbers::pi * frequency_hz_ * static_cast<double>(n_++) / kSampleRateHz;
            sample = static_cast<float>(amplitude_ * std::cos(phase));
        }
        return amplitude_ > 0.0;
    }

    const std::vector<float>& heard() const { return heard_; }

   private:
    double frequency_hz_;
    double amplitude_;
    std::size_t n_ = 0;
    std::vector<float> heard_;
};

// The complex amplitude of a tone in the recording over one second from `start`.
std::complex<double> projection(const std::vector<float>& samples, double frequency_hz,
                                std::size_t start) {
    const auto length = static_cast<std::size_t>(kSampleRateHz);
    std::complex<double> sum = 0.0;
    for (std::size_t n = start; n < start + length; ++n) {
        const double phase =
            2.0 * std::numbers::pi * frequency_hz * static_cast<double>(n) / kSampleRateHz;
        sum += static_cast<double>(samples[n]) * std::polar(1.0, -phase);
    }
    return 2.0 * sum / static_cast<double>(length);
}

constexpr double kSigma = 1e-4;

StationConfig quietStation() {
    StationConfig config;
    config.receiver.noise_sigma = kSigma;
    return config;
}

}  // namespace

ULTRA_TEST(toneArrivesAtItsSnrAndDialOffset) {
    // Station 0's radio sits 3 Hz above the true dial, station 1's 4 Hz below: station 1 hears the
    // tone 7 Hz up, at the gain that puts station 0's output PEP at 30 dB over its floor.
    StationConfig sender = quietStation();
    sender.dial_error_hz = 3.0;
    StationConfig listener = quietStation();
    listener.dial_error_hz = -4.0;
    const std::vector<StationConfig> stations{sender, listener};
    const std::vector<PairConfig> pairs{{.from = 0, .to = 1, .snr_db = 30.0}};
    ToneStation tone(1000.0, sender.transmitter.pep_amplitude);
    ToneStation ear(0.0, 0.0);
    std::vector<CardClient*> clients{&tone, &ear};
    Air air(stations, pairs, clients, 7);
    air.run(samplesFromSeconds(1.5));
    const Transmitter reference(sender.transmitter);
    const double expected = pathGainForSnr(30.0, reference.outputPepAmplitude(), kSigma) *
                            reference.outputPepAmplitude();
    CHECK_NEAR(std::abs(projection(ear.heard(), 1007.0, 12000)), expected, 0.01 * expected);
    CHECK(std::abs(projection(ear.heard(), 1000.0, 12000)) < 0.01 * expected);
}

// The dials move: the sender's steps 3 Hz up at 1.5 s, the listener's 2 Hz down at 3 s. The
// listener hears the tone 7 Hz up, then 10, then 12, each at the pair's gain; the truth and the
// path report the change on the air's clock.
ULTRA_TEST(aDialChangeIsHeardAtItsAirTime) {
    StationConfig sender = quietStation();
    sender.dial_error_hz = 3.0;
    sender.dial_change = dialStep(1.5, 3.0);
    StationConfig listener = quietStation();
    listener.dial_error_hz = -4.0;
    listener.dial_change = dialStep(3.0, -2.0);
    const std::vector<StationConfig> stations{sender, listener};
    const std::vector<PairConfig> pairs{{.from = 0, .to = 1, .snr_db = 30.0}};
    ToneStation tone(1000.0, sender.transmitter.pep_amplitude);
    ToneStation ear(0.0, 0.0);
    std::vector<CardClient*> clients{&tone, &ear};
    Air air(stations, pairs, clients, 7);
    air.run(samplesFromSeconds(5.0));
    const Transmitter reference(sender.transmitter);
    const double expected = pathGainForSnr(30.0, reference.outputPepAmplitude(), kSigma) *
                            reference.outputPepAmplitude();
    // One second inside each dial: the chain's latency is well under the 0.25 s margins.
    for (const auto& [start, heard_hz] :
         {std::pair{std::size_t{12000}, 1007.0}, std::pair{std::size_t{84000}, 1010.0},
          std::pair{std::size_t{156000}, 1012.0}}) {
        CHECK_NEAR(std::abs(projection(ear.heard(), heard_hz, start)), expected, 0.01 * expected);
        for (const double other : {1007.0, 1010.0, 1012.0})
            if (other != heard_hz)
                CHECK(std::abs(projection(ear.heard(), other, start)) < 0.01 * expected);
    }
    const LinkTruth truth = air.truth(0, 1);
    CHECK(truth.dial_offset_hz == 7.0);
    CHECK(truth.dial_change.hzAt(1.0) == 0.0 && truth.dial_change.hzAt(2.0) == 3.0 &&
          truth.dial_change.hzAt(4.0) == 5.0);
    CHECK(air.path(0, 1)->dialOffsetHz() == 12.0);
}

ULTRA_TEST(aKeyedStationHearsNothing) {
    // Both transmit at once: each is deaf to the other while keyed, as a half-duplex radio is.
    const std::vector<StationConfig> stations{quietStation(), quietStation()};
    const std::vector<PairConfig> pairs{{.from = 0, .to = 1, .snr_db = 30.0},
                                        {.from = 1, .to = 0, .snr_db = 30.0}};
    ToneStation a(1000.0, 0.4);
    ToneStation b(1500.0, 0.4);
    std::vector<CardClient*> clients{&a, &b};
    Air air(stations, pairs, clients, 7);
    air.run(samplesFromSeconds(0.5));
    for (const float sample : a.heard())
        CHECK(sample == 0.0f);
    for (const float sample : b.heard())
        CHECK(sample == 0.0f);
}

ULTRA_TEST(theAirRecordsWhatEachRadioDid) {
    // One station keys and plays from its first period, the other stays silent: the record shows
    // the key, the relay delay's audio clipped, the rest on the air and the deaf receiver.
    const std::vector<StationConfig> stations{quietStation(), quietStation()};
    const std::vector<PairConfig> pairs{{.from = 0, .to = 1, .snr_db = 30.0}};
    ToneStation a(1000.0, 0.4);
    ToneStation b(1500.0, 0.0);
    std::vector<CardClient*> clients{&a, &b};
    Air air(stations, pairs, clients, 7);
    air.run(samplesFromSeconds(0.5));
    const StationAirSpans& sent = air.spans(0);
    CHECK(sent.keyed.size() == 1);
    if (sent.keyed.size() == 1) {
        const SampleTime key = sent.keyed[0].begin;
        const SampleTime delay = samplesFromSeconds(stations[0].keying.tx_delay_s);
        const SampleTime now = air.now();
        CHECK(sent.keyed[0].end == now);
        CHECK((sent.on_air == std::vector<AirSpan>{{key + delay, now}}));
        CHECK((sent.clipped == std::vector<AirSpan>{{key, key + delay}}));
        CHECK((sent.deaf == std::vector<AirSpan>{{key, now}}));
    }
    const StationAirSpans& quiet = air.spans(1);
    CHECK(quiet.keyed.empty() && quiet.on_air.empty() && quiet.clipped.empty() &&
          quiet.deaf.empty());
}

ULTRA_TEST(aFastCardRunsMorePeriods) {
    // A card 0.5 % fast plays and records 0.5 % more samples per air second.
    StationConfig fast = quietStation();
    fast.card.clock_ppm = 5000.0;
    const std::vector<StationConfig> stations{quietStation(), fast};
    ToneStation a(0.0, 0.0);
    ToneStation b(0.0, 0.0);
    std::vector<CardClient*> clients{&a, &b};
    Air air(stations, {}, clients, 7);
    air.run(samplesFromSeconds(10.0));
    const auto slow_periods = static_cast<double>(air.card(0).periodsRun());
    const auto fast_periods = static_cast<double>(air.card(1).periodsRun());
    CHECK_NEAR(fast_periods / slow_periods, 1.005, 2.0 / slow_periods);
}

ULTRA_TEST(aMonitorHearsEachSenderOnItsOwnPath) {
    // Three stations: the monitor hears two senders through independent fading paths.
    const std::vector<StationConfig> stations{quietStation(), quietStation(), quietStation()};
    const std::vector<PairConfig> pairs{{.from = 0, .to = 2, .snr_db = 20.0, .fading = kItuGood},
                                        {.from = 1, .to = 2, .snr_db = 20.0, .fading = kItuGood}};
    ToneStation a(1000.0, 0.4);
    ToneStation b(2000.0, 0.4);
    ToneStation monitor(0.0, 0.0);
    std::vector<CardClient*> clients{&a, &b, &monitor};
    Air air(stations, pairs, clients, 11);
    air.run(samplesFromSeconds(0.2));
    const std::complex<double> h0 = air.path(0, 2)->frequencyResponse(1000.0);
    const std::complex<double> h1 = air.path(1, 2)->frequencyResponse(1000.0);
    CHECK(std::abs(h0 - h1) > 1e-6 * std::abs(h0));
    CHECK(air.path(2, 0) == nullptr);
}

ULTRA_TEST(sameSeedSameAir) {
    auto record = [](std::uint64_t seed) {
        StationConfig noisy = quietStation();
        noisy.receiver.noise_sigma = 0.01;
        const std::vector<StationConfig> stations{noisy, noisy};
        const std::vector<PairConfig> pairs{
            {.from = 0, .to = 1, .snr_db = 10.0, .fading = kItuModerate}};
        ToneStation a(1200.0, 0.4);
        ToneStation b(0.0, 0.0);
        std::vector<CardClient*> clients{&a, &b};
        Air air(stations, pairs, clients, seed);
        air.run(samplesFromSeconds(0.3));
        return b.heard();
    };
    CHECK(record(5) == record(5));
    CHECK(record(5) != record(6));
}

}  // namespace ultra::sim
