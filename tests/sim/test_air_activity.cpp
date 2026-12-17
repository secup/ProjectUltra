// Radio states on the master clock, independent of card callbacks and Air::run boundaries.
#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "sim/air.hpp"

namespace ultra::sim {
namespace {

class TwoKeys : public CardClient {
   public:
    bool period(std::span<const float> heard, std::span<float> played) override {
        input.insert(input.end(), heard.begin(), heard.end());
        const bool key = period_ == 1 || period_ == 3;
        ++period_;
        std::ranges::fill(played, key ? 0.25F : 0.0F);
        return key;
    }

    std::vector<float> input;

   private:
    int period_ = 0;
};

struct Capture {
    RadioActivity radio;
    std::vector<float> input;
};

// One callback is 480 samples. The relay needs 7 samples and recovery takes
// 600, longer than the gap between the two 480-sample transmissions.
Capture runKeys(std::span<const SampleTime> steps, bool observe) {
    StationConfig station;
    station.card.period_samples = 480;
    station.keying = {.command_latency_s = 4.0 / kSampleRateHz,
                      .tx_delay_s = 7.0 / kSampleRateHz,
                      .rx_recovery_s = 600.0 / kSampleRateHz};
    TwoKeys client;
    std::array<CardClient*, 1> clients{&client};
    Air air(std::span(&station, 1), {}, clients, 17);
    std::array<RadioActivity, 1> logs;
    for (const SampleTime step : steps) {
        if (observe)
            air.run(step, logs);
        else
            air.run(step);
    }
    return {logs.front(), client.input};
}

}  // namespace

ULTRA_TEST(airReportsSeparateKeysWithOneDeafInterval) {
    // Split before and inside the lead, at release, and inside the second transmission.
    constexpr std::array<SampleTime, 8> kParts{483, 1, 1, 6, 473, 480, 110, 1446};
    constexpr std::array<SampleTime, 1> kWhole{3000};
    const auto live = runKeys(kParts, true);
    const auto whole = runKeys(kWhole, true);
    const auto plain = runKeys(kParts, false);
    const std::vector<AirSpan> keyed{{484, 964}, {1444, 1924}};
    const std::vector<AirSpan> on_air{{491, 964}, {1451, 1924}};
    const std::vector<AirSpan> deaf{{484, 2524}};
    for (const auto* log : {&live.radio, &whole.radio}) {
        CHECK(log->keyed == keyed);
        CHECK(log->on_air == on_air);
        CHECK(log->receiver_deaf == deaf);
    }
    CHECK(!live.input.empty() && live.input == plain.input);
}

ULTRA_TEST(airClipsTheLastKeyAtTheObservationEnd) {
    constexpr std::array<SampleTime, 2> kParts{485, 3};
    const auto result = runKeys(kParts, true);
    const std::vector<AirSpan> lead{{484, 488}};
    CHECK(result.radio.keyed == lead);
    CHECK(result.radio.on_air.empty());
    CHECK(result.radio.receiver_deaf == lead);
}

// The card timestamps its PTT at the first air tick reaching that card position.
// In the first four periods, -100 ppm crosses each edge one tick later than +100 ppm.
ULTRA_TEST(airUsesOneClockForRadiosWithOppositeDrift) {
    std::array<StationConfig, 2> stations{};
    stations[0].card.clock_ppm = 100;
    stations[1].card.clock_ppm = -100;
    for (auto& station : stations) {
        station.card.period_samples = 480;
        station.keying = {.tx_delay_s = 0.0, .rx_recovery_s = 0.0};
    }
    TwoKeys fast, slow;
    std::array<CardClient*, 2> clients{&fast, &slow};
    Air air(stations, {}, clients, 19);
    std::array<RadioActivity, 2> logs;
    air.run(960, logs);
    air.run(961, logs);
    const std::vector<AirSpan> early{{480, 960}, {1440, 1920}};
    const std::vector<AirSpan> late{{481, 961}, {1441, 1921}};
    CHECK(logs[0].keyed == early && logs[1].keyed == late);
    CHECK(logs[0].on_air == early && logs[1].on_air == late);
    CHECK(logs[0].receiver_deaf == early && logs[1].receiver_deaf == late);
}

// A delayed PTT radio talks after its peer's audio but inside the peer's VOX hang.
// Both stations have two 10 ms periods of audio with one silent period between.
ULTRA_TEST(aReplyKeysWhileThePeerIsStillHeldByVox) {
    const auto receive = [](double hang, bool reply, std::span<RadioActivity> logs) {
        std::array<StationConfig, 2> stations{};
        stations[0].keying = {.mode = KeyingMode::Vox,
                              .vox_attack_s = 0.001,
                              .vox_hang_s = hang,
                              .rx_recovery_s = 0.02};
        stations[0].receiver.noise_sigma = 1e-4;
        // Buffer the audio until the PTT command reaches the radio.
        stations[1].card.output_latency_samples = 4800;
        stations[1].keying = {.command_latency_s = 0.1, .tx_delay_s = 0.0};
        TwoKeys vox, ptt;
        std::array<CardClient*, 2> clients{&vox, &ptt};
        const PairConfig path{.from = 1, .to = 0, .snr_db = 30.0};
        Air air(stations, std::span(&path, reply ? 1U : 0U), clients, 23);
        air.run(samplesFromSeconds(0.6), logs);
        return vox.input;
    };

    // Same noise in every run. The reply makes a difference only once the relay returns.
    std::array<RadioActivity, 2> logs;
    const auto muted = receive(0.5, true, logs);
    CHECK(muted == receive(0.5, false, {}));
    const auto heard = receive(0.005, true, {});
    CHECK(heard != receive(0.005, false, {}));
    std::array<RadioActivity, 2> open;
    CHECK(heard == receive(0.005, true, open));
    const auto& source = logs[0];
    CHECK(source.keyed.size() == 1 && source.receiver_deaf.size() == 1);
    CHECK(source.on_air.size() == 1 && logs[1].on_air.size() == 2);
    if (source.keyed.empty() || source.receiver_deaf.empty() || source.on_air.empty()) return;
    const auto held = source.keyed.front();
    CHECK(source.on_air.front().begin == held.begin + samplesFromSeconds(0.001));
    CHECK(source.receiver_deaf.front().end == held.end + samplesFromSeconds(0.02));
    for (const auto& reply : logs[1].on_air) {
        CHECK(reply.begin >= samplesFromSeconds(0.1));
        CHECK(reply.begin >= held.end - samplesFromSeconds(0.5));
        CHECK(reply.end <= held.end);
    }
}

}  // namespace ultra::sim
