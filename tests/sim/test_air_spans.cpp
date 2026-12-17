// Radio states on the master clock, independent of card callbacks and Air::run boundaries.
#include <algorithm>
#include <array>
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

// One callback is 480 samples. Recovery takes 600, longer than the
// idle period between the two transmissions.
StationAirSpans runKeys(std::span<const SampleTime> steps) {
    StationConfig station;
    station.card.period_samples = 480;
    station.keying = {.command_latency_s = 4.0 / kSampleRateHz,
                      .tx_delay_s = 7.0 / kSampleRateHz,
                      .rx_recovery_s = 600.0 / kSampleRateHz};
    TwoKeys client;
    std::array<CardClient*, 1> clients{&client};
    Air air(std::span(&station, 1), {}, clients, 17);
    for (const SampleTime step : steps)
        air.run(step);
    return air.spans(0);
}

// Resampling can also produce nonzero samples just outside a played period.
// Check that the whole command and relay delay clips up to the gate opening.
bool clippedThrough(const StationAirSpans& radio, SampleTime start, SampleTime end) {
    return std::ranges::any_of(radio.clipped, [start, end](const AirSpan& span) {
        return span.begin <= start && span.end == end;
    });
}

struct Reception {
    StationAirSpans vox;
    StationAirSpans ptt;
    std::vector<float> input;
};

Reception receive(double hang, bool reply) {
    std::array<StationConfig, 2> stations{};
    stations[0].keying = {
        .mode = KeyingMode::Vox, .vox_attack_s = 0.001, .vox_hang_s = hang, .rx_recovery_s = 0.02};
    stations[0].receiver.noise_sigma = 1e-4;
    // Buffer the audio until the PTT command reaches the radio.
    stations[1].card.output_latency_samples = 4800;
    stations[1].keying = {.command_latency_s = 0.1, .tx_delay_s = 0.0};
    TwoKeys vox, ptt;
    std::array<CardClient*, 2> clients{&vox, &ptt};
    const PairConfig path{.from = 1, .to = 0, .snr_db = 30.0};
    Air air(stations, std::span(&path, reply ? 1U : 0U), clients, 23);
    air.run(samplesFromSeconds(0.6));
    return {air.spans(0), air.spans(1), vox.input};
}

}  // namespace

ULTRA_TEST(airReportsSeparateKeysWithOneDeafInterval) {
    // Split before and inside the lead, at release, and inside the second transmission.
    constexpr std::array<SampleTime, 8> kParts{483, 1, 1, 6, 473, 480, 110, 1446};
    constexpr std::array<SampleTime, 1> kWhole{3000};
    const auto split = runKeys(kParts);
    const auto whole = runKeys(kWhole);
    const std::vector<AirSpan> keyed{{484, 964}, {1444, 1924}};
    const std::vector<AirSpan> on_air{{491, 964}, {1451, 1924}};
    const std::vector<AirSpan> deaf{{484, 2524}};
    CHECK(split.keyed == keyed && whole.keyed == keyed);
    CHECK(split.on_air == on_air && whole.on_air == on_air);
    CHECK(split.deaf == deaf && whole.deaf == deaf);
    CHECK(split.clipped == whole.clipped);
    CHECK(clippedThrough(split, 480, 491));
    CHECK(clippedThrough(split, 1440, 1451));
}

ULTRA_TEST(airClipsTheLastKeyAtTheObservationEnd) {
    constexpr std::array<SampleTime, 2> kParts{485, 3};
    const auto result = runKeys(kParts);
    const std::vector<AirSpan> lead{{484, 488}};
    CHECK(result.keyed == lead && result.deaf == lead);
    CHECK(result.on_air.empty());
    CHECK(clippedThrough(result, 480, 488));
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
    air.run(960);
    air.run(961);
    const std::vector<AirSpan> early{{480, 960}, {1440, 1920}};
    const std::vector<AirSpan> late{{481, 961}, {1441, 1921}};
    CHECK(air.spans(0).keyed == early && air.spans(1).keyed == late);
    CHECK(air.spans(0).on_air == early && air.spans(1).on_air == late);
    CHECK(air.spans(0).deaf == early && air.spans(1).deaf == late);
}

// A PTT reply reaches an open receiver but disappears inside its peer's VOX hang.
ULTRA_TEST(aReplyKeysWhileThePeerIsStillHeldByVox) {
    // Same noise in every run. Only the reply path changes for each pair.
    const auto muted = receive(0.5, true);
    CHECK(muted.input == receive(0.5, false).input);
    CHECK(receive(0.005, true).input != receive(0.005, false).input);

    const auto& source = muted.vox;
    CHECK(source.keyed.size() == 1 && source.deaf.size() == 1);
    CHECK(source.on_air.size() == 1 && muted.ptt.on_air.size() == 2);
    if (source.keyed.empty() || source.deaf.empty() || source.on_air.empty()) return;
    const auto held = source.keyed.front();
    const auto attack_end = held.begin + samplesFromSeconds(0.001);
    CHECK(source.on_air.front().begin == attack_end);
    CHECK(!source.clipped.empty() && source.clipped.front().begin == held.begin);
    for (const auto& span : source.clipped)
        CHECK(span.end <= attack_end);
    CHECK(source.deaf.front().end == held.end + samplesFromSeconds(0.02));
    for (const auto& reply : muted.ptt.on_air) {
        CHECK(reply.begin >= samplesFromSeconds(0.1));
        CHECK(reply.begin >= held.end - samplesFromSeconds(0.5));
        CHECK(reply.end <= held.end);
    }
}

}  // namespace ultra::sim
