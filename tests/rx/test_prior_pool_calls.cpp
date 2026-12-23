// Channel evidence is learned per direction. Compare the actual soft reads on
// identical audio before and after a call boundary (rx.md, The call's channel evidence).
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "rx/prior_pool.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx::burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr auto kGeometry = phy::kWideOfdm;
constexpr std::uint16_t kNewCall = kCall + 1;

struct Transmission {
    Expectation expected;
    std::vector<float> samples;
    std::vector<std::vector<std::uint8_t>> blocks;
};

enum class Direction : std::uint8_t { Forward, Reverse };

Transmission transmission(Direction direction, std::uint16_t seq, std::size_t count, double snr_db,
                          std::uint64_t seed) {
    auto descriptor = announce(count, kRung);
    if (direction == Direction::Reverse) std::swap(descriptor.from, descriptor.to);
    const auto key = wire::dataKey(wire::pairKey(descriptor.from, descriptor.to), seq);
    auto sent = render(kGeometry, kOrder, count, {.descriptor = descriptor, .data_key = key});
    const auto accepts = [key](std::span<const std::uint8_t> block, const fec::CodeSpec&) {
        return wire::infoBlockAccepts(block, &key);
    };
    auto burst = burstExpectation(kGeometry, kOrder, count, accepts);
    burst.from = descriptor.from;
    burst.to = descriptor.to;
    Expectation expected{
        .accepts = [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; },
        .known = {},
        .ofdm_burst = std::move(burst)};
    // Give the final member time to be decided before changing the expectation.
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(kSampleRateHz));
    auto heard =
        test::overTheAir(sent.audio, {.snr_db = snr_db, .dial_offset_hz = 7.3, .seed = seed});
    return {std::move(expected), std::move(heard.audio), std::move(sent.blocks)};
}

struct Listener {
    RobustReceiver rx{sync::ofdmChirpBand(kGeometry), kShapes,
                      [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; }};
    SampleTime at = 0;

    void skip(const Transmission& sent) {
        std::vector<RxEvent> events;
        rx.push(std::vector<float>(sent.samples.size()), events);
        CHECK(events.empty());
        at += static_cast<SampleTime>(sent.samples.size());
    }

    std::vector<RxEvent> read(const Transmission& sent, std::size_t remembered) {
        rx.setExpectation(sent.expected, at);
        CHECK(rx.channelEvidenceFrames() == remembered);
        std::vector<RxEvent> events;
        rx.push(sent.samples, events);
        at += static_cast<SampleTime>(sent.samples.size());
        CHECK(at < samplesFromSeconds(kPriorMemoryS));
        CHECK(rx.channelEvidenceFrames() == remembered + 1 + sent.blocks.size());
        CHECK(events.size() == sent.blocks.size() + 1);
        if (events.size() != sent.blocks.size() + 1) return {};
        CHECK(events.front().kind == RxEventKind::DescriptorDecoded);
        for (std::size_t i = 0; i < sent.blocks.size(); ++i) {
            CHECK(events[i + 1].kind == RxEventKind::FrameDecoded);
            CHECK(events[i + 1].info == sent.blocks[i]);
        }
        return events;
    }
};

void compareReads(const char* comparison, const std::vector<RxEvent>& actual,
                  const std::vector<RxEvent>& reference) {
    CHECK(!actual.empty() && actual.size() == reference.size());
    if (actual.size() != reference.size()) return;
    for (std::size_t i = 0; i < actual.size(); ++i) {
        const auto& a = actual[i];
        const auto& b = reference[i];
        const double x = a.evidence.bit_information;
        const double y = b.evidence.bit_information;
        std::printf("%s slot %zu bit_information %.17g / %.17g\n", comparison, i, x, y);
        CHECK(std::isfinite(x));
        CHECK(std::bit_cast<std::uint64_t>(x) == std::bit_cast<std::uint64_t>(y));
        CHECK(a.evidence.start == b.evidence.start && a.evidence.end == b.evidence.end);
        CHECK(a.kind == b.kind && a.info == b.info);
        CHECK(a.outcome.stop == b.outcome.stop && a.outcome.iterations == b.outcome.iterations);
    }
}

}  // namespace

ULTRA_TEST(aNewCallFromTheSamePeerReadsLikeAFreshReceiver) {
    const auto first = transmission(Direction::Forward, kCall, 4, 20.0, 52009);
    const auto next = transmission(Direction::Forward, kNewCall, 2, 7.0, 52019);
    Listener trained;
    Listener fresh;
    trained.read(first, 0);
    fresh.skip(first);
    trained.rx.newSession(trained.at);
    fresh.rx.newSession(fresh.at);
    compareReads("redial / fresh", trained.read(next, 0), fresh.read(next, 0));
}

ULTRA_TEST(aMonitorResumesTheChannelOfEachDirection) {
    const auto first = transmission(Direction::Forward, kCall, 4, 20.0, 52009);
    const auto reverse = transmission(Direction::Reverse, kCall, 2, 12.0, 52029);
    const auto next = transmission(Direction::Forward, kCall, 2, 7.0, 52019);
    Listener both;
    Listener one;
    both.read(first, 0);
    one.read(first, 0);
    both.read(reverse, 0);
    one.skip(reverse);
    const auto remembered = first.blocks.size() + 1;
    compareReads("both directions / forward only", both.read(next, remembered),
                 one.read(next, remembered));

    // Neither the active nor the inactive direction carries over to a new call.
    both.rx.newSession(both.at);
    both.rx.setExpectation(reverse.expected, both.at);
    CHECK(both.rx.channelEvidenceFrames() == 0);
    both.rx.setExpectation(first.expected, both.at);
    CHECK(both.rx.channelEvidenceFrames() == 0);
}

}  // namespace ultra::rx::burst_test
