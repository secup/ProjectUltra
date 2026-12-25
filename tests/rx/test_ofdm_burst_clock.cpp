#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "fec/codec.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "sim/card.hpp"
#include "sync/clock_tracker.hpp"
#include "sync/lts_placement.hpp"

namespace ultra::rx::burst_test {

// TX boundaries give the true ends. test_chirp_clock.cpp checks the injected sweep midpoint.
namespace {

void checkClockedSlots(const Burst& sent, std::size_t delay, const std::vector<RxEvent>& events,
                       double ratio, bool erased) {
    CHECK(events.size() == sent.blocks.size() + 1);
    if (events.size() != sent.blocks.size() + 1) return;
    CHECK(events.front().kind == RxEventKind::DescriptorDecoded);
    CHECK(!events.front().last);
    const double truth = static_cast<double>(sent.anchor + delay) * ratio;
    const double first = static_cast<double>(sent.boundaries.front() + delay) * ratio;
    const double last = static_cast<double>(sent.boundaries.back() + delay) * ratio;
    CHECK(events.front().evidence.end == static_cast<SampleTime>(std::ceil(first)));
    CHECK(events.front().burst_end == static_cast<SampleTime>(std::ceil(last)));
    for (std::size_t k = 0; k < sent.blocks.size(); ++k) {
        const auto& event = events[k + 1];
        const double end = static_cast<double>(sent.boundaries[k + 1] + delay) * ratio;
        CHECK(event.member == k);
        CHECK(event.evidence.clock_ratio == ratio);
        CHECK(event.evidence.start == static_cast<SampleTime>(std::floor(truth)));
        CHECK(event.evidence.end == static_cast<SampleTime>(std::ceil(end)));
        if (erased && k == 1) {
            CHECK(event.kind == RxEventKind::FrameFailed);
            CHECK(event.info.empty());
        } else {
            CHECK(event.kind == RxEventKind::FrameDecoded);
            CHECK(event.info == sent.blocks[k]);
        }
    }
}

struct ClockCase {
    const phy::OfdmGeometry& geometry;
    sync::ChirpOrder order;
    bool erased;
};

// What the reader keeps for the frame whose CP starts at `cp`, `delay` the filter's.
void checkKept(const phy::OfdmGeometry& g, SampleTime kept, double cp, std::size_t delay,
               bool significant) {
    if (!significant && sync::LtsPlacement::resolves(g)) {
        // It waits for its first arrival, searched from its place on the burst's line.
        const double place = cp + static_cast<double>(delay);
        CHECK(std::abs(kept - sync::LtsPlacement(g).needFrom(place)) <= 3);
        return;
    }
    // Before the next probe, both CFO hypotheses may need the first LTS.
    const auto advance = significant ? phy::centredAdvance(g) : phy::defaultOfdmAdvance(g);
    CHECK(kept == static_cast<SampleTime>(std::floor(cp)) +
                      static_cast<SampleTime>(delay + g.cp_samples - advance));
}

void clockedBurst(const ClockCase& setup, const Burst& sent, const test::Heard& heard, int ppm,
                  bool significant) {
    const auto& [g, order, erased] = setup;
    const double ratio = 1.0 + static_cast<double>(ppm) * 1e-6;
    std::vector<float> card;
    dsp::Resampler(sim::kCardResampler, kSampleRateHz, 1.0 / ratio).process(heard.audio, card);
    std::vector<dsp::Complex> analytic(card.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(card, analytic);
    const auto& pair = sync::ofdmChirp(g);
    const double truth = static_cast<double>(sent.anchor + heard.delay) * ratio;
    const double midpoint = (2.0 * pair.sweep_s + pair.gap_s) * kSampleRateHz / 2.0;
    const double raw = truth + midpoint * (ratio - 1.0);
    const sync::ChirpDetection chirp{.start = static_cast<SampleTime>(std::floor(raw)),
                                     .start_fraction = raw - std::floor(raw),
                                     .cfo_hz = 7.3 / ratio,
                                     .strength = 1.0,
                                     .order = order};
    const auto decoder = prepareOfdmBurst(expect(g, order, sent.blocks.size()).ofdm_burst, pair);
    CHECK(decoder != nullptr);
    if (!decoder) return;
    const auto check_window = [&](const OfdmBurstReader& reader) {
        const double cp =
            static_cast<double>(sent.boundaries[reader.member()] + heard.delay) * ratio;
        checkKept(g, reader.keepFrom(), cp, filter.delaySamples(), significant);
    };
    const auto read = [&](std::size_t piece) {
        OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = chirp},
                               {.ratio = ratio, .significant = significant}, filter.delaySamples());
        std::vector<RxEvent> events;
        for (std::size_t n = 0; n < analytic.size() && !reader.done();) {
            n += std::min(piece, analytic.size() - n);
            while (auto event = reader.next(std::span(analytic).first(n), 0, false)) {
                events.push_back(std::move(*event));
                if (reader.done()) break;
                check_window(reader);
            }
        }
        CHECK(reader.done());
        return events;
    };
    for (const auto piece : {analytic.size(), std::size_t{777}})
        checkClockedSlots(sent, heard.delay, read(piece), ratio, erased);
}

void checkClockRange(ClockCase setup, std::initializer_list<std::pair<int, bool>> clocks,
                     double gain_db = 0.0) {
    const auto& [g, order, erased] = setup;
    auto sent = render(g, order, erased ? 3U : 4U);
    const auto& at = sent.boundaries;
    if (erased) std::ranges::fill(std::span(sent.audio).subspan(at[1], at[2] - at[1]), 0.0F);
    const auto heard = test::overTheAir(
        sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .rx_gain_db = gain_db, .seed = 52004});
    for (const auto& [ppm, significant] : clocks)
        clockedBurst(setup, sent, heard, ppm, significant);
}

}  // namespace

ULTRA_TEST(ofdmMembersFollowOneFractionalClockAcrossTheBurst) {
    for (const double gain_db : {-40.0, 0.0, 10.0})
        checkClockRange({phy::kWideOfdm, sync::ChirpOrder::DownUp, false},
                        {{-100, true}, {0, false}, {0, true}, {100, true}}, gain_db);
    const std::initializer_list<std::pair<int, bool>> clocks{{-200, true}, {0, false}, {200, true}};
    for (const auto order : {sync::ChirpOrder::UpDown, sync::ChirpOrder::DownUp}) {
        checkClockRange({phy::kWideOfdm, order, true}, clocks);
        checkClockRange({phy::kNarrowOfdm, order, true}, clocks);
    }
}

// At 2 / epsilon samples per step, half a sample of drift per step gives a slope of
// epsilon / 4. Eight exact lines clear the timing floor, but adding the slope to 1
// rounds back to 1. These synthetic spacings exceed any on-air burst.
ULTRA_TEST(clockSignificanceSelectsTheWindowAtUnitRatio) {
    constexpr double kStep = 2.0 / std::numeric_limits<double>::epsilon();
    constexpr std::array<sync::ClockPoint, 3> kLine{{{0.0, 0.0}, {kStep, 0.5}, {2 * kStep, 1.0}}};
    const auto& g = phy::kWideOfdm;
    const auto expected =
        burstExpectation(g, sync::ChirpOrder::UpDown, 2,
                         [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; });
    const auto decoder = prepareOfdmBurst(expected, sync::kWideChirp);
    CHECK(decoder != nullptr);
    if (!decoder) return;
    const sync::ChirpDetection anchor{.start = 0,
                                      .start_fraction = 0.0,
                                      .cfo_hz = 0.0,
                                      .strength = 1.0,
                                      .order = sync::ChirpOrder::UpDown};
    sync::ClockTracker tracker;
    const auto check = [&](std::size_t advance) {
        CHECK(tracker.ratio() == 1.0);
        OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = anchor},
                               {.ratio = tracker.ratio(), .significant = tracker.significant()}, 0);
        // A missing first slot exposes the next FFT window via the history boundary.
        const auto descriptor = reader.next({}, 0, true);
        CHECK(descriptor && descriptor->kind == RxEventKind::DescriptorLost);
        const auto first = reader.next({}, 0, true);
        CHECK(first && first->kind == RxEventKind::FrameFailed);
        if (!first) return;
        // An unmeasured clock's next frame first waits for its arrival (sync::LtsPlacement).
        const SampleTime kept =
            tracker.significant()
                ? first->evidence.end + static_cast<SampleTime>(g.cp_samples - advance)
                : sync::LtsPlacement(g).needFrom(static_cast<double>(first->evidence.end));
        CHECK(reader.keepFrom() == kept);
    };
    CHECK(!tracker.significant());
    check(phy::defaultOfdmAdvance(g));
    for (std::size_t n = 0; n < sync::ClockTracker::kWindowBursts; ++n)
        tracker.addBurst(kLine);
    CHECK(tracker.significant());
    check(phy::centredAdvance(g));
}

}  // namespace ultra::rx::burst_test
