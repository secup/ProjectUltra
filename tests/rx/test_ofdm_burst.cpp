#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/card.hpp"
#include "sync/burst_places.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx {

namespace {

constexpr RungCode kRung{5};
constexpr std::uint16_t kCall = 11;
constexpr std::array<RobustShape, 1> kShapes{{
    {.modulation = Modulation::Dbpsk, .code = {.info_bits = 160, .air_bits = 648}},
}};

std::uint32_t keyFor(std::uint16_t seq) {
    return wire::dataKey(wire::pairKey({1}, {2}), seq);
}

Expectation expect(const phy::OfdmGeometry& geometry, sync::ChirpOrder order, std::size_t members,
                   std::uint16_t call = kCall) {
    const auto data = [key = keyFor(call)](std::span<const std::uint8_t> block) {
        return wire::infoBlockAccepts(block, &key);
    };
    return {.accepts = [](std::span<const std::uint8_t>) { return false; },
            .known = {},
            .ofdm_burst = OfdmBurstExpectation{.geometry = &geometry,
                                               .rung = kRung,
                                               .members = members,
                                               .order = order,
                                               .accepts = data}};
}

struct Burst {
    std::vector<float> audio;
    std::vector<std::vector<std::uint8_t>> blocks;
    std::vector<std::size_t> boundaries;
    std::size_t anchor = 0;
};

Burst render(const phy::OfdmGeometry& g, sync::ChirpOrder order, std::size_t members) {
    const auto data = ofdmDataShape(g, kRung);
    CHECK(data.has_value());
    if (!data) return {};
    const fec::Codec codec(data->code);
    Burst burst;
    std::vector<std::vector<std::uint8_t>> airs;
    for (std::size_t k = 0; k < members; ++k) {
        auto& block = burst.blocks.emplace_back(data->code.info_bits / 8);
        const auto content = test::randomInfo(wire::contentBytes(block.size()), 52001 + k);
        wire::sealInfoBlock(content, keyFor(kCall), block);
        codec.encode(block, airs.emplace_back(data->code.air_bits / 8));
    }
    const auto rendered =
        tx::ofdmBurst(phy::ofdmTables(data->shape), kRung, airs, order, test::kPeak);
    burst.audio.resize(static_cast<std::size_t>(kSampleRateHz));
    burst.anchor = burst.audio.size() + rendered.layout.lead;
    for (std::size_t k = 0; k <= members; ++k)
        burst.boundaries.push_back(burst.anchor + rendered.layout.places.memberStart(k));
    burst.audio.insert(burst.audio.end(), rendered.samples.begin(), rendered.samples.end());
    return burst;
}

std::vector<RxEvent> receive(std::span<const float> audio, const Expectation& expected,
                             std::size_t piece, std::span<const RobustShape> shapes = kShapes) {
    CHECK(expected.ofdm_burst.has_value());
    if (!expected.ofdm_burst) return {};
    RobustReceiver receiver(sync::ofdmChirp(*expected.ofdm_burst->geometry), shapes,
                            expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    while (!audio.empty()) {
        const auto take = std::min(piece, audio.size());
        receiver.push(audio.first(take), events);
        audio = audio.subspan(take);
    }
    receiver.finish(events);
    if (std::ranges::find(events, RxEventKind::FrameDecoded, &RxEvent::kind) != events.end())
        CHECK(receiver.heldReceptions() == 0);
    return events;
}

void checkSlots(const Burst& sent, const test::Heard& heard, const std::vector<RxEvent>& events,
                sync::ChirpOrder order, std::optional<std::size_t> lost = {}) {
    CHECK(events.size() == sent.blocks.size());
    if (events.size() != sent.blocks.size()) return;
    for (std::size_t k = 0; k < events.size(); ++k) {
        const auto& e = events[k];
        CHECK(e.member == k);
        CHECK(e.last == (k + 1 == events.size()));
        CHECK(e.evidence.start == events.front().evidence.start);
        CHECK(e.evidence.chirp_order == order);
        CHECK(e.evidence.clock_ratio == 1.0);
        CHECK(e.evidence.end - events.front().evidence.end ==
              static_cast<SampleTime>(sent.boundaries[k + 1] - sent.boundaries[1]));
        const auto end = static_cast<SampleTime>(sent.boundaries[k + 1] + heard.delay);
        CHECK(std::abs(e.evidence.end - end) <= 3);
        if (lost == k) {
            CHECK(e.kind == RxEventKind::FrameFailed);
            CHECK(e.info.empty());
            CHECK(e.outcome.stop != fec::DecodeStop::Accepted);
        } else {
            CHECK(e.kind == RxEventKind::FrameDecoded);
            CHECK(e.info == sent.blocks[k]);
            CHECK(e.outcome.stop == fec::DecodeStop::Accepted);
            CHECK(e.evidence.bit_information > 0.0);
            CHECK(std::isfinite(e.evidence.carrier_snr_db));
            CHECK(std::isfinite(e.evidence.channel_snr_db));
            CHECK(std::isfinite(e.evidence.cfo_hz));
        }
    }
}

}  // namespace

ULTRA_TEST(anOfdmAnchorReportsEachSlotOnItsOwnClock) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = render(g, order, 3);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52001});
    const auto expected = expect(g, order, sent.blocks.size());
    const auto whole = receive(heard.audio, expected, heard.audio.size());
    const auto split = receive(heard.audio, expected, 777);
    checkSlots(sent, heard, whole, order);
    checkSlots(sent, heard, split, order);
    CHECK(split.size() == whole.size());
    for (std::size_t k = 0; k < std::min(split.size(), whole.size()); ++k) {
        CHECK(split[k].evidence.end == whole[k].evidence.end);
        CHECK(split[k].evidence.bit_information == whole[k].evidence.bit_information);
    }
}

ULTRA_TEST(aMissingOfdmMemberCannotMoveTheFollowingOne) {
    const auto& g = phy::kWideOfdm;
    for (const std::size_t lost : {0U, 1U}) {
        const auto order = lost == 0 ? sync::ChirpOrder::UpDown : sync::ChirpOrder::DownUp;
        auto sent = render(g, order, lost == 0 ? 13U : 3U);
        const auto offset = sent.boundaries[lost];
        std::ranges::fill(std::span(sent.audio).subspan(offset, sent.boundaries[lost + 1] - offset),
                          0.0F);
        const auto heard =
            test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = -7.3, .seed = 52002});
        // A long control overlaps several DATA slots, including the erased one.
        std::vector<RobustShape> controls;
        for (const auto m : {Modulation::Fsk16, Modulation::Dbpsk})
            for (const auto bytes : {wire::kShortContentBytes, wire::kLongContentBytes})
                controls.push_back({m, tx::controlCode(m, bytes)});
        const auto events =
            receive(heard.audio, expect(g, order, sent.blocks.size()), 480, controls);
        checkSlots(sent, heard, events, order, lost);
    }
}

ULTRA_TEST(anOfdmBurstFromAnEarlierCallHasOnlyFailedSlots) {
    const auto& g = phy::kNarrowOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = render(g, order, 2);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52003});
    const auto events = receive(heard.audio, expect(g, order, 2, kCall + 1), 1024);
    CHECK(events.size() == 2);
    for (std::size_t k = 0; k < events.size(); ++k) {
        CHECK(events[k].member == k);
        CHECK(events[k].last == (k == 1));
        CHECK(events[k].info.empty());
        CHECK(events[k].kind == RxEventKind::FrameFailed);
    }
}

// TX boundaries give the true ends. test_chirp_clock.cpp checks the injected sweep midpoint.
namespace {

void checkClockedSlots(const Burst& sent, std::size_t delay, const std::vector<RxEvent>& events,
                       double ratio, bool erased) {
    CHECK(events.size() == sent.blocks.size());
    if (events.size() != sent.blocks.size()) return;
    const double truth = static_cast<double>(sent.anchor + delay) * ratio;
    for (std::size_t k = 0; k < sent.blocks.size(); ++k) {
        const auto& event = events[k];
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
    // Before the next probe, both CFO hypotheses may need the first LTS.
    const auto check_window = [&](const OfdmBurstReader& reader) {
        const double cp =
            static_cast<double>(sent.boundaries[reader.member()] + heard.delay) * ratio;
        const auto advance = significant ? phy::centredAdvance(g) : phy::defaultOfdmAdvance(g);
        const auto offset = filter.delaySamples() + g.cp_samples - advance;
        CHECK(reader.keepFrom() ==
              static_cast<SampleTime>(std::floor(cp)) + static_cast<SampleTime>(offset));
    };
    const auto read = [&](std::size_t piece) {
        OfdmBurstReader reader(decoder, chirp, ratio, significant, filter.delaySamples());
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

ULTRA_TEST(aStartedOfdmBurstKeepsItsAcceptanceToTheLastSlot) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = render(g, order, 3);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52005});
    const auto expected = expect(g, order, sent.blocks.size());
    RobustReceiver receiver(sync::ofdmChirp(g), kShapes, expected.accepts);
    std::vector<RxEvent> events;
    const auto audio = std::span(heard.audio);
    const auto before = sent.boundaries[0] + (sent.boundaries[1] - sent.boundaries[0]) / 2;
    // The detector may already have found the anchor. No frame has been tried yet.
    receiver.push(audio.first(before), events);
    CHECK(events.empty());
    receiver.setExpectation(expected, static_cast<SampleTime>(sent.anchor));
    // The first member cannot be released before both chirp acquisition and
    // the competing control shape have been decided.
    const auto report = sent.anchor + static_cast<std::size_t>(
                                          sync::ChirpDetector(sync::ofdmChirp(g), 1.0).reportLag());
    const auto control =
        sent.boundaries[0] + static_cast<std::size_t>(frameSamples(kShapes.front()));
    const auto after = std::max({report, control, sent.boundaries[1]}) + heard.delay +
                       static_cast<std::size_t>(receiver.decisionLag());
    CHECK(after < sent.boundaries[2] + heard.delay);
    receiver.push(audio.subspan(before, after - before), events);
    CHECK(events.size() == 1);
    // A later call cannot replace the acceptance of the in-flight members.
    receiver.setExpectation(expect(g, order, sent.blocks.size(), kCall + 1), 0);
    receiver.push(audio.subspan(after), events);
    receiver.finish(events);
    checkSlots(sent, heard, events, order);
}

ULTRA_TEST(aControlRetryWinsUnderTheExpectedOfdmAnchor) {
    test::Transmission sent;
    const auto& shape = kShapes.front();
    test::appendFrame(sent, shape.modulation, shape.code, 1.0, 52008);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52008});
    auto expected = expect(phy::kWideOfdm, sync::ChirpOrder::UpDown, 13);
    expected.accepts = test::sentBlocks(sent.infos);
    RobustReceiver receiver(sync::kWideChirp, kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == 1);
    receiver.finish(events);
    CHECK(events.size() == 1);
    if (events.size() != 1) return;
    CHECK(events.front().last);
    CHECK(events.front().info == sent.infos.front());
    CHECK(events.front().modulation == shape.modulation);
    CHECK(events.front().evidence.chirp_order == sync::ChirpOrder::UpDown);
    CHECK(receiver.heldReceptions() == 0);
}

ULTRA_TEST(anOfdmExpectationLeavesTheOtherChirpOrderToRobustFrames) {
    test::Transmission sent;
    test::appendFrame(sent, kShapes.front().modulation, kShapes.front().code, 1.0, 52006);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52006});
    auto expected = expect(phy::kWideOfdm, sync::ChirpOrder::DownUp, 3);
    expected.accepts = test::sentBlocks(sent.infos);
    const auto events = receive(heard.audio, expected, 480);
    CHECK(events.size() == 1);
    if (events.empty()) return;
    CHECK(events.front().last);
    CHECK(events.front().modulation == kShapes.front().modulation);
    CHECK(events.front().info == sent.infos.front());
}

ULTRA_TEST(aTruncatedOfdmRecordingClosesTheRemainingPlacesOnce) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = render(g, order, 3);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52007});
    const auto expected = expect(g, order, sent.blocks.size());
    RobustReceiver receiver(sync::ofdmChirp(g), kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    const auto end =
        sent.boundaries[1] + heard.delay + static_cast<std::size_t>(receiver.decisionLag());
    receiver.push(std::span(heard.audio).first(end), events);
    // The control frame would be longer than the recording. Only finish rules it out.
    CHECK(events.empty());
    receiver.finish(events);
    CHECK(events.size() == 3);
    if (events.size() != 3) return;
    CHECK(events.front().info == sent.blocks.front());
    for (const std::size_t k : {1U, 2U}) {
        CHECK(events[k].kind == RxEventKind::FrameFailed);
        CHECK(events[k].member == k);
        CHECK(events[k].last == (k == 2));
        CHECK(events[k].outcome.stop == fec::DecodeStop::NoEnergy);
    }
}

}  // namespace ultra::rx
