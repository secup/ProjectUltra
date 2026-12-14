#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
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
#include "tx/ofdm_burst.hpp"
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
                             std::size_t piece, SampleTime from = 0) {
    CHECK(expected.ofdm_burst.has_value());
    if (!expected.ofdm_burst) return {};
    RobustReceiver receiver(sync::ofdmChirp(*expected.ofdm_burst->geometry), kShapes,
                            expected.accepts);
    receiver.setExpectation(expected, from);
    std::vector<RxEvent> events;
    while (!audio.empty()) {
        const auto take = std::min(piece, audio.size());
        receiver.push(audio.first(take), events);
        audio = audio.subspan(take);
    }
    receiver.finish(events);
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
    const auto order = sync::ChirpOrder::DownUp;
    for (const std::size_t lost : {0U, 1U}) {
        auto sent = render(g, order, 3);
        const auto offset = sent.boundaries[lost];
        std::ranges::fill(std::span(sent.audio).subspan(offset, sent.boundaries[lost + 1] - offset),
                          0.0F);
        const auto heard =
            test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = -7.3, .seed = 52002});
        const auto events = receive(heard.audio, expect(g, order, sent.blocks.size()), 480);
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

// Inject a known session ratio so this tests placement independently of clock acquisition.
// The card resamples the entire simulated burst, including the anchor and filter transients.
ULTRA_TEST(ofdmMembersFollowOneFractionalClockAcrossTheBurst) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::DownUp;
    const auto sent = render(g, order, 4);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52004});
    const auto expected = expect(g, order, sent.blocks.size());
    const auto decoder = prepareOfdmBurst(expected.ofdm_burst, sync::ofdmChirp(g));
    CHECK(decoder != nullptr);
    if (!decoder) return;
    for (const double ratio : {1.0 - 100e-6, 1.0 + 100e-6}) {
        std::vector<float> card;
        dsp::Resampler(sim::kCardResampler, kSampleRateHz, 1.0 / ratio).process(heard.audio, card);
        std::vector<dsp::Complex> analytic(card.size());
        dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
        filter.process(card, analytic);
        const double start = static_cast<double>(sent.anchor + heard.delay) * ratio;
        const sync::ChirpDetection chirp{.start = static_cast<SampleTime>(std::floor(start)),
                                         .start_fraction = start - std::floor(start),
                                         .cfo_hz = 7.3 / ratio,
                                         .strength = 1.0,
                                         .order = order};
        OfdmBurstReader reader(decoder, chirp, ratio, filter.delaySamples());
        for (std::size_t k = 0; k < sent.blocks.size(); ++k) {
            const auto end = static_cast<std::size_t>(
                std::ceil(static_cast<double>(sent.boundaries[k + 1] + heard.delay) * ratio));
            const auto stream = std::span(analytic).first(end + filter.delaySamples());
            const auto event = reader.next(stream, 0, false);
            CHECK(event.has_value());
            if (!event) return;
            CHECK(event->info == sent.blocks[k]);
            CHECK(event->member == k);
            CHECK(event->evidence.clock_ratio == ratio);
            CHECK(event->evidence.end == static_cast<SampleTime>(end));
        }
        CHECK(reader.done());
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
