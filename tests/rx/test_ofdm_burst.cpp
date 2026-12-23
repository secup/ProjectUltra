#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "fec/codec.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx::burst_test {

namespace {

void checkSlots(const Burst& sent, const test::Heard& heard, const std::vector<RxEvent>& events,
                sync::ChirpOrder order, std::optional<std::size_t> lost = {}) {
    CHECK(events.size() == sent.blocks.size() + 1);
    if (events.size() != sent.blocks.size() + 1) return;
    CHECK(events.front().kind == RxEventKind::DescriptorDecoded);
    CHECK(!events.front().last);
    // The descriptor is never re-read, nor a member its ordinary attempt decoded (rx.md, Soft
    // re-read).
    CHECK(!events.front().evidence.reread_attempted);
    CHECK(!events.front().evidence.reread_accepted);
    for (std::size_t k = 0; k < sent.blocks.size(); ++k) {
        const auto& e = events[k + 1];
        CHECK(e.member == k);
        CHECK(e.last == (k + 1 == sent.blocks.size()));
        CHECK(e.evidence.start == events.front().evidence.start);
        CHECK(e.evidence.chirp_order == order);
        CHECK(e.evidence.clock_ratio == 1.0);
        CHECK(e.evidence.end - events[1].evidence.end ==
              static_cast<SampleTime>(sent.boundaries[k + 1] - sent.boundaries[1]));
        const SampleTime end =
            static_cast<SampleTime>(sent.boundaries[k + 1]) + static_cast<SampleTime>(heard.delay);
        CHECK(std::abs(e.evidence.end - end) <= 3);
        if (lost == k) {
            CHECK(e.kind == RxEventKind::FrameFailed);
            CHECK(e.info.empty());
            CHECK(e.outcome.stop != fec::DecodeStop::Accepted);
        } else {
            CHECK(e.kind == RxEventKind::FrameDecoded);
            CHECK(e.info == sent.blocks[k]);
            CHECK(e.evidence.data_evidence.carriers == phy::kWideOfdm.carriers);
            for (const double value : e.evidence.data_evidence.information.per_bit)
                CHECK(std::isnan(value));
            CHECK(e.outcome.stop == fec::DecodeStop::Accepted);
            CHECK(!e.evidence.reread_attempted);
            CHECK(!e.evidence.reread_accepted);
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
        const auto& a = split[k].evidence.data_evidence;
        const auto& b = whole[k].evidence.data_evidence;
        CHECK(a.carriers == b.carriers);
        if (k == 0) continue;  // descriptor
        CHECK(a.hard_evm_db == b.hard_evm_db);
        for (std::size_t bin = 0; bin < g.carriers; ++bin) {
            CHECK(a.bins[bin].sinr == b.bins[bin].sinr);
            CHECK(a.bins[bin].coded == b.bins[bin].coded);
            CHECK(a.bins[bin].erased == b.bins[bin].erased);
        }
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
        const auto events =
            receive(heard.audio, expect(g, order, sent.blocks.size()), 480, test::kControlShapes);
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
    CHECK(events.size() == 3);
    if (events.size() != 3) return;
    CHECK(events.front().kind == RxEventKind::DescriptorDecoded);  // same pair, different call
    CHECK(events.front().evidence.data_evidence.carriers == 0);
    for (std::size_t k = 1; k < events.size(); ++k) {
        CHECK(events[k].member == k - 1);
        CHECK(events[k].last == (k == 2));
        CHECK(events[k].info.empty());
        CHECK(events[k].kind == RxEventKind::FrameFailed);
        CHECK(events[k].evidence.data_evidence.carriers == g.carriers);
        CHECK(std::isfinite(events[k].evidence.data_evidence.hard_evm_db));
    }
}

ULTRA_TEST(aStartedOfdmBurstKeepsItsAcceptanceToTheLastSlot) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = render(g, order, 3);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52005});
    const auto expected = expect(g, order, sent.blocks.size());
    RobustReceiver receiver(sync::ofdmChirpBand(g), kShapes, expected.accepts);
    std::vector<RxEvent> events;
    const auto audio = std::span(heard.audio);
    const auto before = sent.boundaries[0] + (sent.boundaries[1] - sent.boundaries[0]) / 2;
    // The detector may already have found the anchor. No frame has been tried yet.
    receiver.push(audio.first(before), events);
    CHECK(events.empty());
    receiver.setExpectation(expected, static_cast<SampleTime>(sent.anchor));
    // The competing short spread read finishes after the second member but before
    // the third. Its decision releases the descriptor and both completed members.
    const auto report = sent.anchor + static_cast<std::size_t>(
                                          sync::ChirpDetector(sync::ofdmChirp(g), 1.0).reportLag());
    const auto control = sent.descriptor +
                         static_cast<std::size_t>(frameSamples(Band::Wide, kShapes.front())) +
                         test::firstReadTail(kShapes.front());
    CHECK(sent.boundaries[2] < control);
    const auto after =
        std::max(report, control) + heard.delay + static_cast<std::size_t>(receiver.decisionLag());
    CHECK(after < sent.boundaries[3] + heard.delay);
    receiver.push(audio.subspan(before, after - before), events);
    CHECK(events.size() == 3);
    if (events.size() != 3) return;
    CHECK(events[1].info == sent.blocks[0] && events[2].info == sent.blocks[1]);
    const auto saved = events[1].evidence.data_evidence;
    // A later call cannot replace the acceptance of the in-flight members.
    receiver.setExpectation(expect(g, order, sent.blocks.size(), kCall + 1), 0);
    receiver.push(audio.subspan(after), events);
    receiver.finish(events);
    checkSlots(sent, heard, events, order);
    CHECK(events[1].evidence.data_evidence.hard_evm_db == saved.hard_evm_db);
    for (std::size_t k = 0; k < g.carriers; ++k)
        CHECK(events[1].evidence.data_evidence.bins[k].sinr == saved.bins[k].sinr);
}

ULTRA_TEST(aControlRetryWinsUnderTheExpectedOfdmAnchor) {
    test::Transmission sent;
    const auto& shape = kShapes.front();
    test::appendFrame(sent, shape.modulation, shape.code, 1.0, 52008);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52008});
    auto expected = expect(phy::kWideOfdm, sync::ChirpOrder::UpDown, 13);
    expected.accepts = test::sentBlocks(sent.infos);
    RobustReceiver receiver(Band::Wide, kShapes, expected.accepts);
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
    CHECK(events.front().evidence.data_evidence.carriers == 0);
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
    RobustReceiver receiver(sync::ofdmChirpBand(g), kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    std::vector<RxEvent> events;
    const auto end =
        sent.boundaries[1] + heard.delay + static_cast<std::size_t>(receiver.decisionLag());
    receiver.push(std::span(heard.audio).first(end), events);
    // The descriptor decoded, so no control frame shares the chirp: its event and the member read
    // go at once. Only finish closes the places past the recording.
    CHECK(events.size() == 2);
    receiver.finish(events);
    CHECK(events.size() == 4);
    if (events.size() != 4) return;
    CHECK(events.front().kind == RxEventKind::DescriptorDecoded);
    CHECK(events[1].info == sent.blocks.front());
    CHECK(events[1].evidence.data_evidence.carriers == g.carriers);
    for (const std::size_t k : {1U, 2U}) {
        CHECK(events[k + 1].kind == RxEventKind::FrameFailed);
        CHECK(events[k + 1].evidence.data_evidence.carriers == 0);
        CHECK(std::isnan(events[k + 1].evidence.data_evidence.hard_evm_db));
        CHECK(events[k + 1].member == k);
        CHECK(events[k + 1].last == (k == 2));
        CHECK(events[k + 1].outcome.stop == fec::DecodeStop::NoEnergy);
    }
}

// A call learns its channel from every frame of its bursts that was on the air (the descriptor
// and each member), keeps it while a monitor's other direction has its own, and a new call starts
// without it (prior_pool.hpp).
ULTRA_TEST(aCallLearnsItsChannelFromItsBurstsAndANewCallForgetsIt) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = render(g, order, 3);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52013});
    const auto expected = expect(g, order, sent.blocks.size());
    RobustReceiver receiver(sync::ofdmChirpBand(g), kShapes, expected.accepts);
    receiver.setExpectation(expected, 0);
    CHECK(receiver.channelEvidenceFrames() == 0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    checkSlots(sent, heard, events, order);
    CHECK(receiver.channelEvidenceFrames() == sent.blocks.size() + 1);
    // The other direction (a monitor's): its own path, then this one's pool again.
    const auto end = static_cast<SampleTime>(heard.audio.size());
    Expectation reverse = expected;
    CHECK(reverse.ofdm_burst.has_value());
    if (reverse.ofdm_burst) std::swap(reverse.ofdm_burst->from, reverse.ofdm_burst->to);
    receiver.setExpectation(reverse, end);
    CHECK(receiver.channelEvidenceFrames() == 0);
    receiver.setExpectation(expected, end);
    CHECK(receiver.channelEvidenceFrames() == sent.blocks.size() + 1);
    receiver.newSession(end);
    CHECK(receiver.channelEvidenceFrames() == 0);
}

}  // namespace ultra::rx::burst_test
