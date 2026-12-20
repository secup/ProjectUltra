#include <algorithm>
#include <cmath>
#include <cstddef>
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
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/card.hpp"
#include "sync/burst_places.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"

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
    // The competing short spread read finishes after the second member but before
    // the third. Its decision releases the descriptor and both completed members.
    const auto report = sent.anchor + static_cast<std::size_t>(
                                          sync::ChirpDetector(sync::ofdmChirp(g), 1.0).reportLag());
    const auto control = sent.descriptor + static_cast<std::size_t>(frameSamples(kShapes.front())) +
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
    RobustReceiver receiver(sync::ofdmChirp(g), kShapes, expected.accepts);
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
    RobustReceiver receiver(sync::ofdmChirp(g), kShapes, expected.accepts);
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
