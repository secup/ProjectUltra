#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <variant>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "rx/data_reducer.hpp"
#include "rx/data_shape.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::rx::burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::DownUp;
constexpr RungCode kChanged{8};  // 8PSK: a different constellation and codeword count

void checkWindow(const Burst& sent, std::size_t delay, const std::vector<RxEvent>& events,
                 RxEventKind kind) {
    CHECK(events.size() == sent.blocks.size() + 1);
    if (events.size() != sent.blocks.size() + 1) return;
    const auto& first = events.front();
    CHECK(first.kind == kind);
    CHECK(first.evidence.data_evidence.carriers == 0);
    CHECK(!first.last);
    CHECK(first.descriptor.has_value() == (kind == RxEventKind::DescriptorDecoded));
    CHECK(first.info.empty() == (kind == RxEventKind::DescriptorLost));
    CHECK(first.burst_end == events.back().evidence.end);
    const auto end =
        static_cast<SampleTime>(delay) + static_cast<SampleTime>(sent.boundaries.back());
    CHECK(std::abs(events.back().evidence.end - end) <= 3);
    for (std::size_t k = 0; k < sent.blocks.size(); ++k) {
        const auto& slot = events[k + 1];
        CHECK(slot.member == k);
        CHECK(slot.last == (k + 1 == sent.blocks.size()));
        CHECK(!slot.descriptor);
        CHECK(!slot.burst_end);
        CHECK(slot.kind == RxEventKind::FrameDecoded);
        CHECK(slot.info == sent.blocks[k]);
        CHECK(slot.evidence.data_evidence.carriers > 0);
        CHECK(std::isfinite(slot.evidence.data_evidence.hard_evm_db));
    }
}

struct ChangedMember final : DataReducer {
    phy::MemberInformation reduce(const phy::OfdmGeometry& geometry, RungCode rung,
                                  const phy::OfdmTables& tables,
                                  const phy::OfdmSoftCells&) const override {
        CHECK(rung == kChanged);
        CHECK(geometry == tables.shape.geometry);
        phy::MemberInformation result;
        result.per_bit.fill(0.5);
        return result;
    }
};

void checkChange(const phy::OfdmGeometry& geometry, std::size_t window) {
    const auto sent = render(geometry, kOrder, window, {.rung = kChanged});
    const ChangedMember reducer;
    auto expected = expect(geometry, kOrder, window);
    CHECK(expected.ofdm_burst);
    if (!expected.ofdm_burst) return;
    expected.ofdm_burst->reducer = &reducer;
    for (const double gain : {-40.0, 0.0, 10.0}) {
        const auto heard = test::overTheAir(
            sent.audio, {.snr_db = 26.0, .dial_offset_hz = 7.3, .rx_gain_db = gain, .seed = 52009});
        const auto events = receive(heard.audio, expected, 480);
        checkWindow(sent, heard.delay, events, RxEventKind::DescriptorDecoded);
        if (events.empty()) continue;
        CHECK(std::isnan(events.front().evidence.data_evidence.information.per_bit.front()));
        for (std::size_t i = 1; i < events.size(); ++i)
            CHECK(events[i].evidence.data_evidence.information.per_bit.back() == 0.5);
        const auto& descriptor = events.front().descriptor;
        if (!descriptor) continue;
        const auto& body = *descriptor;
        CHECK(body.frames == window);
        CHECK(body.full_anchor);
        CHECK(body.rung == kChanged);
        CHECK(body.codewords == 12);  // 2592 cells * 3 bits / 648 bits per codeword
        CHECK(body.window_base == 8191);
        CHECK(body.move_epoch == 3);
    }
}

void eraseDescriptor(Burst& sent) {
    const auto length = sent.boundaries.front() - sent.descriptor;
    std::ranges::fill(std::span(sent.audio).subspan(sent.descriptor, length), 0.0F);
}

void checkLost(const phy::OfdmGeometry& geometry, const Burst& sent) {
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = -7.3, .seed = 52010});
    const auto events = receive(heard.audio, expect(geometry, kOrder, sent.blocks.size()), 777);
    checkWindow(sent, heard.delay, events, RxEventKind::DescriptorLost);
}

}  // namespace

ULTRA_TEST(theDescriptorMustFitTheGeometryAndTheShortBlock) {
    const auto& g = phy::kWideOfdm;
    const auto expected = burstExpectation(
        g, kOrder, 13, [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; });
    const auto& chirp = sync::ofdmChirp(g);
    auto bad = expected;
    bad.descriptor_shape = descriptorShape(phy::kNarrowOfdm);
    CHECK(!prepareOfdmBurst(bad, chirp));
    bad = expected;
    bad.descriptor_code.info_bits += 8;
    CHECK(!prepareOfdmBurst(bad, chirp));
    bad = expected;
    bad.descriptor_shape.air_bits += 8;
    CHECK(!prepareOfdmBurst(bad, chirp));
}

ULTRA_TEST(theDescriptorSelectsTheDataRungAcrossReceiverGains) {
    checkChange(phy::kWideOfdm, 13);
    checkChange(phy::kNarrowOfdm, 2);
}

ULTRA_TEST(aLostDescriptorStillLocatesTheSettledMembers) {
    auto wide = render(phy::kWideOfdm, kOrder, 13);
    auto narrow = render(phy::kNarrowOfdm, kOrder, 2);
    eraseDescriptor(wide);
    eraseDescriptor(narrow);
    checkLost(phy::kWideOfdm, wide);
    checkLost(phy::kNarrowOfdm, narrow);
}

ULTRA_TEST(aLostDescriptorCannotMoveTheRung) {
    const auto& g = phy::kWideOfdm;
    auto sent = render(g, kOrder, 3, {.rung = kChanged});
    eraseDescriptor(sent);
    const auto heard = test::overTheAir(sent.audio, {.snr_db = 26.0, .seed = 52011});
    const auto events = receive(heard.audio, expect(g, kOrder, 3), 480);
    CHECK(events.size() == 4);
    if (events.size() != 4) return;
    CHECK(events.front().kind == RxEventKind::DescriptorLost);
    CHECK(events.front().burst_end == events.back().evidence.end);
    const auto settled = ofdmDataShape(g, kRung);
    CHECK(settled.has_value());
    if (!settled) return;
    for (const auto& member : std::span(events).subspan(1)) {
        CHECK(member.kind == RxEventKind::FrameFailed);
        CHECK(member.code.info_bits == settled->code.info_bits);
        CHECK(member.info.empty());
    }
}

ULTRA_TEST(aSealedDescriptorMustMatchThePairAndLayout) {
    const auto& g = phy::kNarrowOfdm;
    const auto refuse = [&](const wire::ControlFrame& frame) {
        checkLost(g, render(g, kOrder, 2, {.descriptor = frame}));
    };
    auto frame = announce(2, kRung);
    auto& body = std::get<wire::Descriptor>(frame.body);
    const auto valid = body;
    body.frames = 3;  // more members than the window holds
    refuse(frame);
    // No frames at all: the packer asserts it never sends one, and wire's parse refuses its byte
    // (test_control_frame, outOfRangeFieldsAreRefused).
    body = valid;
    ++body.codewords;
    refuse(frame);
    body = valid;
    body.full_anchor = false;
    refuse(frame);
    body = valid;
    body.rung = {1};  // robust
    refuse(frame);
    body = valid;
    frame.from = {3};
    refuse(frame);
}

// A short transfer's tail (link.md): the descriptor announces fewer members than the window, and
// the burst ends after its own last member, where its sender listens for the ACK first.
ULTRA_TEST(aShortTailEndsAtItsOwnLastMember) {
    struct Tail {
        const phy::OfdmGeometry* geometry;
        std::size_t window;
        std::size_t members;
    };
    for (const Tail tail : {Tail{&phy::kWideOfdm, 13, 5}, Tail{&phy::kWideOfdm, 13, 12},
                            Tail{&phy::kNarrowOfdm, 2, 1}}) {
        const auto sent = render(*tail.geometry, kOrder, tail.members);
        const auto heard = test::overTheAir(sent.audio, {.snr_db = 20.0, .seed = 52013});
        const auto events = receive(heard.audio, expect(*tail.geometry, kOrder, tail.window), 480);
        checkWindow(sent, heard.delay, events, RxEventKind::DescriptorDecoded);
        if (!events.empty() && events.front().descriptor)
            CHECK(events.front().descriptor->frames == tail.members);
    }
}

// A decoded frame of the burst rules out a control frame behind the chirp, so a short tail's
// verdicts are released within the decision lag of their frames, not after the longest control
// (rx.md, Control arbitration): with its descriptor the last member's, and without it the first
// member's (the rest are read to the window's end). The answer deadline then holds below five.
ULTRA_TEST(aDecodedFrameReleasesAShortTailBeforeTheLongestControl) {
    const auto& g = phy::kWideOfdm;
    constexpr std::size_t kWindow = 13;
    constexpr std::size_t kPiece = 1024;
    for (const bool lost : {false, true}) {
        for (const std::size_t members : {1U, 2U, 3U, 4U}) {
            auto sent = render(g, kOrder, members);
            if (lost) eraseDescriptor(sent);
            auto audio = sent.audio;
            audio.resize(audio.size() + 400'000, 0.0F);  // quiet past the longest control's end
            const auto heard = test::overTheAir(audio, {.snr_db = 20.0, .seed = 52013});
            const auto expected = expect(g, kOrder, kWindow);
            RobustReceiver receiver(sync::ofdmChirpBand(g), test::kControlShapes, expected.accepts);
            receiver.setExpectation(expected, 0);
            // Lost: the descriptor's report and the first member's; else the whole tail.
            const std::size_t wanted = lost ? 2 : members + 1;
            std::vector<RxEvent> events;
            std::span<const float> rest(heard.audio);
            std::size_t pushed = 0;
            while (events.size() < wanted && !rest.empty()) {
                const std::size_t take = std::min(kPiece, rest.size());
                receiver.push(rest.first(take), events);
                rest = rest.subspan(take);
                pushed += take;
            }
            CHECK(events.size() >= wanted);
            if (events.size() < wanted) continue;
            CHECK(events.front().kind ==
                  (lost ? RxEventKind::DescriptorLost : RxEventKind::DescriptorDecoded));
            const RxEvent& verdict = events[wanted - 1];
            CHECK(verdict.kind == RxEventKind::FrameDecoded);
            CHECK(verdict.last == !lost);
            const std::size_t frame_end = heard.delay + sent.boundaries[wanted - 1];
            CHECK(pushed <= frame_end + static_cast<std::size_t>(receiver.decisionLag()) + kPiece);
        }
    }
}

// Without its descriptor a short tail cannot show its count: the receiver reads every place of the
// window and ends the burst at the window's end, where its sender listens too (link.md). The
// empty places fail; none decodes.
ULTRA_TEST(aShortTailsLostDescriptorIsReadToTheWindowEnd) {
    const auto& g = phy::kWideOfdm;
    constexpr std::size_t kSent = 5;
    constexpr std::size_t kWindow = 13;
    auto sent = render(g, kOrder, kSent);
    eraseDescriptor(sent);
    const std::size_t member = sent.boundaries[1] - sent.boundaries[0];
    sent.audio.resize(sent.audio.size() + (kWindow - kSent + 1) * member, 0.0F);
    const auto heard = test::overTheAir(sent.audio, {.snr_db = 20.0, .seed = 52014});
    const auto events = receive(heard.audio, expect(g, kOrder, kWindow), 480);
    CHECK(events.size() == kWindow + 1);
    if (events.size() != kWindow + 1) return;
    const auto& lost = events.front();
    CHECK(lost.kind == RxEventKind::DescriptorLost);
    const std::size_t end_sample =
        heard.delay + sent.boundaries.back() + (kWindow - kSent) * member;
    const auto end = static_cast<SampleTime>(end_sample);
    CHECK(lost.burst_end.has_value() && std::abs(lost.burst_end.value_or(0) - end) <= 3);
    CHECK(lost.burst_end == events.back().evidence.end);
    for (std::size_t k = 0; k < kWindow; ++k) {
        const auto& slot = events[k + 1];
        CHECK(slot.member == k && slot.last == (k + 1 == kWindow));
        if (k < kSent)
            CHECK(slot.kind == RxEventKind::FrameDecoded && slot.info == sent.blocks[k]);
        else
            CHECK(slot.kind == RxEventKind::FrameFailed && slot.info.empty());
    }
}

ULTRA_TEST(aShortTransferRepeatsSequencesToTheFullWindowEnd) {
    const auto& g = phy::kWideOfdm;
    const auto sent = render(g, kOrder, 13, {.distinct = 2});
    const auto heard = test::overTheAir(sent.audio, {.snr_db = 20.0, .seed = 52012});
    const auto events = receive(heard.audio, expect(g, kOrder, 13), 480);
    checkWindow(sent, heard.delay, events, RxEventKind::DescriptorDecoded);
    if (events.size() != 14) return;
    const auto& descriptor = events.front().descriptor;
    if (!descriptor) return;
    CHECK(descriptor->frames == 13);
    for (std::size_t k = 0; k < 13; ++k) {
        const auto& info = events[k + 1].info;
        CHECK(info == events[1 + k % 2].info);
        if (info.empty()) continue;
        std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
        wire::openInfoBlock(info, content);
        const auto data = wire::parseData(content);
        CHECK(data.has_value());
        if (data) CHECK(data->header.seq == 8191 + k % 2 && data->header.from_origin == k % 2);
    }
}

}  // namespace ultra::rx::burst_test
