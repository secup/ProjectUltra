// A robust burst headed in the OFDM order (rate.md, The crossing and the connect pick): a sender
// that stepped down across the boundary unheard flipped its mark twice (4 -> 3 -> 2), so its
// rung-2 burst arrives under the chirp order the receiver's OFDM anchor expects. Read as its
// robust shape once the descriptor is lost, when the expectation lists that shape; a heard OFDM
// burst costs no robust DATA read.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "rx/decode_work.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx::burst_test {

namespace {

constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr RobustShape kStepDown = robustDataShape(*rungOfCode(RungCode{2}));
constexpr std::array kWithData{test::kShortControl, kStepDown};

struct Received {
    std::vector<RxEvent> events;
    DecodeWork work;
    std::size_t held = 0;  // refused readings left for a retry
};

Received receiveAll(std::span<const float> audio, const Expectation& expected) {
    RobustReceiver receiver(sync::kWideChirp, kWithData, expected.accepts);
    receiver.setExpectation(expected, 0);
    Received out;
    for (std::size_t at = 0; at < audio.size(); at += 777) {
        receiver.push(audio.subspan(at, std::min<std::size_t>(777, audio.size() - at)), out.events);
        out.work += receiver.work();
    }
    receiver.finish(out.events);
    out.work += receiver.work();
    out.held = receiver.heldReceptions();
    // A burst proven with no frame lost leaves nothing for a retry.
    const auto has = [&out](RxEventKind kind) {
        return std::ranges::find(out.events, kind, &RxEvent::kind) != out.events.end();
    };
    if (has(RxEventKind::FrameDecoded) && !has(RxEventKind::FrameFailed)) CHECK(out.held == 0);
    return out;
}

Expectation listing(Expectation expected) {
    expected.other_bursts.push_back({.member = kStepDown, .members = 2});
    return expected;
}

}  // namespace

ULTRA_TEST(aStepDownBurstInTheOfdmOrderIsReadAsItsRobustShape) {
    test::Transmission sent;
    std::vector<std::vector<std::uint8_t>> infos;
    infos.reserve(2);
    for (std::uint64_t k = 0; k < 2; ++k)
        infos.push_back(test::randomInfo(kStepDown.code.info_bits / 8, 53001 + k));
    test::appendMarkedBurst(sent, kStepDown, 1.0, std::move(infos), kOrder);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 10.0, .dial_offset_hz = 7.3, .seed = 53001});
    auto anchored = expect(phy::kWideOfdm, kOrder, 3);
    anchored.accepts = test::sentBlocks(sent.infos);

    const auto read = receiveAll(heard.audio, listing(anchored)).events;
    CHECK(read.size() == 2);
    for (std::size_t k = 0; k < std::min<std::size_t>(read.size(), 2); ++k) {
        CHECK(read[k].kind == RxEventKind::FrameDecoded);
        CHECK(read[k].member == k);
        CHECK(read[k].last == (k == 1));
        CHECK(read[k].modulation == kStepDown.modulation);
        CHECK(read[k].info == sent.infos[k]);
        CHECK(read[k].evidence.chirp_order == kOrder);
    }
    // Not listed, the burst stays the anchor's: a lost descriptor and failed members.
    const auto unlisted = receiveAll(heard.audio, anchored).events;
    CHECK(!unlisted.empty());
    if (unlisted.empty()) return;
    CHECK(unlisted.front().kind == RxEventKind::DescriptorLost);
    CHECK(std::ranges::none_of(
        unlisted, [](const RxEvent& e) { return e.kind == RxEventKind::FrameDecoded; }));
}

ULTRA_TEST(aHeardOfdmBurstCostsNoRobustDataRead) {
    const auto sent = render(phy::kWideOfdm, kOrder, 3);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 53002});
    const auto anchored = expect(phy::kWideOfdm, kOrder, sent.blocks.size());
    const auto plain = receiveAll(heard.audio, anchored);
    const auto listed = receiveAll(heard.audio, listing(anchored));
    CHECK(listed.work == plain.work);
    CHECK(listed.events.size() == sent.blocks.size() + 1);
    CHECK(listed.events.size() == plain.events.size());
    for (std::size_t k = 0; k < std::min(listed.events.size(), plain.events.size()); ++k) {
        CHECK(listed.events[k].kind == plain.events[k].kind);
        CHECK(listed.events[k].info == plain.events[k].info);
        CHECK(listed.events[k].evidence.end == plain.events[k].evidence.end);
    }
    if (!listed.events.empty()) CHECK(listed.events.front().kind == RxEventKind::DescriptorDecoded);
}

// The same step-down burst with its first member lost too (Codex on #332): neither the descriptor
// nor any robust shape reads the chirp's own frame, so the burst the chirp's order names is read on
// at its places beside the anchor's. Its members decode, so the burst is robust: its first frame
// reported lost as the named shape, then the members, and none of the anchor's readings. Without
// the step-down named, the anchor's readings stand.
ULTRA_TEST(aStepDownBurstWithItsFirstMemberLostKeepsItsLaterMembers) {
    test::Transmission sent;
    std::vector<std::vector<std::uint8_t>> infos;
    infos.reserve(3);
    for (std::uint64_t k = 0; k < 3; ++k)
        infos.push_back(test::randomInfo(kStepDown.code.info_bits / 8, 53011 + k));
    test::appendMarkedBurst(sent, kStepDown, 1.0, std::move(infos), kOrder);
    std::ranges::fill(test::burstMember(sent, 0, kStepDown), 0.0F);
    sent.audio.resize(sent.audio.size() + 4 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 10.0, .dial_offset_hz = 7.3, .seed = 53011});
    auto anchored = expect(phy::kWideOfdm, kOrder, 3);
    anchored.accepts = test::sentBlocks(sent.infos);
    auto named = listing(anchored);
    named.burst = BurstExpectation{.member = kStepDown, .members = 3};

    const auto received = receiveAll(heard.audio, named);
    CHECK(received.held > 0);  // the lost first member's readings, for its retry
    const auto& read = received.events;
    CHECK(read.size() == 3);
    for (std::size_t k = 0; k < std::min<std::size_t>(read.size(), 3); ++k) {
        CHECK(read[k].kind == (k == 0 ? RxEventKind::FrameFailed : RxEventKind::FrameDecoded));
        CHECK(read[k].member == k);
        CHECK(read[k].last == (k == 2));
        CHECK(read[k].modulation == kStepDown.modulation);
        CHECK(read[k].code == kStepDown.code);
        if (k > 0) CHECK(read[k].info == sent.infos[k]);
    }

    RobustReceiver unnamed(sync::kWideChirp, kWithData, anchored.accepts);
    unnamed.setExpectation(listing(anchored), 0);
    std::vector<RxEvent> events;
    unnamed.push(heard.audio, events);
    unnamed.finish(events);
    CHECK(!events.empty());
    if (!events.empty()) CHECK(events.front().kind == RxEventKind::DescriptorLost);
    CHECK(std::ranges::none_of(
        events, [](const RxEvent& e) { return e.kind == RxEventKind::FrameDecoded; }));
}

// A real OFDM burst whose descriptor is lost is still the anchor's: its first decoded member
// decides the chirp's own frame before the step-down shape's frame has arrived, so that robust
// DATA read is never made (rx.md, Control arbitration), and with the step-down burst named no
// member is read beside the anchor's (receiveAll: no holds left).
ULTRA_TEST(anOfdmBurstWithItsDescriptorLostStaysOfdm) {
    auto sent = render(phy::kWideOfdm, kOrder, 3);
    const auto length = sent.boundaries.front() - sent.descriptor;
    std::ranges::fill(std::span(sent.audio).subspan(sent.descriptor, length), 0.0F);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 53003});
    const auto anchored = expect(phy::kWideOfdm, kOrder, sent.blocks.size());
    const auto plain = receiveAll(heard.audio, anchored);
    auto named = listing(anchored);
    named.burst = BurstExpectation{.member = kStepDown, .members = 3};
    for (const Expectation& expected : {listing(anchored), named}) {
        const auto listed = receiveAll(heard.audio, expected);
        CHECK(listed.work.candidates == plain.work.candidates);  // the step-down shape untried
        CHECK(listed.events.size() == sent.blocks.size() + 1);
        CHECK(listed.events.size() == plain.events.size());
        for (std::size_t k = 0; k < std::min(listed.events.size(), plain.events.size()); ++k) {
            CHECK(listed.events[k].kind == plain.events[k].kind);
            CHECK(listed.events[k].info == plain.events[k].info);
            CHECK(listed.events[k].last == plain.events[k].last);
        }
        if (listed.events.empty()) continue;
        CHECK(listed.events.front().kind == RxEventKind::DescriptorLost);
        for (std::size_t k = 1; k < listed.events.size(); ++k) {
            CHECK(listed.events[k].kind == RxEventKind::FrameDecoded);
            CHECK(listed.events[k].info == sent.blocks[k - 1]);
        }
    }
}

}  // namespace ultra::rx::burst_test
