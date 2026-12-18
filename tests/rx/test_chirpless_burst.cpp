// S7: a warm burst without its anchor, found by its descriptor's LTS pair inside the reply window
// (docs/design/rx.md, OFDM bursts without the anchor). A call's first burst is anchored: its chirp
// gives the path its CFO, at which the next turn's window is searched.

#include <algorithm>
#include <cstddef>

#include "air.hpp"
#include "check.hpp"
#include "chirpless_turns.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx::burst_test {

ULTRA_TEST(aChirplessBurstInTheReplyWindowIsReadByItsStructure) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57901});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const Received whole = receiveTurns(heard.audio, g, window, {.piece = heard.audio.size()});
    const Received split = receiveTurns(heard.audio, g, window, {.piece = 777});
    CHECK(whole.events.size() == 2 * (kMembers + 1));
    checkStructureBurst(secondTurn(whole), sent, heard, RxEventKind::DescriptorDecoded);
    checkStructureBurst(secondTurn(split), sent, heard, RxEventKind::DescriptorDecoded);
    for (std::size_t k = 0; k < std::min(whole.events.size(), split.events.size()); ++k) {
        CHECK(whole.events[k].evidence.end == split.events[k].evidence.end);
        CHECK(whole.events[k].evidence.bit_information == split.events[k].evidence.bit_information);
    }
}

ULTRA_TEST(withNoChirpOnThePathThereIsNoSearch) {
    // A call's first burst always carries its anchor: before any chirp the path has no CFO.
    const auto& g = phy::kWideOfdm;
    const Burst sent = render(g, kOrder, kMembers, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57902});
    Expectation expected = expect(g, kOrder, kMembers);
    CHECK(expected.ofdm_burst.has_value());
    if (expected.ofdm_burst)
        expected.ofdm_burst->reply_window = windowAround(sent.descriptor, heard);
    CHECK(receive(heard.audio, expected, 1024).empty());
}

ULTRA_TEST(aLostDescriptorIsReadFromItsLts) {
    const auto& g = phy::kWideOfdm;
    Turns sent = turns(g, {.chirpless = true});
    // Its LTS pair reaches the air, its data symbols do not.
    const auto lts = phy::kLtsSymbols * phy::symbolSamples(g);
    silence(sent.audio, sent.second.descriptor + lts, sent.second.boundaries.front());
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57903});
    const auto window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, {.piece = 1024});
    checkStructureBurst(secondTurn(received), sent, heard, RxEventKind::DescriptorLost);
}

ULTRA_TEST(aDescriptorLostWithItsLtsIsReadFromMemberZero) {
    // The earliest candidate is member 0's LTS pair: the second hypothesis decodes it, and the
    // descriptor's event names the burst one descriptor before it.
    const auto& g = phy::kWideOfdm;
    Turns sent = turns(g, {.chirpless = true});
    silence(sent.audio, sent.second.descriptor, sent.second.boundaries.front());
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57904});
    const auto window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, {.piece = 1024});
    checkStructureBurst(secondTurn(received), sent, heard, RxEventKind::DescriptorLost);
}

ULTRA_TEST(anAnchoredBurstInTheWindowIsReadOnceByItsChirp) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57905});
    const auto window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, {.piece = 1024});
    const auto second = secondTurn(received);
    CHECK(second.size() == kMembers + 1);
    for (const RxEvent& e : second)
        CHECK(e.evidence.acquired == Acquired::Chirp);
    CHECK(!second.empty() && second.front().kind == RxEventKind::DescriptorDecoded);
}

ULTRA_TEST(anAnchoredBurstAfterTheWindowIsStillRead) {
    // The sender missed the ACK and anchored its next burst at its own retry time, after the
    // window: the chirp detector finds it. The empty window ends with no event, and the receiver's
    // verdicts move past it.
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57906});
    const SampleTime first_end = static_cast<SampleTime>(sent.first.boundaries.back()) +
                                 static_cast<SampleTime>(heard.delay);
    const ReplyWindow window{.from = first_end + 2400, .to = first_end + 2400 + 24000};
    const Received received = receiveTurns(heard.audio, g, window, {.piece = 1024});
    const auto second = secondTurn(received);
    CHECK(second.size() == kMembers + 1);
    for (const RxEvent& e : second) {
        CHECK(e.evidence.acquired == Acquired::Chirp);
        CHECK(e.kind != RxEventKind::FrameFailed);
    }
    CHECK(received.decided > window.to);
}

}  // namespace ultra::rx::burst_test
