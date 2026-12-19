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
#include "rx/decode_work.hpp"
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

// A push reports its own work: the structure search's counts are the same however the audio
// arrives, and the finish after one whole push adds none (Codex on #360: clear() kept the
// structure counts, so 256-sample pushes charged 683 descriptor reads for one).
ULTRA_TEST(theStructureWorkIsTheSameHoweverTheAudioArrives) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57901});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const Received whole = receiveTurns(heard.audio, g, window, {.piece = heard.audio.size()});
    CHECK(whole.work.structure_reads == 1 && whole.work.structure_primaries == 1);
    CHECK(whole.work.structure_candidates >= 1);
    for (const std::size_t piece : {256U, 1024U, 4096U}) {
        const Received split = receiveTurns(heard.audio, g, window, {.piece = piece});
        checkStructureBurst(secondTurn(split), sent, heard, RxEventKind::DescriptorDecoded);
        CHECK(split.work.structure_candidates == whole.work.structure_candidates);
        CHECK(split.work.structure_reads == whole.work.structure_reads);
        CHECK(split.work.structure_primaries == whole.work.structure_primaries);
        CHECK(split.work.structure_retries == whole.work.structure_retries);
        CHECK(split.work.structure_hypotheses == whole.work.structure_hypotheses);
    }
}

ULTRA_TEST(clearingTheWorkZeroesEveryCount) {
    DecodeWork work{.reads = 1,
                    .rereads = 2,
                    .chirps = 3,
                    .candidates = 4,
                    .structure_candidates = 5,
                    .structure_reads = 6,
                    .structure_primaries = 7,
                    .structure_retries = 8,
                    .structure_hypotheses = 9,
                    .signatures = {SignatureReading{}}};
    const std::size_t capacity = work.signatures.capacity();
    work.clear();
    CHECK(work == DecodeWork{});
    CHECK(work.signatures.capacity() == capacity);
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
