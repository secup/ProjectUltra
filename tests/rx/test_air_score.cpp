#include <cstddef>
#include <cstdint>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "rx/rx_event.hpp"

namespace ultra::rx {

namespace {

using test::Score;
using test::Transmission;

constexpr fec::CodeSpec kShort{.info_bits = 160, .air_bits = 648};

// Frames A and B, as sent (no air: the events below are made up, delay 0).
Transmission frames() {
    Transmission sent;
    test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 1);
    test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 2);
    return sent;
}

// A decode of `info` whose chirp starts at `start`.
RxEvent decodeOf(const std::vector<std::uint8_t>& info, std::size_t start, std::size_t copies = 1,
                 Modulation modulation = Modulation::Dbpsk) {
    RxEvent event{};
    event.kind = RxEventKind::FrameDecoded;
    event.modulation = modulation;
    event.code = kShort;
    event.info = info;
    event.evidence.start = static_cast<SampleTime>(start);
    event.copies = copies;
    return event;
}

bool scores(const Transmission& sent, const std::vector<RxEvent>& events, Score expected) {
    const Score got = test::score(sent, 0, events);
    return got.decoded == expected.decoded && got.joined == expected.joined &&
           got.unmatched == expected.unmatched;
}

}  // namespace

// Each frame counts once, as itself: a second decode of A, an A where no frame starts, A and B
// swapped, A read as the other modulation, and a block no frame sent are all unmatched; a joined
// decode counts apart.
ULTRA_TEST(theScoreCountsEachFrameOnceAsItself) {
    const Transmission sent = frames();
    const std::vector<std::uint8_t>& a = sent.infos[0];
    const std::vector<std::uint8_t>& b = sent.infos[1];
    const std::size_t at_a = sent.frame_starts[0];
    const std::size_t at_b = sent.frame_starts[1];
    CHECK(scores(sent, {decodeOf(a, at_a), decodeOf(b, at_b + 3)}, {2, 0, 0}));
    CHECK(scores(sent, {decodeOf(a, at_a), decodeOf(a, at_a)}, {1, 0, 1}));
    CHECK(scores(sent, {decodeOf(a, at_a), decodeOf(a, at_a + 30000)}, {1, 0, 1}));
    CHECK(scores(sent, {decodeOf(b, at_a), decodeOf(a, at_b)}, {0, 0, 2}));
    CHECK(scores(sent, {decodeOf(a, at_a, 1, Modulation::Fsk16)}, {0, 0, 1}));
    std::vector<std::uint8_t> other = a;
    other[3] ^= 0x10;
    CHECK(scores(sent, {decodeOf(other, at_a)}, {0, 0, 1}));
    CHECK(scores(sent, {decodeOf(a, at_a), decodeOf(b, at_b, 2)}, {1, 1, 0}));
}

}  // namespace ultra::rx
