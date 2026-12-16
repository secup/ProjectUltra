#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

// A robust frame whose chirp lost part of a sweep - a fade, a hard cut, a VOX radio's attack - is
// read under its own chirp or not at all: no event carries the other order, which link takes for
// the other mark (link::RungCommander::burst), and no read is spent on a chirp that was not sent
// (docs/design/sync.md, Cross-response).

namespace ultra::rx {

namespace {

constexpr fec::CodeSpec kShort{.info_bits = 160, .air_bits = 648};
constexpr std::array<RobustShape, 1> kShapes{{{.modulation = Modulation::Dbpsk, .code = kShort}}};

// What of the frame's chirp never reaches the air: sweep `sweep` but its first (head) or last
// share of `percent`.
std::pair<std::size_t, std::size_t> cut(const test::Transmission& sent, int sweep, bool head,
                                        int percent) {
    const auto length = static_cast<std::size_t>(sync::sweepSamples(sync::kWideChirp));
    const std::size_t kept = length * static_cast<std::size_t>(percent) / 100;
    std::size_t from = sent.frame_starts[0] +
                       static_cast<std::size_t>(sweep) *
                           static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp));
    std::size_t to = from + length;
    if (head)
        from += kept;
    else
        to -= kept;
    return {from, to};
}

// The frame sent with its chirp cut so, at 30 dB and no dial offset: every event under its own
// chirp's order.
void checkCut(int sweep, bool head, int percent, std::uint64_t seed) {
    test::Transmission sent;
    test::appendFrame(sent, kShapes[0].modulation, kShapes[0].code, 1.0, seed);
    const test::Heard heard =
        test::overTheAir(sent.audio, {.snr_db = 30.0,
                                      .dial_offset_hz = 0.0,
                                      .seed = seed,
                                      .unkeyed = cut(sent, sweep, head, percent)});
    RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(!events.empty());
    for (const RxEvent& event : events)
        CHECK(event.evidence.chirp_order == sync::ChirpOrder::UpDown);
}

}  // namespace

// A band end facing the cut's silence fills the opposite template's window: before the detector
// knew a cross-response, the first sweep keeping 5-25 % gave each of three frames here a DownUp
// event besides its own, read five times over (a CFO of 37 Hz moves the crossing off the band end:
// none).
ULTRA_TEST(aCutChirpNeverGivesItsFrameTheOtherMark) {
    std::uint64_t seed = 67601;
    for (const int sweep : {0, 1})
        for (const bool head : {true, false})
            for (const int percent : {5, 10, 25, 50})
                checkCut(sweep, head, percent, seed++);
}

}  // namespace ultra::rx
