#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

constexpr fec::CodeSpec kShort{.info_bits = 160, .air_bits = 648};
constexpr fec::CodeSpec kLong{.info_bits = 320, .air_bits = 1296};
constexpr std::array<RobustShape, 1> kDbpskOnly{
    {{.modulation = Modulation::Dbpsk, .code = kShort}}};
constexpr std::array<RobustShape, 4> kEveryShape{
    {{.modulation = Modulation::Dbpsk, .code = kShort},
     {.modulation = Modulation::Fsk16, .code = kShort},
     {.modulation = Modulation::Dbpsk, .code = kLong},
     {.modulation = Modulation::Fsk16, .code = kLong}}};

struct Outcome {
    SampleTime start;
    RxEventKind kind;
    std::size_t copies;
    bool operator==(const Outcome&) const = default;
};

// Each frame's event, in the order the frames started.
std::vector<Outcome> outcomes(const test::Heard& heard, std::span<const RobustShape> shapes,
                              const Acceptance& accepts) {
    RobustReceiver receiver(sync::kWideChirp, shapes, accepts);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    std::vector<Outcome> seen;
    seen.reserve(events.size());
    for (const RxEvent& event : events)
        seen.push_back({.start = event.evidence.start, .kind = event.kind, .copies = event.copies});
    std::ranges::sort(seen, {}, &Outcome::start);
    return seen;
}

}  // namespace

// Copies of a short DBPSK frame 1 s apart, too weak to decode alone, join as they do when the
// receiver expects only their shape: a refused reading is offered to the next copy at once, not
// once the longest shape has refused it too (16-FSK 1296 ends after the next copy's DBPSK 648).
// Two copies at -8 dB, and three at -9 dB where the second joins nothing and the third both.
ULTRA_TEST(closeCopiesJoinWhateverShapesAreExpected) {
    for (const auto& [copies, snr_db] : {std::pair{2, -8.0}, std::pair{3, -9.0}}) {
        test::Transmission sent;
        for (int copy = 0; copy < copies; ++copy)
            test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 500);
        const test::Heard heard =
            test::overTheAir(sent.audio, test::Air{.snr_db = snr_db, .seed = 1});
        const Acceptance accepts = test::sentBlocks(sent.infos);
        const std::vector<Outcome> alone = outcomes(heard, kDbpskOnly, accepts);
        CHECK(alone.size() == static_cast<std::size_t>(copies));
        CHECK(alone.back().kind == RxEventKind::FrameDecoded &&
              alone.back().copies == static_cast<std::size_t>(copies));
        CHECK(outcomes(heard, kEveryShape, accepts) == alone);
    }
}

// A frame that decodes withdraws the readings it held while shorter shapes refused it, and so does
// a chirp inside a decoded frame (a strong 16-FSK payload passes the detector now and then; the
// first frame here holds one): after frames that all decode, nothing stays held.
ULTRA_TEST(framesThatDecodeLeaveNothingHeld) {
    test::Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 50);
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 51);
    test::appendFrame(sent, Modulation::Fsk16, kLong, 1.0, 52);
    test::appendFrame(sent, Modulation::Dbpsk, kLong, 1.0, 53);
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const test::Heard heard = test::overTheAir(sent.audio, test::Air{});
    RobustReceiver receiver(sync::kWideChirp, kEveryShape, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == sent.infos.size());
    for (const RxEvent& event : events)
        CHECK(event.kind == RxEventKind::FrameDecoded);
    CHECK(receiver.heldReceptions() == 0);
}

}  // namespace ultra::rx
