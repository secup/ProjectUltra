#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr fec::CodeSpec kControl{.info_bits = 160, .air_bits = 648};
constexpr RobustShape kLone{.modulation = Modulation::Dbpsk, .code = kControl};
constexpr RobustShape kMember{.modulation = Modulation::Dqpsk,
                              .code = {.info_bits = 480, .air_bits = 1296}};
// 324 symbols, longer than a member's 82: a member refused as the burst's shape waits for it, and
// the members after it are read ahead (RobustReceiver::readAhead).
constexpr RobustShape kLong{.modulation = Modulation::Fsk16,
                            .code = {.info_bits = 320, .air_bits = 1296}};
constexpr std::array<RobustShape, 3> kShapes{{kLone, kMember, kLong}};
constexpr std::size_t kWindow = 4;  // one place more than a burst sends: its last place is empty

std::vector<std::vector<std::uint8_t>> blocks(std::size_t count, std::uint64_t seed) {
    std::vector<std::vector<std::uint8_t>> out;
    out.reserve(count);
    for (std::size_t k = 0; k < count; ++k)
        out.push_back(test::randomInfo(kMember.code.info_bits / 8, seed + k));
    return out;
}

// A lone control frame, a burst of three members, and a burst of three whose first member is
// silenced, a second apart, then 6 s of silence.
Transmission threeChirps() {
    Transmission sent;
    test::appendBlock(sent, kLone.modulation, kLone.code, 1.0,
                      test::randomInfo(kLone.code.info_bits / 8, 50));
    test::appendBurst(sent, kMember.modulation, kMember.code, 1.0, blocks(3, 60));
    test::appendBurst(sent, kMember.modulation, kMember.code, 1.0, blocks(3, 70));
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    const auto member = static_cast<std::size_t>(frameSamples(kMember));
    std::fill_n(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.frame_starts[4] + chirp),
                member, 0.0F);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

std::vector<RxEvent> receive(const Heard& heard, const Transmission& sent, bool bursts,
                             std::size_t chunk) {
    RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
    Expectation expected{.accepts = test::sentBlocks(sent.infos), .known = {}};
    if (bursts) expected.burst = BurstExpectation{.member = kMember, .members = kWindow};
    receiver.setExpectation(std::move(expected), 0);
    std::vector<RxEvent> events;
    const std::span<const float> audio(heard.audio);
    for (std::size_t at = 0; at < audio.size(); at += chunk)
        receiver.push(audio.subspan(at, std::min(chunk, audio.size() - at)), events);
    receiver.finish(events);
    return events;
}

// Each chirp's final event, and no other, is marked last.
bool closesEachChirp(const std::vector<RxEvent>& events) {
    for (std::size_t i = 0; i < events.size(); ++i) {
        const bool final = std::none_of(
            events.begin() + static_cast<std::ptrdiff_t>(i) + 1, events.end(),
            [&](const RxEvent& e) { return e.evidence.start == events[i].evidence.start; });
        if (events[i].last != final) return false;
    }
    return true;
}

// Where the event's frame ends in the receiver's stream: its chirp, the members before its place,
// then itself as the shape it was reported as.
double endOf(const RxEvent& event, const Transmission& sent, const Heard& heard) {
    std::size_t frame = 0;  // the sent frame whose chirp the event's is
    for (std::size_t i = 0; i < sent.frame_starts.size(); ++i) {
        const double start = static_cast<double>(sent.frame_starts[i] + heard.delay);
        if (std::abs(static_cast<double>(event.evidence.start) - start) < 100.0) frame = i;
    }
    const RobustShape reported{.modulation = event.modulation, .code = event.code};
    return static_cast<double>(sent.frame_starts[frame] + heard.delay) +
           static_cast<double>(2 * sync::sweepSpacingSamples(sync::kWideChirp)) +
           static_cast<double>(event.member) * static_cast<double>(frameSamples(kMember)) +
           static_cast<double>(frameSamples(reported));
}

}  // namespace

// Every event says where its frame ended on the air, decoded or not: a lone frame's, each member
// at its place, a burst's empty last place, and a lost first member as the shape it is reported
// as, within 2 samples.
ULTRA_TEST(eachEventEndsWhereItsFrameDoes) {
    const Transmission sent = threeChirps();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 21});
    const std::vector<RxEvent> events = receive(heard, sent, true, heard.audio.size());
    CHECK(events.size() == 1 + 2 * kWindow);
    for (const RxEvent& event : events)
        CHECK_NEAR(static_cast<double>(event.evidence.end), endOf(event, sent, heard), 2.0);
}

// A burst of one whose member is lost (Codex: the best reading's shape is not the burst's, so its
// end is not the burst's end): its one event fails, closes the chirp, and carries the chirp's
// start to the sample, which link's end of the burst is counted from.
ULTRA_TEST(aLostBurstOfOneGivesItsChirpsStart) {
    Transmission sent;
    test::appendBurst(sent, kMember.modulation, kMember.code, 1.0, blocks(1, 80));
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    std::fill_n(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.frame_starts[0] + chirp),
                static_cast<std::size_t>(frameSamples(kMember)), 0.0F);
    sent.audio.resize(sent.audio.size() + 6 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 23});
    RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = BurstExpectation{.member = kMember, .members = 1}},
                            0);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == 1);
    if (events.size() != 1) return;
    CHECK(events[0].kind == RxEventKind::FrameFailed && events[0].last && events[0].member == 0);
    CHECK_NEAR(static_cast<double>(events[0].evidence.start),
               static_cast<double>(sent.frame_starts[0] + heard.delay), 1.5);
}

// A chirp's final event is marked last and no other: a lone frame's one, a burst's empty last
// place, and the same when the burst's first member is lost and the members are read ahead;
// without a burst expectation each frame stands alone. The same for any pushes.
ULTRA_TEST(theLastEventClosesEachChirp) {
    const Transmission sent = threeChirps();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 22});
    for (const bool bursts : {true, false}) {
        for (const std::size_t chunk : {std::size_t{777}, heard.audio.size()}) {
            const std::vector<RxEvent> events = receive(heard, sent, bursts, chunk);
            CHECK(closesEachChirp(events));
            const auto lasts = std::count_if(events.begin(), events.end(),
                                             [](const RxEvent& e) { return e.last; });
            CHECK(lasts == 3);
            if (!bursts) continue;
            CHECK(events.size() == 1 + 2 * kWindow);
            for (const RxEvent& event : events)
                if (event.last && event.member != 0) CHECK(event.member == kWindow - 1);
        }
    }
}

}  // namespace ultra::rx
