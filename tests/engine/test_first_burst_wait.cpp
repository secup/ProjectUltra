// A first burst unanswered twice (session.md, A first burst): the caller's Connect follows without
// waiting for a late answer where it is sure to be read before that answer. A callee that made the
// call at the first burst and lost only the second's header is still reading its places then: the
// Connect ends that burst's turn. After a longer burst the caller waits for the late answer.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/first_burst.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "phy/ofdm.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "session/call_types.hpp"
#include "tx/ack_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Job = session::ControlJob;

StationSettings autoSettings(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    return settings;
}

std::ptrdiff_t dataSent(const Station& station) {
    return std::ranges::count_if(station.data_frames_sent, [](auto n) { return n > 0; });
}

std::ptrdiff_t connectsSent(const Station& station) {
    return std::ranges::count(station.controls_sent, Job::Connect, &StationEvent::control);
}

// Until A keys again: runUntil waits for both to settle, which a key-down is not.
SampleTime untilKeyed(Station& a, Station& b, Air& air) {
    const std::size_t from = a.air.size();
    const SampleTime limit = air.at + samplesFromMs(60'000);
    while (air.at < limit) {
        step(a, b, air, air.level);
        for (std::size_t i = from; i < a.air.size(); ++i)
            if (a.air[i] != 0.0F) return static_cast<SampleTime>(i);
    }
    return -1;
}

// Neither station keyed over the other.
void checkNoOverlap(const Station& a, const Station& b) {
    std::size_t both = 0;
    for (std::size_t i = 0; i < std::min(a.air.size(), b.air.size()); ++i)
        both += a.air[i] != 0.0F && b.air[i] != 0.0F;
    CHECK(both == 0);
}

// B loses the header of A's second burst alone: its chirp and members still arrive.
void loseSecondHeader(Station& a, Station& b, Air& air) {
    const SampleTime start = untilKeyed(a, b, air);
    CHECK(start >= 0);
    const auto head = tx::ofdmDescriptorShape(phy::kWideOfdm).shape;
    const auto places = tx::ofdmBurstLayout(head, 2, true).places;
    const auto header = start + static_cast<SampleTime>(places.anchor_samples);
    const auto members = start + static_cast<SampleTime>(places.memberStart(0));
    while (air.at < members) {
        b.deaf_to_peer = air.at >= header;
        step(a, b, air, air.level);
    }
    b.deaf_to_peer = false;
}

// The call after A missed B's answer to its first burst and B the header of the second. With
// `connect_lost`, B does not hear the first Connect either.
void connectAfterLostHeader(bool connect_lost) {
    Station a{autoSettings("VE2ABC", 1)};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(60, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60, [&] { return dataSent(a) == 1; }) >= 0);
    a.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 10, [&] { return b.saw(StationEventKind::FileReceived); }) >= 0);
    loseSecondHeader(a, b, air);
    CHECK(runUntil(a, b, air, 30, [&] { return dataSent(a) == 2; }) >= 0);
    a.deaf_to_peer = false;
    if (connect_lost) {
        CHECK(untilKeyed(a, b, air) >= 0);
        b.deaf_to_peer = true;
        CHECK(runUntil(a, b, air, 30, [&] { return connectsSent(a) == 1; }) >= 0);
        b.deaf_to_peer = false;
    }
    CHECK(runUntil(a, b, air, 200, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    CHECK(std::ranges::count(b.frames_heard, rx::RxEventKind::DescriptorLost,
                             &StationEvent::frame_kind) == 1);
    CHECK(connectsSent(a) == (connect_lost ? 2 : 1));
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file && !b.core.takeFile(got));
    checkNoOverlap(a, b);
}

}  // namespace

ULTRA_TEST(aConnectEndsTheTurnOfABurstWhoseHeaderWasLost) {
    connectAfterLostHeader(false);
}

ULTRA_TEST(aLateAnswerIsNotKeyedOverWhenTheConnectIsLost) {
    connectAfterLostHeader(true);
}

// Five slots: a Connect keyed at the end of the early wait would still be on the air when B's late
// answer is due. A waits, hears it, and needs no Connect.
ULTRA_TEST(aLongFirstBurstWaitsForTheLateAnswer) {
    Station a{autoSettings("VE2ABC", 1)};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(4000, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60, [&] { return dataSent(a) == 1; }) >= 0);
    const auto sent = std::ranges::find_if(a.data_frames_sent, [](auto n) { return n > 0; });
    CHECK(sent != a.data_frames_sent.end() && *sent == 5);
    a.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 10, [&] { return b.saw(StationEventKind::FileReceived); }) >= 0);
    loseSecondHeader(a, b, air);
    CHECK(runUntil(a, b, air, 30, [&] { return dataSent(a) == 2; }) >= 0);
    a.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 200, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    CHECK(std::ranges::count(b.frames_heard, rx::RxEventKind::DescriptorLost,
                             &StationEvent::frame_kind) == 1);
    CHECK(connectsSent(a) == 0);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file && !b.core.takeFile(got));
    checkNoOverlap(a, b);
}

// Every length at every rung: where the caller does not wait, the Connect ends before the late
// answer is due with both stations' lateness to spare; at two members between fast stations it
// does not wait, and at five, or toward a station slow to hear again, it does.
ULTRA_TEST(theCallerSkipsTheLateAnswerOnlyWhereTheConnectIsReadFirst) {
    const SampleTime connect = session::CallControl::longFrameSamples(Band::Wide);
    for (const RungCode rung : kOfdmRungCodes) {
        const SampleTime ack = tx::ackShapeFor(rung).rendered_samples;
        const auto skips = [&](std::size_t members, SampleTime deaf) {
            const SampleTime late =
                fullBurstSamples(Band::Wide, rung) - dataBurstSamples(Band::Wide, rung, members);
            const bool skip = connectBeatsLateAnswer(
                Band::Wide, rung, {.my_deaf_after = deaf, .peer_deaf_after = deaf}, late);
            const SampleTime connect_end = 2 * deaf + 3 * wire::kReplyGuard +
                                           3 * wire::kMaxAnswerLateness +
                                           2 * wire::kMaxPropagation + ack + connect;
            CHECK(skip == (connect_end <= late + deaf + wire::kReplyGuard));
            return skip;
        };
        CHECK(skips(kWideOfdmLastFrameFloor, 8160));
        CHECK(!skips(5, 8160));
        CHECK(!skips(kWideOfdmLastFrameFloor, session::kMaxDeafAfter));
        for (std::size_t members = 3; members < dataWindow(Band::Wide, rung); ++members)
            for (const SampleTime deaf : {SampleTime{0}, SampleTime{8160}, session::kMaxDeafAfter})
                CHECK(!skips(members, deaf) || skips(members - 1, deaf));
    }
}

// The margins the two-frame calls above rest on, at every rung a first burst can take. Both the
// late answer and the Connect follow the second burst's end by the same reply turn. The answer
// waits for the places the burst did not use, two members gone. The Connect's retry waits for the
// Connect, a long frame for the answer to it, and the longest deaf-after a station may announce.
ULTRA_TEST(theConnectFitsBeforeTheLateAnswerAndItsRetryAfter) {
    const SampleTime connect = session::CallControl::longFrameSamples(Band::Wide);
    const SampleTime retry = 2 * connect + session::kMaxDeafAfter;
    for (const RungCode rung : kOfdmRungCodes) {
        const SampleTime late = fullBurstSamples(Band::Wide, rung) -
                                dataBurstSamples(Band::Wide, rung, kWideOfdmLastFrameFloor);
        CHECK(connect < late);
        CHECK(late + wire::kMaxAnswerLateness + tx::ackShapeFor(rung).rendered_samples < retry);
    }
}

}  // namespace ultra::engine
