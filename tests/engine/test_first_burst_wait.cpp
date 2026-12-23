// A first burst sent twice (session.md, A first burst): a callee that made the call at the first
// send and lost only the second's header answers from where the stream's longest burst would have
// ended, and the caller waits for that answer before it falls back to a Connect.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "phy/ofdm.hpp"
#include "rx/rx_event.hpp"
#include "session/call_types.hpp"
#include "tx/ofdm_burst.hpp"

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

// A misses B's answer to its first burst, `bytes` in `slots` slots, and B the header of the
// second. B still answers that one, and A needs no Connect.
void lostHeaderIsAnswered(std::size_t bytes, std::size_t slots) {
    Station a{autoSettings("VE2ABC", 1)};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(bytes, 7);
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60, [&] { return dataSent(a) == 1; }) >= 0);
    const auto sent = std::ranges::find_if(a.data_frames_sent, [](auto n) { return n > 0; });
    CHECK(sent != a.data_frames_sent.end() && *sent == slots);
    a.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 10, [&] { return b.saw(StationEventKind::FileReceived); }) >= 0);
    loseSecondHeader(a, b, air);
    CHECK(runUntil(a, b, air, 30, [&] { return dataSent(a) == 2; }) >= 0);
    a.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 200, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    CHECK(std::ranges::count(b.frames_heard, rx::RxEventKind::DescriptorLost,
                             &StationEvent::frame_kind) == 1);
    CHECK(connectsSent(a) == 0);
    CHECK(std::ranges::count(a.controls_sent, Job::ShortConnect, &StationEvent::control) == 0);
    CHECK(std::ranges::count(a.data_frames_sent, std::max(slots, kWideOfdmLastFrameFloor)) ==
          (slots < kWideOfdmLastFrameFloor ? 1 : 2));
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file && !b.core.takeFile(got));
    checkNoOverlap(a, b);
}

}  // namespace

// One copy behind the Short chirp, then two behind the Full one, the most this stream takes: B
// answers from the burst's own end.
ULTRA_TEST(aShortFirstBurstWhoseHeaderWasLostIsAnsweredAtOnce) {
    lostHeaderIsAnswered(60, 1);
}

// Five slots of a stream that could take thirteen: B answers late, and A waits for it.
ULTRA_TEST(aLongFirstBurstWaitsForTheLateAnswer) {
    lostHeaderIsAnswered(4000, kWideOfdmTailFloor);
}

}  // namespace ultra::engine
