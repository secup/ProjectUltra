// A call whose second burst goes without its anchor (link.md, The anchor; rx.md, OFDM bursts
// without the anchor): the first burst's chirp and decoded members teach B the path's CFO, B's
// ACK says the next may come without the anchor, and A, its floor at -infinity, sends it so. B
// finds it by its structure in that ACK's reply window and the file arrives whole.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kRung{5};
constexpr double kLevel = 0.014;

StationSettings chirpless(const char* callsign, std::uint64_t seed) {
    StationSettings settings = ofdmSettingsFor(callsign, seed, kRung);
    settings.trace_capacity = 4096;
    settings.chirpless_floor_db = -std::numeric_limits<double>::infinity();
    return settings;
}

std::vector<CallTrace> drain(Station& station) {
    std::vector<CallTrace> all;
    std::vector<CallTrace> buffer(256);
    while (const std::size_t n = station.core.takeTraces(buffer))
        all.insert(all.end(), buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(n));
    return all;
}

std::vector<CallTrace> ofKind(const std::vector<CallTrace>& records, TraceKind kind) {
    std::vector<CallTrace> out;
    std::copy_if(records.begin(), records.end(), std::back_inserter(out),
                 [kind](const CallTrace& r) { return r.kind == kind; });
    return out;
}

}  // namespace

ULTRA_TEST(theSecondBurstGoesWithoutItsAnchorAndArrives) {
    Station a(chirpless("VE2ABC", 1));
    Station b(chirpless("W1AW", 2));
    // 20 frames' worth: two bursts at rung 5.
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
    const std::vector<std::uint8_t> file = fileOf(payload * 20 - link::kFileHeaderBytes, 5);
    CHECK(a.core.sendFile(file) && a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 300.0, kLevel) > 0.0);
    CHECK(a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::FileReceived));
    const std::vector<CallTrace> at_a = drain(a);
    const std::vector<CallTrace> at_b = drain(b);
    const std::vector<CallTrace> keyed = ofKind(at_a, TraceKind::DataKeyDown);
    const std::vector<CallTrace> acks = ofKind(at_b, TraceKind::AckSent);
    const std::vector<CallTrace> settled = ofKind(at_b, TraceKind::Settled);
    CHECK(keyed.size() == 2 && acks.size() == 2 && settled.size() == 2);
    if (keyed.size() != 2 || acks.size() != 2 || settled.size() != 2) return;
    // The first burst is anchored (no answer before it); its ACK says the next may not be.
    CHECK(keyed[0].anchor == TraceAnchor::Kept && acks[0].word.anchor_optional);
    CHECK(keyed[1].anchor == TraceAnchor::Omitted);
    // B read the second burst whole, placed where A sent its descriptor, at the rung it named.
    const std::size_t window = dataWindow(Band::Wide, kRung);
    for (const CallTrace& burst : settled)
        CHECK(burst.rung == kRung && burst.count == window && burst.failed == 0);
    CHECK(std::llabs(settled[1].chirp_at - keyed[1].chirp_at) <= 48);
    // Its ACK lies after it, as the anchored burst's does.
    CHECK(acks[1].at > settled[1].at && settled[1].at > keyed[1].at);
}

}  // namespace ultra::engine
