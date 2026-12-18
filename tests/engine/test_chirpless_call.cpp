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

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "session/call_control.hpp"
#include "tx/tx_job.hpp"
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

// A VOX radio with a 500 ms attack, the slowest the envelope plans for: every key-down carries
// the lead-in the radio swallows before its frames. `render`: the station's declared render bound.
StationSettings voxChirpless(const char* callsign, std::uint64_t seed, SampleTime render) {
    StationSettings settings = chirpless(callsign, seed);
    settings.keying = audio::KeyingTiming{};
    settings.keying.method = audio::KeyingMethod::Vox;
    settings.keying.input_latency = static_cast<SampleTime>(kPeriod);
    settings.keying.vox_attack = 24000;
    settings.keying.vox_hang = 4800;
    settings.keying.rx_recovery = 960;
    settings.render_bound = render;
    CHECK(validStationSettings(settings, static_cast<SampleTime>(kPeriod)));
    return settings;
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

// Behind a VOX lead-in the frames start after the fill the radio swallows: the anchor rule charges
// it (the key-up fits the render allowance), so a burst after a flagged ACK either goes without its
// anchor inside the receiver's search or keeps it (Late); none is sent unanchored and missed.
// Quick: the fill fits and the anchor goes. Slowest render the envelope allows: whichever it is,
// every burst arrives.
ULTRA_TEST(behindAVoxLeadInABurstGoesWithoutItsAnchorOnlyWhereItIsSearched) {
    const auto period = static_cast<SampleTime>(kPeriod);
    for (const bool slowest : {false, true}) {
        StationSettings at_a = voxChirpless("VE2ABC", 1, 0);
        if (slowest)
            at_a.render_bound =
                session::kMaxAnswerLateness -
                (answerLateness(at_a, period) - tx::voxLeadInSamples(at_a.keying.vox_attack));
        CHECK(validStationSettings(at_a, period));
        Station a(at_a);
        Station b(voxChirpless("W1AW", 2, 0));
        const std::size_t payload =
            wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
        const std::vector<std::uint8_t> file = fileOf(payload * 20 - link::kFileHeaderBytes, 5);
        CHECK(a.core.sendFile(file) && a.core.call(callsignOf("W1AW")));
        CHECK(run(a, b, 300.0, kLevel) > 0.0);
        CHECK(a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::FileReceived));
        const std::vector<CallTrace> keyed = ofKind(drain(a), TraceKind::DataKeyDown);
        const std::vector<CallTrace> settled = ofKind(drain(b), TraceKind::Settled);
        CHECK(keyed.size() == 2 && settled.size() == 2);
        if (keyed.size() != 2 || settled.size() != 2) continue;
        CHECK(keyed[0].anchor == TraceAnchor::Kept);
        CHECK(keyed[1].anchor == TraceAnchor::Omitted || keyed[1].anchor == TraceAnchor::Late);
        if (!slowest) CHECK(keyed[1].anchor == TraceAnchor::Omitted);
        const std::size_t window = dataWindow(Band::Wide, kRung);
        for (const CallTrace& burst : settled)
            CHECK(burst.count == window && burst.failed == 0);
        CHECK(std::llabs(settled[1].chirp_at - keyed[1].chirp_at) <= 48);
    }
}

}  // namespace ultra::engine
