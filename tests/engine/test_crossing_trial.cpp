// A crossing up to rung 4 is tried for two bursts (docs/design/link.md, The crossing). A first
// burst that brings nothing does not end it: its copies wait for the second's. Both stations decide
// from the audio. Only the simulated propagation and noise change.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/robust_call.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "rx/rx_event.hpp"
#include "sim/noise.hpp"
#include "sync/chirp.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

using namespace robust_call;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kAcross{4};
// The first period of PTT audio fits inside the meter, the previous burst is outside it.
constexpr SampleTime kMeter = 2 * static_cast<SampleTime>(kPeriod);

std::size_t windowBytes(RungCode rung) {
    const auto content = wire::contentBytes(dataBlockBytes(Band::Wide, rung));
    return dataWindow(Band::Wide, rung) * wire::dataCapacityBytes(content);
}

// A lost burst: the one-based DATA turn, and the chirp ahead of it. The first of a try follows an
// applied ACK on a quiet path, behind the Short chirp it named; the second follows silence.
struct Loss {
    int turn;
    sync::ChirpLength chirp;
};

// Count even the OFDM filter's leading zeros. Cut the forward path in the gap after both sweeps,
// before the descriptor's precursor, to the burst's end.
void hearOnlySweeps(Station& a, Station& b, Air& air, Loss loss) {
    while ((a.sent < loss.turn || a.core.duty() == 0.0) && air.at < 4 * kLinkLost)
        step(a, b, air, kQuiet);
    CHECK(a.sent == loss.turn);
    const auto played = std::llround(a.core.duty() * static_cast<double>(kMeter));
    CHECK(played > 0 && played < kMeter);
    const std::size_t window = dataWindow(Band::Wide, kAcross);
    const SampleTime end =
        air.at - played + dataBurstSamples(Band::Wide, kAcross, window, true, loss.chirp);
    const SampleTime chirp = end - chirpToEndSamples(Band::Wide, kAcross, window, loss.chirp);
    const auto& sweeps = sync::chirpOf(Band::Wide, loss.chirp);
    const SampleTime cut = chirp + sync::sweepSpacingSamples(sweeps) + sync::sweepSamples(sweeps);
    while (air.at - b.keying.input_latency < cut)
        step(a, b, air, kQuiet);
    b.deaf_to_peer = true;
    while (air.at - b.keying.input_latency < end)
        step(a, b, air, kQuiet);
    b.deaf_to_peer = false;
}

std::vector<RungCode> pathOf(const std::vector<CallTrace>& sent) {
    std::vector<RungCode> path;
    for (const CallTrace& r : sent)
        if (r.kind == TraceKind::DataKeyDown) path.push_back(r.rung);
    return path;
}

// Bytes A's ACK of its `nth` burst at rung 4 newly acknowledged, from 0.
std::size_t creditedAcross(const std::vector<CallTrace>& sent, std::size_t nth) {
    std::vector<std::uint32_t> turns;
    for (const CallTrace& r : sent)
        if (r.kind == TraceKind::DataKeyDown && r.rung == kAcross) turns.push_back(r.turn);
    std::size_t bytes = 0;
    for (const CallTrace& r : sent)
        if (r.kind == TraceKind::Acknowledged && nth < turns.size() && r.turn == turns[nth])
            bytes += r.length;
    return bytes;
}

// What B read of the bursts at rung 4, in order: the members decoded, and whether the descriptor.
struct AcrossRead {
    std::size_t decoded;
    bool descriptor;
};
std::vector<AcrossRead> readsAcross(const std::vector<CallTrace>& received) {
    std::vector<AcrossRead> reads;
    for (const CallTrace& r : received)
        if (r.kind == TraceKind::Settled && r.read_rung == kAcross)
            reads.push_back({.decoded = r.count, .descriptor = r.rung != kNoRung});
    return reads;
}

void finish(Station& a, Station& b, Air& air, double rms) {
    const SampleTime limit = air.at + 2 * kLinkLost;
    while (air.at < limit &&
           !(a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected) &&
             a.core.settled() && b.core.settled()))
        step(a, b, air, rms);
}

}  // namespace

// Rung 4 brings nothing, twice, on both of its first tries: each ends after two bursts, back on the
// rung it left, and the second waits a burst longer for the next.
ULTRA_TEST(aCrossingThatNeverCarriesEndsAfterTwoBurstsAndWaitsLonger) {
    auto caller = robustSettings("VE2ABC", 1);
    caller.duty_window = kMeter;
    Station a(caller);
    Station b(robustSettings("W1AW", 2));
    Air air{0, 11, 22};
    const auto file =
        fileOf(6 * windowBytes(kTop) + windowBytes(kAcross) - link::kFileHeaderBytes, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    using sync::ChirpLength;
    for (const Loss loss : {Loss{2, ChirpLength::Short}, Loss{3, ChirpLength::Full},
                            Loss{6, ChirpLength::Short}, Loss{7, ChirpLength::Full}})
        hearOnlySweeps(a, b, air, loss);
    finish(a, b, air, kQuiet);
    const auto sent = records(a);
    CHECK((pathOf(sent) == std::vector{kTop, kAcross, kAcross, kTop, kTop, kAcross, kAcross, kTop,
                                       kTop, kTop, kAcross}));
    const auto received = records(b);
    const auto reads = readsAcross(received);
    CHECK(reads.size() == 5);
    for (std::size_t i = 0; i + 1 < reads.size(); ++i)
        CHECK(reads[i].decoded == 0 && !reads[i].descriptor);
    checkFile(a, b, file, received);
}

// A steady channel where one copy of a rung 4 member fails and two joined decode. The first burst
// brings nothing; the second brings members, their descriptor lost: they are credited in the new
// epoch, nothing sends the call back, and it stays.
ULTRA_TEST(aCrossingStaysWhereTwoJoinedCopiesCarry) {
    constexpr double kJoinedSnrDb = -0.75;
    const double noise = sim::noiseSigmaForSnr(kJoinedSnrDb, kPathGain * StationSettings{}.peak);
    Station a(robustSettings("VE2ABC", 1));
    Station b(robustSettings("W1AW", 2));
    Air air{0, 11, 22};
    const auto file =
        fileOf(windowBytes(kTop) + 2 * windowBytes(kAcross) - link::kFileHeaderBytes, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    finish(a, b, air, noise);
    const auto sent = records(a);
    const auto path = pathOf(sent);
    const auto across = std::ranges::find(path, kAcross);
    CHECK(path.front() == kTop && path.end() - across > 2);
    CHECK(std::all_of(across, path.end(), [](RungCode rung) { return rung == kAcross; }));
    const auto received = records(b);
    const auto reads = readsAcross(received);
    CHECK(reads.size() > 2);
    if (reads.size() < 2) return;
    CHECK(reads[0].decoded == 0 && !reads[0].descriptor);
    CHECK(reads[1].decoded > 0 && !reads[1].descriptor);
    CHECK(creditedAcross(sent, 1) > 0);
    checkFile(a, b, file, received);
}

}  // namespace ultra::engine
