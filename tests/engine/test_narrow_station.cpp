// The 500 Hz call (docs/design/engine.md, The call's band): what the engine hands link for it, and
// whole contacts between two stations behind 500 Hz radio filters.

#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/arq.hpp"
#include "link/link_fixture.hpp"
#include "link/turns.hpp"
#include "sim/if_filter.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kLowestOfdm = kOfdmRungCodes.front();

// A station of a 500 Hz call: it picks its rungs, and its radio passes 1250-1750 Hz.
struct NarrowPair {
    Station a;
    Station b;
    explicit NarrowPair(int short_attempts)
        : a(narrow("VE2ABC", 1, short_attempts)), b(narrow("W1AW", 2, short_attempts)) {
        const auto filter = sim::IfFilter::design({.low_hz = 1250.0, .high_hz = 1750.0});
        CHECK(filter.has_value());
        a.radio.emplace(sim::ReceiverConfig{.if_filter = filter}, sim::Random(1));
        b.radio.emplace(sim::ReceiverConfig{.if_filter = filter}, sim::Random(2));
    }
    static StationSettings narrow(const char* callsign, std::uint64_t seed, int short_attempts) {
        StationSettings settings = settingsFor(callsign, seed);
        settings.band = Band::Narrow;
        settings.data_rung = kNoRung;
        settings.short_attempts = short_attempts;
        return settings;
    }
};

// One 400-byte file across the call; the fastest and the slowest rung its data went on.
struct Rungs {
    RungCode slowest = kNoRung;
    RungCode fastest = kNoRung;
};
Rungs contact(int short_attempts, double level) {
    NarrowPair pair(short_attempts);
    const std::vector<std::uint8_t> file = fileOf(400, 7);
    CHECK(pair.a.core.sendFile(file) && pair.a.core.call(callsignOf("W1AW")));
    CHECK(run(pair.a, pair.b, 900.0, level) > 0.0);
    CHECK(pair.a.count(StationEventKind::FileSent) == 1);
    CHECK(pair.b.count(StationEventKind::FileReceived) == 1);
    CHECK(pair.a.saw(StationEventKind::Disconnected) && pair.b.saw(StationEventKind::Disconnected));
    std::vector<std::uint8_t> received;
    CHECK(pair.b.core.takeFile(received) && received == file);
    Rungs used;
    for (const RungCode rung : pair.a.rungs_sent) {
        if (rung == kNoRung) continue;
        CHECK(carries(Band::Narrow, rung));
        if (used.slowest == kNoRung || rung.value < used.slowest.value) used.slowest = rung;
        if (rung.value > used.fastest.value) used.fastest = rung;
    }
    return used;
}

}  // namespace

// The engine's own rungs, unchanged, in link's turn controller: from rung 4 a sender unheard twice
// goes to the band's fastest robust rung, and its ACK's length is the band's.
ULTRA_TEST(theSenderRungsCarryTheirBand) {
    struct Row {
        Band band;
        RungCode down;
        SampleTime ack;
    };
    for (const Row& row :
         {Row{Band::Narrow, RungCode{2}, 149504}, Row{Band::Wide, RungCode{3}, 75776}}) {
        link::SenderRungs rungs = senderRungs(row.band, kLowestOfdm);
        for (const Rung& rung : kRungs)
            if (carries(row.band, rung)) CHECK(rungs.tail.ack(rung.code) == row.ack);
        link::ArqSender arq(dataWindow(row.band, kLowestOfdm));
        link_fixture::queueFile(arq, kLowestOfdm);
        link::SenderTurns turns(
            arq, link_fixture::kA, std::move(rungs),
            [band = row.band](RungCode rung) { return dataWindow(band, rung); }, 0);
        for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n)
            CHECK(link_fixture::unheardTurn(turns).has_value());
        CHECK(turns.rung() == row.down);
    }
}

ULTRA_TEST(aFileCrossesA500HzCallAfterTheFullExchange) {
    CHECK(isOfdm(contact(0, kQuiet).slowest));
}
ULTRA_TEST(aFileCrossesA500HzCallAfterAShortCall) {
    CHECK(isOfdm(contact(1, kQuiet).slowest));
}

// Under heavy noise the call walks down to the slowest rung and still delivers.
ULTRA_TEST(aFileCrossesA500HzCallUnderHeavyNoise) {
    constexpr double kHeavy = 1.2;
    const Rungs used = contact(1, kHeavy);
    CHECK(used.slowest == RungCode{1} && isRobust(used.fastest));
}

}  // namespace ultra::engine
