// The 500 Hz call (docs/design/engine.md, The call's band): what the engine hands link for it, and
// whole contacts between two stations behind 500 Hz radio filters.

#include <algorithm>
#include <cstdint>
#include <functional>
#include <iterator>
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
#include "session/call_types.hpp"
#include "sim/if_filter.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using session::ControlJob;

namespace {

constexpr RungCode kLowestOfdm = kOfdmRungCodes.front();

// How many short calls each station tries, and takes when it is above zero.
struct ShortAttempts {
    int caller;
    int answerer;
};

// A station of a 500 Hz call: it picks its rungs, and its radio passes 1250-1750 Hz.
struct NarrowPair {
    Station a;
    Station b;
    explicit NarrowPair(ShortAttempts tries)
        : a(narrow("VE2ABC", 1, tries.caller)), b(narrow("W1AW", 2, tries.answerer)) {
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

// What a contact went through: the control frames each station sent, whether it connected as a
// short call, and the rungs its data went on, in order.
struct Contact {
    std::vector<ControlJob> caller;
    std::vector<ControlJob> answerer;
    bool short_call = false;
    std::vector<RungCode> rungs;
};

std::vector<ControlJob> controlsOf(const Station& station) {
    std::vector<ControlJob> jobs;
    jobs.reserve(station.controls_sent.size());
    for (const StationEvent& event : station.controls_sent)
        jobs.push_back(event.control);
    return jobs;
}

// Whether the station set its call up with exactly `setup`: those frames first, in order, and none
// of a call's setup after them.
bool setUpBy(const std::vector<ControlJob>& sent, const std::vector<ControlJob>& setup) {
    const auto closes = [](ControlJob job) {
        return job == ControlJob::Disconnect || job == ControlJob::Ident;
    };
    const auto end = std::ranges::find_if(sent, closes);
    return std::ranges::equal(sent.begin(), end, setup.begin(), setup.end()) &&
           std::all_of(end, sent.end(), closes);
}

bool allOfdm(const std::vector<RungCode>& rungs) {
    return std::ranges::all_of(rungs, [](RungCode rung) { return isOfdm(rung); });
}

// One 400-byte file across the call, delivered whole, both stations connected once.
Contact contact(ShortAttempts tries, double level) {
    NarrowPair pair(tries);
    const std::vector<std::uint8_t> file = fileOf(400, 7);
    CHECK(pair.a.core.sendFile(file) && pair.a.core.call(callsignOf("W1AW")));
    CHECK(run(pair.a, pair.b, 900.0, level) > 0.0);
    CHECK(pair.a.count(StationEventKind::FileSent) == 1);
    CHECK(pair.b.count(StationEventKind::FileReceived) == 1);
    CHECK(pair.a.saw(StationEventKind::Disconnected) && pair.b.saw(StationEventKind::Disconnected));
    std::vector<std::uint8_t> received;
    CHECK(pair.b.core.takeFile(received) && received == file);
    Contact made;
    made.caller = controlsOf(pair.a);
    made.answerer = controlsOf(pair.b);
    CHECK(pair.a.connected.size() == 1 && pair.b.connected.size() == 1);
    if (pair.a.connected.size() == 1 && pair.b.connected.size() == 1) {
        const StationEvent& caller = pair.a.connected.front();
        const StationEvent& answerer = pair.b.connected.front();
        CHECK(caller.seq == answerer.seq && caller.seq != 0);
        CHECK(caller.short_call == answerer.short_call);
        CHECK(caller.short_code == answerer.short_code);
        CHECK(caller.short_code.has_value() == caller.short_call);
        made.short_call = caller.short_call;
    }
    std::ranges::copy_if(pair.a.rungs_sent, std::back_inserter(made.rungs),
                         [](RungCode rung) { return rung != kNoRung; });
    CHECK(!made.rungs.empty());
    CHECK(
        std::ranges::all_of(made.rungs, [](RungCode rung) { return carries(Band::Narrow, rung); }));
    return made;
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
    const Contact made = contact({.caller = 0, .answerer = 0}, kQuiet);
    CHECK(!made.short_call && setUpBy(made.caller, {ControlJob::Connect}));
    CHECK(setUpBy(made.answerer, {ControlJob::ConnectAck}));
    CHECK(allOfdm(made.rungs));
}

ULTRA_TEST(aFileCrossesA500HzCallAfterAShortCall) {
    const Contact made = contact({.caller = 1, .answerer = 1}, kQuiet);
    CHECK(made.short_call);
    CHECK(setUpBy(made.caller, {ControlJob::CallSignature, ControlJob::ShortConnect}));
    CHECK(setUpBy(made.answerer, {ControlJob::AnswerSignature, ControlJob::ShortConnectAck}));
    CHECK(allOfdm(made.rungs));
}

// An answerer that takes no short calls leaves the signature unanswered: the full exchange follows.
ULTRA_TEST(aRefusedShortCallAt500HzGoesOnInFull) {
    const Contact made = contact({.caller = 1, .answerer = 0}, kQuiet);
    CHECK(!made.short_call);
    CHECK(setUpBy(made.caller, {ControlJob::CallSignature, ControlJob::Connect}));
    CHECK(setUpBy(made.answerer, {ControlJob::ConnectAck}));
}

// Under heavy noise the data starts on rung 2, steps down to rung 1 and still arrives.
ULTRA_TEST(aFileCrossesA500HzCallUnderHeavyNoise) {
    constexpr double kHeavy = 1.2;
    const Contact made = contact({.caller = 1, .answerer = 1}, kHeavy);
    CHECK(!made.rungs.empty() && made.rungs.front() == RungCode{2});
    CHECK(!made.rungs.empty() && made.rungs.back() == RungCode{1});
    CHECK(std::ranges::is_sorted(made.rungs, std::ranges::greater{}, &RungCode::value));
}

}  // namespace ultra::engine
