// A call kept open (docs/design/link.md, Turn hand-over): both stations send in it, over the air.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "station_pair.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;
using Kind = StationEventKind;

struct Pair {
    Station a;
    Station b;
    Air air{0, 71, 72};
    wire::Callsign of_a = callsignOf("VE2ABC");
    wire::Callsign of_b = callsignOf("W1AW");

    explicit Pair(RungCode rung = RungCode{5})
        : a(ofdmSettingsFor("VE2ABC", 7, rung)), b(ofdmSettingsFor("W1AW", 8, rung)) {}

    template <typename Done>
    bool until(double seconds, Done done) {
        const auto periods = static_cast<std::size_t>(seconds * kSampleRateHz / kPeriod);
        for (std::size_t n = 0; n < periods; ++n) {
            step(a, b, air, air.level);
            if (done()) return true;
        }
        return false;
    }
};

std::ptrdiff_t receipts(const Station& s, Kind kind) {
    return std::ranges::count(s.items, kind, &StationEvent::kind);
}

std::vector<std::uint8_t> takeOne(Station& s) {
    std::vector<std::uint8_t> bytes;
    CHECK(s.core.takeFile(bytes));
    return bytes;
}

}  // namespace

// A sends X, B answers with Y, A sends Z, queued only after X left: one call, one number, a receipt
// for each item under its own turn, and never both on the air.
ULTRA_TEST(bothStationsSendInOneCall) {
    Pair p;
    const auto x = fileOf(200, 1);
    const auto y = fileOf(300, 2);
    const auto z = fileOf(200, 3);
    CHECK(p.a.core.queueItem(p.of_b, {}, x) && p.b.core.queueItem(p.of_a, {}, y));
    CHECK(p.a.core.call(p.of_b, 11, true));
    CHECK(p.until(120.0, [&] { return receipts(p.a, Kind::FileSent) == 1; }));
    CHECK(p.a.core.queueItem(p.of_b, {}, z));
    CHECK(p.until(240.0, [&] { return receipts(p.a, Kind::FileSent) == 2; }));
    CHECK(receipts(p.b, Kind::FileSent) == 1 && receipts(p.a, Kind::FileReceived) == 1);
    CHECK(takeOne(p.b) == x && takeOne(p.b) == z && takeOne(p.a) == y);
    CHECK(p.a.taken.size() == 2 && p.b.taken.size() == 1);
    CHECK(p.a.connected.size() == 1 && p.b.connected.size() == 1);
    std::vector<std::uint16_t> turns;
    for (const StationEvent& e : p.a.dials)
        if (e.kind == Kind::FileSent) turns.push_back(e.turn);
    CHECK(turns.size() == 2 && turns.front() == 0 && turns.back() > 1);
    CHECK(p.b.dials.empty());
    CHECK(p.a.core.hangUp());
    CHECK(runUntil(p.a, p.b, p.air, 200.0, [&] {
              return p.a.saw(Kind::Disconnected) && p.b.saw(Kind::Disconnected);
          }) > 0.0);
    CHECK(p.a.failed_why.empty() && p.b.failed_why.empty());
    CHECK(simultaneous(p.a, p.b) == 0);
}

// Called with nothing to send: the first Grant goes at once, and items B queues later go at a poll.
ULTRA_TEST(anIdleCallCarriesWhatTheCalledStationQueues) {
    Pair p;
    CHECK(p.a.core.call(p.of_b, 12, true));
    CHECK(p.until(60.0, [&] { return p.b.saw(Kind::Connected); }));
    CHECK(!p.until(40.0, [&] { return p.a.saw(Kind::Disconnected); }));
    const auto y = fileOf(120, 4);
    CHECK(p.b.core.queueItem(p.of_a, {}, y));
    CHECK(p.until(200.0, [&] { return receipts(p.b, Kind::FileSent) == 1; }));
    CHECK(takeOne(p.a) == y && p.a.taken.empty());
    CHECK(p.a.failed_why.empty() && p.b.failed_why.empty() && simultaneous(p.a, p.b) == 0);
}

// B said Empty and hangs up: it keys nothing into A's turn, not even for a redial, and answers A's
// next Grant with its Disconnect.
ULTRA_TEST(aHangUpBehindAnEmptyWaitsForTheNextGrant) {
    Pair p;
    CHECK(p.a.core.call(p.of_b, 15, true));
    const auto words = [](const Station& s) {
        return std::ranges::count(s.controls_sent, session::ControlJob::TurnOver,
                                  &StationEvent::control);
    };
    CHECK(p.until(60.0, [&] { return words(p.b) == 1; }));
    const int sent = p.b.sent;
    const auto granted = words(p.a);
    CHECK(p.b.core.hangUp() && p.b.core.call(callsignOf("K1ABC"), 16));
    CHECK(p.until(60.0, [&] { return words(p.a) > granted; }));
    CHECK(p.b.sent == sent);
    CHECK(p.until(30.0, [&] { return p.a.saw(Kind::Disconnected); }));
    // Its key-down's report comes after the Ident behind it.
    CHECK(p.until(10.0, [&] {
        return std::ranges::count(p.b.controls_sent, session::ControlJob::Disconnect,
                                  &StationEvent::control) == 1;
    }));
    CHECK(words(p.a) == granted + 1 && simultaneous(p.a, p.b) == 0);
}

// The first Grant lost: the same turn again after its span, and the batch arrives once.
ULTRA_TEST(aLostGrantDelaysTheBatchAndNothingElse) {
    Pair p;
    CHECK(p.a.core.queueItem(p.of_b, {}, fileOf(100, 1)) &&
          p.b.core.queueItem(p.of_a, {}, fileOf(150, 2)));
    CHECK(p.a.core.call(p.of_b, 13, true));
    CHECK(p.until(120.0, [&] { return receipts(p.a, Kind::FileSent) == 1; }));
    p.b.deaf_to_peer = true;
    const auto words = [&] {
        return std::ranges::count(p.a.controls_sent, session::ControlJob::TurnOver,
                                  &StationEvent::control);
    };
    CHECK(p.until(30.0, [&] { return words() == 1; }));
    p.b.deaf_to_peer = false;
    CHECK(p.until(200.0, [&] { return receipts(p.b, Kind::FileSent) == 1; }));
    CHECK(words() >= 2 && receipts(p.a, Kind::FileReceived) == 1);
    CHECK(p.a.failed_why.empty() && p.b.failed_why.empty() && simultaneous(p.a, p.b) == 0);
}

// A call not kept open still ends behind its last receipt, whatever the other station has queued.
ULTRA_TEST(aCallNotKeptOpenEndsWithItsBatch) {
    Pair p;
    CHECK(p.a.core.queueItem(p.of_b, {}, fileOf(100, 1)) &&
          p.b.core.queueItem(p.of_a, {}, fileOf(150, 2)));
    CHECK(p.a.core.call(p.of_b, 14));
    CHECK(runUntil(p.a, p.b, p.air, 120.0, [&] { return p.b.saw(Kind::Disconnected); }) > 0.0);
    CHECK(p.b.taken.empty() && receipts(p.b, Kind::FileReceived) == 1);
}

}  // namespace ultra::engine
