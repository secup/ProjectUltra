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

std::ptrdiff_t controls(const Station& s, session::ControlJob kind) {
    return std::ranges::count(s.controls_sent, kind, &StationEvent::control);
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

// A later turn announces no size: all that waits goes in it, item after item.
ULTRA_TEST(aLaterTurnCarriesSeveralItems) {
    Pair p;
    const std::vector files{fileOf(90, 5), fileOf(400, 6), fileOf(20, 7)};
    for (const auto& file : files)
        CHECK(p.b.core.queueItem(p.of_a, {}, file));
    CHECK(p.a.core.call(p.of_b, 13, true));
    CHECK(p.until(240.0, [&] { return receipts(p.b, Kind::FileSent) == 3; }));
    for (const auto& file : files)
        CHECK(takeOne(p.a) == file);
    CHECK(p.b.taken.size() == 1 && p.a.failed_why.empty() && p.b.failed_why.empty());
}

// B said Empty and hangs up just ahead of A's poll: it keys nothing into A's turn, not even for a
// redial, and answers A's next Grant with its Disconnect. Between two polls: test_closing_waits.
ULTRA_TEST(aHangUpAheadOfAPollWaitsForTheGrant) {
    Pair p;
    CHECK(p.a.core.call(p.of_b, 15, true));
    const auto words = [](const Station& s) { return controls(s, session::ControlJob::TurnOver); };
    CHECK(p.until(60.0, [&] { return words(p.b) == 2; }));
    CHECK(p.until(60.0, [&] { return p.b.core.settled(); }));
    // The poll behind it comes as long after it as the call is old.
    const SampleTime said = p.b.controls_sent.back().at;
    const SampleTime poll = said + (said - p.b.times.front());
    while (p.air.at < poll - samplesFromMs(5'000))
        step(p.a, p.b, p.air, p.air.level);
    const int sent = p.b.sent;
    const auto granted = words(p.a);
    CHECK(p.b.core.hangUp() && p.b.core.call(callsignOf("K1ABC"), 16));
    CHECK(p.until(60.0, [&] { return words(p.a) > granted; }));
    CHECK(p.b.sent == sent);
    CHECK(p.until(30.0, [&] { return p.a.saw(Kind::Disconnected); }));
    // Its key-down's report comes after the Ident behind it.
    CHECK(p.until(10.0, [&] { return controls(p.b, session::ControlJob::Disconnect) == 1; }));
    CHECK(words(p.a) == granted + 1 && simultaneous(p.a, p.b) == 0);
}

// B's answers are all lost: it sends its batch twice in the granted span and once in the next
// attempt's, and reports it unconfirmed once. Both stations then lose the call and name themselves,
// B first.
ULTRA_TEST(aBatchWhoseAnswersAreLostIsReportedOnce) {
    Pair p;
    CHECK(p.a.core.queueItem(p.of_b, {}, fileOf(100, 1)) &&
          p.b.core.queueItem(p.of_a, {}, fileOf(60, 2)));
    CHECK(p.a.core.call(p.of_b, 17, true));
    CHECK(p.until(120.0, [&] { return !p.b.taken.empty(); }));
    p.b.deaf_to_peer = true;
    const auto idents = [](const Station& s) {
        return std::ranges::count(s.controls_sent, session::ControlJob::Ident,
                                  &StationEvent::control);
    };
    const int before = p.b.sent;
    CHECK(p.until(260.0, [&] { return idents(p.a) == 1 && idents(p.b) == 1; }));
    CHECK(p.b.sent - before == 4);  // the burst, its retry, one more, the Ident
    CHECK((p.b.failed_why == std::vector{TransferEnd::LinkLost}) && p.b.taken.size() == 1);
    CHECK(receipts(p.a, Kind::FileReceived) == 1 && p.a.failed_why.empty());
    CHECK(p.b.saw(Kind::Disconnected));
    CHECK(p.b.controls_sent.back().at < p.a.controls_sent.back().at);
    // A heard that Ident: evidence, so its own timer runs once more.
    CHECK(p.until(260.0, [&] { return p.a.saw(Kind::Disconnected); }));
    CHECK(simultaneous(p.a, p.b) == 0);
}

// Both answers to B's burst and its retry are lost, and no Grant follows, for A read them: B sends
// once more a span later, and the call goes on.
ULTRA_TEST(twoLostAnswersDoNotEndTheCall) {
    Pair p;
    const auto y = fileOf(60, 2);
    CHECK(p.a.core.queueItem(p.of_b, {}, fileOf(100, 1)) && p.b.core.queueItem(p.of_a, {}, y));
    CHECK(p.a.core.call(p.of_b, 19, true));
    CHECK(p.until(120.0, [&] { return !p.b.taken.empty(); }));
    const int before = p.b.sent;
    p.b.deaf_to_peer = true;
    CHECK(p.until(120.0, [&] { return p.b.sent - before == 2; }));
    CHECK(!p.until(15.0, [&] { return p.b.sent - before > 2; }));
    p.b.deaf_to_peer = false;
    CHECK(p.until(120.0, [&] { return receipts(p.b, Kind::FileSent) == 1; }));
    CHECK(p.b.sent - before == 3 && takeOne(p.a) == y);
    const auto z = fileOf(80, 3);
    CHECK(p.a.core.queueItem(p.of_b, {}, z));
    CHECK(p.until(200.0, [&] { return receipts(p.a, Kind::FileSent) == 2; }));
    CHECK(p.a.failed_why.empty() && p.b.failed_why.empty() && simultaneous(p.a, p.b) == 0);
}

// The same, B redialling as soon as its closing Ident is out: A, still in the call, answers that
// Ident, and the new call waits for it.
ULTRA_TEST(aRedialAfterALostCallWaitsForThePeersIdent) {
    Pair p;
    CHECK(p.a.core.queueItem(p.of_b, {}, fileOf(100, 1)) &&
          p.b.core.queueItem(p.of_a, {}, fileOf(60, 2)));
    CHECK(p.a.core.call(p.of_b, 21, true));
    CHECK(p.until(120.0, [&] { return !p.b.taken.empty(); }));
    p.b.deaf_to_peer = true;
    CHECK(p.until(260.0, [&] { return controls(p.b, session::ControlJob::Ident) == 1; }));
    CHECK(p.b.core.call(callsignOf("K1ABC"), 22));
    CHECK(p.until(60.0, [&] { return controls(p.b, session::ControlJob::Connect) == 1; }));
    CHECK(controls(p.a, session::ControlJob::Ident) == 1);
    CHECK(simultaneous(p.a, p.b) == 0);
}

// The operator hangs up while B's first burst is on the air, or once it has left with A's answer
// still to come. B's Disconnect waits for that answer, and a redial for the Disconnect.
ULTRA_TEST(aHangUpDuringAGrantedBurstWaitsForItsAnswer) {
    for (const bool on_air : {true, false}) {
        Pair p;
        CHECK(p.b.core.queueItem(p.of_a, {}, fileOf(60, 2)) && p.a.core.call(p.of_b, 18, true));
        CHECK(p.until(120.0, [&] { return !p.b.taken.empty(); }));
        const std::size_t at = p.b.air.size();
        const int sent = p.b.sent;
        CHECK(p.until(30.0, [&] {
            return on_air ? p.b.air.size() > at + 48'000 && p.b.air.back() != 0.0F
                          : p.b.sent > sent;
        }));
        const int answers = p.a.sent;
        CHECK(p.b.core.hangUp() && p.b.core.call(callsignOf("K1ABC"), 20));
        CHECK(p.until(60.0, [&] { return controls(p.b, session::ControlJob::Connect) == 1; }));
        CHECK(p.a.sent > answers && receipts(p.a, Kind::FileReceived) == 1);
        CHECK(controls(p.b, session::ControlJob::Disconnect) == 1 && p.a.saw(Kind::Disconnected));
        CHECK(simultaneous(p.a, p.b) == 0 && p.b.failed_why.size() == 1);
    }
}

// A reads neither of B's bursts, and B hangs up once both answer windows are over: silent until it
// hears A grant the turn again (the next Grant, or the one after if that is lost), it answers with
// its Disconnect, and a redial goes after it.
ULTRA_TEST(aHangUpBehindUnreadBurstsWaitsForTheNextGrant) {
    for (const int lost : {0, 1}) {
        Pair p;
        CHECK(p.b.core.queueItem(p.of_a, {}, fileOf(60, 2)) && p.a.core.call(p.of_b, 23, true));
        CHECK(p.until(120.0, [&] { return !p.b.taken.empty(); }));
        p.a.deaf_to_peer = true;
        const int before = p.b.sent;
        const auto grants = [&] { return controls(p.a, session::ControlJob::TurnOver); };
        const auto granted = grants();
        const auto windows = [&] { return std::ranges::count(p.b.events, Kind::AckHeard); };
        CHECK(p.until(120.0, [&] { return windows() == 2; }));
        CHECK(p.b.sent == before + 2 && grants() == granted);
        CHECK(p.b.core.hangUp() && p.b.core.call(callsignOf("K1ABC"), 24));
        p.b.deaf_to_peer = lost == 1;
        CHECK(p.until(120.0, [&] { return grants() == granted + 1; }));
        p.b.deaf_to_peer = false;
        CHECK(p.until(120.0, [&] { return grants() == granted + 1 + lost; }));
        CHECK(p.b.sent == before + 2);
        p.a.deaf_to_peer = false;
        CHECK(p.until(60.0, [&] { return controls(p.b, session::ControlJob::Connect) == 1; }));
        CHECK(controls(p.b, session::ControlJob::Disconnect) == 1 && p.a.saw(Kind::Disconnected));
        CHECK(simultaneous(p.a, p.b) == 0 && p.b.failed_why.size() == 1);
    }
}

// Short messages both ways, each batch one burst: no second burst for an Ident to go ahead of, yet
// neither station keys ten minutes without its callsign.
ULTRA_TEST(shortMessagesNeverOutlastTheTenMinutes) {
    Pair p;
    CHECK(p.a.core.queueItem(p.of_b, {}, fileOf(20, 1)) && p.a.core.call(p.of_b, 19, true));
    std::size_t queued_a = 1;
    std::size_t queued_b = 0;
    CHECK(!p.until(660.0, [&] {
        if (p.a.taken.size() == queued_a)
            CHECK(p.a.core.queueItem(p.of_b, {}, fileOf(20, 2 * ++queued_a)));
        if (p.b.taken.size() == queued_b)
            CHECK(p.b.core.queueItem(p.of_a, {}, fileOf(20, 2 * ++queued_b + 1)));
        return p.a.saw(Kind::Disconnected) || p.b.saw(Kind::Disconnected);
    }));
    for (const Station* s : {&p.a, &p.b}) {
        CHECK(receipts(*s, Kind::FileSent) >= 10 && s->failed_why.empty());
        SampleTime named = 0;
        for (const StationEvent& c : s->controls_sent) {
            if (c.control == session::ControlJob::TurnOver) continue;
            CHECK(c.at - named <= samplesFromMs(600'000));
            named = c.at;
        }
        CHECK(p.air.at - named <= samplesFromMs(600'000));
    }
    CHECK(simultaneous(p.a, p.b) == 0);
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
