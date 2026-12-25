// MYCALL and BW on a station that is busy or does not start, and an ABORT that waits for nothing.

#include <string>

#include "check.hpp"
#include "host_pair.hpp"

namespace ultra::app::tnc {

namespace {

// ALPHA in the middle of a transmission of its call.
void sending(HostPair& pair) {
    pair.connect();
    pair.alpha.session.data(incompressible(20'000), pair.now());
    CHECK(pair.runUntil(60.0, [&] { return pair.alpha.told("PTT ON") != 0; }));
    pair.run(3.0);
}

// ALPHA's host has just aborted, and the station owes its ID.
void aborted(HostPair& pair) {
    sending(pair);
    pair.alpha.send("ABORT");
    CHECK(pair.runUntil(10.0, [&] { return pair.alpha.told("DISCONNECTED") != 0; }));
    CHECK(pair.on.a.snapshot().ident_owed);
    pair.alpha.forget();
}

void newHost(HostPair& pair) {
    pair.alpha.session.hostLeft();
    pair.alpha.look(pair.now());
    pair.alpha.forget();
    pair.alpha.session.hostCame(pair.now());
}

}  // namespace

ULTRA_TEST(settingsThatStandAreOkWhateverTheStationDoes) {
    HostPair pair;
    aborted(pair);
    for (const char* line : {"MYCALL ALPHA", "MYCALL alpha", "BW2300", "BW2750"})
        pair.alpha.send(line);
    pair.run(0.1);
    CHECK(pair.alpha.story() == "OK | OK | OK | OK" && pair.on.a.snapshot().ident_owed);
    CHECK(pair.runUntil(90.0, [&] { return !pair.on.a.snapshot().ident_owed; }));
    pair.run(5.0);
    pair.connect();
    pair.alpha.send("MYCALL ALPHA");
    pair.alpha.send("BW2300");
    pair.run(0.1);
    CHECK(pair.alpha.story() == "OK | OK");
}

ULTRA_TEST(newSettingsWaitForTheIdOfTheOldOnes) {
    HostPair pair;
    aborted(pair);
    pair.alpha.send("MYCALL GAMMA");
    pair.alpha.send("BW500");
    pair.alpha.send("LISTEN ON");
    pair.run(0.1);
    CHECK(pair.alpha.story() == "OK | OK | OK");
    CHECK(pair.on.a.settings().callsign == "ALPHA");
    CHECK(pair.runUntil(120.0, [&] {
        const bool changed = pair.on.a.settings().callsign == "GAMMA";
        CHECK(changed || pair.on.a.answering() == session::Answering::Off);
        return changed;
    }));
    CHECK(pair.alpha.told("PTT ON") == 1);  // ALPHA's ID, before that
    pair.run(1.0);
    CHECK(pair.on.a.settings().band == Band::Narrow && !pair.on.a.snapshot().ident_owed);
    CHECK(pair.on.a.answering() == session::Answering::Automatic);
}

ULTRA_TEST(aCallWaitsForTheCallsignItGoesUnder) {
    HostPair pair;
    aborted(pair);
    pair.alpha.send("MYCALL GAMMA");
    pair.alpha.send("CONNECT GAMMA BRAVO");
    CHECK(pair.runUntil(120.0, [&] {
        const bool calls = pair.on.a.snapshot().call.phase == CallPhase::Calling;
        CHECK(calls == (pair.alpha.story() == "OK | OK"));
        CHECK(!calls || pair.on.a.settings().callsign == "GAMMA");
        return calls;
    }));
    CHECK(pair.alpha.told("PTT ON") == 1);  // ALPHA's ID, before that
}

ULTRA_TEST(aChangeDoesNotWaitForAnIdNobodySends) {
    HostPair pair;
    OperatorSettings settings = hostOperator("ALPHA", Band::Wide);
    settings.ident_after_abort = false;
    HostPair::taken(pair.on.a, settings);
    sending(pair);
    newHost(pair);
    pair.alpha.send("MYCALL GAMMA");
    pair.run(0.1);
    pair.alpha.send("ABORT");
    pair.run(2.0);
    CHECK(pair.alpha.story() == "OK | OK" && pair.on.a.snapshot().ident_owed);
    pair.alpha.forget();
    pair.alpha.send("CONNECT GAMMA BRAVO");
    pair.alpha.send("MYCALL GAMMA");
    pair.alpha.send("MYCALL ALPHA");
    pair.alpha.send("LISTEN ON");
    pair.run(0.2);
    CHECK(pair.alpha.story() == "WRONG | WRONG | OK | OK");
    CHECK(pair.on.a.settings().callsign == "ALPHA");
}

ULTRA_TEST(aNewHostEndsTheTransmissionOfTheLast) {
    HostPair pair;
    sending(pair);
    newHost(pair);
    CHECK(pair.on.a.snapshot().transmitting);
    pair.alpha.send("ABORT");
    pair.run(0.2);
    CHECK(pair.alpha.story() == "OK" && !pair.on.a.snapshot().transmitting);
    CHECK(pair.on.a.snapshot().call.phase == CallPhase::Idle);
    // Nothing goes on the air any more but the ID.
    CHECK(pair.runUntil(90.0, [&] { return !pair.on.a.snapshot().ident_owed; }));
    pair.run(120.0);
    CHECK(pair.alpha.told("PTT ON") <= 1 && pair.alpha.story() == "OK");
}

ULTRA_TEST(anAbortOvertakesACommandThatWaits) {
    HostPair pair;
    sending(pair);
    newHost(pair);
    pair.alpha.send("MYCALL GAMMA");
    pair.alpha.send("CONNECT GAMMA BRAVO");
    pair.run(0.1);
    CHECK(pair.alpha.story() == "OK");
    CHECK(pair.runUntil(60.0, [&] { return pair.on.a.snapshot().transmitting; }));
    CHECK(pair.alpha.story() == "OK");
    pair.alpha.send("BUFFER");
    pair.alpha.send("ABORT");
    pair.run(0.2);
    // One answer to each, in order; the call was not placed.
    CHECK(pair.alpha.story() == "OK | WRONG | OK" && pair.alpha.told("BUFFER 0") == 1);
    CHECK(!pair.on.a.snapshot().transmitting);
}

ULTRA_TEST(aChangeNoStationRunsOnLeavesTheOldOne) {
    HostPair pair;
    pair.alpha.send("LISTEN ON");
    pair.run(0.2);
    pair.alpha.forget();
    // The card refuses once: the change fails and the way back does not.
    pair.on.a_computer.refusals = 1;
    pair.alpha.send("BW500");
    pair.run(0.2);
    CHECK(pair.alpha.story() == "WRONG" && pair.on.a.snapshot().power == Power::On);
    CHECK(pair.on.a.settings().band == Band::Wide);
    CHECK(pair.on.a.answering() == session::Answering::Automatic);
    pair.connect();
}

ULTRA_TEST(aStationThatIsDownIsToldAsSuchAndTriedAgain) {
    HostPair pair;
    pair.on.a_computer.refusal = "the card is gone";
    for (const char* line : {"BW500", "LISTEN ON", "CONNECT ALPHA BRAVO", "MYCALL ALPHA"})
        pair.alpha.send(line);
    pair.run(1.0);
    CHECK(pair.alpha.story() == "WRONG | WRONG | WRONG | WRONG");
    CHECK(pair.on.a.snapshot().power == Power::Off);
    pair.run(60.0);
    std::ptrdiff_t told = 0;
    for (const std::string& note : pair.alpha.notes)
        told += note.find("the card is gone") != std::string::npos ? 1 : 0;
    CHECK(told >= 1 && told <= 3);  // not at every try
    pair.on.a_computer.refusal.clear();
    CHECK(pair.runUntil(10.0, [&] { return pair.on.a.snapshot().power == Power::On; }));
    CHECK(pair.on.a.settings().band == Band::Wide);
    pair.connect();
}

ULTRA_TEST(aChangeTakenAndNotMadeIsToldAtTheNextCommand) {
    HostPair pair;
    aborted(pair);
    pair.alpha.send("MYCALL GAMMA");
    pair.alpha.send("LISTEN ON");
    pair.run(0.1);
    CHECK(pair.alpha.story() == "OK | OK");
    pair.on.a_computer.refusals = 1;
    CHECK(pair.runUntil(90.0, [&] { return pair.on.a_computer.refusals == 0; }));
    pair.run(1.0);
    CHECK(pair.on.a.settings().callsign == "ALPHA" && pair.on.a.snapshot().power == Power::On);
    CHECK(pair.on.a.answering() == session::Answering::Off);
    pair.alpha.forget();
    pair.alpha.send("LISTEN ON");
    pair.alpha.send("MYCALL GAMMA");
    pair.alpha.send("LISTEN ON");
    pair.run(0.5);
    CHECK(pair.alpha.story() == "WRONG | OK | OK");
    CHECK(pair.on.a.answering() == session::Answering::Automatic);
}

}  // namespace ultra::app::tnc
