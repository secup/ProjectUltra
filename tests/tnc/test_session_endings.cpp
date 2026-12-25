// How calls end for a host, and that nothing it wrote for one goes in another.

#include <string>

#include "check.hpp"
#include "host_pair.hpp"

namespace ultra::app::tnc {

namespace {

bool isOver(const Host& host) {
    return host.told("DISCONNECTED") != 0;
}

std::ptrdiff_t transmissions(const Host& host) {
    return host.told("PTT ON");
}

}  // namespace

ULTRA_TEST(whatWasWrittenBeforeADisconnectArrivesFirst) {
    HostPair pair;
    pair.connect();
    const Bytes bytes = incompressible(9000);
    pair.alpha.session.data(bytes, pair.now());
    pair.alpha.send("DISCONNECT");
    pair.alpha.send("SENDMSG too late");
    CHECK(pair.runUntil(400.0, [&] { return isOver(pair.alpha) && isOver(pair.bravo); }));
    CHECK(pair.bravo.data == bytes);
    CHECK(pair.alpha.story() == "OK | WRONG | DISCONNECTED");
    // All had arrived before the end.
    CHECK(pair.alpha.text.find("BUFFER 0\r") < pair.alpha.text.find("DISCONNECTED"));
}

ULTRA_TEST(aCallNobodyAnswersEndsOnceHoweverItIsEnded) {
    HostPair pair;
    for (const char* ending : {"DISCONNECT", "ABORT", ""}) {
        pair.alpha.forget();
        pair.alpha.send("CONNECT ALPHA BRAVO");
        pair.run(3.0);
        if (*ending != '\0') pair.alpha.send(ending);
        CHECK(pair.runUntil(400.0, [&] { return isOver(pair.alpha); }));
        pair.run(20.0);
        CHECK(pair.alpha.story() ==
              (*ending != '\0' ? "OK | OK | DISCONNECTED" : "OK | DISCONNECTED"));
    }
    CHECK(pair.bravo.story().empty());
}

ULTRA_TEST(anAbortEmptiesTheBufferEndsTheCallAndListensAgain) {
    HostPair pair;
    pair.bravo.send("LISTEN ON");
    pair.connect();
    pair.bravo.session.data(incompressible(20'000), pair.now());
    CHECK(pair.runUntil(60.0, [&] { return transmissions(pair.bravo) != 0; }));
    pair.run(3.0);
    pair.bravo.forget();
    pair.bravo.send("ABORT");
    pair.run(1.0);
    CHECK(pair.bravo.story() == "OK | DISCONNECTED");
    const std::size_t zero = pair.bravo.text.find("BUFFER 0\r");
    CHECK(zero != std::string::npos && zero < pair.bravo.text.find("DISCONNECTED"));
    CHECK(pair.on.b.log().entries().empty());
    // It keyed without its callsign: that goes out by itself, and only then does it answer again.
    CHECK(pair.on.b.answering() == session::Answering::Off);
    CHECK(pair.runUntil(90.0,
                        [&] { return pair.on.b.answering() == session::Answering::Automatic; }));
    CHECK(!pair.on.b.snapshot().ident_owed && transmissions(pair.bravo) >= 1);
    CHECK(pair.runUntil(400.0, [&] { return isOver(pair.alpha); }));
    pair.alpha.data.clear();
    pair.alpha.send("CONNECT ALPHA BRAVO");
    CHECK(pair.runUntil(200.0, [&] { return pair.bravo.told("CONNECTED ALPHA BRAVO 2300") == 1; }));
    pair.bravo.session.data(bytesOf("new"), pair.now());
    CHECK(pair.runUntil(200.0, [&] { return !pair.alpha.data.empty(); }));
    CHECK(pair.alpha.data == bytesOf("new"));
}

ULTRA_TEST(theIdentAfterAnAbortCanBeTheOperators) {
    HostPair pair;
    OperatorSettings settings = hostOperator("ALPHA", Band::Wide);
    settings.ident_after_abort = false;
    HostPair::taken(pair.on.a, settings);
    pair.connect();
    pair.alpha.session.data(incompressible(20'000), pair.now());
    CHECK(pair.runUntil(60.0, [&] { return transmissions(pair.alpha) != 0; }));
    pair.run(3.0);
    pair.alpha.send("ABORT");
    pair.run(2.0);
    pair.alpha.forget();
    pair.run(60.0);
    CHECK(pair.on.a.snapshot().ident_owed && transmissions(pair.alpha) == 0);
}

ULTRA_TEST(aHostThatAbortsAndLeavesOwesNoIdent) {
    HostPair pair;
    pair.connect();
    pair.alpha.session.data(incompressible(20'000), pair.now());
    CHECK(pair.runUntil(60.0, [&] { return transmissions(pair.alpha) != 0; }));
    pair.run(3.0);
    pair.alpha.send("ABORT");
    pair.alpha.look(pair.now());
    pair.alpha.session.hostLeft();
    CHECK(pair.runUntil(5.0, [&] { return pair.on.a.snapshot().ident_owed; }));
    CHECK(pair.runUntil(90.0, [&] { return !pair.on.a.snapshot().ident_owed; }));
    pair.run(5.0);
    CHECK(pair.on.a.answering() == session::Answering::Off);
}

// The other station is off the air in the middle: its bytes' fate is not known, and is not
// told as an empty buffer before the end.
ULTRA_TEST(bytesNobodyConfirmedAreNeverToldAsSent) {
    HostPair pair;
    pair.connect();
    pair.alpha.session.data(incompressible(20'000), pair.now());
    pair.run(8.0);
    pair.on.b.stopAtOnce();
    CHECK(pair.runUntil(600.0, [&] { return isOver(pair.alpha); }));
    CHECK(pair.alpha.text.find("BUFFER 0\r") > pair.alpha.text.find("DISCONNECTED"));
    CHECK(pair.alpha.told("BUFFER 0") == 1 && pair.alpha.story() == "DISCONNECTED");
    CHECK(pair.bravo.story() == "DISCONNECTED");
    const std::string& last = pair.alpha.notes.back();
    CHECK(last.find("were not confirmed") != std::string::npos);
    pair.run(1.0);
    CHECK(pair.on.a.log().entries().empty());
}

ULTRA_TEST(aHostThatVanishesTakesItsCallWithIt) {
    HostPair pair;
    pair.connect();
    pair.alpha.session.data(incompressible(20'000), pair.now());
    pair.run(1.0);
    pair.alpha.session.hostLeft();
    CHECK(pair.runUntil(300.0, [&] { return isOver(pair.bravo); }));
    CHECK(pair.on.runUntilIdle(300.0));
    // The next host hears nothing of that call.
    pair.alpha.forget();
    pair.alpha.data.clear();
    pair.alpha.session.hostCame(pair.now());
    pair.run(30.0);
    CHECK(pair.alpha.story().empty() && pair.alpha.data.empty());
    CHECK(pair.on.a.log().entries().empty());
    pair.connect();
}

ULTRA_TEST(callsThatCrossEndOneAndBringTheOther) {
    HostPair pair;
    for (Host* const host : {&pair.alpha, &pair.bravo})
        host->send("LISTEN ON");
    pair.run(0.2);
    pair.alpha.send("CONNECT ALPHA BRAVO");
    pair.bravo.send("CONNECT BRAVO ALPHA");
    const auto up = [](const Host& host) {
        return host.text.find("CONNECTED ") != std::string::npos &&
               host.text.find(" 2300\r") != std::string::npos;
    };
    CHECK(pair.runUntil(400.0, [&] { return up(pair.alpha) && up(pair.bravo); }));
    const bool alphas = pair.alpha.told("CONNECTED ALPHA BRAVO 2300") == 1;
    const std::string line = alphas ? "CONNECTED ALPHA BRAVO 2300" : "CONNECTED BRAVO ALPHA 2300";
    const Host& caller = alphas ? pair.alpha : pair.bravo;
    const Host& other = alphas ? pair.bravo : pair.alpha;
    CHECK(caller.story() == "OK | OK | " + line);
    CHECK(other.story() == "OK | OK | DISCONNECTED | PENDING | " + line);
}

}  // namespace ultra::app::tnc
