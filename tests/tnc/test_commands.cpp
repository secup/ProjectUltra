// Every command's answer, and what it does to a station that is idle or alone.

#include <string>

#include "app/version.hpp"
#include "check.hpp"
#include "host_pair.hpp"
#include "scratch.hpp"

namespace ultra::app::tnc {

namespace {

// The answer to one line, telemetry left out.
std::string answered(HostPair& pair, const std::string& line) {
    pair.alpha.forget();
    pair.alpha.send(line);
    CHECK(pair.runUntil(5.0, [&] { return !pair.alpha.story().empty(); }));
    return pair.alpha.story();
}

}  // namespace

ULTRA_TEST(anIdleStationAnswersEveryCommand) {
    HostPair pair;
    CHECK(answered(pair, "VERSION") == "VERSION " + std::string(version()));
    for (const char* line : {"UNKNOWN", "MYCALL BAD!", "ACCEPT", "REJECT", "ABORT", "DISCONNECT",
                             "SENDMSG hello", "SENDFILE /none", "SN", "CONNECT OTHER BRAVO",
                             "CONNECT ALPHA BAD!", "CONNECT ALPHA ALPHA"})
        CHECK(answered(pair, line) == "WRONG");
    for (const char* line : {"LISTEN OFF", "LISTEN ON", "LISTEN CQ", "LISTEN ASK", "CHAT OFF",
                             "RETRIES 3", "MONITOR OFF", "BW2300", "BW2750"})
        CHECK(answered(pair, line) == "OK");
    pair.alpha.forget();
    pair.alpha.send("BITRATE");
    pair.alpha.send("BUFFER");
    pair.run(0.1);
    CHECK(pair.alpha.text == "BITRATE (0) 0 BPS\rBUFFER 0\r");
    CHECK(answered(pair, "STATS") ==
          "STATS frames_sent=none frames_recv=none retx=none timeouts=none failed=none "
          "out_of_order=none rate=none mod=none mode=none snr=none snr_source=none bps=0 "
          "backlog=0");
}

ULTRA_TEST(aCallsignAndABandwidthReachTheStation) {
    HostPair pair;
    CHECK(pair.on.a.answering() == session::Answering::Off && pair.on.a.settings().keep_open);
    CHECK(answered(pair, "LISTEN ASK") == "OK");
    CHECK(pair.on.a.answering() == session::Answering::Ask);
    CHECK(answered(pair, "MYCALL ve2abc-10") == "OK" && answered(pair, "BW500") == "OK");
    CHECK(pair.on.a.settings().callsign == "VE2ABC-10");
    CHECK(pair.on.a.settings().band == Band::Narrow);
    CHECK(pair.on.a.snapshot().power == Power::On);
    pair.run(0.2);
    CHECK(pair.on.a.answering() == session::Answering::Ask);  // it stands through a restart
}

ULTRA_TEST(aStationWithoutACallsignStartsWithTheHosts) {
    HostPair pair;
    const OperatorSettings nameless = hostOperator("", Band::Wide);
    std::string error;
    pair.on.a.stopAtOnce();
    CHECK(pair.on.a.configure(nameless, error));
    CHECK(answered(pair, "LISTEN ON") == "WRONG" && answered(pair, "BW500") == "OK");
    CHECK(pair.on.a.snapshot().power == Power::Off);
    CHECK(answered(pair, "CONNECT ALPHA BRAVO") == "WRONG");
    CHECK(answered(pair, "MYCALL ALPHA") == "OK");
    CHECK(pair.on.a.snapshot().power == Power::On);
}

ULTRA_TEST(aStationThatDoesNotStartIsNoOk) {
    HostPair pair;
    pair.on.a.stopAtOnce();
    pair.on.a_computer.refusal = "the sound card is in use";
    CHECK(answered(pair, "MYCALL VE2ABC") == "WRONG");
    CHECK(pair.alpha.notes.back().find("the sound card is in use") != std::string::npos);
}

ULTRA_TEST(aNewHostFindsAStationThatAnswersNobody) {
    HostPair pair;
    CHECK(answered(pair, "LISTEN ON") == "OK");
    pair.alpha.session.hostLeft();
    pair.run(0.2);
    CHECK(pair.on.a.answering() == session::Answering::Off);
    pair.alpha.session.hostCame(pair.now());
    CHECK(answered(pair, "LISTEN ON") == "OK" && answered(pair, "MYCALL ALPHA") == "OK");
}

ULTRA_TEST(aQuietHostHearsThatTheProgramIsAlive) {
    HostPair pair;
    pair.run(61.0);
    CHECK(pair.alpha.text == "IAMALIVE\r");
}

}  // namespace ultra::app::tnc
