// The band of a call (docs/design/session.md, The call's band): its caller's. A station calls on
// its own band and answers on the one the call came on, whole exchange and closing.

#include <initializer_list>
#include <optional>
#include <utility>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "tx/tx_job.hpp"

namespace ultra::session {

using namespace harness;

namespace {

Station stationOn(Band band, const char* callsign, std::uint64_t seed, int short_attempts) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.band = band;
    settings.data_rung = kNoRung;
    settings.short_attempts = short_attempts;
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

// `caller` calls and `answerer` answers, long or short; the answer that connects them.
OnAir connect(Station& caller, Station& answerer, int short_attempts) {
    const OnAir request = short_attempts > 0 ? sendShortRequest(caller, answerer).request
                                             : caller.transmit(0, answerer.hash).value_or(OnAir{});
    answerer.control.heard(heardOf(request));
    OnAir answer = answerer.transmit(request.end, caller.hash).value_or(OnAir{});
    caller.control.heard(heardOf(answer));
    return answer;
}

}  // namespace

ULTRA_TEST(aStationAnswersOnTheBandItWasCalledOn) {
    using Bands = std::pair<Band, Band>;  // the caller's, the answerer's own
    for (const auto& [called, own] :
         {Bands{Band::Narrow, Band::Wide}, Bands{Band::Wide, Band::Narrow}})
        for (const int short_attempts : {0, 1}) {
            Station a = stationOn(called, "VE2ABC", 1, short_attempts);
            Station b = stationOn(own, "W1AW", 2, short_attempts);
            b.control.takeCalls(true);
            CHECK(b.control.band() == own);
            CHECK(a.control.call(callsignOf("W1AW"), 0));
            const OnAir answer = connect(a, b, short_attempts);
            CHECK(answer.decoded && answer.band == called);
            CHECK(b.control.band() == called);
            CHECK(a.control.state() == CallState::Connected);
            const std::optional<DataSetup> setup = b.control.takeSetup();
            CHECK(setup && setup->band == called && carries(called, setup->first_rung));

            // Its closing goes there too, and its own next call on its own band.
            b.control.hangUp();
            const std::optional<OnAir> closing = b.transmit(answer.end, a.hash);
            CHECK(closing && closing->band == called);
            CHECK(b.control.call(callsignOf("VE2ABC"), 0));
            CHECK(b.control.band() == own);
            while (const auto job = b.control.takeJob())
                CHECK(job->band == own);
        }
}

// A Disconnect's reply comes on the band it went out on, though a call on another was queued behind
// it, before it was taken or while it was on the air.
ULTRA_TEST(aDisconnectWaitsForItsOwnBandsReplyBehindARedial) {
    for (const auto& [called, own] :
         {std::pair{Band::Narrow, Band::Wide}, std::pair{Band::Wide, Band::Narrow}})
        for (const bool taken_first : {false, true}) {
            Station a = stationOn(called, "VE2ABC", 1, 0);
            Station b = stationOn(own, "W1AW", 2, 0);
            b.control.takeCalls(true);
            CHECK(a.control.call(callsignOf("W1AW"), 0));
            const OnAir answer = connect(a, b, 0);
            b.control.hangUp();
            const auto redial = [&] { CHECK(b.control.call(callsignOf("VE2ABC"), 0)); };
            if (!taken_first) redial();
            const std::optional<tx::TxJob> closing = b.control.takeJob();
            if (taken_first) redial();
            CHECK(closing && closing->band == called);
            const SampleTime end = answer.end + 1'000'000;
            b.control.sent(Sent{.frame_end = end, .hears_again = end + kDeafAfter});
            const SampleTime latest = link::replyWindow(end, kDeafAfter, kReplySlack).latest;
            CHECK(b.control.nextJobAt() ==
                  link::replyNotBefore(latest + CallControl::longFrameSamples(called),
                                       kMaxDeafAfter));
            const std::optional<tx::TxJob> connect_again = b.control.takeJob();
            CHECK(connect_again && connect_again->band == own);
        }
}

}  // namespace ultra::session
