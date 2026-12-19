// S7's chirpless eligibility (rx.md, OFDM bursts without the anchor, Eligibility): what the ACK's
// anchor_optional says, judged on the receiver's own thread and on the tracker snapshot each OFDM
// burst's last event carries.

#include <algorithm>
#include <cstddef>
#include <optional>
#include <utility>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "chirpless_turns.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/cfo_tracker.hpp"

namespace ultra::rx::burst_test {

namespace {

// The eligibility tests' call: the two turns at 20 dB and the second turn's reply window.
struct EligibilityCall {
    test::Heard heard;
    ReplyWindow window;
};

EligibilityCall eligibilityCall() {
    const Turns sent = turns(phy::kWideOfdm, {.chirpless = true});
    auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57913});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    return {.heard = std::move(heard), .window = window};
}

// The call's expectation for a burst in `reply`.
Expectation under(std::optional<ReplyWindow> reply) {
    Expectation expected = expect(phy::kWideOfdm, kOrder, kMembers);
    if (expected.ofdm_burst) expected.ofdm_burst->reply_window = reply;
    return expected;
}

// The same window `seconds` later.
ReplyWindow later(ReplyWindow window, double seconds) {
    const auto shift = static_cast<SampleTime>(seconds * kSampleRateHz);
    return {.from = window.from + shift, .to = window.to + shift};
}

}  // namespace

// The ACK's anchor_optional (link.md, The anchor): a reply window is eligible once a burst has
// taught the path its CFO and the tracker's bound at the window's last start is within the cost
// study's 4 Hz. Before any burst, with no window, or a window far enough out for the drift
// allowance alone to pass 4 Hz, the sender keeps the anchor. Each burst's last event carries the
// tracker it left (the ACK is decided on the engine's control thread), and it judges alike.
ULTRA_TEST(aWindowIsChirplessOnlyWithinTheStudiedCfoBound) {
    const auto& g = phy::kWideOfdm;
    const EligibilityCall call = eligibilityCall();
    const double drifted_s = sync::kChirplessPriorBoundHz / sync::kDialDriftHzPerS;
    const RobustReceiver fresh(sync::ofdmChirp(g), kShapes, under(call.window).accepts);
    CHECK(!fresh.chirplessEligible(under(call.window)));
    bool asked = false;
    const Received received =
        receiveTurns(call.heard.audio, g, call.window,
                     {.piece = 1024, .cut_at = 0, .cut = [&](RobustReceiver& receiver, SampleTime) {
                          asked = true;
                          CHECK(receiver.chirplessEligible(under(call.window)));
                          CHECK(!receiver.chirplessEligible(under(std::nullopt)));
                          CHECK(!receiver.chirplessEligible(under(later(call.window, drifted_s))));
                      }});
    CHECK(asked);
    std::size_t lasts = 0;
    for (const RxEvent& event : received.events) {
        CHECK(event.last == event.path_cfo.has_value());
        if (!event.path_cfo) continue;
        ++lasts;
        CHECK(chirplessEligible(under(call.window), *event.path_cfo));
        CHECK(!chirplessEligible(under(later(call.window, drifted_s)), *event.path_cfo));
    }
    CHECK(lasts == 2);
}

// Only a window the receiver would search (Codex on #360): a one-sample window qualifies, one
// inverted by a sample does not, nor an expectation with no DATA acceptance or no members.
ULTRA_TEST(aWindowTheReceiverWouldNotSearchIsNeverChirpless) {
    const EligibilityCall call = eligibilityCall();
    const Received received = receiveTurns(call.heard.audio, phy::kWideOfdm, call.window, {});
    const auto first = std::ranges::find_if(
        received.events, [](const RxEvent& event) { return event.path_cfo.has_value(); });
    const std::optional<sync::CfoTracker> snapshot =
        first == received.events.end() ? std::nullopt : first->path_cfo;
    CHECK(snapshot.has_value());
    if (!snapshot) return;
    const sync::CfoTracker& taught = *snapshot;
    const ReplyWindow& window = call.window;
    CHECK(chirplessEligible(under(ReplyWindow{.from = window.to, .to = window.to}), taught));
    CHECK(!chirplessEligible(under(ReplyWindow{.from = window.to + 1, .to = window.to}), taught));
    Expectation unaccepted = under(window);
    if (unaccepted.ofdm_burst) unaccepted.ofdm_burst->accepts = nullptr;
    CHECK(!chirplessEligible(unaccepted, taught));
    Expectation empty = under(window);
    if (empty.ofdm_burst) empty.ofdm_burst->window = 0;
    CHECK(!chirplessEligible(empty, taught));
    CHECK(chirplessEligible(under(window), taught));
}

}  // namespace ultra::rx::burst_test
