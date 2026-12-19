// The connect pick over the air (docs/design/session.md, The connect pick): two stations left to
// pick (data_rung kNoRung, the default) start their call at the rung the answerer named from the
// Connect's chirp reading, the same at both ends; a caller's fixed rung is named whatever the
// reading.

#include <cstdint>
#include <limits>
#include <numeric>
#include <utility>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "receiver_gate.hpp"
#include "session/call_control.hpp"
#include "station_pair.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;

namespace {

// Both stations' first data rung once connected: the caller's, the answerer's.
std::pair<RungCode, RungCode> connectedAt(RungCode caller_rung, RungCode answerer_rung) {
    StationSettings caller = settingsFor("VE2ABC", 7);
    StationSettings answerer = settingsFor("W1AW", 8);
    caller.data_rung = caller_rung;
    answerer.data_rung = answerer_rung;
    Station a(caller);
    Station b(answerer);
    Air air{0, 71, 72};
    CHECK(a.core.call(answerer.callsign));
    CHECK(runUntil(a, b, air, 60.0, [&] {
              return a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected);
          }) > 0.0);
    CHECK(!a.connected.empty() && !b.connected.empty());
    if (a.connected.empty() || b.connected.empty()) return {kNoRung, kNoRung};
    return {a.connected.front().data_rung, b.connected.front().data_rung};
}

// Locate the first spread crossover from the current curves instead of pinning a tiny dB gap.
double spreadBoundary(const rate::LadderRate& rates) {
    double low = -20.0;
    double high = -10.0;
    for (int i = 0; i < std::numeric_limits<double>::digits; ++i) {
        const double mid = std::midpoint(low, high);
        if (rate::connectPick(mid, rates) == RungCode{1})
            low = mid;
        else
            high = mid;
    }
    return high;
}

}  // namespace

// On the quiet path the chirp reads high: the pick crosses to OFDM, and both ends agree.
ULTRA_TEST(twoStationsLeftToPickStartAtTheAnswerersPick) {
    const auto [caller, answerer] = connectedAt(kNoRung, kNoRung);
    CHECK(caller == answerer && isOfdm(caller));
}

ULTRA_TEST(aCallersFixedRungIsNamedWhateverTheReading) {
    constexpr RungCode kFixed{2};
    const auto [caller, answerer] = connectedAt(kFixed, kNoRung);
    CHECK(caller == kFixed && answerer == kFixed);
}

// The long recovery sets the next DATA start. The caller waits for the announced whole ticks,
// so the same two directional times must price the Connect and the DATA controller's ladder.
ULTRA_TEST(theConnectReferenceUsesTheAnswerersAnnouncedRecovery) {
    const auto caller = settingsFor("VE2ABC", 7);
    auto answerer = slowToHear("W1AW", 8);
    answerer.data_rung = kNoRung;
    const SampleTime sender =
        session::announcedDeafAfter(audio::deafAfterBound(caller.keying, kPeriod));
    const SampleTime bound = audio::deafAfterBound(answerer.keying, kPeriod);
    const SampleTime announced = session::announcedDeafAfter(bound);
    const auto ladder = [sender](SampleTime acker) {
        return rate::ladderOf(
            [=](RungCode rung) { return fullRate(Band::Wide, rung, sender, acker); });
    };
    const auto raw = ladder(bound);
    const auto actual = ladder(announced);
    const double snr_db = std::midpoint(spreadBoundary(raw), spreadBoundary(actual));
    CHECK(rate::connectPick(snr_db, raw) == RungCode{1});
    const auto expected = rate::connectPick(snr_db, actual);
    CHECK(expected == RungCode{2});

    wire::Connect request{};
    request.caller = caller.callsign;
    request.waveform_mask = catalogWaveformMask();
    request.deaf_after_ms = static_cast<std::uint16_t>(sender / kSamplesPerMs);
    request.payload_bytes = 32 * 1024;  // no offered rung fits one burst to override the reference
    StationCore core(answerer);
    auto& control = ReceiverGate::startSession(core, kPeriod);
    control.heard({.frame = {.seq = 1,
                             .from = wire::hashCallsign(request.caller),
                             .to = wire::hashCallsign(answerer.callsign),
                             .body = request},
                   .start = 0,
                   .samples = session::CallControl::longFrameSamples(Band::Wide),
                   .channel_snr_db = snr_db});
    CHECK(control.takeJob().has_value());
    const auto setup = control.takeSetup();
    CHECK(setup && setup->payload_bytes == request.payload_bytes &&
          setup->deaf_after == announced && setup->peer_deaf_after == sender);
    CHECK(setup && setup->first_rung == expected);
}

}  // namespace ultra::engine
