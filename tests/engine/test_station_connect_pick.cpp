// The connect pick over the air (docs/design/session.md, The connect pick): two stations left to
// pick (data_rung kNoRung, the default) start their call at the rung the answerer named from the
// Connect's chirp reading, the same at both ends; a caller's fixed rung is named whatever the
// reading.

#include <array>
#include <cstdint>
#include <limits>
#include <numeric>
#include <utility>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "receiver_gate.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "session/call_control.hpp"
#include "station_pair.hpp"
#include "sync/chirp.hpp"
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
        if (rate::connectPick(Band::Wide, mid, rates) == RungCode{1})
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
    CHECK(rate::connectPick(Band::Wide, snr_db, raw) == RungCode{1});
    const auto expected = rate::connectPick(Band::Wide, snr_db, actual);
    CHECK(expected == RungCode{2});

    wire::Connect request{};
    request.caller = caller.callsign;
    request.waveform_mask = catalogWaveformMask(Band::Wide);
    request.deaf_after_ms = static_cast<std::uint16_t>(sender / kSamplesPerMs);
    request.payload_bytes = 32 * 1024;  // no offered rung fits one burst to override the reference
    StationCore core(answerer);
    auto& control = ReceiverGate::startSession(core, kPeriod);
    control.heard({.frame = {.seq = 1,
                             .from = wire::hashCallsign(request.caller),
                             .to = wire::hashCallsign(answerer.callsign),
                             .body = request},
                   .band = Band::Wide,
                   .start = 0,
                   .samples = session::CallControl::longFrameSamples(Band::Wide),
                   .channel_snr_db = snr_db});
    CHECK(control.takeJob().has_value());
    const auto setup = control.takeSetup();
    CHECK(setup && setup->payload_bytes == request.payload_bytes &&
          setup->deaf_after == announced && setup->peer_deaf_after == sender);
    CHECK(setup && setup->first_rung == expected);
}

namespace {

// The answerer takes its ConnectAck job at this stream sample after a CONNECT at two seconds.
constexpr SampleTime kDataFrom = samplesFromMs(10'000);

void checkFailedChirp(SampleTime start, bool in_call) {
    auto settings = settingsFor("W1AW", 8);
    settings.trace_capacity = 8;
    Station station(settings);
    ReceiverGate::startSession(station.core, kPeriod);
    wire::Connect request{};
    request.caller = callsignOf("VE2ABC");
    request.waveform_mask = catalogWaveformMask(Band::Wide);
    request.forced_rung = RungCode{1};
    const session::Heard connect{.frame = {1, wire::hashCallsign(request.caller),
                                           wire::hashCallsign(settings.callsign), request},
                                 .band = settings.band,
                                 .start = samplesFromMs(2000),
                                 .samples = session::CallControl::longFrameSamples(settings.band)};
    CHECK(ReceiverGate::answer(station.core, connect, kDataFrom));

    const auto shape = rx::robustDataShape(*rungOfCode(request.forced_rung));
    rx::RxEvent failure{};
    failure.kind = rx::RxEventKind::FrameFailed;
    failure.modulation = shape.modulation;
    failure.code = shape.code;
    failure.evidence.start = start;
    failure.evidence.end = start + 2 * sync::sweepSpacingSamples(sync::kWideChirp) +
                           rx::frameSamples(Band::Wide, shape);
    failure.evidence.clock_ratio = 1.0;
    failure.last = true;
    const SampleTime at = failure.evidence.end + settings.decode_bound;
    CHECK(at > kDataFrom && settings.keying.input_latency > 0);
    ReceiverGate::deliver(station.core, failure, at);
    station.poll();
    CHECK(station.frames_heard.size() == 1);
    if (station.frames_heard.empty()) return;
    const auto& heard = station.frames_heard.front();
    CHECK(heard.frame_kind == failure.kind && heard.evidence.start == start && heard.at == at);

    std::array<CallTrace, 3> records{};
    const auto count = station.core.takeTraces(records);
    CHECK(!station.core.traceOverflowed());
    CHECK(count == (in_call ? 2U : 0U));
    if (!in_call || count != 2) return;
    CHECK(records[0].kind == TraceKind::MemberRead && records[0].read == TraceRead::Failed);
    CHECK(records[1].kind == TraceKind::Settled && records[1].failed == 1);
    CHECK(records[1].chirp_at == start - settings.keying.input_latency);
}

}  // namespace

ULTRA_TEST(aFailedChirpBeforeTheSetupIsHeardButNeverEntersTheCall) {
    // A longer idle read can finish after a later, shorter CONNECT.
    checkFailedChirp(samplesFromMs(1000), false);
    checkFailedChirp(kDataFrom - 1, false);
}

ULTRA_TEST(theFirstStreamSampleOfTheSetupBelongsToTheCall) {
    checkFailedChirp(kDataFrom, true);
}

}  // namespace ultra::engine
