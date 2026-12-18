// An Ident reaches the link timer through control acceptance and session, even after
// the answerer has switched to a DATA expectation.
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr SampleTime kCard = static_cast<SampleTime>(kPeriod);
// Four separate turns inside the original timeout. Leave room for the ConnectAck
// and receiver recovery before the first Ident.
constexpr SampleTime kSpacing = kLinkLost / 4;

void put(std::span<float> recording, SampleTime at, const wire::Callsign& callee,
         const wire::ControlFrame& frame) {
    const auto encoded =
        tx::controlTxFrame(frame, tx::kControlModulation, std::nullopt, wire::callsignKey(callee));
    CHECK(encoded.has_value());
    if (!encoded) return;
    tx::TxJob job{};
    job.frames.push_back(*encoded);
    const auto audio = tx::renderJob(job, StationSettings{}.peak, 0);
    const auto slot =
        recording.subspan(static_cast<std::size_t>(at), static_cast<std::size_t>(kSpacing));
    CHECK(audio.size() < slot.size());
    if (audio.size() < slot.size()) std::ranges::copy(audio, slot.begin());
}

}  // namespace

ULTRA_TEST(onlyAnIdentOfTheLiveCallExtendsTheAnswerersDeadline) {
    const auto settings = settingsFor("W1AW", 14);
    const auto& callee = settings.callsign;
    const auto to = wire::hashCallsign(callee);
    const auto caller = callsignOf("VE2ABC");
    const auto from = wire::hashCallsign(caller);
    const auto other = callsignOf("VE3XYZ");
    wire::Connect connect{};
    connect.caller = caller;
    connect.waveform_mask = robustWaveformMask();
    std::vector<float> audio(static_cast<std::size_t>(kLinkLost + 2 * kSpacing));
    put(audio, kCard, callee, {1, from, to, connect});
    put(audio, kCard + kSpacing, callee, {1, from, to, wire::Ident{caller, callee}});
    // Public Idents with a different call sequence, then a different sender.
    put(audio, kCard + 2 * kSpacing, callee, {2, from, to, wire::Ident{caller, callee}});
    put(audio, kCard + 3 * kSpacing, callee,
        {1, wire::hashCallsign(other), to, wire::Ident{other, callee}});

    Station b(settings);
    for (std::size_t i = 0; i + kPeriod <= audio.size(); i += kPeriod) {
        b.core.period(std::span(audio).subspan(i, kPeriod), b.played);
        b.poll();
        if (b.saw(StationEventKind::Disconnected)) break;
    }
    CHECK(b.count(StationEventKind::Connected) == 1);
    CHECK(b.frames_heard.size() == 4);
    if (b.frames_heard.size() != 4) return;
    for (std::size_t i = 0; i < b.frames_heard.size(); ++i) {
        const auto& frame = b.frames_heard[i];
        const SampleTime slot = kCard + static_cast<SampleTime>(i) * kSpacing;
        CHECK(std::abs(frame.evidence.start - slot) <= sync::kChirpMargin);
        CHECK(frame.frame_kind ==
              (i == 3 ? rx::RxEventKind::FrameFailed : rx::RxEventKind::FrameDecoded));
    }
    // A silent call with no DATA ends in Disconnected, timestamped on the card
    // callback after the receiver decides the deadline and the inline hold clears.
    const SampleTime start = b.frames_heard[1].evidence.start;
    const SampleTime due = start - b.keying.input_latency + kLinkLost;
    const SampleTime lag = sync::ChirpDetector(sync::kWideChirp, 1.0).reportLag();
    const SampleTime ended = b.timeOf(StationEventKind::Disconnected);
    CHECK(b.count(StationEventKind::Disconnected) == 1);
    CHECK(ended > due);
    CHECK(ended <=
          due + b.keying.input_latency + lag + kReceiverStep + settings.decode_bound + kCard);
}

}  // namespace ultra::engine
