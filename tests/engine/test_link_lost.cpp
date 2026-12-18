// Link loss is measured between peer signal starts, even when a frame finishes much later.
// Replay a single-frame transfer over a silent gap (docs/design/engine.md, The data path).
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/turn_timing.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

using Event = StationEventKind;
enum class Side : std::uint8_t { Sender, Answerer };
enum class Arrival : std::uint8_t { AtLimit, OnePast };
constexpr SampleTime kSecond = samplesFromMs(1000);
constexpr SampleTime kStep = static_cast<SampleTime>(kPeriod);

StationSettings radio(Side side, RungCode rung) {
    const bool sender = side == Side::Sender;
    auto settings = sender ? settingsFor("VE2ABC", 13) : settingsFor("W1AW", 14);
    settings.data_rung = rung;
    // Put the tenth rung-one ACK window over the 180 s point. Each unanswered turn
    // adds both recovery times (2.8 s less the path's round trip, which the reply
    // window carries) to the burst, the reply window and the ACK.
    settings.keying.rx_recovery = sender ? 5 * kSecond / 2 - link::kRoundTrip : 3 * kSecond / 10;
    // The sender's decode takes longer than the peer's recovery. It keys on a period
    // boundary, so moving the ConnectAck one sample does not move the ACK search grid.
    if (sender) settings.decode_bound = kSecond / 3;
    settings.trace_capacity = 128;  // one file, at most ten turns
    CHECK(withinAnswerEnvelope(settings, kStep));
    return settings;
}

void call(StationCore& sender) {
    CHECK(sender.sendFile(fileOf(1, 4)));
    CHECK(sender.call(callsignOf("W1AW")));
}

// Equal taps place the chirp halfway between samples, away from the detector's floor
// boundary. The checks below use the actual receiver timestamps, including for the ACK.
void copySignal(const Station& peer, std::pair<SampleTime, SampleTime> span,
                std::span<float> capture, SampleTime start) {
    const auto last = start + (span.second - span.first) + 1;
    const bool fits = start >= 0 && last < static_cast<SampleTime>(capture.size());
    CHECK(fits);
    if (!fits) return;
    for (SampleTime t = span.first; t <= span.second; ++t) {
        const std::size_t i = static_cast<std::size_t>(start + t - span.first);
        const auto sample = static_cast<float>(kPathGain * peer.airAt(t) / 2);
        capture[i] += sample;
        capture[i + 1] += sample;
    }
}

// Hold decidedThrough before the deadline until the new DATA has decoded. A bare
// opposite-mark chirp two seconds earlier ends before the new chirp, but its slow
// read (10.24 s slot) stays open past the first rung-two member (5.12 s slot).
// Otherwise the timer can close the call before the late DATA reaches the engine.
void pendingRead(std::span<float> capture, SampleTime data_start) {
    const auto chirp = sync::dualChirp(sync::kWideChirp, kPathGain * StationSettings{}.peak,
                                       sync::ChirpOrder::DownUp);
    constexpr SampleTime kLead = 2 * kSecond;
    const bool fits = data_start >= kLead &&
                      data_start <= static_cast<SampleTime>(capture.size()) &&
                      static_cast<SampleTime>(chirp.size()) < kLead;
    CHECK(fits);
    if (!fits) return;
    std::ranges::copy(chirp, capture.subspan(static_cast<std::size_t>(data_start - kLead)).begin());
}

// Keep the original controls and first DATA or ACK. The retries of the one-frame
// file all carry the same bytes, so the original ACK can answer the last retry.
std::vector<float> recording(Side side, Arrival arrival, const StationSettings& settings) {
    Station a(radio(Side::Sender, settings.data_rung));
    Station b(radio(Side::Answerer, settings.data_rung));
    Air air{0, 51, 52, 0.0};
    call(a.core);
    CHECK(runUntil(a, b, air, 60.0, [&] { return b.sent == 2; }) > 0);
    CHECK(b.saw(Event::FileReceived));
    const auto& peer = side == Side::Sender ? b : a;
    const auto signals = transmissions(peer);
    CHECK(signals.size() == 2);
    if (signals.size() != 2) return {};
    const SampleTime late = arrival == Arrival::OnePast ? 1 : 0;
    // Align to a card period. The ACK receiver refines in 16-sample steps. Move the
    // earlier ConnectAck for its one-sample case and keep the ACK waveform fixed.
    const SampleTime anchor = (signals.front().first / kStep + 1) * kStep;
    const SampleTime first = anchor - (side == Side::Sender ? late : 0);
    const SampleTime second =
        anchor + kLinkLost + (side == Side::Sender ? -tx::ackSyncOfAudioStart(0) : late);
    // Allow one more exchange (under 30 s) for the decision and any reply to leave the air.
    const auto length = static_cast<std::size_t>(anchor + kLinkLost + 30 * kSecond);
    std::vector<float> capture(length);
    const SampleTime latency = settings.keying.input_latency;
    copySignal(peer, signals.front(), capture, first + latency);
    if (side == Side::Answerer) pendingRead(capture, second + latency);
    copySignal(peer, signals.back(), capture, second + latency);
    return capture;
}

struct Outcome {
    std::vector<SampleTime> starts;
    std::vector<TransferEnd> failures;
    int connected = 0;
    int disconnected = 0;
    int sent = 0;
    int received = 0;
    int answered = 0;
    int acks = 0;
    std::vector<TraceDisposition> decisions;
};

void observe(Outcome& out, const StationEvent& event, Side side) {
    if (event.kind == Event::Connected) ++out.connected;
    if (event.kind == Event::Disconnected) ++out.disconnected;
    if (event.kind == Event::FileSent) ++out.sent;
    if (event.kind == Event::FileReceived) ++out.received;
    if (event.kind == Event::TransferFailed) out.failures.push_back(event.transfer_end);
    if (event.kind == Event::AckHeard && event.ack_answered) ++out.answered;
    if ((event.kind == Event::FrameHeard || event.kind == Event::AckHeard) &&
        event.frame_kind == rx::RxEventKind::FrameDecoded) {
        // Rung two repeats the one frame. Every member reports the burst's start.
        if (out.starts.size() == 2) {
            CHECK(side == Side::Answerer && event.evidence.start == out.starts.back());
            return;
        }
        const bool expect_ack = side == Side::Sender && !out.starts.empty();
        CHECK(event.kind == (expect_ack ? Event::AckHeard : Event::FrameHeard));
        if (!out.starts.empty()) CHECK(out.connected == 1 && out.disconnected == 0);
        out.starts.push_back(event.evidence.start);
    }
}

Outcome replay(Side side, Arrival arrival) {
    const auto settings = radio(side, side == Side::Sender ? RungCode{1} : RungCode{2});
    const auto input = recording(side, arrival, settings);
    StationCore core(settings);
    if (side == Side::Sender) call(core);
    Outcome out;
    std::array<float, kPeriod> played{};
    std::array<StationEvent, 16> events{};
    for (std::size_t i = 0; i + kPeriod <= input.size(); i += kPeriod) {
        core.period(std::span(input).subspan(i, kPeriod), played);
        for (const auto& event : std::span(events).first(core.poll(events)))
            observe(out, event, side);
    }
    std::vector<CallTrace> traces(settings.trace_capacity);
    traces.resize(core.takeTraces(traces));
    CHECK(!core.traceOverflowed());
    for (const auto& trace : traces) {
        if (trace.kind == TraceKind::AckSent) ++out.acks;
        if (trace.kind == TraceKind::AckDisposition &&
            trace.disposition != TraceDisposition::Missed) {
            CHECK(trace.word_set);
            out.decisions.push_back(trace.disposition);
        }
    }
    CHECK(out.connected == 1);
    CHECK(out.starts.size() == 2);
    // Both reports include the same input latency. It cancels in the difference.
    const SampleTime gap = kLinkLost + (arrival == Arrival::OnePast ? 1 : 0);
    if (out.starts.size() == 2) CHECK(out.starts.back() - out.starts.front() == gap);
    std::vector<std::uint8_t> file;
    CHECK(core.takeFile(file) == (out.received == 1));
    if (out.received == 1) CHECK(file == fileOf(1, 4));
    return out;
}

// Sanitizers keep both expiry paths. Replaying the same 180 s gaps for equality doubles the cost.
bool checkEquality() {
    if (test::kSanitizerSized)
        std::puts("Deadline equality runs in full Release and Debug builds only.");
    return !test::kSanitizerSized;
}

}  // namespace

ULTRA_TEST(dataStartingAtTheLinkDeadlineStillDelivers) {
    if (!checkEquality()) return;
    const auto result = replay(Side::Answerer, Arrival::AtLimit);
    CHECK(result.received == 1 && result.acks == 1);
    CHECK(result.failures.empty() && result.disconnected == 0);
}

ULTRA_TEST(dataOneSamplePastTheLinkDeadlineCannotReviveTheCall) {
    const auto result = replay(Side::Answerer, Arrival::OnePast);
    CHECK(result.received == 0 && result.acks == 0);
    // No DATA before expiry means no transfer to fail.
    CHECK(result.failures.empty() && result.disconnected == 1);
}

ULTRA_TEST(anAckStartingAtTheLinkDeadlineStillAnswers) {
    if (!checkEquality()) return;
    const auto result = replay(Side::Sender, Arrival::AtLimit);
    CHECK(result.sent == 1 && result.answered == 1 && result.failures.empty());
    CHECK(result.decisions == std::vector<TraceDisposition>{TraceDisposition::Applied});
}

ULTRA_TEST(anAckOneSamplePastTheLinkDeadlineExpires) {
    const auto result = replay(Side::Sender, Arrival::OnePast);
    CHECK(result.sent == 0 && result.answered == 0 && result.disconnected == 1);
    CHECK(result.failures == std::vector<TransferEnd>{TransferEnd::LinkLost});
    CHECK(result.decisions == std::vector<TraceDisposition>{TraceDisposition::Expired});
}

}  // namespace ultra::engine
