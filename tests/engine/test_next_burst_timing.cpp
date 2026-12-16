// When a burst answers a tone ACK (link.md, The next burst's envelope).
// Use the actual on-air start and the receiver's sample clock, including the case
// where a weak sync makes the receiver wait for the entire listening window.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "link/turn_timing.hpp"
#include "phy/ack_tone.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/ack_receiver.hpp"
#include "tx/ack_tx.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kRung{5};
enum class Signal : std::uint8_t { Strong, Weak };

SampleTime announced(const Station& station) {
    const SampleTime bound = audio::deafAfterBound(station.keying, kPeriod);
    constexpr SampleTime kTenMs = 480;  // The Connect exchange rounds up to 10 ms.
    return (bound + kTenMs - 1) / kTenMs * kTenMs;
}

// A deep fade on the way back from B. About 41 dB down for the sync, recovering
// 6 dB for the coded word. Count from the first audible sample of B's answer.
// Change only the period just transmitted, before A captures it.
constexpr std::size_t kSync =
    tx::kAckLeadSamples + phy::kAckSyncSymbols * phy::kRobustSymbolSamples;
void fadeAck(Station& b, std::size_t& remaining) {
    for (float& sample : std::span(b.air).last(kPeriod)) {
        if (remaining == kSync && sample == 0.0F) continue;
        sample *= remaining > 0 ? 0.009F : 0.018F;
        if (remaining > 0) --remaining;
    }
}

// An ACK can be decided no later than its window's final sync start plus
// the on-air symbols and the receiver lag. Neither the TX tail nor the
// control step that delivers AckHeard is part of the receiver's decision.
SampleTime lastDecision(const Station& a) {
    const auto window = link::replyWindow(a.sent_at[1], announced(a));
    const auto last = tx::ackSyncOfAudioStart(window.latest) + a.keying.input_latency;
    const auto samples =
        static_cast<SampleTime>(phy::ackSamples(tx::ackShapeFor(kNoRung).code.air_bits));
    return last + samples + rx::AckReceiver().decisionLag();
}

struct AckTiming {
    SampleTime start;
    SampleTime at;
};

void checkTiming(const Station& a, const Station& b, AckTiming ack, const StationSettings& caller,
                 Signal signal) {
    const auto sync = ack.start - a.keying.input_latency;
    const auto end = sync + tx::ackShapeFor(kNoRung).sync_to_end;
    CHECK(std::abs(end - b.sent_at[1]) <= wire::kReplyGuard);
    const auto due = link::replyNotBefore(end, announced(b));
    const auto decision = lastDecision(a);
    // Inline reports the result after the capture period and the configured decode bound.
    constexpr auto kStep = static_cast<SampleTime>(kPeriod);
    const auto full = ((decision + kStep - 1) / kStep) * kStep + caller.decode_bound;
    const bool weak = signal == Signal::Weak;
    CHECK(weak ? ack.at == full : ack.at < full);
    CHECK(decision > due);
    // FrameSent is the exclusive end of the full burst, including the filter's precursor.
    // Its first sample can be zero. Check the air independently up to the chirp start.
    const auto end_of_burst = a.sent_at[2];
    const auto start = end_of_burst - fullBurstSamples(kRung);
    const auto keyed = transmissions(a);
    CHECK(keyed.size() >= 3);
    if (keyed.size() >= 3) {
        CHECK(keyed[2].first >= start);
        CHECK(keyed[2].first <= end_of_burst - chirpToEndSamples(kRung));
        CHECK(keyed[2].second < end_of_burst);
    }
    CHECK(start >= due);
    const auto spare = (weak ? decision : due) + wire::kMaxAnswerLateness - start;
    std::printf("PTT command %lld, %s ACK, next burst spare %lld samples\n",
                static_cast<long long>(caller.keying.command_latency), weak ? "weak" : "strong",
                static_cast<long long>(spare));
    CHECK(spare >= 0);
}

void checkTurn(const StationSettings& caller, Signal signal) {
    Station a(caller);
    Station b(ofdmSettingsFor("W1AW", 2, kRung));
    Air air{0, 11, 22, 0.014};  // Same clean forward path as aFileCrossesInOfdmBursts.
    const auto payload = wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(kRung)));
    const auto file = fileOf(payload * 20 - link::kFileHeaderBytes, 5);  // 13 + 7 members.
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    const auto limit = samplesFromSeconds(100.0);
    while (a.sent < 2 && air.at < limit)
        step(a, b, air, air.level);
    CHECK(a.sent == 2);
    if (a.sent != 2) return;

    // The same noise draw in both arms. With the fade the word still checks,
    // but the sync does not clear the early-decision bound.
    air.noise_a = 63;
    std::size_t remaining = kSync;
    while (!a.saw(StationEventKind::AckHeard) && air.at < limit) {
        step(a, b, air, air.level);
        if (signal == Signal::Weak) fadeAck(b, remaining);
    }
    CHECK(a.answered == 1 && a.sent == 2 && b.sent == 2);
    if (a.answered != 1 || a.sent != 2 || b.sent != 2) return;
    const auto heard = std::ranges::find_if(a.buffer, [&](const StationEvent& event) {
        return event.kind == StationEventKind::AckHeard && event.ack_answered &&
               event.at == a.timeOf(StationEventKind::AckHeard);
    });
    CHECK(heard != a.buffer.end());
    if (heard == a.buffer.end()) return;
    // runUntil can grow the event buffer. Save both times before advancing the air.
    const AckTiming ack{heard->evidence.start, heard->at};
    CHECK(runUntil(a, b, air, 200.0, [&] {
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(a.answered == 2 && a.count(StationEventKind::AckHeard) == 2);
    std::vector<std::uint8_t> delivered;
    CHECK(b.core.takeFile(delivered) && delivered == file);
    CHECK(a.sent_at.size() >= 3);
    if (a.sent_at.size() >= 3) checkTiming(a, b, ack, caller, signal);
}

}  // namespace

ULTRA_TEST(theBurstAfterAStrongOrWeakAckStartsWithinItsEnvelope) {
    const StationSettings caller = ofdmSettingsFor("VE2ABC", 1, kRung);
    StationSettings slow = caller;
    // 200 ms buffers, 500 ms PTT command and 30 ms T/R switch.
    slow.keying.input_latency = 9600;
    slow.keying.output_latency = 9600;
    slow.keying.command_latency = 24000;
    slow.keying.tx_delay = 1440;
    for (const auto signal : {Signal::Strong, Signal::Weak}) {
        checkTurn(caller, signal);
        checkTurn(slow, signal);
    }
}

}  // namespace ultra::engine
