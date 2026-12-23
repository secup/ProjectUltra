// When a burst answers a tone ACK (link.md, The next burst's envelope).
// Use the actual on-air start and the receiver's sample clock, both for an ACK decided early, at
// its word's end, and for one decided at the window's latest: a foreign sync ahead of a faded ACK
// costs one refused decode, and the ACK is decided late (rx.md, Tone ACK).
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <span>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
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
enum class Decision : std::uint8_t { Early, Late };

SampleTime announced(const Station& station) {
    const SampleTime bound = audio::deafAfterBound(station.keying, kPeriod);
    constexpr SampleTime kTenMs = 480;  // The Connect exchange rounds up to 10 ms.
    return (bound + kTenMs - 1) / kTenMs * kTenMs;
}

// The late decision's air, in amplitude over B's ACK. Per symbol, a foreign station's sync S_f
// (a station's Costas symbols, no word: not an ACK), then B's faded ACK, its sync W_rs and its
// data W_rd. The foreign sync clears the early bound and is refused; B's sync is no new maximum
// (W_rs < S_f), so B's ACK is decided at the window's latest. There its timing must win the word:
// read from the foreign's start, the word holds the foreign sync and B's first 60 symbols,
// 12 S_f + 12 W_rs + 48 W_rd, against 12 W_rs + 60 W_rd from B's, so W_rd > S_f. B's data must not
// top the foreign sync at a chance alignment (2-3 Costas matches), 3 W_rd < 12 S_f. So
// S_f < W_rd < 4 S_f, at W_rd = 2 S_f, 3 dB inside both, and W_rs = S_f / 2.
constexpr double kForeign = 0.03;
constexpr double kAckSync = kForeign / std::numbers::sqrt2;  // W_rs = S_f / 2
constexpr double kAckData = kForeign * std::numbers::sqrt2;  // W_rd = 2 S_f
constexpr std::size_t kSync =
    tx::kAckLeadSamples + phy::kAckSyncSymbols * phy::kRobustSymbolSamples;

// B's answer, from its first audible sample, as the late decision's air carries it. Change only
// the period just transmitted, before A captures it.
void fadeAck(Station& b, std::size_t& remaining) {
    for (float& sample : std::span(b.air).last(kPeriod)) {
        if (remaining == kSync && sample == 0.0F) continue;
        sample *= static_cast<float>(remaining > 0 ? kAckSync : kAckData);
        if (remaining > 0) --remaining;
    }
}

// The foreign sync on B's path, from air time `from`, added to the period just transmitted.
void addForeign(Station& b, SampleTime from, std::span<const float> sync) {
    const auto first = static_cast<SampleTime>(b.air.size() - kPeriod);
    for (std::size_t i = 0; i < kPeriod; ++i) {
        const SampleTime k = first + static_cast<SampleTime>(i) - from;
        if (k >= 0 && k < static_cast<SampleTime>(sync.size()))
            b.air[b.air.size() - kPeriod + i] += sync[static_cast<std::size_t>(k)];
    }
}

// An ACK can be decided no later than its window's final sync start plus
// the on-air symbols and the receiver lag. Neither the TX tail nor the
// control step that delivers AckHeard is part of the receiver's decision.
SampleTime lastDecision(const Station& a) {
    const auto window = link::replyWindow(a.sent_at[1], announced(a));
    const auto last = tx::ackSyncOfAudioStart(window.latest) + a.keying.input_latency;
    const auto samples = static_cast<SampleTime>(
        phy::ackSamples(tx::ackShapeFor(Band::Wide, kNoRung).code.air_bits, Band::Wide));
    return last + samples + rx::AckReceiver(Band::Wide).decisionLag();
}

struct AckTiming {
    SampleTime start;
    SampleTime at;
};

void checkTiming(Station& a, const Station& b, AckTiming ack, const StationSettings& caller,
                 Decision decision_path) {
    const auto sync = ack.start - a.keying.input_latency;
    const auto end = sync + tx::ackShapeFor(Band::Wide, kNoRung).sync_to_end;
    CHECK(std::abs(end - b.sent_at[1]) <= wire::kReplyGuard);
    const auto due = link::replyNotBefore(end, announced(b));
    const auto decision = lastDecision(a);
    // Inline reports the result after the capture period and the configured decode bound.
    constexpr auto kStep = static_cast<SampleTime>(kPeriod);
    const auto full = ((decision + kStep - 1) / kStep) * kStep + caller.decode_bound;
    const bool late = decision_path == Decision::Late;
    CHECK(ack.at <= full);
    CHECK(decision > due);
    // FrameSent is the exclusive end of the burst, including the filter's precursor: the second
    // carries the 7 frames left, a tail (link.md, The tail), at its own slots. Its first sample
    // can be zero. Check the air independently up to the chirp start.
    const auto end_of_burst = a.sent_at[2];
    const std::size_t slots = a.data_frames_sent[2];
    CHECK(slots >= 7 && slots <= dataWindow(Band::Wide, kRung));
    const auto chirps = takeDataChirps(a);
    CHECK(chirps.size() == 2);
    if (chirps.size() != 2) return;
    const auto start =
        end_of_burst - dataBurstSamples(Band::Wide, kRung, slots, true, chirps.back());
    const auto keyed = transmissions(a);
    CHECK(keyed.size() >= 3);
    if (keyed.size() >= 3) {
        CHECK(keyed[2].first >= start);
        CHECK(keyed[2].first <=
              end_of_burst - chirpToEndSamples(Band::Wide, kRung, slots, chirps.back()));
        CHECK(keyed[2].second < end_of_burst);
    }
    CHECK(start >= due);
    const auto spare = (late ? decision : due) + wire::kMaxAnswerLateness - start;
    std::printf("PTT command %lld, %s ACK, next burst spare %lld samples\n",
                static_cast<long long>(caller.keying.command_latency), late ? "late" : "early",
                static_cast<long long>(spare));
    CHECK(spare >= 0);
}

// B decodes slowly (a declared bound of 0.6 s, within the envelope): its answer starts far enough
// into A's window for a foreign sync to come ahead of it.
StationSettings slowDecoder() {
    StationSettings settings = ofdmSettingsFor("W1AW", 2, kRung);
    settings.decode_bound = 28'800;
    return settings;
}

// The stream bytes one DATA frame at kRung carries.
std::size_t payloadBytes() {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
}

// With the call trace on: its key-downs name their chirps (takeDataChirps).
StationSettings traced(StationSettings settings) {
    settings.trace_capacity = 4096;
    return settings;
}

// A's first burst, its whole window, leaves the air; the path is clean after it.
bool sendFirstWindow(Station& a, Station& b, Air& air, SampleTime limit) {
    a.noise_floor = kNoClimbNoise;
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.sent < 2 && air.at < limit)
        step(a, b, air, air.level);
    a.noise_floor = 0.0;
    CHECK(a.sent == 2);
    if (a.sent != 2) return false;
    CHECK(a.data_frames_sent[1] == dataWindow(Band::Wide, kRung));
    return true;
}

void checkTurn(const StationSettings& caller, Decision decision_path) {
    Station a(traced(caller));
    const StationSettings answerer = slowDecoder();
    Station b(answerer);
    std::vector<float> foreign;
    phy::ackModulate({}, answerer.peak * kForeign, foreign, Band::Wide);
    Air air{0, 11, 22, 0.014};  // Same clean forward path as aFileCrossesInOfdmBursts.
    const auto payload = payloadBytes();
    const auto file = fileOf(payload * 20 - link::kFileHeaderBytes, 5);  // 13 + 7 members.
    CHECK(a.core.sendFile(file));
    const auto limit = samplesFromSeconds(100.0);
    if (!sendFirstWindow(a, b, air, limit)) return;

    // The same noise draw in both arms.
    air.noise_a = 63;
    std::size_t remaining = kSync;
    const SampleTime earliest =
        tx::ackSyncOfAudioStart(link::replyWindow(a.sent_at[1], announced(a)).earliest);
    while (!a.saw(StationEventKind::AckHeard) && air.at < limit) {
        step(a, b, air, air.level);
        if (decision_path == Decision::Early) continue;
        fadeAck(b, remaining);
        addForeign(b, earliest, foreign);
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
    // The receiver's path: at the word's end on its own, else one refused decode at the foreign
    // sync and the ACK at the window's latest.
    const bool late = decision_path == Decision::Late;
    CHECK(heard->ack_early == !late && heard->ack_attempts == (late ? 2U : 1U));
    CHECK(runUntil(a, b, air, 200.0, [&] {
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(a.answered == 2 && a.count(StationEventKind::AckHeard) == 2);
    std::vector<std::uint8_t> delivered;
    CHECK(b.core.takeFile(delivered) && delivered == file);
    CHECK(a.sent_at.size() >= 3);
    if (a.sent_at.size() >= 3) checkTiming(a, b, ack, caller, decision_path);
}

}  // namespace

ULTRA_TEST(theBurstAfterAnEarlyOrLateAckDecisionStartsWithinItsEnvelope) {
    const StationSettings caller = ofdmSettingsFor("VE2ABC", 1, kRung);
    StationSettings slow = caller;
    // 200 ms buffers, 500 ms PTT command and 30 ms T/R switch.
    slow.keying.input_latency = 9600;
    slow.keying.output_latency = 9600;
    slow.keying.command_latency = 24000;
    slow.keying.tx_delay = 1440;
    for (const auto decision_path : {Decision::Early, Decision::Late}) {
        checkTurn(caller, decision_path);
        checkTurn(slow, decision_path);
    }
}

}  // namespace ultra::engine
