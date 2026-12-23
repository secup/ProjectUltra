// A file through a fade on the robust ladder (docs/design/engine.md, The data path).
// Both stations decide from the audio. Only the simulated propagation and noise change.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "audio/playout.hpp"
#include "base/arq_limits.hpp"
#include "base/design_channel.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/transmitter.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

using sync::ChirpOrder;
constexpr RungCode kTop{3};
constexpr RungCode kFloor{1};

// The fade, PEP over noise in 3 kHz, where neither rung above the floor carries, two joined copies
// of a rung 2 frame included: joining gains 3 dB, and at -14.5 dB, where spread R3/7 decoded none
// of 90 alone (docs/design/rate.md, The curves), the second copy decodes and the call has no need
// of the floor. From -18 dB down B misses chirps the collisions below need.
constexpr double kFadeSnrDb = -17.0;

// Per turn, the burst, verdict and recut plus a member and acknowledgement per slot.
constexpr std::size_t kRecords = kMaxSends * (3 + 2 * link::kMaxWindow);

StationSettings robustSettings(const char* call, std::uint64_t seed) {
    StationSettings s = settingsFor(call, seed);
    s.data_rung = kTop;
    s.trace_capacity = kRecords;
    return s;
}

std::vector<CallTrace> records(Station& station) {
    CHECK(!station.core.traceOverflowed());
    std::vector<CallTrace> all(kRecords);
    all.resize(station.core.takeTraces(all));
    return all;
}

// Another radio at the same path gain, one 10 Hz tuning step high. Its chirp
// arrives a path delay later (ITU Poor's separation), plus its own filter delay.
// No stochastic taps on this path, so Random supplies no draws.
std::vector<float> interferingChirp(ChirpOrder order) {
    sim::Transmitter radio({});
    sim::PathConfig config;
    config.gain = kPathGain;
    config.dial_offset_hz = 10.0;
    sim::Path path(config, sim::Random(1));
    std::vector<float> audio =
        sync::dualChirp(sync::kWideChirp, radio.config().pep_amplitude, order);
    for (float& sample : audio)
        sample = path.step(radio.step(sample));
    const auto delay = static_cast<std::size_t>(samplesFromSeconds(kItuPoor.delay_s));
    audio.insert(audio.begin(), delay, 0.0F);
    return audio;
}

// Erased is the idealised worst case of perfect cancellation over both
// sweeps. Attenuated leaves the wanted signal 30 dB down across the band.
// Both isolate mark confusion from frequency-selective fading.
enum class SweepPath : std::uint8_t { Erased, Attenuated };

// Arrange a worst-case overlap. The foreign station keys at A's burst onset
// so its delayed chirp reaches B inside the wanted sweep window.
// Preserve the noise, B's monitor and A's payload, including its filter lead.
struct Collision {
    int turn;
    ChirpOrder heard;
    std::vector<float> wanted;
    std::vector<float> other;
    SampleTime start = -1;
    std::size_t pos = 0;
    bool matches = true;
    double lost_gain;

    Collision(int burst, ChirpOrder order, SweepPath path)
        : turn(burst),
          heard(order),
          wanted(sync::dualChirp(
              sync::kWideChirp, StationSettings{}.peak,
              order == ChirpOrder::UpDown ? ChirpOrder::DownUp : ChirpOrder::UpDown)),
          other(interferingChirp(order)),
          lost_gain(path == SweepPath::Erased ? kPathGain
                                              : kPathGain * (1.0 - amplitudeRatioFromDb(-30.0))) {
        wanted.resize(static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp) +
                                               sync::sweepSamples(sync::kWideChirp)));
    }

    void mix(const Station& a, Station& b, SampleTime at) {
        // The Connect is A's first key-down. Its retry-free handshake leaves
        // a.sent equal to the one-based DATA turn while that burst is playing.
        if (a.sent != turn || pos == other.size()) return;
        for (std::size_t i = 0; i < kPeriod && pos < other.size(); ++i) {
            const SampleTime t = at - b.keying.input_latency + static_cast<SampleTime>(i);
            const float sent = a.airAt(t);
            if (pos == 0 && sent == 0.0F) continue;
            if (pos == 0) start = t;
            if (pos < wanted.size()) matches = matches && sent == wanted[pos];
            const double lost = pos < wanted.size() ? lost_gain * sent : 0.0;
            b.heard[i] += static_cast<float>(other[pos] - lost);
            ++pos;
        }
    }

    void check(const Station& b, const std::vector<CallTrace>& received) const {
        CHECK(start >= 0 && pos == other.size() && matches);
        const auto end = start + static_cast<SampleTime>(other.size());
        CHECK(std::ranges::any_of(b.frames_heard, [&](const StationEvent& event) {
            const auto t = event.evidence.start - b.keying.input_latency;
            if (t < start || t >= end || event.evidence.chirp_order != heard) return false;
            return std::ranges::any_of(received, [t](const CallTrace& r) {
                return r.kind == TraceKind::Settled && r.chirp_at == t;
            });
        }));
    }
};

// A complete traversal must happen on the air. A pending command in the
// receiver or a move after the final member cannot establish it.
void checkTravel(const std::vector<CallTrace>& sent) {
    std::vector<RungCode> rungs;
    for (const auto& r : sent)
        if (r.kind == TraceKind::DataKeyDown) rungs.push_back(r.rung);
    CHECK(!rungs.empty() && rungs.front() == kTop);
    const auto bottom = std::ranges::find(rungs, kFloor);
    CHECK(bottom != rungs.end() && std::find(bottom, rungs.end(), kTop) != rungs.end());
    // Each frame spends at most one send per turn, even when it pads
    // the burst. Bound the whole short transfer, across rung changes.
    CHECK(rungs.size() < static_cast<std::size_t>(kMaxSends));
}

// Every ACK answers a burst B proved, a member decoded, or one read at the floor, the only rung
// whose end a lower rung cannot share (link.md, The reply must fit): in the fade no answer is
// timed from a rung A may have left, so the descent is A's own, two unheard windows a rung.
void checkAnswers(const std::vector<CallTrace>& received) {
    std::size_t acks = 0;
    for (const CallTrace& ack : received) {
        if (ack.kind != TraceKind::AckSent) continue;
        ++acks;
        const auto settled = std::ranges::find_if(received, [&](const CallTrace& r) {
            return r.kind == TraceKind::Settled && r.rx_burst == ack.rx_burst;
        });
        CHECK(settled != received.end() && (settled->count > 0 || settled->read_rung == kFloor));
    }
    CHECK(acks > 0);
}

void checkFile(Station& a, Station& b, const std::vector<std::uint8_t>& file,
               const std::vector<CallTrace>& received) {
    CHECK(a.failed_why.empty() && b.failed_why.empty());
    CHECK(a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected));
    CHECK(a.core.settled() && b.core.settled());
    CHECK(a.count(StationEventKind::FileSent) == 1);
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    std::size_t next = 0;
    for (const auto& r : received) {
        if (r.kind != TraceKind::Covered) continue;
        CHECK(r.offset == next && r.length > 0);
        next += r.length;
    }
    CHECK(next == file.size() + link::kFileHeaderBytes);
    std::vector<std::uint8_t> bytes;
    CHECK(b.core.takeFile(bytes) && bytes == file);
    CHECK(!b.core.takeFile(bytes));
}

// Station and file seeds 1, 2 and 5 keep the clean transfer's identity and data.
// Air seeds 11 and 22 pair the fade alone with both collisions. The second
// control (12 and 23) changes only the noise, as in the noisy transfer test.
// The fade lasts A's descent: two unheard windows at each rung above the floor.
constexpr int kDescent = 2 * link::kUnheardTurnsToStepDown;

void transfer(std::uint64_t seed, int faded_turns, Collision* collision = nullptr) {
    Station a(robustSettings("VE2ABC", 1));
    Station b(robustSettings("W1AW", 2));
    Air air{0, 11 + seed, 22 + seed};
    // A full window at the top and one more at the middle leave data to
    // transmit on the return climb, even if some members cross in the fade.
    const auto slots = dataWindow(Band::Wide, kTop) + dataWindow(Band::Wide, RungCode{2});
    const auto per_slot =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kTop)));
    const auto file = fileOf(slots * per_slot - link::kFileHeaderBytes, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (!a.saw(StationEventKind::Connected) && air.at < kLinkLost)
        step(a, b, air, kQuiet);
    CHECK(a.sent == 1 && a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected));
    // Watchdog only. Allow a full link timeout for the exchange and one
    // for a stranded peer. The trace bounds the sends independently.
    const auto limit = air.at + 2 * kLinkLost;
    const double fade = sim::noiseSigmaForSnr(kFadeSnrDb, kPathGain * StationSettings{}.peak);
    while (air.at < limit && a.sent <= kMaxSends + 1 && a.failed_why.empty() &&
           b.failed_why.empty()) {
        if (a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected) &&
            a.core.settled() && b.core.settled())
            break;
        // Raise the noise at both stations through the selected DATA key-downs.
        // Cut just the path back to A for the first reply in the loss cases.
        a.deaf_to_peer = collision != nullptr && !a.saw(StationEventKind::AckHeard);
        const double rms = a.sent <= faded_turns ? fade : kQuiet;
        a.capture(b, air.at, air.noise_a, rms);
        b.capture(a, air.at, air.noise_b, rms);
        if (collision) collision->mix(a, b, air.at);
        playCaptured(a, b, air);
    }
    const auto sent = records(a);
    const auto received = records(b);
    checkTravel(sent);
    checkAnswers(received);
    if (collision) collision->check(b, received);
    checkFile(a, b, file, received);
}

void falseStepDown(SweepPath path) {
    Collision collision(2, ChirpOrder::DownUp, path);
    transfer(0, kDescent, &collision);
}

void hiddenStepDown(SweepPath path) {
    Collision collision(3, ChirpOrder::UpDown, path);
    // B misreads the first changed mark, A's first burst at rung 2.
    transfer(0, kDescent, &collision);
}

constexpr RungCode kAcross{4};
// The crossing burst follows an applied ACK on a quiet path: behind the Short chirp it named.
constexpr sync::ChirpLength kAcrossChirp = sync::ChirpLength::Short;
SampleTime acrossChirpToEnd() {
    return chirpToEndSamples(Band::Wide, kAcross, dataWindow(Band::Wide, kAcross), kAcrossChirp);
}
// The first period of PTT audio fits inside the meter, the previous burst is outside it.
constexpr SampleTime kMeter = 2 * static_cast<SampleTime>(kPeriod);

std::size_t windowBytes(RungCode rung) {
    const auto content = wire::contentBytes(dataBlockBytes(Band::Wide, rung));
    return dataWindow(Band::Wide, rung) * wire::dataCapacityBytes(content);
}

// Turn two starts after A hears the crossing command. Count even the OFDM filter's leading
// zeros. Cut the forward path in the gap after both sweeps, before the descriptor's precursor.
SampleTime hearOnlySweeps(Station& a, Station& b, Air& air) {
    while ((a.answered == 0 || a.core.duty() == 0.0) && air.at < kLinkLost)
        step(a, b, air, kQuiet);
    CHECK(a.answered == 1 && a.sent == 2);
    const auto played = std::llround(a.core.duty() * static_cast<double>(kMeter));
    CHECK(played > 0 && played < kMeter);
    if (played <= 0 || played >= kMeter) return -1;
    const SampleTime start = air.at - played;
    const auto end = start + dataBurstSamples(Band::Wide, kAcross, dataWindow(Band::Wide, kAcross),
                                              true, kAcrossChirp);
    const auto chirp = end - acrossChirpToEnd();
    const auto& sweeps = sync::chirpOf(Band::Wide, kAcrossChirp);
    const auto spacing = sync::sweepSpacingSamples(sweeps);
    const auto cut = chirp + spacing + sync::sweepSamples(sweeps);
    while (air.at - b.keying.input_latency < cut)
        step(a, b, air, kQuiet);
    CHECK(air.at - b.keying.input_latency < start + 2 * spacing);
    b.deaf_to_peer = true;
    while (air.at - b.keying.input_latency < end)
        step(a, b, air, kQuiet);
    b.deaf_to_peer = false;
    return chirp;
}

void checkProbation(const std::vector<CallTrace>& sent, SampleTime chirp, link::PeerTiming timing) {
    std::vector<RungCode> path;
    std::vector<RungCode> moves;
    const auto end = chirp + acrossChirpToEnd();
    const auto window = link::replyWindow(end, timing.my_deaf_after);
    const auto ready = link::afterLatestAnswer(window, tx::ackShapeFor(kAcross).rendered_samples,
                                               timing.peer_deaf_after);
    bool missed = false;
    for (const auto& r : sent) {
        if (r.kind == TraceKind::Recut && r.flag) moves.push_back(r.rung);
        if (r.kind == TraceKind::AckDisposition && r.turn == 2) {
            CHECK(r.at >= window.latest);
            missed = !r.word_set && r.disposition == TraceDisposition::Missed;
        }
        if (r.kind != TraceKind::DataKeyDown) continue;
        path.push_back(r.rung);
        if (r.turn == 2) {
            CHECK(r.flag && r.anchor == TraceAnchor::Kept && r.epoch == 1);
            CHECK(r.chirp == kAcrossChirp && r.chirp_at == chirp && r.at == end);
            CHECK(r.count == dataWindow(Band::Wide, kAcross));
        }
        if (r.turn == 3) CHECK(r.chirp_at >= ready && r.epoch == 2);
    }
    CHECK(missed);
    CHECK((moves == std::vector{kAcross, kTop, kAcross}));
    CHECK((path == std::vector{kTop, kAcross, kTop, kTop, kAcross}));
}

void checkPendingCrossing(const Station& b, const std::vector<CallTrace>& received,
                          SampleTime chirp) {
    std::vector<RungCode> commands;
    bool lost = false;
    for (const auto& r : received) {
        if (r.kind == TraceKind::AckSent) {
            CHECK(r.rx_burst != 2);
            commands.push_back(r.word.rung);
        }
        if (r.kind != TraceKind::Settled || r.rx_burst != 2) continue;
        CHECK(r.read_rung == kAcross && r.rung == kNoRung);
        CHECK(r.count == 0 && r.failed == dataWindow(Band::Wide, kAcross));
        CHECK(std::abs(r.chirp_at - chirp) <= wire::kReplyGuard);
        lost = std::ranges::any_of(b.frames_heard, [&](const StationEvent& frame) {
            return frame.frame_kind == rx::RxEventKind::DescriptorLost &&
                   frame.evidence.chirp_order == ChirpOrder::DownUp &&
                   frame.evidence.start - b.keying.input_latency == r.chirp_at;
        });
    }
    CHECK(lost);
    // A strong return burst spends the first retry wait. The next one commands the climb.
    CHECK((commands == std::vector{kAcross, kNoRung, kAcross, kNoRung}));
}

}  // namespace

ULTRA_TEST(aFileFollowsTheFadeAcrossTwoRobustRungs) {
    const std::uint64_t seeds = test::kSanitizerSized ? 1 : 2;
    for (std::uint64_t seed = 0; seed < seeds; ++seed)
        transfer(seed, kDescent);
}

ULTRA_TEST(aForeignChirpFalselySignalsAStepDown) {
    falseStepDown(SweepPath::Erased);
}

ULTRA_TEST(aForeignChirpHidesAStepDown) {
    hiddenStepDown(SweepPath::Erased);
}

ULTRA_TEST(aWeakMarkFalselySignalsAStepDown) {
    falseStepDown(SweepPath::Attenuated);
}

ULTRA_TEST(aWeakMarkHidesAStepDown) {
    hiddenStepDown(SweepPath::Attenuated);
}

ULTRA_TEST(aCrossingHeardOnlyByItsSweepsWaitsOneReturnBurst) {
    auto caller = robustSettings("VE2ABC", 1);
    caller.duty_window = kMeter;
    Station a(caller);
    Station b(robustSettings("W1AW", 2));
    Air air{0, 11, 22};
    // A full first window on each side of the boundary avoids a second, late ACK window.
    const auto file = fileOf(windowBytes(kTop) + windowBytes(kAcross) - link::kFileHeaderBytes, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    const auto chirp = hearOnlySweeps(a, b, air);
    if (chirp < 0) return;
    const auto seconds = static_cast<double>(kLinkLost) / kSampleRateHz;
    CHECK(runUntil(a, b, air, seconds, [&] {
              return a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    const auto recovery = [](const Station& station) {
        return session::announcedDeafAfter(audio::deafAfterBound(station.keying, kPeriod));
    };
    checkProbation(records(a), chirp,
                   {.my_deaf_after = recovery(a), .peer_deaf_after = recovery(b)});
    const auto received = records(b);
    checkPendingCrossing(b, received, chirp);
    checkFile(a, b, file, received);
}

}  // namespace ultra::engine
