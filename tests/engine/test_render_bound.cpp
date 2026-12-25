// The render allowance R (docs/design/engine.md, Turn timing): Inline holds a key-down's frames
// until its decision plus R, rounded up to a callback start; PTT keys at its usual edge, and a VOX
// lead-in grows to fill the wait.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

using station_pair::Air;
using station_pair::callsignOf;
using station_pair::kPeriod;
using station_pair::Station;

StationSettings withKeying(StationSettings settings, audio::KeyingMethod method,
                           SampleTime render) {
    settings.render_bound = render;
    if (method == audio::KeyingMethod::Vox) {
        settings.keying = audio::KeyingTiming{};
        settings.keying.method = audio::KeyingMethod::Vox;
        settings.keying.input_latency = static_cast<SampleTime>(kPeriod);
        settings.keying.vox_attack = 2400;
        settings.keying.vox_hang = 4800;
        settings.keying.rx_recovery = 960;
    }
    return settings;
}

struct Answer {
    SampleTime keyed = -1;      // the answerer's first audible sample on the air
    SampleTime frame_end = -1;  // its ConnectAck's end on the air (FrameSent)
    std::size_t audible = 0;    // its audible samples up to the call's connection
};

// A calls B, whose render bound is `render`; B's answer as it reached the air.
Answer answerWith(audio::KeyingMethod method, SampleTime render) {
    Station a(withKeying(station_pair::settingsFor("VE2ABC", 1), method, 0));
    Station b(withKeying(station_pair::settingsFor("W1AW", 2), method, render));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22};
    const double took =
        station_pair::runUntil(a, b, air, 40.0, [&] { return a.saw(StationEventKind::Connected); });
    CHECK(took > 0.0);
    Answer answer;
    const auto spans = station_pair::transmissions(b);
    if (!spans.empty()) answer.keyed = spans.front().first;
    if (!b.sent_at.empty()) answer.frame_end = b.sent_at.front();
    answer.audible = static_cast<std::size_t>(
        std::count_if(b.air.begin(), b.air.end(), [](float x) { return x != 0.0F; }));
    return answer;
}

// R rounded up to a callback start, less what the key-up already takes: how much later the
// frames start than they would at R = 0, when they key at once.
SampleTime excess(SampleTime render, SampleTime key_up) {
    const auto period = static_cast<SampleTime>(kPeriod);
    return std::max<SampleTime>(0, (render + period - 1) / period * period - key_up);
}

constexpr SampleTime kRenders[] = {480, 720, 2880, 3000, 5000};

}  // namespace

// PTT keys at its usual edge; the answer's frames wait for the render where it is the longer.
ULTRA_TEST(aRenderBoundDelaysTheAnswerByItsExcessOverTheKeyUp) {
    const Answer base = answerWith(audio::KeyingMethod::Ptt, 0);
    // The station's PTT lead: command 240 and relay 480, no output latency.
    constexpr SampleTime kKeyLead = 720;
    for (const SampleTime render : kRenders) {
        const Answer late = answerWith(audio::KeyingMethod::Ptt, render);
        CHECK(late.keyed - base.keyed == excess(render, kKeyLead));
        CHECK(late.frame_end - base.frame_end == excess(render, kKeyLead));
    }
}

// The absolute boundary (one card clock): the Connect's capture period starts at s, control
// decides at the first callback start t >= s + D, and the answer's frames start at t + ceil(R/P)P.
// Rounding D and R apart is what the fractional pair pins: ceil((D + R)/P)P would give 5760.
ULTRA_TEST(theAnswerStartsAtTheDecodeAndTheRenderEachRoundedToACallback) {
    struct Edge {
        SampleTime decode;
        SampleTime render;
        SampleTime frames_from_capture;
    };
    std::optional<SampleTime> origin;
    for (const Edge edge : {Edge{4800, 960, 5760}, Edge{4801, 481, 6240}}) {
        Station a(station_pair::settingsFor("VE2ABC", 1));
        StationSettings answerer =
            withKeying(station_pair::settingsFor("W1AW", 2), audio::KeyingMethod::Ptt, edge.render);
        answerer.decode_bound = edge.decode;
        Station b(answerer);
        CHECK(a.core.call(callsignOf("W1AW")));
        Air air{0, 11, 22};
        CHECK(station_pair::runUntil(a, b, air, 40.0,
                                     [&] { return a.saw(StationEventKind::Connected); }) > 0.0);
        const auto decoded = std::find_if(
            b.frames_heard.begin(), b.frames_heard.end(),
            [](const StationEvent& e) { return e.frame_kind == rx::RxEventKind::FrameDecoded; });
        CHECK(decoded != b.frames_heard.end() && !b.sent_at.empty());
        if (decoded == b.frames_heard.end() || b.sent_at.empty()) continue;
        const SampleTime period = static_cast<SampleTime>(kPeriod);
        // The release is stamped the decode bound after the capture period's end.
        const SampleTime capture = decoded->at - edge.decode - period;
        CHECK(capture % period == 0);
        if (origin) CHECK(capture == *origin);
        origin = capture;
        const SampleTime length = tx::robustFrameSamples(
            Band::Wide, decoded->modulation,
            tx::controlCode(decoded->modulation, wire::kLongContentBytes).air_bits);
        CHECK(b.sent_at.front() - length - capture == edge.frames_from_capture);
    }
}

// VOX keys on its lead-in as before; where the render is the longer the tone lasts until the
// frames are ready, without a gap: every added sample is audible.
ULTRA_TEST(aVoxLeadInLastsUntilTheFramesAreReady) {
    const Answer base = answerWith(audio::KeyingMethod::Vox, 0);
    constexpr SampleTime kLeadIn = 2400 + 480;  // the attack and the margin
    for (const SampleTime render : kRenders) {
        const Answer late = answerWith(audio::KeyingMethod::Vox, render);
        const SampleTime wait = excess(render, kLeadIn);
        CHECK(late.keyed == base.keyed);
        CHECK(late.frame_end - base.frame_end == wait);
        CHECK(late.audible - base.audible == static_cast<std::size_t>(wait));
    }
}

namespace {

// The slowest station's 500 ms VOX attack, with the longest render the envelope allows it: the
// longest lead-in any key-down can carry (engine.md, Turn timing).
StationSettings longestLead(StationSettings settings) {
    settings = withKeying(settings, audio::KeyingMethod::Vox, 0);
    settings.keying.vox_attack = 24000;
    const SampleTime key_up = tx::voxLeadInSamples(settings.keying.vox_attack);
    const auto period = static_cast<SampleTime>(kPeriod);
    settings.render_bound =
        session::kMaxAnswerLateness - (answerLateness(settings, period) - key_up);
    CHECK(validStationSettings(settings, period));
    StationSettings beyond = settings;
    ++beyond.render_bound;
    CHECK(!validStationSettings(beyond, period));
    return settings;
}

// Frames and descriptors the station heard and could not read: what a tone taken for a chirp
// gives.
std::size_t failedFrames(const Station& station) {
    return static_cast<std::size_t>(std::count_if(
        station.frames_heard.begin(), station.frames_heard.end(), [](const StationEvent& e) {
            return e.frame_kind == rx::RxEventKind::FrameFailed ||
                   e.frame_kind == rx::RxEventKind::DescriptorLost;
        }));
}

}  // namespace

// Every key-down of a transfer carries the longest lead-in, both ways: the sender's bursts into a
// receiver waiting for a burst, the receiver's tone ACKs into a sender waiting for its ACK. The
// tone alone is no frame and no ACK word, carrier sense lets each turn go, and every burst and
// ACK after it is heard: the transfer completes as a transfer without the lead does.
ULTRA_TEST(theLongestVoxLeadInIsHeardAsNothingBothWays) {
    for (const RungCode rung : {RungCode{1}, RungCode{5}}) {  // robust, then OFDM bursts
        Station a(longestLead(station_pair::ofdmSettingsFor("VE2ABC", 1, rung)));
        Station b(longestLead(station_pair::ofdmSettingsFor("W1AW", 2, rung)));
        const std::vector<std::uint8_t> file = station_pair::fileOf(150, 5);
        CHECK(a.core.sendFile(file));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(station_pair::run(a, b, 600.0) > 0.0);
        CHECK(a.saw(StationEventKind::FileSent) && !a.saw(StationEventKind::TransferFailed));
        std::vector<std::uint8_t> received;
        CHECK(b.saw(StationEventKind::FileReceived) && b.core.takeFile(received) &&
              received == file);
        // One verdict per ACK window, every one answered: B keyed its ConnectAck, one ACK a burst
        // and, having keyed ACKs, its Ident after A's Disconnect; A heard each ACK.
        const std::ptrdiff_t acks = a.count(StationEventKind::AckHeard);
        CHECK(acks >= 1 && acks == a.answered && acks == b.sent - 2);
        CHECK(!b.controls_sent.empty() &&
              b.controls_sent.back().control == session::ControlJob::Ident);
        // No frame heard that failed: no tone was taken for a chirp.
        CHECK(failedFrames(a) == 0 && failedFrames(b) == 0);
    }
}

// Short OFDM bursts give the receiver less time to release the chirp's control hypotheses.
// Fill the tail with one through five distinct frames and let the caller choose its copies.
// A late first ACK must fail here even if a retry could deliver the file.
ULTRA_TEST(shortOfdmBurstsMeetTheReplyWindowAtTheLongestVoxLead) {
    constexpr RungCode kRung{5};
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kRung)));
    const auto caller = longestLead(station_pair::ofdmSettingsFor("VE2ABC", 1, kRung));
    const auto peer = longestLead(station_pair::ofdmSettingsFor("W1AW", 2, kRung));
    const auto deaf = session::announcedDeafAfter(audio::deafAfterBound(caller.keying, kPeriod));
    const auto full = dataWindow(Band::Wide, kRung);
    for (std::size_t frames = 1; frames <= kWideOfdmTailFloor; ++frames) {
        Station a(caller);
        Station b(peer);
        const auto file = station_pair::fileOf(frames * payload - link::kFileHeaderBytes, 5);
        const auto price = link::deliveryCost(
            frames * payload, senderRungs(Band::Wide, kRung), full, {deaf, deaf},
            {.full_turn = turnSamples(Band::Wide, kRung, deaf, deaf), .member_loss = 0.0});
        const auto slots = price.last_slots;
        CHECK(price.rounds == 1 && slots < full);
        CHECK(frames == 1 ? slots == kWideOfdmLastFrameFloor : slots >= kWideOfdmTailFloor);
        CHECK(a.core.sendFile(file) && a.core.call(peer.callsign));
        CHECK(station_pair::run(a, b, 300.0) > 0.0);
        std::vector<std::uint8_t> received;
        CHECK(a.saw(StationEventKind::FileSent) && b.core.takeFile(received) && received == file);
        CHECK(a.count(StationEventKind::AckHeard) == 1 && a.answered == 1);
        CHECK(a.core.underruns() == 0 && b.core.underruns() == 0);
        // Each station keys setup, its one DATA or ACK, and teardown.
        CHECK(a.sent_at.size() == 3 && b.sent_at.size() == 3);
        if (a.sent_at.size() != 3 || b.sent_at.size() != 3) continue;
        CHECK(a.data_frames_sent[1] == slots && a.rungs_sent[1] == kRung);
        const auto window = link::replyWindow(a.sent_at[1], deaf);
        const auto start = b.sent_at[1] - tx::ackShapeFor(Band::Wide, kRung).rendered_samples;
        CHECK(window.earliest <= start && start <= window.latest);
        // On this zero-path link the propagation allowance cannot hide a late receiver.
        const auto head = std::ranges::find(b.frames_heard, rx::RxEventKind::DescriptorDecoded,
                                            &StationEvent::frame_kind);
        CHECK(head != b.frames_heard.end());
        if (head == b.frames_heard.end()) continue;
        CHECK(head->data_frames == slots && head->data_rung == kRung);
        const auto chirp = anchorStart(head->evidence, Band::Wide) - b.keying.input_latency;
        const auto span = heardChirpToEnd(Band::Wide, kRung, slots, head->evidence.clock_ratio);
        const auto due = link::replyNotBefore(chirp + span, deaf);
        CHECK(due <= start && start <= due + session::kMaxAnswerLateness);
    }
}

// The output cannot be quicker than at once.
ULTRA_TEST(theOutputsSpreadIsWithinItsLatency) {
    StationSettings spread = station_pair::settingsFor("W1AW", 1);
    spread.keying.output_spread = spread.keying.output_latency;
    CHECK(validStationSettings(spread, station_pair::kPeriod));
    spread.keying.output_spread += 1;
    CHECK(!validStationSettings(spread, station_pair::kPeriod));
}

}  // namespace ultra::engine
