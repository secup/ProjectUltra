// A sender obeys an OFDM command on the air. Read each station's actual transmission,
// including the descriptor before any loss and the ACK before changing its rung.
// See docs/design/rate.md, When a command takes effect.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/turn_timing.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "session/call_control.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kFirst{5};
constexpr RungCode kUp{8};
constexpr RungCode kBack{6};
constexpr SampleTime kSecond = samplesFromMs(1000);

StationSettings slowCaller() {
    StationSettings settings = slowToHear("VE2ABC", 1001);
    settings.data_rung = kFirst;
    settings.trace_capacity = 4096;
    return settings;
}

std::size_t payload(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, rung)));
}

// A key-down at a time: while one station keys, the peer has nothing to send.
// This lets us read an ACK before A captures any of it. Check that the replying
// station never keys into the samples its peer already took as silence.
void periodOf(Station& s, const Station& peer, std::uint64_t& noise) {
    const SampleTime at = s.core.now();
    s.capture(peer, at, noise, kQuiet);
    s.transmit(at, s.core.period(s.heard, s.played));
    s.poll();
}

bool nextKey(Station& s, const Station& peer, std::uint64_t& noise) {
    const int sent = s.sent;
    const SampleTime limit = s.core.now() + kLinkLost;
    while (s.sent == sent && s.core.now() < limit && s.failed_why.empty())
        periodOf(s, peer, noise);
    return s.sent == sent + 1;
}

std::optional<wire::AckWord> readAck(std::span<const float> audio, std::uint32_t key) {
    rx::AckReceiver reader{Band::Wide};
    const SampleTime sync = tx::ackSyncOfAudioStart(0);
    reader.expect({.from = sync,
                   .to = sync,
                   .cfo_hz = 0.0,
                   .accepts = [key](std::span<const std::uint8_t> block,
                                    const fec::CodeSpec&) { return wire::ackAccepts(block, &key); },
                   .code = tx::ackShapeFor(Band::Wide, kNoRung).code});
    std::vector<rx::AckEvent> heard;
    reader.push(audio, heard);
    reader.push(std::vector<float>(static_cast<std::size_t>(reader.decisionLag())), heard);
    if (heard.size() != 1 || !heard.front().decoded) return std::nullopt;
    const auto& info = heard.front().info;
    if (info.size() != wire::kAckBlockBytes) return std::nullopt;
    return wire::openAck(std::span<const std::uint8_t, wire::kAckBlockBytes>(info));
}

struct Call {
    StationSettings caller = slowCaller();
    StationSettings peer = ofdmSettingsFor("W1AW", 1002);
    wire::StationHash from = wire::hashCallsign(caller.callsign);
    wire::StationHash to = wire::hashCallsign(peer.callsign);
    std::uint16_t seq = 0;
    session::CallKeys keys{};  // the caller's: its call's callee is W1AW

    Call() {
        session::CallControl call(
            {.me = caller.callsign, .seed = caller.seed, .data_rung = kFirst});
        call.call(peer.callsign);
        seq = call.callSeq();
        keys = call.keys();
    }
};

// Read A's unaltered audio independently, including bursts that B will lose.
std::vector<rx::RxEvent> readBurst(const Call& call, std::span<const float> audio,
                                   sync::ChirpLength chirp) {
    session::DataSetup setup{};
    setup.role = session::CallRole::Answerer;
    setup.first_rung = kFirst;
    setup.peer = call.from;
    setup.seq = call.seq;
    setup.keys = {call.keys.callee, call.keys.callee};  // W1AW answering its own call
    const DataReceiver data(setup, call.to);
    const auto shapes = stationShapes(Band::Wide);
    rx::RobustReceiver reader(Band::Wide, shapes, data.expectation().accepts, std::nullopt,
                              sync::chirpOf(Band::Wide, sync::ChirpLength::Short));
    auto expected = data.expectation();
    if (chirp == sync::ChirpLength::Short)  // A's own audio, no offset
        expected.short_chirp = sync::CfoPrior{.hz = 0.0, .bound_hz = 1.0, .certified = true};
    reader.setExpectation(expected, 0);
    std::vector<rx::RxEvent> heard;
    reader.push(audio, heard);
    reader.finish(heard);
    return heard;
}

struct Turn {
    RungCode sent;
    std::uint8_t epoch;
    RungCode command = kNoRung;
    bool lose_ack = false;
    bool lose_members = false;
};

// Each successful window carries exactly one new interval per slot. Track
// bytes separately from seqs: an abandoned window consumes seqs but no bytes.
// An ACK lost on the return path leaves A due to send the same window again.
struct Stream {
    std::size_t bytes = 0;
    std::size_t next = 0;
    std::size_t receiver_next = 0;

    bool inspect(const Turn& turn, std::span<const rx::RxEvent> frames) {
        const std::size_t slots = dataWindow(Band::Wide, turn.sent);
        if (frames.size() != slots + 1 || !frames.front().descriptor) return false;
        const auto& head = *frames.front().descriptor;
        CHECK(frames.front().evidence.chirp_order == sync::ChirpOrder::UpDown);
        CHECK(head.rung == turn.sent && head.move_epoch == turn.epoch);
        CHECK(head.frames == slots);
        // Every change here follows exactly one window of fresh seqs in that epoch.
        const std::size_t origin = turn.epoch * dataWindow(Band::Wide, kFirst);
        CHECK(head.window_base == origin);
        const std::size_t first = std::max(origin, next);
        const std::size_t capacity = payload(turn.sent);
        for (std::size_t i = 0; i < slots; ++i) {
            const auto& event = frames[i + 1];
            if (event.kind != rx::RxEventKind::FrameDecoded ||
                event.info.size() != dataBlockBytes(Band::Wide, turn.sent))
                return false;
            std::vector<std::uint8_t> content(wire::contentBytes(event.info.size()));
            wire::openInfoBlock(event.info, content);
            const auto frame = wire::parseData(content);
            if (!frame) return false;
            CHECK(frame->header.move_epoch == turn.epoch && frame->header.seq == first + i);
            CHECK(frame->header.offset == bytes + i * capacity);
            CHECK(frame->payload.size() == capacity);
        }
        if (!turn.lose_members) receiver_next = first + slots;
        if (!turn.lose_members && !turn.lose_ack) {
            bytes += slots * capacity;
            next = receiver_next;
        }
        return true;
    }
};

struct Transfer {
    Call call;
    Stream stream;
    Station a{call.caller};
    Station b{call.peer};
    Air air{0, 1003, 1004};
    // One full window on the initial rung, then two at the new capacity.
    std::vector<std::uint8_t> file =
        fileOf(dataWindow(Band::Wide, kFirst) * payload(kFirst) +
                   2 * dataWindow(Band::Wide, kUp) * payload(kUp) - link::kFileHeaderBytes,
               1005);

    bool start() {
        a.noise_floor = kNoClimbNoise;
        return a.core.sendFile(file) && a.core.call(call.peer.callsign) &&
               firstBurstStart(a, b, air) > 0 && a.sent == 1 && b.sent == 1;
    }

    bool burst(const Turn& turn) {
        if (!nextKey(a, b, air.noise_a)) return false;
        const auto shape = rx::ofdmDataShape(phy::kWideOfdm, turn.sent);
        if (!shape) return false;
        const auto chirps = takeDataChirps(a);
        CHECK(!chirps.empty());
        if (chirps.empty()) return false;
        const auto layout = tx::ofdmBurstLayout(shape->shape, dataWindow(Band::Wide, turn.sent),
                                                true, true, chirps.back());
        const SampleTime end = a.sent_at.back();
        const SampleTime start = end - static_cast<SampleTime>(layout.total);
        if (start < kSecond || end > static_cast<SampleTime>(a.air.size())) return false;
        CHECK(start >= b.core.now() - b.keying.input_latency);
        const auto audio =
            std::span(a.air).subspan(static_cast<std::size_t>(start - kSecond),
                                     static_cast<std::size_t>(kSecond) + layout.total);
        if (!stream.inspect(turn, readBurst(call, audio, chirps.back()))) return false;
        if (turn.lose_members) {
            const auto from =
                start + static_cast<SampleTime>(layout.lead + layout.places.memberStart(0));
            std::fill(a.air.begin() + from, a.air.begin() + end, 0.0F);
        }
        return true;
    }

    void checkTiming(const StationEvent& head, SampleTime start, RungCode rung) const {
        // The caller announces its deaf-after rounded up to 10 ms. Its 2 s recovery
        // leaves B time to key exactly at that bound, including after a lost descriptor.
        const SampleTime bound = audio::deafAfterBound(a.keying, kPeriod);
        constexpr SampleTime kTenMs = kSecond / 100;
        const SampleTime announced = (bound + kTenMs - 1) / kTenMs * kTenMs;
        const SampleTime chirp = head.evidence.start - b.keying.input_latency;
        const double span = static_cast<double>(chirpToEndSamples(
            Band::Wide, rung, dataWindow(Band::Wide, rung), head.evidence.chirp_length));
        const SampleTime end = chirp + std::llround(span * head.evidence.clock_ratio);
        CHECK(start == link::replyNotBefore(end, announced));
        CHECK(start >= a.core.now() - a.keying.input_latency);
    }

    bool answer(const Turn& turn) {
        const auto before = b.frames_heard.size();
        if (!nextKey(b, a, air.noise_b)) return false;
        CHECK(b.frames_heard.size() == before + 1 + dataWindow(Band::Wide, turn.sent));
        if (b.frames_heard.size() != before + 1 + dataWindow(Band::Wide, turn.sent)) return false;
        const auto& head = b.frames_heard[before];
        CHECK(head.frame_kind == rx::RxEventKind::DescriptorDecoded);
        const SampleTime end = b.sent_at.back();
        const SampleTime start = end - tx::ackShapeFor(Band::Wide, kNoRung).rendered_samples;
        if (start < 0 || end > static_cast<SampleTime>(b.air.size())) return false;
        checkTiming(head, start, turn.sent);
        auto audio = std::span(b.air).subspan(static_cast<std::size_t>(start),
                                              static_cast<std::size_t>(end - start));
        const auto key =
            wire::ackKey(wire::callPairKey(call.to, call.from, call.keys.callee), call.seq);
        auto word = readAck(audio, key);
        CHECK(word.has_value());
        if (!word || word->type != wire::AckType::Ack) return false;
        CHECK(std::ranges::equal(
            audio, tx::renderAck(Band::Wide, *word, key, tx::ackShapeFor(Band::Wide, kNoRung),
                                 call.peer.peak)));
        CHECK(word->move_epoch == turn.epoch && word->frame_mask == 0);
        if (turn.lose_members) {
            // B adopted the epoch from the descriptor; on the air its word becomes one that
            // confirms nothing (the old epoch, its next, no member), as a lost burst's would.
            CHECK(word->group == ((turn.epoch * dataWindow(Band::Wide, kFirst)) & 0x3FU));
            word->move_epoch = 0;
            word->group = stream.receiver_next & 0x3FU;
        } else {
            CHECK(word->group == (stream.receiver_next & 0x3FU));
        }
        word->rung = turn.command;
        const auto reply = tx::renderAck(Band::Wide, *word, key,
                                         tx::ackShapeFor(Band::Wide, kNoRung), call.peer.peak);
        if (reply.size() != audio.size()) return false;
        std::ranges::copy(reply, audio.begin());
        if (turn.lose_ack) std::ranges::fill(audio, 0.0F);
        return true;
    }

    void finish(int answers) {
        while (a.core.now() < b.core.now())
            periodOf(a, b, air.noise_a);
        air.at = a.core.now();
        CHECK(air.at == b.core.now());
        CHECK(runUntil(a, b, air, 120.0, [&] {
                  return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
              }) > 0.0);
        CHECK(a.answered == answers && a.failed_why.empty() && b.failed_why.empty());
        CHECK(stream.bytes == file.size() + link::kFileHeaderBytes);
        CHECK(b.count(StationEventKind::FileReceived) == 1);
        std::vector<std::uint8_t> received;
        CHECK(b.core.takeFile(received) && received == file);
        CHECK(!b.core.takeFile(received));
    }
};

void checkTurns(std::span<const Turn> turns) {
    Transfer transfer;
    const bool started = transfer.start();
    CHECK(started);
    if (!started) return;
    int answers = 0;
    for (const auto& turn : turns) {
        const bool sent = transfer.burst(turn);
        CHECK(sent);
        if (!sent) return;
        CHECK(transfer.a.answered == answers);
        const bool answered = transfer.answer(turn);
        CHECK(answered);
        if (!answered) return;
        if (!turn.lose_ack) ++answers;
    }
    transfer.finish(answers);
}

}  // namespace

// Inject commands on the air until the OFDM policy issues them. The lost ACK
// changes nothing. Only the command in B's next ACK reaches A.
ULTRA_TEST(aLostOfdmCommandMovesTheSenderOnlyOnTheRepeat) {
    const Turn turns[]{{kFirst, 0, kUp, true}, {kFirst, 0, kUp}, {kUp, 1}, {kUp, 1}};
    checkTurns(turns);
}

// Inject the repeated command on the air to exercise the sender independently
// of the policy. Its own rung must not open another epoch.
ULTRA_TEST(aRepeatedOfdmCommandRecutsOnlyOnce) {
    const Turn turns[]{{kFirst, 0, kUp}, {kUp, 1, kUp}, {kUp, 1}};
    checkTurns(turns);
}

// Inject commands on the air to reach the cap independently of the policy.
// Lose the members and replace B's words so no ACK confirms a new epoch. The
// fourth change is refused. The next intact burst settles the third.
ULTRA_TEST(anOfdmSenderRefusesACommandPastTheEpochCap) {
    static_assert(link::kMaxOpenEpochs == 4);
    const Turn turns[]{{kFirst, 0, kUp},
                       {kUp, 1, kBack, false, true},
                       {kBack, 2, kUp, false, true},
                       {kUp, 3, kBack, false, true},
                       {kUp, 3},
                       {kUp, 3}};
    checkTurns(turns);
}

}  // namespace ultra::engine
