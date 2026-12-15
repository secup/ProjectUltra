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
#include "phy/ofdm_evidence.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "session/call_control.hpp"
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
constexpr SampleTime kSecond = 48000;

StationSettings slowCaller() {
    StationSettings settings = slowToHear("VE2ABC", 1001);
    settings.data_rung = kFirst;
    return settings;
}

std::size_t payload(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(rung)));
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
    rx::AckReceiver reader(tx::kAckCode);
    const SampleTime sync = tx::ackSyncOfAudioStart(0);
    reader.expect({.from = sync,
                   .to = sync,
                   .cfo_hz = 0.0,
                   .accepts = [key](std::span<const std::uint8_t> block) {
                       return wire::ackAccepts(block, &key);
                   }});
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

    Call() {
        session::CallControl call(
            {.me = caller.callsign, .seed = caller.seed, .data_rung = kFirst});
        call.call(peer.callsign);
        seq = call.callSeq();
    }
};

// Read A's unaltered audio independently, including bursts that B will lose.
std::vector<rx::RxEvent> readBurst(const Call& call, std::span<const float> audio) {
    session::DataSetup setup{};
    setup.role = session::CallRole::Answerer;
    setup.first_rung = kFirst;
    setup.peer = call.from;
    setup.seq = call.seq;
    const DataReceiver data(setup, call.to);
    const auto shapes = stationShapes();
    rx::RobustReceiver reader(sync::kWideChirp, shapes, data.expectation().accepts);
    reader.setExpectation(data.expectation(), 0);
    std::vector<rx::RxEvent> heard;
    reader.push(audio, heard);
    reader.finish(heard);
    return heard;
}

enum class Loss : std::uint8_t { None, AfterChirp, DescriptorOnly };

struct Turn {
    RungCode sent;
    std::uint8_t epoch;
    RungCode command = kNoRung;
    bool lose_ack = false;
    Loss loss = Loss::None;
};

// Each successful window carries exactly one new interval per slot. Track
// bytes separately from seqs: an abandoned window consumes seqs but no bytes.
// An ACK lost on the return path leaves A due to send the same window again.
struct Stream {
    std::size_t bytes = 0;
    std::size_t next = 0;
    std::size_t receiver_next = 0;

    bool inspect(const Turn& turn, std::span<const rx::RxEvent> frames) {
        const std::size_t slots = dataWindow(turn.sent);
        if (frames.size() != slots + 1 || !frames.front().descriptor) return false;
        const auto& head = *frames.front().descriptor;
        CHECK(frames.front().evidence.chirp_order == sync::ChirpOrder::UpDown);
        CHECK(head.rung == turn.sent && head.move_epoch == turn.epoch);
        CHECK(head.frames == slots);
        // Every change here follows exactly one window of fresh seqs in that epoch.
        const std::size_t origin = turn.epoch * dataWindow(kFirst);
        CHECK(head.window_base == origin);
        const std::size_t first = std::max(origin, next);
        const std::size_t capacity = payload(turn.sent);
        for (std::size_t i = 0; i < slots; ++i) {
            const auto& event = frames[i + 1];
            if (event.kind != rx::RxEventKind::FrameDecoded ||
                event.info.size() != dataBlockBytes(turn.sent))
                return false;
            std::vector<std::uint8_t> content(wire::contentBytes(event.info.size()));
            wire::openInfoBlock(event.info, content);
            const auto frame = wire::parseData(content);
            if (!frame) return false;
            CHECK(frame->header.move_epoch == turn.epoch && frame->header.seq == first + i);
            CHECK(frame->header.offset == bytes + i * capacity);
            CHECK(frame->payload.size() == capacity);
        }
        if (turn.loss == Loss::None) receiver_next = first + slots;
        if (turn.loss == Loss::None && !turn.lose_ack) {
            bytes += slots * capacity;
            next = receiver_next;
        }
        return true;
    }
};

// We decoded A's original audio independently. B missed the descriptor and
// tried the settled QPSK shape. Even information above that code's rate
// cannot prove which rung was sent, including when both rungs use QPSK.
void checkUnproven(std::span<const StationEvent> members, RungCode sent) {
    CHECK(sent != kFirst);
    constexpr auto& kCodes = phy::kOfdmDataRungs;
    constexpr auto kIndex =
        static_cast<std::size_t>(std::ranges::find(kCodes, kFirst) - kCodes.begin());
    static_assert(kIndex < kCodes.size());
    constexpr auto& kSettled = *rungOfCode(kFirst);
    for (const auto& member : members) {
        CHECK(member.frame_kind == rx::RxEventKind::FrameFailed);
        CHECK(member.modulation == kSettled.modulation);
        const auto& data = member.evidence.data_evidence;
        CHECK(data.carriers == kDataOfdmGeometry.carriers);
        for (const double value : data.information.per_bit)
            CHECK(std::isfinite(value) && value >= 0.0 && value <= 1.0);
        CHECK(data.information.per_bit[kIndex] > kSettled.rate.value());
    }
}

struct Transfer {
    Call call;
    Stream stream;
    Station a{call.caller};
    Station b{call.peer};
    Air air{0, 1003, 1004};
    // One full window on the initial rung, then two at the new capacity.
    std::vector<std::uint8_t> file =
        fileOf(dataWindow(kFirst) * payload(kFirst) + 2 * dataWindow(kUp) * payload(kUp) -
                   link::kFileHeaderBytes,
               1005);

    bool start() {
        return a.core.sendFile(file) && a.core.call(call.peer.callsign) &&
               firstBurstStart(a, b, air) > 0 && a.sent == 1 && b.sent == 1;
    }

    bool burst(const Turn& turn) {
        if (!nextKey(a, b, air.noise_a)) return false;
        const auto shape = rx::ofdmDataShape(kDataOfdmGeometry, turn.sent);
        if (!shape) return false;
        const auto layout = tx::ofdmBurstLayout(shape->shape, dataWindow(turn.sent), true);
        const SampleTime end = a.sent_at.back();
        const SampleTime start = end - static_cast<SampleTime>(layout.total);
        if (start < kSecond || end > static_cast<SampleTime>(a.air.size())) return false;
        CHECK(start >= b.core.now() - b.keying.input_latency);
        const auto audio =
            std::span(a.air).subspan(static_cast<std::size_t>(start - kSecond),
                                     static_cast<std::size_t>(kSecond) + layout.total);
        if (!stream.inspect(turn, readBurst(call, audio))) return false;
        if (turn.loss != Loss::None) {
            const auto from =
                start + static_cast<SampleTime>(layout.lead + layout.places.anchor_samples);
            const auto to = turn.loss == Loss::AfterChirp
                                ? end
                                : from + static_cast<SampleTime>(layout.places.descriptor_samples);
            std::fill(a.air.begin() + from, a.air.begin() + to, 0.0F);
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
        const double span = static_cast<double>(chirpToEndSamples(rung));
        const SampleTime end = chirp + std::llround(span * head.evidence.clock_ratio);
        CHECK(start == link::replyNotBefore(end, announced));
        CHECK(start >= a.core.now() - a.keying.input_latency);
    }

    bool answer(const Turn& turn) {
        const auto before = b.frames_heard.size();
        if (!nextKey(b, a, air.noise_b)) return false;
        CHECK(b.frames_heard.size() == before + 1 + dataWindow(turn.sent));
        if (b.frames_heard.size() != before + 1 + dataWindow(turn.sent)) return false;
        const auto& head = b.frames_heard[before];
        CHECK(head.frame_kind == (turn.loss == Loss::None ? rx::RxEventKind::DescriptorDecoded
                                                          : rx::RxEventKind::DescriptorLost));
        if (turn.loss == Loss::DescriptorOnly)
            checkUnproven(std::span(b.frames_heard).subspan(before + 1), turn.sent);
        const SampleTime end = b.sent_at.back();
        const SampleTime start = end - tx::renderedAckSamples();
        if (start < 0 || end > static_cast<SampleTime>(b.air.size())) return false;
        checkTiming(head, start, turn.sent);
        auto audio = std::span(b.air).subspan(static_cast<std::size_t>(start),
                                              static_cast<std::size_t>(end - start));
        const auto key = wire::ackKey(wire::pairKey(call.to, call.from), call.seq);
        auto word = readAck(audio, key);
        CHECK(word.has_value());
        if (!word || word->type != wire::AckType::Ack) return false;
        CHECK(std::ranges::equal(audio, tx::renderAck(*word, key, call.peer.peak)));
        CHECK(word->move_epoch == (turn.loss == Loss::None ? turn.epoch : 0));
        CHECK(word->group == (stream.receiver_next & 0x3FU) && word->frame_mask == 0);
        word->rung = turn.command;
        const auto reply = tx::renderAck(*word, key, call.peer.peak);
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

void checkEpochCap(Loss loss) {
    static_assert(link::kMaxOpenEpochs == 4);
    const Turn turns[]{{kFirst, 0, kUp},
                       {kUp, 1, kBack, false, loss},
                       {kBack, 2, kUp, false, loss},
                       {kUp, 3, kBack, false, loss},
                       {kUp, 3},
                       {kUp, 3}};
    checkTurns(turns);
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
// Keep only the anchors so B's real ACKs cannot confirm a new epoch. The
// fourth change is refused. The next intact descriptor settles the third.
ULTRA_TEST(anOfdmSenderRefusesACommandPastTheEpochCap) {
    checkEpochCap(Loss::AfterChirp);
}

// Preserve the clean DATA while losing only the three descriptors. Each
// failed read has measurements, but none confirms the sender's new rung.
ULTRA_TEST(cleanOfdmMembersCanLookStrongAtAnUnprovenRung) {
    checkEpochCap(Loss::DescriptorOnly);
}

}  // namespace ultra::engine
