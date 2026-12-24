// M5 S3. A two-frame file goes as a tail burst (link.md, The tail): its frames and copies of them,
// the floor's five slots. Exercise the descriptor, epoch guard and ACK timing through two inline
// stations: a receiver that hears the descriptor answers from the burst's own end, one that lost
// it reads all W places and answers from where W would have ended, and the sender hears both.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "fec/codec.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "link/turn_timing.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

// One file fits in two members. Rung 8 is the only 8PSK rung, distinct from
// the descriptor's QPSK even when all a station reports is the modulation.
constexpr SampleTime kSecond = samplesFromMs(1000);
constexpr RungCode kSettled{8};
enum class FirstBurst : std::uint8_t {
    LoseFirstCopy,
    FadeSecondCopy,
    LoseDescriptor,
    OtherEpoch,
    HangUpWithLostDescriptor,
};

// A's first job as another DATA epoch would send it, its members too far from that epoch's first to
// name it. Use the same call sequence and seal again, so B really
// decodes the members. A bad CRC proves nothing.
constexpr std::size_t kFarFrom = 40;
std::vector<float> otherEpochAudio(const StationSettings& a, const wire::Callsign& peer,
                                   const std::vector<std::uint8_t>& file) {
    session::CallControl call({.me = a.callsign, .seed = a.seed, .data_rung = kSettled});
    call.call(peer);
    const wire::StationHash me = wire::hashCallsign(a.callsign);
    session::DataSetup setup{};
    setup.role = session::DataRole::Sender;
    setup.peer = wire::hashCallsign(peer);
    setup.seq = call.callSeq();
    setup.first_rung = kSettled;
    setup.keys = call.keys();
    const auto stream = link_fixture::encodedFile(file);
    DataSender sender(setup, me, stream);
    std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job && job->frames.size() == kWideOfdmTailFloor);
    if (!job || job->frames.empty()) return {};

    std::vector<std::uint8_t> block(dataBlockBytes(Band::Wide, kSettled));
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    const auto pieces = link::cutRun(0, stream.bytes, wire::dataCapacityBytes(content.size()));
    CHECK(pieces.size() == 2);
    if (pieces.size() != 2) return {};
    const std::uint32_t key =
        wire::dataKey(wire::callPairKey(me, setup.peer, setup.keys.callee), setup.seq);
    const fec::Codec codec(rx::ofdmDataCode(*rungOfCode(kSettled)));
    std::vector<std::uint8_t> air(job->frames.front().air.size());
    const auto encode = [&](std::size_t piece, std::uint8_t epoch) {
        const auto seq = static_cast<std::uint16_t>(piece + (epoch == 0 ? 0 : kFarFrom));
        wire::packData({.seq = seq,
                        .offset = pieces[piece].offset,
                        .from_origin = wire::fromOrigin(seq, 0),
                        .move_epoch = epoch},
                       pieces[piece].bytes, content);
        wire::sealInfoBlock(content, key, block);
        codec.encode(block, air);
    };
    for (std::size_t slot = 0; slot < job->frames.size(); ++slot) {
        encode(slot % pieces.size(), 0);
        CHECK(job->frames[slot].air == air);
        encode(slot % pieces.size(), 1);
        job->frames[slot].air = air;
    }
    return tx::renderJob(*job, a.peak, 0);
}

struct FirstWindow {
    const tx::OfdmBurstLayout& layout;  // the tail burst A sent
    const tx::OfdmBurstLayout& full;    // the same with W members, as a lost descriptor reads it
    FirstBurst loss;
    SampleTime start;
    std::size_t before;  // B's frame count before the descriptor
    std::size_t slots;   // the tail floor of A's file
};

struct Erasure {
    SampleTime from;
    SampleTime to;
};

Erasure erasureOf(const FirstWindow& window) {
    const auto& places = window.layout.places;
    const SampleTime chirp = window.start + static_cast<SampleTime>(window.layout.lead);
    const auto member = [&](std::size_t i) {
        return chirp + static_cast<SampleTime>(places.memberStart(i));
    };
    if (window.loss == FirstBurst::LoseFirstCopy) return {member(0), member(1)};
    if (window.loss == FirstBurst::FadeSecondCopy) {
        // Keep the training pair and half the whole DATA symbols. Rung 8 codes at
        // rate 2/3, so the copy can be measured but has too few cells to decode.
        const auto stride = phy::symbolSamples(phy::kWideOfdm);
        const auto symbols = places.member_samples / stride - phy::kLtsSymbols;
        const auto kept = (phy::kLtsSymbols + symbols / 2) * stride;
        return {member(1) + static_cast<SampleTime>(kept), member(2)};
    }
    return {chirp + static_cast<SampleTime>(places.anchor_samples), member(0)};
}

// Change only samples B has yet to hear, after A rendered them. In the other-epoch
// case replace every member after the erased descriptor, leaving A at epoch zero.
void impairFirstBurst(Station& a, SampleTime heard, const FirstWindow& window,
                      const std::vector<float>& replacement) {
    const auto [from, to] = erasureOf(window);
    const SampleTime end = std::min(heard + static_cast<SampleTime>(kPeriod),
                                    window.start + static_cast<SampleTime>(window.layout.total));
    if (end <= from || heard >= end) return;
    CHECK(end <= static_cast<SampleTime>(a.air.size()));
    if (end > static_cast<SampleTime>(a.air.size())) return;
    for (SampleTime t = std::max(heard, from); t < end; ++t) {
        const auto i = static_cast<std::size_t>(t - window.start);
        if (t < to)
            a.air[static_cast<std::size_t>(t)] = 0.0F;
        else if (i < replacement.size())
            a.air[static_cast<std::size_t>(t)] = replacement[i];
    }
}

void checkFadedCopy(const StationEvent& previous, const StationEvent& faded,
                    const StationEvent& following) {
    const auto& data = faded.evidence.data_evidence;
    CHECK(data.carriers == phy::kWideOfdm.carriers);
    std::size_t cells = 0;
    for (const auto& bin : data.bins)
        cells += bin.coded;
    CHECK(cells == phy::kOfdmMemberCells);
    const auto& left = previous.evidence.data_evidence.information.per_bit;
    const auto& right = following.evidence.data_evidence.information.per_bit;
    for (std::size_t i = 0; i < data.information.per_bit.size(); ++i) {
        const double value = data.information.per_bit[i];
        CHECK(std::isfinite(value) && value >= 0.0 && value <= 1.0 && value < left[i] &&
              value < right[i]);
    }
}

// CONNECT and CONNECT_ACK announce the recovery rounded up to the next 10 ms.
SampleTime announcedBy(const Station& station) {
    constexpr SampleTime kTenMs = 480;
    const auto bound = audio::deafAfterBound(station.keying, kPeriod);
    return (bound + kTenMs - 1) / kTenMs * kTenMs;
}

void checkFirstAnswer(const Station& a, const Station& b, const FirstWindow& window) {
    const auto& layout = window.layout;
    const std::size_t n = layout.places.members;
    // Without its descriptor B reads all W places. Those past the tail are empty air.
    const bool first = window.loss == FirstBurst::LoseFirstCopy;
    const bool faded = window.loss == FirstBurst::FadeSecondCopy;
    const tx::OfdmBurstLayout& read = first || faded ? layout : window.full;
    const std::size_t w = read.places.members;
    const auto before = window.before;
    CHECK(a.answered == (window.loss == FirstBurst::HangUpWithLostDescriptor ? 0 : 1));
    CHECK(a.sent_at.size() == 2 && b.sent_at.size() == 2);
    CHECK(b.frames_heard.size() == before + 1 + w);
    if (a.sent_at.size() != 2 || b.sent_at.size() != 2 || b.frames_heard.size() != before + 1 + w)
        return;
    CHECK(a.sent_at.back() == window.start + static_cast<SampleTime>(layout.total));
    CHECK(a.data_frames_sent.back() == n && n == window.slots && n < window.full.places.members);
    const StationEvent& head = b.frames_heard[before];
    CHECK(head.frame_kind ==
          (first || faded ? rx::RxEventKind::DescriptorDecoded : rx::RxEventKind::DescriptorLost));
    CHECK(head.evidence.data_evidence.carriers == 0);
    CHECK(std::isnan(head.evidence.data_evidence.hard_evm_db));
    for (const double value : head.evidence.data_evidence.information.per_bit)
        CHECK(std::isnan(value));
    for (std::size_t k = 0; k < w; ++k) {
        const StationEvent& frame = b.frames_heard[before + 1 + k];
        CHECK(frame.modulation == Modulation::Psk8);
        CHECK(frame.evidence.start == head.evidence.start);
        CHECK(frame.evidence.end > b.frames_heard[before + k].evidence.end);
        const bool lost = (first && k == 0) || (faded && k == 1) || k >= n;
        CHECK(frame.frame_kind ==
              (lost ? rx::RxEventKind::FrameFailed : rx::RxEventKind::FrameDecoded));
    }
    if (faded) {
        CHECK(w >= 3);
        if (w >= 3)
            checkFadedCopy(b.frames_heard[before + 1], b.frames_heard[before + 2],
                           b.frames_heard[before + 3]);
    }
    // A's long recovery leaves B ready before key-up. Its ACK can start
    // exactly at the announced bound. Count the filter tail once, no precursor.
    const SampleTime chirp = head.evidence.start - b.keying.input_latency;
    const auto span = static_cast<double>(read.total - read.lead);
    const SampleTime end = chirp + std::llround(span * head.evidence.clock_ratio);
    CHECK(b.sent_at.back() - tx::ackShapeFor(Band::Wide, kSettled).rendered_samples ==
          link::replyNotBefore(end, announcedBy(a)));
}

// If A hangs up after key-down but before the DATA report, its sender is gone.
// In that case wait for B's ACK on the air.
void playFirstBurst(Station& a, Station& b, Air& air, const FirstWindow& window,
                    const std::vector<float>& replacement) {
    const bool held = window.loss == FirstBurst::HangUpWithLostDescriptor;
    if (held) {
        CHECK(a.sent == 1 && air.at > window.start);
        CHECK(a.core.hangUp());
    }
    const auto answered = [&] { return held ? b.sent >= 2 : a.saw(StationEventKind::AckHeard); };
    while (!answered() && air.at < window.start + 40 * kSecond) {
        impairFirstBurst(a, air.at - b.keying.input_latency, window, replacement);
        step(a, b, air, air.level);
    }
    checkFirstAnswer(a, b, window);
}

// The held Disconnect must clear the latest possible ACK, even when the one B actually
// keys is prompt. A lost descriptor can hold the receiver through all W places.
void checkHeldTail(const Station& a, const Station& b, const FirstWindow& window) {
    CHECK(a.count(StationEventKind::Disconnected) == 1);
    CHECK(b.count(StationEventKind::Disconnected) == 1);
    CHECK(!a.saw(StationEventKind::FileSent) && !a.saw(StationEventKind::AckHeard));
    CHECK(a.sent_at.size() == 3 && b.sent_at.size() == 3);
    if (a.sent_at.size() != 3 || b.sent_at.size() != 3) return;
    CHECK(a.timeOf(StationEventKind::Disconnected) < a.sent_at[1]);
    CHECK(a.controls_sent.size() == 2 &&
          a.controls_sent.back().control == session::ControlJob::Disconnect);
    CHECK(b.controls_sent.size() == 2 &&
          b.controls_sent.back().control == session::ControlJob::Ident);
    const auto end = window.start + static_cast<SampleTime>(window.full.total);
    const auto latest = link::replyWindow(end, announcedBy(a)).latest;
    const auto ack_end = latest + tx::ackShapeFor(Band::Wide, kSettled).rendered_samples;
    const auto earliest = link::replyNotBefore(ack_end, announcedBy(b));
    const auto code = tx::controlCode(tx::kControlModulation, wire::kShortContentBytes);
    const auto disconnect =
        tx::robustFrameSamples(Band::Wide, tx::kControlModulation, code.air_bits);
    CHECK(a.sent_at.back() ==
          earliest + disconnect + session::CallControl::longFrameSamples(Band::Wide));
    checkDisconnectWaitsForB(a, b, audio::deafAfterBound(b.keying, kPeriod));
}

// Every key-down reports its rung: the data bursts the settled one, the rest none. Every decoded
// descriptor reports the rung it announces, every other frame none (a run whose descriptor is
// erased decodes none).
void checkReportedRungs(const Station& a, const Station& b, bool descriptor_heard) {
    CHECK(a.rungs_sent.size() == a.data_frames_sent.size());
    for (std::size_t k = 0; k < a.rungs_sent.size(); ++k)
        CHECK(a.rungs_sent[k] == (a.data_frames_sent[k] > 0 ? kSettled : kNoRung));
    std::size_t descriptors = 0;
    for (const StationEvent& heard : b.frames_heard) {
        const bool descriptor = heard.frame_kind == rx::RxEventKind::DescriptorDecoded;
        descriptors += descriptor ? 1 : 0;
        CHECK(heard.data_rung == (descriptor ? kSettled : kNoRung));
    }
    CHECK((descriptors > 0) == descriptor_heard);
}

struct Seeds {
    std::uint64_t caller, answerer, noise_a, noise_b, file;
};

constexpr Seeds kSeeds{21, 22, 111, 112, 23};

// The OFDM filter's precursor can begin with exact zeros. Find the first audible
// period, then count back the PTT audio samples already played, including those
// zeros. The meter window covers only this burst, not the earlier Connect.
SampleTime firstLayoutStart(Station& a, Station& b, Air& air, SampleTime meter_window) {
    const SampleTime audible = firstBurstStart(a, b, air);
    CHECK(audible > 0);
    if (audible <= 0) return audible;
    CHECK(a.sent_at.size() == 1 && a.sent_at.front() <= air.at - meter_window);
    const auto played = std::llround(a.core.duty() * static_cast<double>(meter_window));
    CHECK(played > 0 && played < meter_window);
    const SampleTime start = air.at - played;
    CHECK(start > 0 && start <= audible);
    return start;
}

// A short call's file of `frames` data frames at the settled rung, the last one part full. At the
// lowest rung it needs more slots than its tail takes, so the tail stays shorter than W.
std::vector<std::uint8_t> fileOfFrames(std::size_t frames, std::uint64_t seed) {
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kSettled)));
    return fileOf(400 + (frames - 1) * payload, seed);
}

// The file is delivered once, and every key-down and decode reported its rung.
void checkDeliveredOnce(const Station& a, Station& b, const std::vector<std::uint8_t>& file,
                        bool descriptor_heard) {
    CHECK(a.count(StationEventKind::AckHeard) == a.answered);
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    checkReportedRungs(a, b, descriptor_heard);
}

void checkShortBurst(FirstBurst loss, Seeds seeds = kSeeds, std::size_t frames = 2) {
    StationSettings caller = slowToHear("VE2ABC", seeds.caller);
    caller.duty_window = kSecond;
    caller.data_rung = kSettled;
    StationSettings answerer = ofdmSettingsFor("W1AW", seeds.answerer, kSettled);
    answerer.keying.output_latency = 960;
    Station a(caller);
    Station b(answerer);
    Air air{0, seeds.noise_a, seeds.noise_b, 0.014};  // about 20 dB in 3 kHz (test_station_ofdm)
    const auto file = fileOfFrames(frames, seeds.file);
    const std::size_t slots = tailFloor(Band::Wide, kSettled, frames, sync::ChirpLength::Full);
    const auto shape = rx::ofdmDataShape(phy::kWideOfdm, kSettled);
    CHECK(shape.has_value());
    if (!shape) return;
    const std::size_t w =
        streamWindow(Band::Wide, kSettled, link_fixture::encodedFile(file).bytes.size());
    const auto layout = tx::ofdmBurstLayout(shape->shape, slots, true);
    const auto full = tx::ofdmBurstLayout(shape->shape, w, true);
    const bool foreign = loss == FirstBurst::OtherEpoch;
    std::vector<float> replacement;
    if (foreign) {
        replacement = otherEpochAudio(caller, answerer.callsign, file);
        CHECK(replacement.size() == layout.total);
        if (replacement.size() != layout.total) return;
    }
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(answerer.callsign));
    const SampleTime start = firstLayoutStart(a, b, air, caller.duty_window);
    if (start <= 0) return;
    const FirstWindow window{layout, full, loss, start, b.frames_heard.size(), slots};
    playFirstBurst(a, b, air, window, replacement);

    // An answered ACK at epoch zero with no progress means a retry. The
    // genuine epoch-zero burst must then deliver the same single file.
    CHECK(b.saw(StationEventKind::FileReceived) == !foreign);
    const bool held = loss == FirstBurst::HangUpWithLostDescriptor;
    CHECK(a.saw(StationEventKind::FileSent) == (!foreign && !held));
    CHECK(runUntil(a, b, air, 120.0, [&] {
              return a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(a.count(StationEventKind::TransferFailed) == (held ? 1 : 0) && b.failed_why.empty());
    if (held)
        checkHeldTail(a, b, window);
    else
        CHECK(a.count(StationEventKind::FileSent) == 1 && a.answered == (foreign ? 2 : 1));
    checkDeliveredOnce(a, b, file, loss != FirstBurst::LoseDescriptor && !held);
}

}  // namespace

ULTRA_TEST(aShortOfdmJobRepeatsThroughItsTail) {
    checkShortBurst(FirstBurst::LoseFirstCopy);
}

ULTRA_TEST(aFailedOfdmMemberStillReportsItsOwnDataReadings) {
    checkShortBurst(FirstBurst::FadeSecondCopy, {1011, 1012, 1013, 1014, 1015});
}

ULTRA_TEST(aLostDescriptorLeavesMembersAtTheSettledRung) {
    checkShortBurst(FirstBurst::LoseDescriptor);
    checkShortBurst(FirstBurst::LoseDescriptor, kSeeds, 1);
}

ULTRA_TEST(membersFarFromTheirOriginCannotMoveTheEpoch) {
    checkShortBurst(FirstBurst::OtherEpoch);
}

ULTRA_TEST(aHeldDisconnectClearsTheLateAckAfterALostDescriptor) {
    CHECK(kWideOfdmTailFloor < dataWindow(Band::Wide, kSettled));
    checkShortBurst(FirstBurst::HangUpWithLostDescriptor);
    checkShortBurst(FirstBurst::HangUpWithLostDescriptor, kSeeds, 1);
}

}  // namespace ultra::engine
