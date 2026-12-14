// M5 S3. A single-frame file fills a whole OFDM window with copies. Exercise
// the descriptor, epoch guard and ACK timing through two inline stations.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "fec/codec.hpp"
#include "link/file_stream.hpp"
#include "link/turn_timing.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "tx/ack_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

// One file fits in a single member. Rung 8 is the only 8PSK rung, distinct from
// the descriptor's QPSK even when all a station reports is the modulation.
constexpr SampleTime kSecond = 48000;
constexpr RungCode kSettled{8};
enum class FirstBurst : std::uint8_t { LoseFirstCopy, LoseDescriptor, OtherEpoch };

// A's first job with only the DATA epoch changed. Use the same call sequence
// and seal again, so B really decodes the members. A bad CRC proves nothing.
std::vector<float> otherEpochAudio(const StationSettings& a, const wire::Callsign& peer,
                                   const std::vector<std::uint8_t>& file) {
    session::CallControl call({.me = a.callsign, .seed = a.seed, .data_rung = kSettled});
    call.call(peer);
    const wire::StationHash me = wire::hashCallsign(a.callsign);
    session::DataSetup setup{};
    setup.role = session::CallRole::Caller;
    setup.peer = wire::hashCallsign(peer);
    setup.seq = call.callSeq();
    setup.first_rung = kSettled;
    DataSender sender(setup, me, file);
    std::optional<tx::TxJob> job = sender.nextJob(0);
    CHECK(job && job->frames.size() == dataWindow(kSettled));
    if (!job || job->frames.empty()) return {};

    std::vector<std::uint8_t> block(dataBlockBytes(kSettled));
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    const auto pieces = link::cutFile(file, wire::dataCapacityBytes(content.size()));
    CHECK(pieces.size() == 1);
    if (pieces.size() != 1) return {};
    const std::uint32_t key = wire::dataKey(wire::pairKey(me, setup.peer), setup.seq);
    const fec::Codec codec(rx::ofdmDataCode(*rungOfCode(kSettled)));
    std::vector<std::uint8_t> air(job->frames.front().air.size());
    const auto encode = [&](std::uint8_t epoch) {
        wire::packData({.seq = 0, .offset = 0, .epoch_rebase = false, .move_epoch = epoch},
                       pieces.front().bytes, content);
        wire::sealInfoBlock(content, key, block);
        codec.encode(block, air);
    };
    encode(0);
    for (const tx::TxFrame& frame : job->frames)
        CHECK(frame.air == air);
    encode(1);
    for (tx::TxFrame& frame : job->frames)
        frame.air = air;
    return tx::renderJob(*job, a.peak, 0);
}

struct FirstWindow {
    const tx::OfdmBurstLayout& layout;
    FirstBurst loss;
    SampleTime start;
    std::size_t before;  // B's frame count before the descriptor
};

// Change only samples B has yet to hear, after A rendered them. Erase exactly
// the descriptor or the first copy. In the other-epoch case replace every
// member, through the rendered tail, leaving A's own sender at epoch zero.
void impairFirstBurst(Station& a, SampleTime heard, const FirstWindow& window,
                      const std::vector<float>& replacement) {
    const auto& places = window.layout.places;
    const SampleTime chirp = window.start + static_cast<SampleTime>(window.layout.lead);
    const SampleTime member = chirp + static_cast<SampleTime>(places.memberStart(0));
    const bool first = window.loss == FirstBurst::LoseFirstCopy;
    const SampleTime from = first ? member : chirp + static_cast<SampleTime>(places.anchor_samples);
    const SampleTime to = first ? member + static_cast<SampleTime>(places.member_samples) : member;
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

void checkFirstAnswer(const Station& a, const Station& b, const FirstWindow& window) {
    const auto& layout = window.layout;
    const std::size_t w = layout.places.members;
    const auto before = window.before;
    CHECK(a.answered == 1);
    CHECK(a.sent_at.size() == 2 && b.sent_at.size() == 2);
    CHECK(b.frames_heard.size() == before + 1 + w);
    if (a.sent_at.size() != 2 || b.sent_at.size() != 2 || b.frames_heard.size() != before + 1 + w)
        return;
    CHECK(a.sent_at.back() == window.start + static_cast<SampleTime>(layout.total));
    const StationEvent& head = b.frames_heard[before];
    const bool first = window.loss == FirstBurst::LoseFirstCopy;
    CHECK(head.frame_kind ==
          (first ? rx::RxEventKind::DescriptorDecoded : rx::RxEventKind::DescriptorLost));
    for (std::size_t k = 0; k < w; ++k) {
        const StationEvent& frame = b.frames_heard[before + 1 + k];
        CHECK(frame.modulation == Modulation::Psk8);
        CHECK(frame.evidence.start == head.evidence.start);
        CHECK(frame.evidence.end > b.frames_heard[before + k].evidence.end);
        CHECK(frame.frame_kind ==
              (first && k == 0 ? rx::RxEventKind::FrameFailed : rx::RxEventKind::FrameDecoded));
    }
    // A's long recovery leaves B ready before key-up. Its ACK can start
    // exactly at the announced bound. Count the filter tail once, no precursor.
    const SampleTime bound = audio::deafAfterBound(a.keying, kPeriod);
    constexpr SampleTime kTenMs = 480;
    const SampleTime announced = (bound + kTenMs - 1) / kTenMs * kTenMs;
    const SampleTime chirp = head.evidence.start - b.keying.input_latency;
    const auto span = static_cast<double>(layout.total - layout.lead);
    const SampleTime end = chirp + std::llround(span * head.evidence.clock_ratio);
    CHECK(b.sent_at.back() - tx::renderedAckSamples() == link::replyNotBefore(end, announced));
}

void checkShortBurst(FirstBurst loss) {
    StationSettings caller = slowToHear("VE2ABC", 21);
    caller.data_rung = kSettled;
    StationSettings answerer = ofdmSettingsFor("W1AW", 22, kSettled);
    answerer.keying.output_latency = 960;
    Station a(caller);
    Station b(answerer);
    Air air{0, 111, 112, 0.014};  // about 20 dB in 3 kHz (test_station_ofdm)
    const auto file = fileOf(67, 23);
    const auto shape = rx::ofdmDataShape(kDataOfdmGeometry, kSettled);
    CHECK(shape.has_value());
    if (!shape) return;
    const std::size_t w = dataWindow(kSettled);
    const auto layout = tx::ofdmBurstLayout(shape->shape, w, true);
    const bool foreign = loss == FirstBurst::OtherEpoch;
    std::vector<float> replacement;
    if (foreign) {
        replacement = otherEpochAudio(caller, answerer.callsign, file);
        CHECK(replacement.size() == layout.total);
        if (replacement.size() != layout.total) return;
    }
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(answerer.callsign));
    const SampleTime start = firstBurstStart(a, b, air);
    CHECK(start > 0);
    if (start <= 0) return;
    const FirstWindow window{layout, loss, start, b.frames_heard.size()};
    while (!a.saw(StationEventKind::AckHeard) && air.at < start + 40 * kSecond) {
        impairFirstBurst(a, air.at - b.keying.input_latency, window, replacement);
        step(a, b, air, air.level);
    }
    checkFirstAnswer(a, b, window);

    // An answered ACK at epoch zero with no progress means a retry. The
    // genuine epoch-zero burst must then deliver the same single file.
    CHECK(b.saw(StationEventKind::FileReceived) == !foreign);
    CHECK(a.saw(StationEventKind::FileSent) == !foreign);
    CHECK(runUntil(a, b, air, 120.0, [&] {
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(a.answered == (foreign ? 2 : 1));
    CHECK(a.count(StationEventKind::AckHeard) == a.answered);
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
}

}  // namespace

ULTRA_TEST(aShortOfdmJobRepeatsThroughTheFullWindow) {
    checkShortBurst(FirstBurst::LoseFirstCopy);
}

ULTRA_TEST(aLostDescriptorLeavesMembersAtTheSettledRung) {
    checkShortBurst(FirstBurst::LoseDescriptor);
}

ULTRA_TEST(membersAloneCannotMoveTheOfdmEpoch) {
    checkShortBurst(FirstBurst::OtherEpoch);
}

}  // namespace ultra::engine
