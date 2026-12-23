// A checked tone word occupies its span in the chirp receiver (rx.md, A decoded frame holds
// the channel). Drive both readers with the same samples, including a pending detection.

#include <algorithm>
#include <cstddef>
#include <span>
#include <vector>

#include "ack_air.hpp"
#include "air.hpp"
#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "phy/ack_tone.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

// The same chirp, with the ACK verdict already in or with the chirp found first.
std::vector<RxEvent> readFrames(const test::Transmission& sent, const test::Heard& heard,
                                const AckEvent& ack, bool pending) {
    RobustReceiver receiver(sync::kWideChirp, test::kControlShapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    std::span<const float> audio(heard.audio);
    if (pending) {
        const auto cut = static_cast<std::size_t>(ack.start + receiver.chirpReportLag() + 4800);
        CHECK(cut < audio.size());
        if (cut >= audio.size()) return {};
        receiver.push(audio.first(cut), events);
        CHECK(receiver.work().chirps > 0 && events.empty());
        audio = audio.subspan(cut);
    }
    receiver.noteAck(ack);
    receiver.push(audio, events);
    receiver.finish(events);
    return events;
}

}  // namespace

// A real dual chirp 10 dB below the tones ensures a detection independent of any particular word.
// A second, real control starts at the very end of the word.
ULTRA_TEST(onlyAnAcceptedAckClaimsTheChirpInsideItsTones) {
    const auto ack = test::ackAt(12000, 19);
    test::Transmission sent;
    sent.audio = ack.audio;
    sent.audio.resize(ack.start + phy::ackSamples(test::kAckCode.air_bits, Band::Wide));
    const auto chirp = sync::dualChirp(sync::kWideChirp, test::kPeak * 0.316);
    for (std::size_t i = 0; i < chirp.size(); ++i)
        sent.audio[ack.start + 2000 + i] += chirp[i];
    test::appendFrame(sent, Modulation::Spread, test::kShortControl.code, 0.0, 23);
    const auto heard = test::overTheAir(sent.audio, test::Air{});
    const auto accepted = test::receive(ack, heard);
    const auto refused = test::receiveAck(heard, test::sentBlocks(sent.infos));
    CHECK(accepted.size() == 1 && accepted.front().decoded);
    CHECK(refused.size() == 1 && !refused.front().decoded);
    if (accepted.empty() || refused.empty()) return;
    for (const bool pending : {false, true}) {
        const auto claimed = readFrames(sent, heard, accepted.front(), pending);
        CHECK(claimed.size() == 1 && claimed.front().info == sent.infos.front());
        auto unclaimed = readFrames(sent, heard, refused.front(), pending);
        CHECK(unclaimed.size() == 2);
        if (unclaimed.size() != 2) continue;
        // The shorter control can decode before the earlier chirp exhausts its longer shapes.
        std::ranges::sort(unclaimed, {}, [](const RxEvent& e) { return e.evidence.start; });
        CHECK(unclaimed[0].kind == RxEventKind::FrameFailed);
        CHECK(unclaimed[0].evidence.start > accepted.front().start &&
              unclaimed[0].evidence.start < accepted.front().end);
        CHECK(unclaimed[1].info == sent.infos.front());
    }
}

// The control starts first. Even with both sweeps overlapping the accepted ACK, its start
// precedes the sync and both messages can be read.
ULTRA_TEST(aControlStartingBeforeTheAckStillDecodes) {
    test::Transmission sent;
    test::appendFrame(sent, Modulation::Spread, test::kShortControl.code, 1.0, 23);
    const auto ack = test::ackAt(11168, 19);
    for (std::size_t i = 0; i < std::min(ack.audio.size(), sent.audio.size()); ++i)
        sent.audio[i] += 0.5F * ack.audio[i];
    const auto heard = test::overTheAir(sent.audio, test::Air{});
    const auto accepted = test::receive(ack, heard);
    CHECK(accepted.size() == 1 && accepted.front().decoded);
    if (accepted.empty()) return;
    const auto frames = readFrames(sent, heard, accepted.front(), true);
    CHECK(frames.size() == 1 && frames.front().info == sent.infos.front());
    CHECK(!frames.empty() && frames.front().evidence.start < accepted.front().start);
}

}  // namespace ultra::rx
