// The chirp and the demodulator measure different things. Feed exactly the same audio to
// the detector alone and to a receiver whose block check either accepts or refuses the frame.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::rx {
namespace {

std::vector<RxEvent> readFrame(const test::Heard& heard, const Acceptance& accepts) {
    constexpr std::array kShapes{test::kShortControl, test::kLongControl};
    RobustReceiver receiver(sync::kWideChirp, kShapes, accepts);
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    return events;
}

}  // namespace

ULTRA_TEST(onlyAnAcceptedRobustFrameReportsItsResidualCfo) {
    test::Transmission sent;
    const auto shape = test::kLongControl;
    test::appendFrame(sent, shape.modulation, shape.code, 1.0, 20);
    const test::Air path{.snr_db = -12.0, .dial_offset_hz = 0.0, .seed = 1};
    const test::Heard heard = test::overTheAir(sent.audio, path);
    sync::ChirpDetector detector(sync::kWideChirp, 1.0);
    std::vector<sync::ChirpDetection> found;
    detector.push(heard.audio, found);
    const auto accepted = readFrame(heard, test::sentBlocks(sent.infos));
    const auto refused =
        readFrame(heard, [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; });
    CHECK(found.size() == 1 && accepted.size() == 1 && refused.size() == 1);
    if (found.size() != 1 || accepted.size() != 1 || refused.size() != 1) return;
    const auto& good = accepted.front();
    const auto& bad = refused.front();
    CHECK(good.kind == RxEventKind::FrameDecoded && good.info == sent.infos.front());
    CHECK_NEAR(good.evidence.cfo_hz, path.dial_offset_hz, 0.1);
    CHECK(std::abs(good.evidence.cfo_hz - found.front().cfo_hz) > 1e-6);
    CHECK(bad.kind == RxEventKind::FrameFailed && bad.tried.size() == 2);
    CHECK(bad.evidence.start == found.front().start);
    CHECK_NEAR(bad.evidence.cfo_hz, found.front().cfo_hz, 1e-8);
    const auto best = std::ranges::max_element(bad.tried, {}, &ShapeReading::carrier_snr_db);
    CHECK(best != bad.tried.end() && best->code == bad.code &&
          best->carrier_snr_db == bad.evidence.carrier_snr_db);
}

}  // namespace ultra::rx
