#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

#include "rx/robust_receiver.hpp"

namespace ultra::rx {

void RobustReceiver::setExpectation(Expectation expected, SampleTime from) {
    // A new epoch: a reception refused under the earlier acceptance belongs to an exchange that
    // ended, and joined with a frame of the next it adds only what their structure shares
    // (docs/design/rx.md). Receptions join only within an epoch.
    // A burst keeps kHeldCopies per place of its window, under either chirp order and at any shape
    // it may come in (Codex on #133: a DownUp burst sized by the UpDown one pushed each member's
    // copy out before its retry).
    assert(burstsAreShapes(expected));  // a burst of no shape the receiver reads is never read
    const auto ofdm = prepareOfdmBurst(expected.ofdm_burst, geometry_);
    const std::size_t epoch = next_epoch_++;
    std::size_t members = 1;
    for (const std::optional<BurstExpectation>& burst : {expected.burst, expected.down_up_burst})
        if (burst) members = std::max(members, burst->members);
    for (const BurstExpectation& burst : expected.other_bursts)
        members = std::max(members, burst.members);
    if (members > 1) combiner_.setCapacity(epoch, CopyCombiner::kHeldCopies * members);
    std::erase_if(expected.known, [](const KnownBlock& known) {
        return std::ranges::all_of(known.mask, [](std::uint8_t byte) { return byte == 0xFF; });
    });
    for (Candidate& candidate : candidates_) {
        if (candidate.chirp.start >= from && candidate.next_shape == 0 &&
            !candidate.first_decided) {
            candidate.expected = expected;
            candidate.epoch = epoch;
            armBurst(candidate, ofdm);  // link may name it after its chirp was found
        }
    }
    std::erase_if(acceptances_, [&](const ScheduledAcceptance& s) { return s.from >= from; });
    acceptances_.push_back(
        {.from = from, .expected = std::move(expected), .epoch = epoch, .ofdm = ofdm});
}

void RobustReceiver::armBurst(Candidate& candidate,
                              const std::shared_ptr<OfdmBurstDecoder>& decoder) const {
    candidate.ofdm.reset();
    const auto& expected = candidate.expected.ofdm_burst;
    if (decoder && expected && expected->order == candidate.chirp.order) {
        candidate.ofdm.emplace(decoder, candidate.chirp, candidate.clock_ratio,
                               analytic_.delaySamples());
        return;
    }
    expectBurst(candidate);
}

bool RobustReceiver::advanceOfdm(Candidate& candidate, bool ended, std::vector<RxEvent>& events) {
    if (!candidate.first_decided && insideDecodedFrame(candidate.chirp.start)) return true;
    auto& burst = *candidate.ofdm;
    while (!burst.done()) {
        auto event = burst.next(history_, static_cast<std::size_t>(history_start_), ended);
        if (!event) return false;
        candidate.first_decided = true;
        if (event->kind == RxEventKind::FrameDecoded) {
            occupied_.push_back({.start = candidate.chirp.start, .end = event->evidence.end});
        }
        events.push_back(std::move(*event));
    }
    return true;
}

}  // namespace ultra::rx
