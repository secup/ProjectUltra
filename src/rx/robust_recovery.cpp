// The robust receiver's recovery of a refused frame: the other CFO reading, and joining copies
// (docs/design/rx.md, Recovery).

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

namespace {

// The CFO a refused frame was not read at, for a modem whose read follows the residual rule
// (DPSK): the chirp's own when it removed a residual, the residual's when the frame showed one too
// weak to stand out of its noise; none for a modem whose read has no such choice.
std::optional<phy::ResidualCfo> otherReading(const phy::RobustDecodeShape& decode,
                                             const phy::FrameQuality& quality) {
    if (!decode.residual_rule) return std::nullopt;
    if (quality.residual_cfo_hz != 0.0) return phy::ResidualCfo::Keep;
    if (quality.residual_estimate_hz != 0.0) return phy::ResidualCfo::Remove;
    return std::nullopt;
}

}  // namespace

// The frame as one shape (tryShape); a decoded frame releases its earlier copies.
RxEvent RobustReceiver::attempt(Candidate& candidate, std::size_t shape, std::size_t member) {
    RxEvent event = tryShape(candidate, shape, member);
    if (event.kind == RxEventKind::FrameDecoded) {
        combiner_.noteDecoded();
        releaseCopies(candidate.epoch, shape, event.info);
        // DATA on a robust rung re-cut every frame in flight: no OFDM copy has a resend coming.
        if (isDataShape(shapes_[shape].modulation, shapes_[shape].code)) pools_.clearCopies();
    }
    return event;
}

// The decoded frame's earlier copies held in its shape and epoch, the ones it joined included:
// those proven to be its codeword (provenSameCodeword). A join's test is tentative, so a
// reception it took may be a related frame's; that one, and a copy too weak to prove itself,
// stay held until the epoch's capacity pushes them out.
void RobustReceiver::releaseCopies(std::size_t epoch, std::size_t shape,
                                   std::span<const std::uint8_t> info) {
    combiner_.forgetCopiesOf(shape, epoch, codewordLlrs(codecs_[shape], info));
}

// The frame as one shape, then the recovery hypotheses in order (docs/design/rx.md, their
// measured win rates):
// 1. A refused frame is joined with the earlier refused receptions of the same shape it matches
//    (a retried Connect, a resent burst). The frame's own later passes left time for it
//    (pass_reserve_): the last frame of a burst has none for all of them and a join.
// 2. A refused DPSK frame is read once more at the other CFO (otherReading): DPSK removes the
//    residual its symbols show only when it stands out of its noise, which is right on a clean
//    channel and wrong on multipath at a low SNR, where the chirp's phantom is real but its
//    reading is weak. The CRC tells which.
// A frame every hypothesis refused is held for the next ones at once: a copy may follow before the
// longest shape has arrived (a short frame's retry). The hold is provisional until every shape has
// refused the frame. The reading held is the first, the significant CFO's.
// rx.md, Read budget: the first reading always runs; the other reading, a join and every later pass
// each only while the frame's budget affords it.
RxEvent RobustReceiver::tryShape(Candidate& candidate, std::size_t shape, std::size_t member) {
    startAllowance(candidate, shape, member);
    allowance_.charge(costs_.read);
    RxEvent event = decodeAt(candidate, shape, phy::ResidualCfo::Significant, member);
    if (event.kind == RxEventKind::FrameDecoded) return event;
    phy::SoftSymbols symbols = readers_[shape]->symbols();
    std::vector<float> llrs = llrs_;
    const phy::RobustDecodeShape& decode =
        phy::robustModem(band_, shapes_[shape].modulation).decode;
    const std::optional<phy::ResidualCfo> other = otherReading(decode, quality_);
    // The sum's later passes leave the other reading its time where its first decode does.
    pass_reserve_ = other ? costs_.read : 0;
    std::optional<RxEvent> joined = join(candidate, shape, symbols, llrs, event);
    pass_reserve_ = 0;
    if (joined) return *joined;
    if (other && allowance_.trySpend(costs_.read)) {
        RxEvent again = decodeAt(candidate, shape, *other, member);
        if (again.kind == RxEventKind::FrameDecoded) return again;
    }
    (member == 0 ? candidate.held : candidate.member_held)
        .push_back(combiner_.hold(shape, candidate.epoch, std::move(symbols), std::move(llrs)));
    return event;
}

std::optional<RxEvent> RobustReceiver::join(const Candidate& candidate, std::size_t shape,
                                            const phy::SoftSymbols& symbols,
                                            std::span<const float> llrs, const RxEvent& refused) {
    if (no_copies_ || !allowance_.affords(costs_.pass)) return std::nullopt;
    const std::optional<JoinedCopies> joined =
        combiner_.join(shape, candidate.epoch, symbols, llrs);
    if (!joined || !allowance_.trySpend(costs_.pass)) return std::nullopt;
    phy::softBits(joined->symbols, llrs_);
    joined_reread_.bind(joined->symbols);
    std::vector<std::uint8_t> info(fec::infoBytes(shapes_[shape].code));
    const fec::DecodeOutcome outcome = decodeBlock(shape, joined_reread_, info);
    if (outcome.stop != fec::DecodeStop::Accepted) return std::nullopt;
    RxEvent event = refused;
    event.kind = RxEventKind::FrameDecoded;
    event.info = std::move(info);
    event.outcome = outcome;
    event.copies = 1 + joined->held_ids.size();
    // The sum confirms the payload, not any copy's CFO: the refused read's stays the estimate, its
    // span unknown (a short chirp named on it is read at its own reading).
    event.evidence.cfo_span_hz = std::numeric_limits<double>::quiet_NaN();
    return event;
}

}  // namespace ultra::rx
