// The robust receiver's decode of a frame's soft symbols: the decoder on the soft bits as read,
// then, on a refused DATA frame, iterative demapping (docs/design/rx.md, Decode).

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "phy/soft_bits.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

namespace {

// Demapper-decoder passes on a refused DATA frame, its first (the soft bits as read) included.
// Each pass gains less: 16-FSK R1/4 at -13.5 dB AWGN decodes 1, 23, 67, 93, 124 and 133 frames of
// 200 at 1, 2, 3, 4, 6 and 8 passes (damping 0.75); at damping 0.5, 150 at 8 and 164 at 12, and
// ITU Good no more at 12 than at 8: twelve would add half the worst decode work again for about
// 0.05 dB on AWGN alone. What the passes cost in time is measured in docs/design/rx.md, Decode:
// CPU.
constexpr int kDemapPasses = 8;

// The decoder's extrinsic information goes back to the demapper scaled by 0.5, frozen at the
// measured optimum. Max-log-MAP overstates its extrinsic information (fec damps it by 0.75
// between its constituents for that reason), and its posterior minus its input removes a bit's
// own reading from the direct term only, not from what that reading fed the other bits over the
// iterations. 16-FSK R1/4, 8 passes, 200 frames at -13.5 dB AWGN: 106, 140, 150, 149 and 133
// decoded at 0.25, 0.375, 0.5, 0.625 and 0.75; ITU Good flat (docs/design/rx.md, Decode). No
// clip: the demapper takes any prior exactly.
constexpr float kExtrinsicScale = 0.5F;

bool accepted(const fec::DecodeOutcome& outcome) {
    return outcome.stop == fec::DecodeStop::Accepted;
}

// The shapes whose frames iterate: the robust DATA frame's, the one the passes were measured on.
// A control frame keeps its single decode until its own gain is measured.
bool demapsIteratively(const RobustShape& shape) {
    return shape.code.info_bits == kDataInfoBits;
}

}  // namespace

// The workspace at its largest before the first frame: every buffer as many soft bits as the
// longest frame that iterates, so a decode never allocates (input_ and next_input_ trade buffers
// each pass, both reserved).
void RobustReceiver::reserveDemapping() {
    std::size_t air_bits = 0;
    for (const RobustShape& shape : shapes_)
        air_bits = demapsIteratively(shape) ? std::max(air_bits, shape.code.air_bits) : air_bits;
    for (std::vector<float>* buffer :
         {&posterior_, &pinned_posterior_, &prior_, &input_, &next_input_})
        buffer->reserve(air_bits);
}

std::array<std::size_t, 5> RobustReceiver::demapCapacities() const {
    return {posterior_.capacity(), pinned_posterior_.capacity(), prior_.capacity(),
            input_.capacity(), next_input_.capacity()};
}

// The block in llrs_ (the soft bits of `symbols`): with the frame's known bits pinned first when
// it has some for this shape, then free, for a frame that is not the expected one; exactly that,
// so a frame that decodes as read decodes as it always did. A DATA frame both refuse is read
// again by iterative demapping, the pinned chain first.
fec::DecodeOutcome RobustReceiver::decodeBlock(std::size_t shape, const phy::SoftSymbols& symbols,
                                               std::span<std::uint8_t> info) {
    const bool iterates = demapsIteratively(shapes_[shape]);
    const std::size_t air_bits = llrs_.size();
    posterior_.assign(iterates ? air_bits : 0, 0.0F);
    pinned_posterior_.assign(iterates && known_ != nullptr ? air_bits : 0, 0.0F);
    DecodeChain pinned{.posterior = pinned_posterior_};
    if (known_ != nullptr) {
        assert(known_->values.size() == info.size() && known_->mask.size() == info.size());
        pinned.known = {.values = known_->values, .mask = known_->mask};
        pinned.first = codecs_[shape].decode(llrs_, check_, info, pinned.known, pinned.posterior);
        if (accepted(pinned.first)) return pinned.first;
    }
    const DecodeChain free{.first = codecs_[shape].decode(llrs_, check_, info, {}, posterior_),
                           .posterior = posterior_};
    if (accepted(free.first) || !iterates) return free.first;
    if (known_ != nullptr) {
        const fec::DecodeOutcome again = demapAgain(shape, symbols, pinned, info);
        if (accepted(again)) return again;
    }
    return demapAgain(shape, symbols, free, info);
}

// The later passes of one chain, its first decode on llrs_ having left its a-posteriori LLRs in
// chain.posterior. Each pass demaps the frame's symbols again with the decoder's extrinsic
// information on every air bit (its posterior minus its input there, damped) as the prior, and
// decodes the new soft bits, until the check accepts, the passes run out, or the feedback moves
// no soft bit (a group of one bit: its soft bit has no other bits to learn from), when the next
// decode would repeat the last. Reports the last pass, its iterations those of every pass.
fec::DecodeOutcome RobustReceiver::demapAgain(std::size_t shape, const phy::SoftSymbols& symbols,
                                              const DecodeChain& chain,
                                              std::span<std::uint8_t> info) {
    input_.assign(llrs_.begin(), llrs_.end());
    prior_.resize(llrs_.size());
    next_input_.resize(llrs_.size());
    fec::DecodeOutcome outcome = chain.first;
    for (int pass = 1; pass < kDemapPasses && outcome.stop != fec::DecodeStop::NoEnergy; ++pass) {
        for (std::size_t a = 0; a < input_.size(); ++a)
            prior_[a] = kExtrinsicScale * (chain.posterior[a] - input_[a]);
        phy::softBits(symbols, prior_, next_input_);
        if (next_input_ == input_) break;
        std::swap(input_, next_input_);
        const bool last = pass + 1 == kDemapPasses;
        const fec::DecodeOutcome again = codecs_[shape].decode(
            input_, check_, info, chain.known, last ? std::span<float>{} : chain.posterior);
        outcome = {.stop = again.stop,
                   .iterations = outcome.iterations + again.iterations,
                   .half_agreement = again.half_agreement};
        if (accepted(outcome)) break;
    }
    return outcome;
}

}  // namespace ultra::rx
