// The robust receiver's decode of a frame's soft bits: the decoder on the soft bits as read, then,
// on a refused DATA frame, later passes that read the frame again on the decoder's evidence
// (docs/design/rx.md, Decode).

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

namespace {

// Decoder passes on a refused DATA frame, its first (the soft bits as read) included.
// Each pass gains less: 16-FSK R1/4 at -13.5 dB AWGN decodes 1, 23, 67, 93, 124 and 133 frames of
// 200 at 1, 2, 3, 4, 6 and 8 passes (damping 0.75); at damping 0.5, 150 at 8 and 164 at 12, and
// ITU Good no more at 12 than at 8: twelve would add half the worst decode work again for about
// 0.05 dB on AWGN alone. What the passes cost in time is measured in docs/design/rx.md, Decode:
// CPU.
constexpr std::size_t kDemapPasses = 8;

bool accepted(const fec::DecodeOutcome& outcome) {
    return outcome.stop == fec::DecodeStop::Accepted;
}

}  // namespace

// The passes a frame of `shape` may take: kDemapPasses for the robust DATA frame, the one they
// were measured on, when its modem's soft bits can move on the decoder's evidence; one otherwise.
// A control frame keeps its single decode until its own gain is measured.
std::size_t RobustReceiver::passesOf(std::size_t shape) const {
    const RobustShape& expected = shapes_[shape];
    const bool iterates = expected.code.info_bits == kDataInfoBits &&
                          phy::robustModem(expected.modulation).decode.rereads;
    return iterates ? kDemapPasses : 1;
}

// The workspace at its largest before the first frame: every buffer as many soft bits as the
// longest frame whose passes run, so a decode never allocates (input_ and next_input_ trade buffers
// each pass, both reserved).
void RobustReceiver::reserveDemapping() {
    std::size_t air_bits = 0;
    for (std::size_t shape = 0; shape < shapes_.size(); ++shape)
        if (passesOf(shape) > 1) air_bits = std::max(air_bits, shapes_[shape].code.air_bits);
    for (std::vector<float>* buffer : {&posterior_, &pinned_posterior_, &input_, &next_input_})
        buffer->reserve(air_bits);
    joined_reread_ = phy::SymbolReread(air_bits);
}

std::array<std::size_t, 5> RobustReceiver::demapCapacities() const {
    return {posterior_.capacity(), pinned_posterior_.capacity(), input_.capacity(),
            next_input_.capacity(), joined_reread_.reserved()};
}

// The block in llrs_, the soft bits `rereader` read: with the frame's known bits pinned first when
// it has some for this shape, then free, for a frame that is not the expected one; exactly that,
// so a frame that decodes as read decodes as it always did. A frame both refuse takes its later
// passes, the pinned chain's first.
fec::DecodeOutcome RobustReceiver::decodeBlock(std::size_t shape, phy::Rereader& rereader,
                                               std::span<std::uint8_t> info) {
    const std::size_t passes = passesOf(shape);
    const std::size_t air_bits = passes > 1 ? llrs_.size() : 0;
    posterior_.assign(air_bits, 0.0F);
    pinned_posterior_.assign(known_ != nullptr ? air_bits : 0, 0.0F);
    DecodeChain pinned{.posterior = pinned_posterior_};
    if (known_ != nullptr) {
        assert(known_->values.size() == info.size() && known_->mask.size() == info.size());
        pinned.known = {.values = known_->values, .mask = known_->mask};
        pinned.first = codecs_[shape].decode(llrs_, check_, info, pinned.known, pinned.posterior);
        ++work_.reads;
        if (accepted(pinned.first)) return pinned.first;
    }
    const DecodeChain free{.first = codecs_[shape].decode(llrs_, check_, info, {}, posterior_),
                           .posterior = posterior_};
    ++work_.reads;
    if (accepted(free.first) || passes == 1) return free.first;
    if (known_ != nullptr) {
        const fec::DecodeOutcome again = decodeAgain(shape, rereader, pinned, passes, info);
        if (accepted(again)) return again;
    }
    return decodeAgain(shape, rereader, free, passes, info);
}

// The later passes of one chain, its first decode on llrs_ having left its a-posteriori LLRs in
// chain.posterior: the one loop of every modem. Each pass rereads the frame on the decoder's
// evidence and decodes the new soft bits, until the check accepts, the decoder finds no energy,
// the passes run out, the frame has no use for the evidence, or a reread moves no soft bit, when
// the next decode would repeat the last. Reports the last pass, its iterations those of every
// pass.
fec::DecodeOutcome RobustReceiver::decodeAgain(std::size_t shape, phy::Rereader& rereader,
                                               const DecodeChain& chain, std::size_t passes,
                                               std::span<std::uint8_t> info) {
    input_.assign(llrs_.begin(), llrs_.end());
    fec::DecodeOutcome outcome = chain.first;
    for (std::size_t pass = 1; pass < passes && outcome.stop != fec::DecodeStop::NoEnergy; ++pass) {
        next_input_.assign(input_.begin(), input_.end());
        if (!rereader.reread(chain.posterior, next_input_)) break;
        ++work_.rereads;
        if (next_input_ == input_) break;
        std::swap(input_, next_input_);
        const bool last = pass + 1 == passes;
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
