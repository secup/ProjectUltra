// The robust receiver's decode of a frame's soft bits: the decoder on the soft bits as read, then,
// on a refused DATA frame, later passes that read the frame again on the decoder's evidence
// (docs/design/rx.md, Decode).

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>
#include <vector>

#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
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
    const bool iterates = isDataShape(expected.modulation, expected.code) &&
                          phy::robustModem(band_, expected.modulation).decode.rereads;
    return iterates ? kDemapPasses : 1;
}

// rx.md, Read budget: the frame's decodes as `shape` may spend, after its last sample, decode_bound
// and the air of the frames its burst still has after it: W - 1 - member frames of the shape (a
// burst fills its W places, link.md), none for a frame that heads no burst of that shape.
void RobustReceiver::startAllowance(const Candidate& candidate, std::size_t shape,
                                    std::size_t member) {
    const std::optional<ReadBudget>& budget = candidate.expected.read_budget;
    if (!budget) {
        costs_ = RobustReadCosts{};
        allowance_ = FrameAllowance{};
        return;
    }
    // Every shape the receiver holds is a robust modem's, so its row exists.
    const std::optional<RobustReadCosts> costs =
        robustCosts(budget->robust, shapes_[shape].modulation);
    assert(costs.has_value());
    costs_ = costs.value_or(RobustReadCosts{});
    std::size_t members = candidate.members;
    if (member == 0) {
        const std::optional<BurstExpectation> burst = burstShaped(candidate, shapes_[shape]);
        members = burst ? burst->members : 1;
    }
    const std::size_t later = members > member ? members - 1 - member : 0;
    // A member's decodes fit its own air, so none waits on the one before (as an OFDM member's).
    assert(later == 0 || worstWork(shape, costs_) <= frameSamples(band_, shapes_[shape]));
    const auto after = static_cast<SampleTime>(
        std::floor(heard(static_cast<SampleTime>(later) * frameSamples(band_, shapes_[shape]),
                         candidate.clock_ratio)));
    // Its reads go on the candidate's ledger, which an OFDM anchor's share and limit, and its
    // further ones leave the control frames still to try their first.
    std::optional<LedgerEntry> entry;
    if (candidate.ledger) {
        candidate.ledger->expectControls(
            candidate.ofdm ? controlReads(candidate, std::max(shape + 1, candidate.next_shape))
                           : Reservation{});
        entry = LedgerEntry{.ledger = candidate.ledger,
                            .ready = readyAt(candidate, shape, member),
                            .reserved = candidate.ofdm ? candidate.ofdm->pending() : Reservation{},
                            .limits = candidate.ledger_limits};
    }
    allowance_ = FrameAllowance(frameBudget(*budget, after), std::move(entry));
}

// The last sample a read of the candidate's frame as `shape` takes (as readMember waits for it),
// absolute: when the read can start.
SampleTime RobustReceiver::readyAt(const Candidate& candidate, std::size_t shape,
                                   std::size_t member) const {
    const double end = memberFirst(candidate, member) +
                       heard(frameSamples(band_, shapes_[shape]), candidate.clock_ratio) +
                       readTail(candidate, shape, member);
    return history_start_ + static_cast<SampleTime>(std::ceil(end)) -
           static_cast<SampleTime>(analytic_.delaySamples());
}

// The first read of every control shape from `from` on, still to try as the chirp's own frame:
// while an OFDM anchor's burst is unproven every further read but its descriptor's leaves them on
// time (rx.md, Read budget). A DATA shape waits for the descriptor's verdict and has no answer to
// be late for.
Reservation RobustReceiver::controlReads(const Candidate& candidate, std::size_t from) const {
    Reservation reads;
    const std::optional<ReadBudget>& budget = candidate.expected.read_budget;
    if (!budget || candidate.first_decided || insideDecodedFrame(candidate.chirp.start))
        return reads;
    for (std::size_t shape = from; shape < shapes_.size(); ++shape) {
        const auto& [modulation, code] = shapes_[shape];
        if (isDataShape(modulation, code) || !decodable(candidate.expected, code)) continue;
        const auto costs = robustCosts(budget->robust, modulation).value_or(RobustReadCosts{});
        const SampleTime ready = readyAt(candidate, shape, 0);
        reads.push_back(
            {.ready = ready, .cost = costs.read, .deadline = ready + budget->decode_bound});
    }
    std::ranges::sort(reads, {}, &ReservedRead::ready);
    return reads;
}

// Whether the robust DATA frame `shape` waits: under an OFDM anchor its whole decode would put a
// control frame's first read, still to come, past its time. It heads a burst, whose answer is due
// frames later, so it is read whole behind that control and not at once with fewer passes.
bool RobustReceiver::postpones(const Candidate& candidate, std::size_t shape) const {
    const auto& [modulation, code] = shapes_[shape];
    const std::optional<ReadBudget>& budget = candidate.expected.read_budget;
    if (!candidate.ofdm || !candidate.ledger || !budget || !isDataShape(modulation, code))
        return false;
    Reservation controls = controlReads(candidate, candidate.next_shape);
    if (controls.empty()) return false;
    candidate.ledger->expectControls(std::move(controls));
    const auto costs = robustCosts(budget->robust, modulation).value_or(RobustReadCosts{});
    return !candidate.ledger->canRun(readyAt(candidate, shape, 0), worstWork(shape, costs),
                                     std::numeric_limits<SampleTime>::max(),
                                     candidate.ofdm->pending());
}

// The postponed shapes no control frame still to come holds back; true once one decodes.
bool RobustReceiver::tryPostponed(Candidate& candidate, std::vector<RxEvent>& events) {
    while (!candidate.postponed.empty() && !postpones(candidate, candidate.postponed.front())) {
        const std::size_t shape = candidate.postponed.front();
        candidate.postponed.erase(candidate.postponed.begin());
        tryFirstShape(candidate, shape, events);
        if (candidate.first_decided) return true;
    }
    return false;
}

// The most a frame of `shape` decodes at `costs` (its own modem's row), under any budget, with no
// known bits (no DATA frame has any): the chirp's reading and the other one, each a first decode
// and its later passes, and a join's decode and its later passes.
SampleTime RobustReceiver::worstWork(std::size_t shape, const RobustReadCosts& costs) const {
    const auto passes = static_cast<SampleTime>(passesOf(shape));
    return 2 * costs.read + (3 * passes - 2) * costs.pass;
}

// The workspace at its largest before the first frame: every buffer as many soft bits as the
// longest frame whose passes run, so a pass never allocates (input_ and next_input_ trade buffers
// each pass, both reserved).
void RobustReceiver::reserveDemapping() {
    std::size_t air_bits = 0;
    std::size_t signatures = 0;
    for (std::size_t shape = 0; shape < shapes_.size(); ++shape) {
        const auto& spec = shapes_[shape];
        if (passesOf(shape) > 1) air_bits = std::max(air_bits, spec.code.air_bits);
        // One chirp: primary and joined, plus the other CFO if the modem tries it.
        if (spec.code.family == fec::CodeFamily::ReedSolomon16)
            signatures += phy::robustModem(band_, spec.modulation).decode.residual_rule ? 3U : 2U;
    }
    work_.signatures.reserve(signatures);
    for (std::vector<float>* buffer : {&posterior_, &pinned_posterior_, &input_, &next_input_})
        buffer->reserve(air_bits);
    joined_reread_ = phy::SymbolReread(air_bits);
}

std::array<std::size_t, 5> RobustReceiver::demapCapacities() const {
    return {posterior_.capacity(), pinned_posterior_.capacity(), input_.capacity(),
            next_input_.capacity(), joined_reread_.reserved()};
}

void RobustReceiver::selectKnown(const Candidate& candidate, std::size_t shape) {
    accepts_ = &candidate.expected.accepts;
    known_ = nullptr;
    for (const KnownBlock& known : candidate.expected.known) {
        if (known.code == shapes_[shape].code) known_ = &known;
    }
}

// Decode with any known bits pinned first. A free decode can recover a different frame of
// the same shape unless its control bits are required. A DATA frame both refuse takes its
// later passes, the pinned chain's first.
fec::DecodeOutcome RobustReceiver::decodeBlock(std::size_t shape, phy::Rereader& rereader,
                                               std::span<std::uint8_t> info) {
    const std::size_t passes = passesOf(shape);
    const std::size_t air_bits = passes > 1 ? llrs_.size() : 0;
    posterior_.assign(air_bits, 0.0F);
    pinned_posterior_.assign(known_ != nullptr ? air_bits : 0, 0.0F);
    const CheckedDecoder decoder{codecs_[shape], *accepts_};
    DecodeChain pinned{.posterior = pinned_posterior_};
    if (known_ != nullptr) {
        assert(known_->values.size() == info.size() && known_->mask.size() == info.size());
        pinned.known = {.values = known_->values, .mask = known_->mask};
        pinned.first = decoder.decode(llrs_, info, pinned.known, pinned.posterior);
        ++work_.reads;
        // A following free read has no pinned hash and cannot score a signature.
        // Preserve the pinned search even when a later shape wins the chirp.
        const auto& code = shapes_[shape].code;
        if (code.family == fec::CodeFamily::ReedSolomon16)
            work_.signatures.push_back({code, pinned.first.margin});
        const bool required = known_->scope == KnownBlock::Scope::Required && passes == 1 &&
                              code.family == fec::CodeFamily::Turbo &&
                              !isDataShape(shapes_[shape].modulation, code);
        if (accepted(pinned.first) || required) return pinned.first;
    }
    const DecodeChain free{.first = decoder.decode(llrs_, info, {}, posterior_),
                           .posterior = posterior_};
    ++work_.reads;
    if (accepted(free.first) || passes == 1) return free.first;
    // Where earlier copies wait, the later passes leave time for their sum (tryShape's join).
    if (copies_epoch_) {
        no_copies_ = !combiner_.holdsCopyOf(shape, *copies_epoch_, llrs_);
        pass_reserve_ = no_copies_ ? 0 : costs_.pass;
    }
    if (known_ != nullptr) {
        const fec::DecodeOutcome again = decodeAgain(shape, rereader, pinned, passes, info);
        if (accepted(again)) return again;
    }
    return decodeAgain(shape, rereader, free, passes, info);
}

// The later passes of one chain, its first decode on llrs_ having left its a-posteriori LLRs in
// chain.posterior: the one loop of every modem. Each pass rereads the frame on the decoder's
// evidence and decodes the new soft bits, until the check accepts, the decoder finds no energy,
// the passes run out, the frame's read budget affords no more, the frame has no use for the
// evidence, or a reread moves no soft bit, when the next decode would repeat the last. Reports the
// last pass, its iterations those of every pass.
fec::DecodeOutcome RobustReceiver::decodeAgain(std::size_t shape, phy::Rereader& rereader,
                                               const DecodeChain& chain, std::size_t passes,
                                               std::span<std::uint8_t> info) {
    input_.assign(llrs_.begin(), llrs_.end());
    const CheckedDecoder decoder{codecs_[shape], *accepts_};
    fec::DecodeOutcome outcome = chain.first;
    for (std::size_t pass = 1; pass < passes && outcome.stop != fec::DecodeStop::NoEnergy; ++pass) {
        if (!allowance_.affords(costs_.pass + pass_reserve_)) break;
        allowance_.charge(costs_.pass);
        next_input_.assign(input_.begin(), input_.end());
        if (!rereader.reread(chain.posterior, next_input_)) break;
        ++work_.rereads;
        if (next_input_ == input_) break;
        std::swap(input_, next_input_);
        const bool last = pass + 1 == passes;
        const fec::DecodeOutcome again =
            decoder.decode(input_, info, chain.known, last ? std::span<float>{} : chain.posterior);
        outcome = {.stop = again.stop,
                   .iterations = outcome.iterations + again.iterations,
                   .half_agreement = again.half_agreement};
        if (accepted(outcome)) break;
    }
    return outcome;
}

}  // namespace ultra::rx
