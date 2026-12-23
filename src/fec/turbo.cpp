#include "fec/turbo.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>

#include "fec/bits.hpp"
#include "fec/trellis.hpp"

namespace ultra::fec {

namespace {

// 16 iterations, not 8: near the waterfall the decoder is still converging at 8. Measured on
// BPSK/AWGN (300 frames): R1/2 K = 2592 at Eb/N0 1.0 dB FER 25.0 % -> 6.3 %, R2/3 K = 3488 at
// 1.9 dB 23.7 % -> 7.7 %; 24 and 32 are within noise of 16. The check stops clean frames at 1-3.
constexpr int kMaxIterations = 16;

// Max-log-MAP overstates its extrinsic information; scaling it is the standard correction
// (J. Vogt and A. Finger, Electronics Letters 36(23), 2000: 0.7 near-optimal). 0.75 measured
// better at 16 iterations: R2/3 at 1.9 dB 7.7 -> 5.7 %, R3/4 at 2.6 dB 3.0 -> 1.7 % FER.
constexpr float kExtrinsicScale = 0.75F;

// Decisions unchanged on this many consecutive iterations, from the third on, mean the decoder
// has converged: more iterations would not move it.
constexpr int kStillIterations = 2;
constexpr int kFirstConvergedIteration = 3;

// Encodes `bits` (read through `order` when given) into `parity`; writes the 3 terminating
// steps' systematic and parity bits into `tail` at tail[2i], tail[2i + 1].
void encodeConstituent(std::span<const std::uint8_t> bits, std::span<const std::uint32_t> order,
                       std::span<std::uint8_t> parity, std::span<std::uint8_t> tail) {
    std::size_t s = 0;
    for (std::size_t i = 0; i < bits.size(); ++i) {
        const std::size_t u = bits[order.empty() ? i : order[i]];
        parity[i] = kTrellis.parity[s][u];
        s = kTrellis.next[s][u];
    }
    for (std::size_t i = 0; i < kTerminationSteps; ++i) {
        const std::size_t u = kTrellis.tail_input[s];
        tail[2 * i] = static_cast<std::uint8_t>(u);
        tail[2 * i + 1] = kTrellis.parity[s][u];
        s = kTrellis.next[s][u];
    }
}

}  // namespace

bool isValidTurbo(const CodeSpec& spec) {
    const std::size_t k = spec.info_bits;
    const std::size_t n = spec.air_bits;
    return k > 0 && k <= kMaxTurboInfoBits && k % 8 == 0 && n % 8 == 0 && n >= k + kTailBits &&
           n <= 6 * k + kTailBits;
}

TurboCode::TurboCode(const CodeSpec& spec)
    : spec_(spec), tables_(buildTurboTables(spec.info_bits, spec.air_bits)) {
    const std::size_t k = spec.info_bits;
    code_bits_.assign(3 * k + kTailBits, 0);
    slots_.assign(3 * k + kTailBits, 0.0F);
    for (auto* v : {&sys1_, &par1_, &sys2_, &par2_, &sys1_out_, &par1_out_, &sys2_out_, &par2_out_})
        v->assign(k + kTerminationSteps, 0.0F);
    for (auto* v : {&prior_, &extrinsic_, &app1_, &app2_})
        v->assign(k, 0.0F);
    alpha_.assign((k + kTerminationSteps + 1) * kStates, 0.0F);
    known1_.assign(k, BitConstraint::Free);
    known2_.assign(k, BitConstraint::Free);
    previous_.assign(k, 0);
    inverse_.assign(k, 0);
    for (std::size_t i = 0; i < k; ++i)
        inverse_[tables_.interleaver[i]] = static_cast<std::uint32_t>(i);
}

std::size_t TurboCode::systematicAirBits() const {
    const std::size_t k = spec_.info_bits;
    return static_cast<std::size_t>(
        std::ranges::count_if(tables_.air_slot, [k](std::uint32_t slot) { return slot < k; }));
}

void TurboCode::encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const {
    const std::size_t k = spec_.info_bits;
    const std::span<std::uint8_t> bits(code_bits_);
    for (std::size_t i = 0; i < k; ++i)
        bits[i] = static_cast<std::uint8_t>(bitOf(info, i));
    const std::span<std::uint8_t> tails = bits.subspan(3 * k);
    std::array<std::uint8_t, 2 * kTerminationSteps> tail2{};
    encodeConstituent(bits.first(k), {}, bits.subspan(k, k), tails.first(2 * kTerminationSteps));
    encodeConstituent(bits.first(k), tables_.interleaver, bits.subspan(2 * k, k), tail2);
    std::copy(tail2.begin(), tail2.end(), tails.begin() + 2 * kTerminationSteps);
    std::fill(air.begin(), air.end(), std::uint8_t{0});
    for (std::size_t a = 0; a < spec_.air_bits; ++a) {
        setBit(air, a, bits[tables_.air_slot[a]]);
    }
}

DecodeOutcome TurboCode::decode(std::span<const Llr> air_llrs, InfoCheck check,
                                std::span<std::uint8_t> info, KnownBits known,
                                std::span<Llr> air_posterior) {
    assert(air_posterior.empty() || air_posterior.size() == spec_.air_bits);
    std::fill(air_posterior.begin(), air_posterior.end(), 0.0F);
    coded_wanted_ = !air_posterior.empty();
    assert(known.mask.empty() ||
           (known.mask.size() == info.size() && known.values.size() == info.size()));
    startFromKnown(info, known);
    DecodeOutcome outcome{DecodeStop::NoEnergy, 0, 0.5F};
    if (!gatherSlots(air_llrs)) return outcome;
    prepare(known);
    outcome.stop = DecodeStop::Exhausted;
    int still = 0;
    for (int it = 1; it <= kMaxIterations; ++it) {
        outcome.iterations = it;
        const int flips = iterate(outcome, info);
        if (check.accepts(info, check.context)) {
            outcome.stop = DecodeStop::Accepted;
            break;
        }
        still = flips == 0 ? still + 1 : 0;
        if (it >= kFirstConvergedIteration && still >= kStillIterations) {
            outcome.stop = DecodeStop::Converged;
            break;
        }
    }
    if (coded_wanted_) writePosterior(air_posterior);
    return outcome;
}

// Sums each air bit's LLR into its decoder slot (a repeated bit adds its evidence; a non-finite
// value carries none). False when no air bit carries any evidence.
bool TurboCode::gatherSlots(std::span<const Llr> air_llrs) {
    std::fill(slots_.begin(), slots_.end(), 0.0F);
    bool energy = false;
    for (std::size_t a = 0; a < air_llrs.size(); ++a) {
        const float v = std::isfinite(air_llrs[a]) ? air_llrs[a] : 0.0F;
        energy = energy || v != 0.0F;
        slots_[tables_.air_slot[a]] += v;
    }
    return energy;
}

// Lays the slots out for the two constituent decoders and sets the known bits' constraints.
void TurboCode::prepare(KnownBits known) {
    const std::size_t k = spec_.info_bits;
    for (std::size_t i = 0; i < k; ++i) {
        par1_[i] = slots_[k + i];
        par2_[i] = slots_[2 * k + i];
        const bool is_known = !known.mask.empty() && bitOf(known.mask, i) != 0;
        known1_[i] =
            is_known ? static_cast<BitConstraint>(bitOf(known.values, i)) : BitConstraint::Free;
    }
    for (std::size_t i = 0; i < kTerminationSteps; ++i) {
        sys1_[k + i] = slots_[3 * k + 2 * i];
        par1_[k + i] = slots_[3 * k + 2 * i + 1];
        sys2_[k + i] = slots_[3 * k + 2 * kTerminationSteps + 2 * i];
        par2_[k + i] = slots_[3 * k + 2 * kTerminationSteps + 2 * i + 1];
    }
    for (std::size_t i = 0; i < k; ++i)
        known2_[i] = known1_[tables_.interleaver[i]];
    std::fill(prior_.begin(), prior_.end(), 0.0F);
    std::fill(previous_.begin(), previous_.end(), std::uint8_t{2});
}

// One full iteration: decoder 1, then decoder 2 on the interleaved order. Writes the decisions
// into `info` and the agreement into `outcome`; returns how many decisions changed.
int TurboCode::iterate(DecodeOutcome& outcome, std::span<std::uint8_t> info) {
    const std::size_t k = spec_.info_bits;
    for (std::size_t i = 0; i < k; ++i)
        sys1_[i] = slots_[i] + prior_[i];
    siso({sys1_, par1_, known1_}, alpha_, app1_);
    for (std::size_t i = 0; i < k; ++i) {
        extrinsic_[i] =
            known1_[i] == BitConstraint::Free ? kExtrinsicScale * (app1_[i] - sys1_[i]) : 0.0F;
    }
    for (std::size_t i = 0; i < k; ++i)
        sys2_[i] = slots_[tables_.interleaver[i]] + extrinsic_[tables_.interleaver[i]];
    siso({sys2_, par2_, known2_}, alpha_, app2_,
         coded_wanted_ ? SisoCoded{sys2_out_, par2_out_} : SisoCoded{});
    int flips = 0;
    int agree = 0;
    int voted = 0;
    for (std::size_t i = 0; i < k; ++i) {
        const std::uint32_t j = tables_.interleaver[i];
        prior_[j] =
            known2_[i] == BitConstraint::Free ? kExtrinsicScale * (app2_[i] - sys2_[i]) : 0.0F;
        if (prior_[j] != 0.0F && extrinsic_[j] != 0.0F) {
            ++voted;
            agree += (prior_[j] > 0.0F) == (extrinsic_[j] > 0.0F) ? 1 : 0;
        }
        const auto bit = static_cast<std::uint8_t>(app2_[i] < 0.0F ? 1 : 0);
        flips += bit != previous_[j] ? 1 : 0;
        previous_[j] = bit;
        setBit(info, j, bit);
    }
    outcome.half_agreement =
        voted > 0 ? static_cast<float>(agree) / static_cast<float>(voted) : 0.5F;
    return flips;
}

// A decoder slot's posterior after the loop: an information bit's from decoder 2's last pass
// (the decisions'), its parity's and tails' from that pass, decoder 1's from writePosterior's.
float TurboCode::slotPosterior(std::uint32_t slot) const {
    const std::size_t k = spec_.info_bits;
    if (slot < k) return app2_[inverse_[slot]];
    if (slot < 2 * k) return par1_out_[slot - k];
    if (slot < 3 * k) return par2_out_[slot - 2 * k];
    const std::size_t tail = slot - 3 * k;  // x1 z1 x1 z1 x1 z1, then decoder 2's
    const std::size_t step = k + tail % (2 * kTerminationSteps) / 2;
    const bool second = tail >= 2 * kTerminationSteps;
    const bool parity = tail % 2 == 1;
    if (second) return parity ? par2_out_[step] : sys2_out_[step];
    return parity ? par1_out_[step] : sys1_out_[step];
}

// Decoder 1 once more with the final prior, so its parity and tails are as fresh as decoder 2's
// (app1 and alpha are workspace; the prior, extrinsic and decisions stay), then every air bit's
// slot posterior.
void TurboCode::writePosterior(std::span<Llr> air_posterior) {
    const std::size_t k = spec_.info_bits;
    for (std::size_t i = 0; i < k; ++i)
        sys1_[i] = slots_[i] + prior_[i];
    siso({sys1_, par1_, known1_}, alpha_, app1_, SisoCoded{sys1_out_, par1_out_});
    for (std::size_t a = 0; a < air_posterior.size(); ++a)
        air_posterior[a] = slotPosterior(tables_.air_slot[a]);
}

}  // namespace ultra::fec
