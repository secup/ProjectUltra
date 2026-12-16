#include "fec/codec.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <vector>

#include "fec/bits.hpp"
#include "fec/rs16.hpp"
#include "fec/siso.hpp"
#include "fec/trellis.hpp"
#include "fec/turbo_tables.hpp"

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

bool decodesWithoutKnownBits(const CodeSpec& spec) {
    return spec.family != CodeFamily::ReedSolomon16 || spec.info_bits <= kRs16MaxFreeBits;
}

bool isValid(const CodeSpec& spec) {
    if (spec.family == CodeFamily::ReedSolomon16) return isValidRs16(spec);
    const std::size_t k = spec.info_bits;
    const std::size_t n = spec.air_bits;
    return k > 0 && k % 8 == 0 && n % 8 == 0 && n >= k + kTailBits && n <= 6 * k + kTailBits;
}

struct Codec::State {
    CodeSpec spec;
    TurboTables tables;
    // The encoder's workspace: the systematic, both parity streams and the tails.
    mutable std::vector<std::uint8_t> code_bits;
    // The decoder's workspace.
    std::vector<float> slots;                   // channel LLR per decoder slot
    std::vector<float> sys1, par1, sys2, par2;  // K + 3 each
    std::vector<float> prior, extrinsic, app1, app2, alpha;
    std::vector<BitConstraint> known1, known2;
    std::vector<std::uint8_t> previous;
    std::vector<std::uint32_t> inverse;  // information bit j is decoder 2's step inverse[j]
    // The coded bits' posteriors, K + 3 each: decoder 1's (from one more pass after the loop) and
    // decoder 2's (from its last pass); written only when a decode asks for them.
    std::vector<float> sys1_out, par1_out, sys2_out, par2_out;
    bool coded_wanted = false;

    explicit State(const CodeSpec& code)
        : spec(code), tables(buildTurboTables(code.info_bits, code.air_bits)) {
        const std::size_t k = code.info_bits;
        code_bits.assign(3 * k + kTailBits, 0);
        slots.assign(3 * k + kTailBits, 0.0F);
        for (auto* v : {&sys1, &par1, &sys2, &par2, &sys1_out, &par1_out, &sys2_out, &par2_out})
            v->assign(k + kTerminationSteps, 0.0F);
        for (auto* v : {&prior, &extrinsic, &app1, &app2})
            v->assign(k, 0.0F);
        alpha.assign((k + kTerminationSteps + 1) * kStates, 0.0F);
        known1.assign(k, BitConstraint::Free);
        known2.assign(k, BitConstraint::Free);
        previous.assign(k, 0);
        inverse.assign(k, 0);
        for (std::size_t i = 0; i < k; ++i)
            inverse[tables.interleaver[i]] = static_cast<std::uint32_t>(i);
    }

    bool gatherSlots(std::span<const Llr> air_llrs);
    void prepare(KnownBits known);
    int iterate(DecodeOutcome& outcome, std::span<std::uint8_t> info);
    float slotPosterior(std::uint32_t slot) const;
    void writePosterior(std::span<Llr> air_posterior);
};

Codec::Codec(const CodeSpec& spec) {
    assert(isValid(spec));
    if (spec.family == CodeFamily::ReedSolomon16)
        rs16_ = std::make_unique<Rs16Code>(spec);
    else
        state_ = std::make_unique<State>(spec);
}
Codec::~Codec() = default;
Codec::Codec(Codec&&) noexcept = default;
Codec& Codec::operator=(Codec&&) noexcept = default;

const CodeSpec& Codec::spec() const {
    return rs16_ ? rs16_->spec() : state_->spec;
}

std::size_t Codec::systematicAirBits() const {
    // A signature's information symbols' inner words: its other words follow from them.
    if (rs16_) return rs16_->spec().info_bits / kRs16SymbolBits * kRs16SymbolAirBits;
    const std::size_t k = state_->spec.info_bits;
    return static_cast<std::size_t>(std::ranges::count_if(
        state_->tables.air_slot, [k](std::uint32_t slot) { return slot < k; }));
}

void Codec::encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const {
    if (rs16_) {
        rs16_->encode(info, air);
        return;
    }
    const std::size_t k = state_->spec.info_bits;
    const std::span<std::uint8_t> bits(state_->code_bits);
    for (std::size_t i = 0; i < k; ++i)
        bits[i] = static_cast<std::uint8_t>(bitOf(info, i));
    const std::span<std::uint8_t> tails = bits.subspan(3 * k);
    std::array<std::uint8_t, 2 * kTerminationSteps> tail2{};
    encodeConstituent(bits.first(k), {}, bits.subspan(k, k), tails.first(2 * kTerminationSteps));
    encodeConstituent(bits.first(k), state_->tables.interleaver, bits.subspan(2 * k, k), tail2);
    std::copy(tail2.begin(), tail2.end(), tails.begin() + 2 * kTerminationSteps);
    std::fill(air.begin(), air.end(), std::uint8_t{0});
    for (std::size_t a = 0; a < state_->spec.air_bits; ++a) {
        setBit(air, a, bits[state_->tables.air_slot[a]]);
    }
}

DecodeOutcome Codec::decode(std::span<const Llr> air_llrs, InfoCheck check,
                            std::span<std::uint8_t> info, KnownBits known,
                            std::span<Llr> air_posterior) {
    if (rs16_) return rs16_->decode(air_llrs, check, info, known, air_posterior);
    State& st = *state_;
    assert(air_posterior.empty() || air_posterior.size() == st.spec.air_bits);
    std::fill(air_posterior.begin(), air_posterior.end(), 0.0F);
    st.coded_wanted = !air_posterior.empty();
    assert(known.mask.empty() ||
           (known.mask.size() == info.size() && known.values.size() == info.size()));
    startFromKnown(info, known);
    DecodeOutcome outcome{DecodeStop::NoEnergy, 0, 0.5F};
    if (!st.gatherSlots(air_llrs)) return outcome;
    st.prepare(known);
    outcome.stop = DecodeStop::Exhausted;
    int still = 0;
    for (int it = 1; it <= kMaxIterations; ++it) {
        outcome.iterations = it;
        const int flips = st.iterate(outcome, info);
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
    if (st.coded_wanted) st.writePosterior(air_posterior);
    return outcome;
}

// Sums each air bit's LLR into its decoder slot (a repeated bit adds its evidence; a non-finite
// value carries none). False when no air bit carries any evidence.
bool Codec::State::gatherSlots(std::span<const Llr> air_llrs) {
    std::fill(slots.begin(), slots.end(), 0.0F);
    bool energy = false;
    for (std::size_t a = 0; a < air_llrs.size(); ++a) {
        const float v = std::isfinite(air_llrs[a]) ? air_llrs[a] : 0.0F;
        energy = energy || v != 0.0F;
        slots[tables.air_slot[a]] += v;
    }
    return energy;
}

// Lays the slots out for the two constituent decoders and sets the known bits' constraints.
void Codec::State::prepare(KnownBits known) {
    const std::size_t k = spec.info_bits;
    for (std::size_t i = 0; i < k; ++i) {
        par1[i] = slots[k + i];
        par2[i] = slots[2 * k + i];
        const bool is_known = !known.mask.empty() && bitOf(known.mask, i) != 0;
        known1[i] =
            is_known ? static_cast<BitConstraint>(bitOf(known.values, i)) : BitConstraint::Free;
    }
    for (std::size_t i = 0; i < kTerminationSteps; ++i) {
        sys1[k + i] = slots[3 * k + 2 * i];
        par1[k + i] = slots[3 * k + 2 * i + 1];
        sys2[k + i] = slots[3 * k + 2 * kTerminationSteps + 2 * i];
        par2[k + i] = slots[3 * k + 2 * kTerminationSteps + 2 * i + 1];
    }
    for (std::size_t i = 0; i < k; ++i)
        known2[i] = known1[tables.interleaver[i]];
    std::fill(prior.begin(), prior.end(), 0.0F);
    std::fill(previous.begin(), previous.end(), std::uint8_t{2});
}

// One full iteration: decoder 1, then decoder 2 on the interleaved order. Writes the decisions
// into `info` and the agreement into `outcome`; returns how many decisions changed.
int Codec::State::iterate(DecodeOutcome& outcome, std::span<std::uint8_t> info) {
    const std::size_t k = spec.info_bits;
    for (std::size_t i = 0; i < k; ++i)
        sys1[i] = slots[i] + prior[i];
    siso({sys1, par1, known1}, alpha, app1);
    for (std::size_t i = 0; i < k; ++i) {
        extrinsic[i] =
            known1[i] == BitConstraint::Free ? kExtrinsicScale * (app1[i] - sys1[i]) : 0.0F;
    }
    for (std::size_t i = 0; i < k; ++i)
        sys2[i] = slots[tables.interleaver[i]] + extrinsic[tables.interleaver[i]];
    siso({sys2, par2, known2}, alpha, app2,
         coded_wanted ? SisoCoded{sys2_out, par2_out} : SisoCoded{});
    int flips = 0;
    int agree = 0;
    int voted = 0;
    for (std::size_t i = 0; i < k; ++i) {
        const std::uint32_t j = tables.interleaver[i];
        prior[j] = known2[i] == BitConstraint::Free ? kExtrinsicScale * (app2[i] - sys2[i]) : 0.0F;
        if (prior[j] != 0.0F && extrinsic[j] != 0.0F) {
            ++voted;
            agree += (prior[j] > 0.0F) == (extrinsic[j] > 0.0F) ? 1 : 0;
        }
        const auto bit = static_cast<std::uint8_t>(app2[i] < 0.0F ? 1 : 0);
        flips += bit != previous[j] ? 1 : 0;
        previous[j] = bit;
        setBit(info, j, bit);
    }
    outcome.half_agreement =
        voted > 0 ? static_cast<float>(agree) / static_cast<float>(voted) : 0.5F;
    return flips;
}

// A decoder slot's posterior after the loop: an information bit's from decoder 2's last pass
// (the decisions'), its parity's and tails' from that pass, decoder 1's from writePosterior's.
float Codec::State::slotPosterior(std::uint32_t slot) const {
    const std::size_t k = spec.info_bits;
    if (slot < k) return app2[inverse[slot]];
    if (slot < 2 * k) return par1_out[slot - k];
    if (slot < 3 * k) return par2_out[slot - 2 * k];
    const std::size_t tail = slot - 3 * k;  // x1 z1 x1 z1 x1 z1, then decoder 2's
    const std::size_t step = k + tail % (2 * kTerminationSteps) / 2;
    const bool second = tail >= 2 * kTerminationSteps;
    const bool parity = tail % 2 == 1;
    if (second) return parity ? par2_out[step] : sys2_out[step];
    return parity ? par1_out[step] : sys1_out[step];
}

// Decoder 1 once more with the final prior, so its parity and tails are as fresh as decoder 2's
// (app1 and alpha are workspace; the prior, extrinsic and decisions stay), then every air bit's
// slot posterior.
void Codec::State::writePosterior(std::span<Llr> air_posterior) {
    const std::size_t k = spec.info_bits;
    for (std::size_t i = 0; i < k; ++i)
        sys1[i] = slots[i] + prior[i];
    siso({sys1, par1, known1}, alpha, app1, SisoCoded{sys1_out, par1_out});
    for (std::size_t a = 0; a < air_posterior.size(); ++a)
        air_posterior[a] = slotPosterior(tables.air_slot[a]);
}

}  // namespace ultra::fec
