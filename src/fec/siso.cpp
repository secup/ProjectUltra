#include "fec/siso.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>

#include "fec/trellis.hpp"

namespace ultra::fec {

namespace {

using Metrics = std::array<float, kStates>;

// An unreachable path metric. Metrics are normalised to a maximum of 0 at every step, so a
// reachable one stays far above half of this.
constexpr float kUnreachable = -1.0e30F;
constexpr float kReachable = kUnreachable / 2;

struct Step {
    std::size_t t;
    std::size_t info_steps;
    float half_systematic;
    float half_parity;
};

Step stepAt(const SisoInput& in, std::size_t t) {
    return {t, in.constraint.size(), 0.5F * in.systematic[t], 0.5F * in.parity[t]};
}

// Whether input u may leave state s at this step: a terminating step takes only the input that
// zeroes the feedback, a known bit only its value.
bool allowed(const SisoInput& in, const Step& step, std::size_t s, std::size_t u) {
    if (step.t >= step.info_steps) return u == kTrellis.tail_input[s];
    const BitConstraint c = in.constraint[step.t];
    return c == BitConstraint::Free || static_cast<std::size_t>(c) == u;
}

// The branch metric: half the LLR of each coded bit, signed by the bit the branch emits.
float branch(const Step& step, std::size_t s, std::size_t u) {
    const float x = u != 0 ? -step.half_systematic : step.half_systematic;
    return x + (kTrellis.parity[s][u] != 0 ? -step.half_parity : step.half_parity);
}

void normalise(Metrics& m) {
    const float top = *std::max_element(m.begin(), m.end());
    if (top <= kReachable) return;
    for (float& v : m)
        v = v > kReachable ? v - top : kUnreachable;
}

void forward(const SisoInput& in, std::span<float> alpha) {
    const std::size_t steps = in.systematic.size();
    std::fill(alpha.begin(), alpha.begin() + static_cast<std::ptrdiff_t>((steps + 1) * kStates),
              kUnreachable);
    alpha[0] = 0.0F;
    for (std::size_t t = 0; t < steps; ++t) {
        const Step step = stepAt(in, t);
        Metrics next;
        next.fill(kUnreachable);
        for (std::size_t s = 0; s < kStates; ++s) {
            const float a = alpha[t * kStates + s];
            for (std::size_t u = 0; u < 2 && a > kReachable; ++u) {
                if (!allowed(in, step, s, u)) continue;
                float& n = next[kTrellis.next[s][u]];
                n = std::max(n, a + branch(step, s, u));
            }
        }
        normalise(next);
        std::copy(next.begin(), next.end(),
                  alpha.begin() + static_cast<std::ptrdiff_t>((t + 1) * kStates));
    }
}

// The a-posteriori LLR of an information bit from the best path through each input; a known bit
// has one input only and is certain.
float posterior(float best_zero, float best_one) {
    constexpr float kCertain = std::numeric_limits<float>::infinity();
    if (best_zero <= kReachable) return -kCertain;
    if (best_one <= kReachable) return kCertain;
    return best_zero - best_one;
}

// One backward step: the new beta from `next_beta`, and the best path through each input.
Metrics backwardStep(const SisoInput& in, const Step& step, std::span<const float> alpha,
                     const Metrics& next_beta, std::array<float, 2>& best) {
    Metrics beta;
    for (std::size_t s = 0; s < kStates; ++s) {
        beta[s] = kUnreachable;
        const float a = alpha[step.t * kStates + s];
        for (std::size_t u = 0; u < 2; ++u) {
            const float b = next_beta[kTrellis.next[s][u]];
            if (!allowed(in, step, s, u) || b <= kReachable) continue;
            const float g = branch(step, s, u);
            beta[s] = std::max(beta[s], g + b);
            if (a > kReachable) best[u] = std::max(best[u], a + g + b);
        }
    }
    normalise(beta);
    return beta;
}

}  // namespace

void siso(const SisoInput& in, std::span<float> alpha, std::span<float> app) {
    forward(in, alpha);
    Metrics beta;
    beta.fill(kUnreachable);
    beta[0] = 0.0F;
    for (std::size_t t = in.systematic.size(); t-- > 0;) {
        std::array<float, 2> best = {kUnreachable, kUnreachable};
        beta = backwardStep(in, stepAt(in, t), alpha, beta, best);
        if (t < in.constraint.size()) app[t] = posterior(best[0], best[1]);
    }
}

}  // namespace ultra::fec
