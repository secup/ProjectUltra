#pragma once

// The channel estimate's prior, read from the frame itself: its observations, the model's
// correlations, the mean delay and the mean channel power, and the one-cell Wiener estimator over
// them (docs/design/phy.md, Channel estimate). Internal to phy: estimateChannel, residualNoise and
// choosePrior build on it; nothing outside phy includes it.

#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "dsp/cholesky.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy::prior {

// One observation of the channel: its place (time in half symbols from the first LTS symbol, so
// the LTS pair's mean sits on the grid; its carrier), its value with the mean delay's phase removed
// and the variance of its noise.
struct Observation {
    std::size_t half_symbol;
    std::size_t carrier;
    std::complex<double> value;
    double noise;
    double known_power = 1.0;  // |known cell|^2: a pilot's noise in the cell is noise * this
};

inline std::size_t distance(std::size_t a, std::size_t b) {
    return a > b ? a - b : b - a;
}

// The model's correlations on the frame's grid: R_t by distance in half symbols, R_f by distance
// in carriers.
struct Correlations {
    std::vector<double> time;
    std::vector<double> frequency;

    double between(std::size_t half_a, std::size_t carrier_a, std::size_t half_b,
                   std::size_t carrier_b) const {
        return time[distance(half_a, half_b)] * frequency[distance(carrier_a, carrier_b)];
    }
};

Correlations correlationsFor(const ChannelPrior& prior, std::size_t half_symbols,
                             std::size_t carriers, double half_symbol_s, double spacing_hz);

// The mean delay from the LTS channel's phase slope, each step weighted by its LMMSE share of
// signal at the frame's power (ofdm_prior.cpp); 0 at power 0.
double meanDelay(const LtsReading& lts, std::span<const double> noise, double power,
                 double spacing_hz);

// The mean delay's phase at a carrier, and every observation turned by it.
std::complex<double> centring(std::size_t carrier, double spacing_hz, double mean_delay_s);
void centre(std::vector<Observation>& observations, double spacing_hz, double mean_delay_s);

// The frame's mean channel power per cell from each observation's power less its stated noise:
// a stated noise too high reads the power low, to 0 (the start of crossPower and the first delay).
double meanPower(std::span<const Observation> observations);

// The frame's mean channel power per cell from pairs of observations, which no noise reading
// biases: the pairs' fit's mean given P >= 0, so never 0 where the pairs have any spread
// (ofdm_prior.cpp). Observations centred on the mean delay; `start` seeds the weights.
double crossPower(std::span<const Observation> observations, const Correlations& r, double start);

// How a cell's estimate picks its budget of observations: those the model correlates most with
// it (pilots, spares and the LTS pair, whose noise differs little), or those that alone would
// explain most of it, r^2 / (P + noise) (with a decode's data cells, whose noise spans orders of
// magnitude: an uncertain symbol near the cell must not displace a pilot further away).
enum class Ranking : std::uint8_t { Correlation, Information };

// One cell's Wiener estimate from the observations the ranking puts first.
class CellEstimator {
   public:
    CellEstimator(std::span<const Observation> observations, const Correlations& r, double power,
                  std::size_t budget, Ranking ranking = Ranking::Correlation)
        : observations_(observations),
          r_(r),
          power_(power),
          budget_(std::min(budget, observations.size())),
          ranking_(ranking),
          ranked_(observations.size()) {}

    // The estimate at (half_symbol, carrier) and its error variance, P - w^T P r, from every
    // observation but `left_out` (an index; none by default).
    double estimate(std::size_t half_symbol, std::size_t carrier, std::complex<double>& value,
                    std::size_t left_out = kNone) {
        value = 0.0;
        const std::size_t n =
            std::min(budget_, observations_.size() - (left_out < observations_.size() ? 1 : 0));
        if (n == 0) return power_;
        choose(half_symbol, carrier, left_out, n);
        matrix_.assign(n * n, 0.0);
        target_.resize(n);
        weights_.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            const Observation& a = observations_[chosen_[i]];
            for (std::size_t j = 0; j <= i; ++j) {
                const Observation& b = observations_[chosen_[j]];
                matrix_[i * n + j] = matrix_[j * n + i] =
                    power_ * r_.between(a.half_symbol, a.carrier, b.half_symbol, b.carrier);
            }
            matrix_[i * n + i] += a.noise;
            target_[i] = power_ * r_.between(a.half_symbol, a.carrier, half_symbol, carrier);
            weights_[i] = target_[i];
        }
        dsp::solveSpd(matrix_, weights_);
        double explained = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            value += weights_[i] * observations_[chosen_[i]].value;
            explained += weights_[i] * target_[i];
        }
        return std::max(0.0, power_ - explained);
    }

    // The last estimate regressed on the channel as `fit` describes it: the cross-power of the
    // channel with the estimate, P w^T r, and the estimate's power, w^T (P R + N) w (the
    // observations' noise independent, as the solve takes it).
    void regression(const Correlations& fit, std::size_t half_symbol, std::size_t carrier,
                    double& cross, double& power) const {
        cross = 0.0;
        power = 0.0;
        for (std::size_t i = 0; i < weights_.size() && i < chosen_.size(); ++i) {
            const Observation& a = observations_[chosen_[i]];
            cross +=
                weights_[i] * power_ * fit.between(a.half_symbol, a.carrier, half_symbol, carrier);
            double row = 0.0;
            for (std::size_t j = 0; j < weights_.size() && j < chosen_.size(); ++j) {
                const Observation& b = observations_[chosen_[j]];
                row += weights_[j] * power_ *
                       fit.between(a.half_symbol, a.carrier, b.half_symbol, b.carrier);
            }
            power += weights_[i] * (row + weights_[i] * a.noise);
        }
    }

    static constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

   private:
    struct Ranked {
        double correlation;
        std::size_t index;
    };

    // The budget's first observations by the ranking, ties to the earlier one so every platform
    // chooses the same set, in index order so every platform sums in the same order.
    void choose(std::size_t half_symbol, std::size_t carrier, std::size_t left_out, std::size_t n) {
        for (std::size_t i = 0; i < observations_.size(); ++i) {
            const Observation& o = observations_[i];
            const double r = r_.between(o.half_symbol, o.carrier, half_symbol, carrier);
            const double score = ranking_ == Ranking::Correlation ? r : r * r / (power_ + o.noise);
            ranked_[i] = {i == left_out ? -std::numeric_limits<double>::infinity() : score, i};
        }
        const auto before = [](const Ranked& a, const Ranked& b) {
            return a.correlation > b.correlation ||
                   (a.correlation == b.correlation && a.index < b.index);
        };
        std::nth_element(ranked_.begin(), ranked_.begin() + static_cast<std::ptrdiff_t>(n),
                         ranked_.end(), before);
        chosen_.clear();
        for (std::size_t i = 0; i < n; ++i)
            chosen_.push_back(ranked_[i].index);
        std::sort(chosen_.begin(), chosen_.end());
    }

    std::span<const Observation> observations_;
    const Correlations& r_;
    double power_;
    std::size_t budget_;
    Ranking ranking_;
    std::vector<Ranked> ranked_;
    std::vector<std::size_t> chosen_;
    std::vector<double> matrix_;
    std::vector<double> target_;
    std::vector<double> weights_;
};

// A frame's observations ready for the estimator: floored, centred on the mean delay, with the
// prior's power and the model's correlations.
struct Prepared {
    std::vector<Observation> observations;
    double power = 0.0;
    double mean_delay_s = 0.0;
    Correlations r;
};

Prepared prepare(const OfdmTables& tables, const OfdmCells& cells, const ChannelInputs& inputs);

// Each data symbol's observation (the LTS pair's mean is none) predicted from every other one, in
// the observations' order: visit(observation, its prediction, the estimator's error variance). The
// residual reading and the prior choice score these same cells.
template <typename Visit>
void leaveOneOut(const Prepared& prepared, CellEstimator& cell, Visit&& visit) {
    for (std::size_t i = 0; i < prepared.observations.size(); ++i) {
        const Observation& o = prepared.observations[i];
        if (o.half_symbol < 2 * kLtsSymbols) continue;
        std::complex<double> value;
        const double claim = cell.estimate(o.half_symbol, o.carrier, value, i);
        visit(o, value, claim);
    }
}

// Each residual pass updates the weights while the LTS floor and its counts stay fixed.
std::vector<std::size_t> ltsReadings(const ChannelInputs& inputs);
ResidualNoise residualPass(const OfdmTables& tables, const OfdmCells& cells,
                           const ChannelInputs& inputs, std::span<const double> floor,
                           std::span<const std::size_t> floor_readings);

}  // namespace ultra::phy::prior
