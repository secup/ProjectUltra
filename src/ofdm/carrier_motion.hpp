#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

namespace ultra {
namespace ofdm {

// WITHIN-FRAME CHANNEL MOTION (2026-12-04, the 500 Hz steadiness test, connection_policy::
// withinFrameSteady). Fed each pilot reading |h| with the LOGICAL carrier it sits on; reports the
// power-weighted normalized lag-1 autocovariance of every carrier's successive readings,
//     sum_k w_k (E[|h_t| |h_t-1|] - mean_k^2) / mean_k^2,   w_k = mean_k^2.
// A channel that moves contributes its |H| variance times the readings' lag-1 correlation (one pilot
// revisit apart); noise, clipping and an IF filter's intersymbol interference are white from reading to
// reading and contribute nothing on average - no noise model. Indexed by logical carrier, never by
// pilot slot: scattered pilots rotate across carriers, so a slot's readings would mix carriers of
// different |H| (a filtered static band would read as motion).
// A frame "holds still" when its motion is no more than a 1 dB amplitude dip: 1 - 10^(-1/20) (the 500 Hz
// steadiness test, connection_policy::steadyMaxTemporalCv). NOT a Doppler-prior input: |H| is blind to
// a residual-CFO phase rotation, and a 0.1 Hz prior on "still" frames took wideband AWGN 17 dB 16QAM
// R3/4 from 89 to 63 decoded frames of 100 (2026-12-04, reverted).
inline float stillFrameMaxMotion() { return 1.0f - std::pow(10.0f, -1.0f / 20.0f); }

class CarrierMotionAccumulator {
public:
    void reset(size_t carriers) {
        sum_.assign(carriers, 0.0);
        lag_.assign(carriers, 0.0);
        prev_.assign(carriers, 0.0);
        first_.assign(carriers, 0.0);
        n_.assign(carriers, 0);
        pairs_.assign(carriers, 0);
    }
    void clear() { reset(0); }
    size_t carriers() const { return sum_.size(); }

    void add(size_t carrier, float magnitude) {
        if (carrier >= sum_.size() || !std::isfinite(magnitude)) return;
        sum_[carrier] += magnitude;
        if (n_[carrier] == 0) first_[carrier] = magnitude;
        if (n_[carrier] > 0) {
            lag_[carrier] += static_cast<double>(magnitude) * prev_[carrier];
            ++pairs_[carrier];
        }
        prev_[carrier] = magnitude;
        ++n_[carrier];
    }

    // The power-weighted normalized lag-1 autocovariance (may be slightly negative on a still
    // channel); < -0.5 sentinel (-1) when no carrier has three readings.
    float autocovariance() const {
        double num = 0.0, den = 0.0;
        for (size_t k = 0; k < sum_.size(); ++k) {
            if (n_[k] < 3 || pairs_[k] < 2) continue;
            const double mean = sum_[k] / n_[k];
            if (!(mean > 0.0)) continue;
            const double pairs = pairs_[k];
            const double centred =
                (lag_[k] - mean * (2.0 * sum_[k] - first_[k] - prev_[k]) + pairs * mean * mean) / pairs;
            num += centred;  // w_k x C_k / mean_k^2 with w_k = mean_k^2
            den += mean * mean;
        }
        return den > 0.0 ? static_cast<float>(num / den) : -1.0f;
    }

    // The motion as an amplitude CV: sqrt of the autocovariance's positive part (-1 if unmeasured).
    static float motion(float autocov) {
        if (!(autocov > -0.5f)) return -1.0f;
        return std::sqrt(autocov > 0.0f ? autocov : 0.0f);
    }

private:
    std::vector<double> sum_, lag_, prev_, first_;
    std::vector<int> n_, pairs_;
};

}  // namespace ofdm
}  // namespace ultra
