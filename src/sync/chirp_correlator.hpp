#pragma once

// The matched-filter statistic of both sweeps of a dual chirp, sample by sample. S = |c|^2 /
// (E_x E_t): c the correlation of the band-limited analytic input with the sweep, E_x the input's
// energy under the sweep, E_t the sweep's. With band noise alone S * TB is exponential with mean
// 1 (TB: the sweep's duration times the band's noise bandwidth); a clean sweep gives S * TB = TB.
// A ratio: no absolute level enters, and the filters' own rounding counts as noise, so digital
// silence beside a strong signal reads nothing (docs/design/sync.md).

#include <cstddef>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "dsp/fir.hpp"
#include "sync/chirp.hpp"

namespace ultra::sync {

// Matched outputs at the same lag as the statistic, before power and normalization.
struct ChirpCorrelations {
    dsp::Complex up;
    dsp::Complex down;
};

struct ChirpStatistic {
    SampleTime position;  // the sweep start both statistics read, counted in input samples
    double up;            // S * TB for an up sweep starting there
    double down;          // and for a down sweep
    double band_energy;   // |b|^2 of the band output at input sample position + bandLead()
};

class ChirpCorrelator {
   public:
    // Given max_lag, the matched filters' blocks are as short as it needs, where their taps allow
    // (lag() says what it got): the statistic sooner for more work per sample.
    explicit ChirpCorrelator(const ChirpGeometry& geometry,
                             std::optional<SampleTime> max_lag = std::nullopt);

    // The next input sample, of any level; the stream's first is sample 0. The statistic trails
    // the input by the sweep's length and the filters' delays.
    ChirpStatistic step(float sample, ChirpCorrelations* matched = nullptr);

    double noiseBandwidthHz() const { return noise_bandwidth_hz_; }
    // How many input samples the statistic trails the sweep start it reads.
    SampleTime lag() const { return lag_; }
    double timeBandwidth() const { return time_bandwidth_; }
    // How many input samples the band output of a step leads the sweep start it reads.
    SampleTime bandLead() const { return band_lead_; }
    double templateEnergy() const { return template_energy_; }
    // The float arithmetic's error energy, as a share of the energy it acts on.
    double roundingShare() const { return arithmetic_floor_ / time_bandwidth_; }

   private:
    struct Filters;
    struct Energies {
        double window;  // under the template
        double span;    // over the FFT blocks the output comes from
        double band;    // of the band output entering this step
    };
    ChirpCorrelator(const ChirpGeometry& geometry, const Filters& filters,
                    std::optional<SampleTime> max_lag);
    Energies updateEnergies(dsp::Complex band);

    dsp::FftFir band_;
    dsp::FftFir up_;
    dsp::FftFir down_;
    std::size_t sweep_samples_;
    double template_energy_;
    double noise_bandwidth_hz_;
    double time_bandwidth_;
    SampleTime lag_;                   // output n reads the sweep starting at input n - lag_
    SampleTime band_lead_;             // band output n is input n - lag_ + band_lead_
    double arithmetic_floor_ = 0.0;    // the rounding's noise, per unit of span energy
    std::vector<double> energy_ring_;  // |b|^2 of the band output
    std::size_t energy_head_ = 0;
    double window_sum_ = 0.0;
    double span_sum_ = 0.0;
    std::size_t since_recount_ = 0;
    SampleTime now_ = 0;
};

}  // namespace ultra::sync
