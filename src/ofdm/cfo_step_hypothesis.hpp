#pragma once

// A failed OFDM frame's CFO-step hypothesis: the CFO it is demodulated at once more (INV-CFO-007).
// One rule for every OFDM site - the control-first frame, a burst member, a lone frame
// (ARCHITECTURE_PLAN Layer 2 slice 6).
//
// A frame reads the CFO error it ran with twice:
//   - its LTS pair (lts_cfo::stepHypothesisHz, recorded as a TOTAL in lts_step_cfo_hz when the
//     prior cannot explain it): coarse - sigma ~1.3 Hz at AWGN 3 dB - and read over one symbol
//     period, so unambiguous to +-fs / (2 N) (23.4 Hz wideband, 11.7 Hz at 500 Hz);
//   - its pilots' common-phase slope over the data symbols (cpe_cfo.hpp): fine - ~0.05 Hz over
//     28 symbols - but unwrapped symbol to symbol, so ambiguous modulo 1 / T_sym (41.7 Hz
//     wideband, 20.8 Hz at 500 Hz), and no measurement at all when its unwrap may have slipped
//     (cpe_cfo::kMaxExpectedSlips: a fade, or an error near half the symbol rate).
// They read one quantity, and the hypothesis is the finer reading. When the slope is at least as
// fine as the pair (cpe_cfo::certifies) and lies within the two readings' joint error of the
// pair's step,
//     |slope - lts| <= z sqrt(sigma_lts^2 + sigma_cpe^2 + sigma_D^2),  z = kSignificanceSigmas,
// the slope decides: significant (at the LTS stage's level, t over K - 1), it is the hypothesis;
// not significant, the frame ran at the right CFO and there is no step to ask about. A slope that
// disagrees (an alias of a step past half the symbol rate, a slope bent by ICI, a pair that read a
// false peak the slope cannot) leaves the pair's step. sigma_D (the design channel's Doppler) is
// in the joint error because the pair reads the channel's frequency over two symbols, the slope
// its mean over the frame.
// A frame whose pair offers no step asks its slope alone only when the caller allows it (a lone
// data frame, BUG-FAILED-FRAME-CFO-LATCH); a burst member or a control-first frame does not.
//
// Why (BUG-CFO-STEP-COARSE-READING-ADOPTED, 2026-12-12): the pair's step was the hypothesis
// whenever it existed. A QPSK R1/4 frame decodes through ~2 Hz of error (the CPE correction
// follows it), so a frame that failed at a certified 5.3 Hz on a 7.3 Hz link also decoded at its
// pair's 8.8-9.1 Hz reading - and the CRC-proven step put the session 1.5-1.8 Hz off the link
// (StreamingConfig, AWGN 3 dB, 40 channel seeds: 5 of 5 pair-reading adoptions off the link by
// more than 0.5 Hz, every slope adoption within 0.07 Hz; Linux CI drew such a realization).
//
// The re-demodulation at a slope hypothesis holds the LTS stage: the coarser pair would correct
// the finer reading straight back (StreamingDecoder::cfo_prior_held_for_redemod_).

#include "ofdm/cpe_cfo.hpp"
#include "ofdm/lts_cfo_update.hpp"

#include <cmath>
#include <limits>

namespace ultra {
namespace cfo_step {

struct Hypothesis {
    double cfo_hz = std::numeric_limits<double>::quiet_NaN();  // TOTAL CFO to demodulate at
    bool from_slope = false;                                   // the pilots' slope, not the pair
    bool valid() const { return std::isfinite(cfo_hz); }
    const char* readingName() const { return from_slope ? "pilot phase slope" : "LTS"; }
};

// m: the demodulation's own measurement. ran_at_hz: the CFO it ran at (the waveform's
// estimatedCFO(): its NCO plus any correction its LTS stage applied - none when the pair offers a
// step). slope_alone: whether the slope may ask when the pair offers no step.
inline Hypothesis finest(const cpe_cfo::FrameMeasurement& m, double ran_at_hz, bool slope_alone) {
    Hypothesis h;
    const bool pair_step = std::isfinite(m.lts_step_cfo_hz);
    const bool slope_fine = std::isfinite(ran_at_hz) && cpe_cfo::certifies(m) &&
                            std::isfinite(m.cpe.cfo_hz);
    const bool slope_significant =
        slope_fine &&
        cpe_cfo::significant(m.cpe, lts_cfo::significanceThreshold(m.cpe.symbols - 1));
    const double slope_total = ran_at_hz + m.cpe.cfo_hz;
    if (pair_step) {
        if (slope_fine) {
            const double joint_sigma = std::sqrt(
                m.lts_sigma_hz * m.lts_sigma_hz + m.cpe.sigma_hz * m.cpe.sigma_hz +
                lts_cfo::kDesignDopplerSigmaHz * lts_cfo::kDesignDopplerSigmaHz);
            if (std::abs(slope_total - m.lts_step_cfo_hz) <=
                lts_cfo::kSignificanceSigmas * joint_sigma) {
                if (slope_significant) {
                    h.cfo_hz = slope_total;
                    h.from_slope = true;
                }
                return h;
            }
        }
        h.cfo_hz = m.lts_step_cfo_hz;
        return h;
    }
    if (slope_alone && slope_significant) {
        h.cfo_hz = slope_total;
        h.from_slope = true;
    }
    return h;
}

}  // namespace cfo_step
}  // namespace ultra
