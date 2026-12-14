#pragma once

// The clip rule's need model (docs/design/tx.md, The clip ratio): the PEP over the noise per cell a
// rung needs at one (C, L), from each carrier's coherent power P_k and distortion floor D_k / P_k.
// Per carrier k of a fade g_k the decoder sees SINR_k = 1 / (1 / (g_k P_k x) + D_k / P_k); a frame
// decodes where its carriers' mean BICM information per coded bit clears the code's threshold
// (rate.md), so on a fading channel half the frames decode where the median over fades of that mean
// meets it. The need is the worst over AWGN and the three design channels
// (base/design_channel.hpp). The distortion fades with its own carrier's signal (D_k / P_k fixed
// per carrier); on a delayed path some can survive in a signal notch, a limit tx.md bounds (The
// clip ratio, The model).

#include <span>
#include <vector>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"

namespace ultra::tx {

// The BICM information per coded bit as a function of the SNR (linear), monotone cubic between
// the points of a table in dB.
class InformationCurve {
   public:
    explicit InformationCurve(Modulation modulation);
    double at(double snr) const;

   private:
    std::vector<double> values_;
    std::vector<double> slopes_;
};

class NeedModel {
   public:
    NeedModel(const phy::OfdmGeometry& geometry, Modulation modulation);

    // The x (dB, on the powers' unit) at which the median frame meets `threshold` (information per
    // coded bit) on the worst of the channels; infinite where the distortion alone keeps it below.
    double requiredDb(std::span<const double> coherent, std::span<const double> floor,
                      double threshold) const;

   private:
    InformationCurve curve_;
    std::vector<std::vector<double>> channels_;  // per channel, draw-major carrier gains
};

}  // namespace ultra::tx
