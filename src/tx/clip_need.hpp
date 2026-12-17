#pragma once

// The clip rule's need model (docs/design/tx.md, The clip ratio): the PEP over the noise per cell a
// frame needs at one clip setting, from each carrier's coherent power P_k and distortion floor
// D_k / P_k. One model for every shaped envelope: an OFDM rung's (C, L) and a robust modem's C.
// Per carrier k of a fade g_k the decoder sees SINR_k = 1 / (1 / (g_k P_k x) + D_k / P_k); a frame
// decodes where its carriers' mean BICM information per coded bit clears the code's threshold
// (rate.md), so on a fading channel half the frames decode where the median over fades of that mean
// meets it. The need is the worst over AWGN and the three design channels
// (base/design_channel.hpp). The distortion fades with its own carrier's signal (D_k / P_k fixed
// per carrier); on a delayed path some can survive in a signal notch, a limit tx.md bounds (The
// clip ratio, The model).

#include <functional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "phy/information_curve.hpp"
#include "phy/ofdm.hpp"

namespace ultra::tx {

using InformationCurve = phy::InformationCurve;

// Information per coded bit against a cell's SINR (linear), on the scale P_k and D_k are read on.
using Information = std::function<double(double)>;

class NeedModel {
   public:
    // Carriers at `carrier_hz`, each cell's information from `information`.
    NeedModel(std::span<const double> carrier_hz, Information information);
    // An OFDM geometry's carriers and its BICM curve for `modulation`.
    NeedModel(const phy::OfdmGeometry& geometry, Modulation modulation);

    // The x (dB, on the powers' unit) at which the median frame meets `threshold` (information per
    // coded bit) on the worst of the channels; infinite where the distortion alone keeps it below.
    double requiredDb(std::span<const double> coherent, std::span<const double> floor,
                      double threshold) const;

   private:
    Information information_;
    std::vector<std::vector<double>> channels_;  // per channel, draw-major carrier gains
};

// A clip candidate's need under `model` (requiredDb, its floor each carrier's distortion over its
// coherent power): infinite where its neighbours at `mask_dbc` break the mask's margin.
double clipNeedDb(const NeedModel& model, std::span<const double> coherent,
                  std::span<const double> distortion, double threshold, double mask_dbc);

}  // namespace ultra::tx
