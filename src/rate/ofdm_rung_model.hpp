#pragma once

// Translate one OFDM DATA observation to a candidate rung at equal peak
// envelope power (docs/design/rate.md, OFDM member estimates).

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "phy/information_curve.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"

namespace ultra::rate {

// Linear powers at unit peak envelope power, in geometry order. Pilot
// restoration in the peak controller gives the two cell types different floors.
struct OfdmPowers {
    std::span<const double> data_coherent;
    std::span<const double> data_distortion;
    std::span<const double> pilot_coherent;
    std::span<const double> pilot_distortion;
};

struct MemberEstimate {
    double information;  // per coded bit, including erased cells
    phy::EquivalentSnr snr;
    std::size_t heard;     // usable cells, zero for a measured outage
    std::size_t censored;  // carriers at or above the source pilot ceiling
};

class OfdmRungModel {
   public:
    // Once at configuration. Copy the powers and prepare the target curve.
    static std::optional<OfdmRungModel> make(const phy::OfdmGeometry& geometry, RungCode rung,
                                             OfdmPowers powers);

    // Carrier-mean comparison for calibration. On a changing channel use
    // OfdmReducer while the individual cells are still available.
    std::optional<MemberEstimate> decodeFrom(const OfdmRungModel& source,
                                             const phy::OfdmDataEvidence& reading) const;

    // For calibration against another measurement of the same channel.
    std::optional<MemberEstimate> meterFrom(const OfdmRungModel& source,
                                            const phy::OfdmDataEvidence& reading) const;

   private:
    friend class OfdmReducer;

    enum class Domain : std::uint8_t { Data, Pilot };

    struct Power {
        double coherent;
        double distortion;

        double noiseFrom(double gain) const { return coherent / gain - distortion; }

        double translated(double gain, double noise) const {
            if (noise > 0.0) return coherent / (noise + distortion);
            // Unresolved external noise cannot justify a gain. Respect
            // the target's own distortion ceiling as well.
            return distortion > 0.0 ? std::min(gain, coherent / distortion) : gain;
        }
    };

    struct Bin {
        Power data;
        Power pilot;
        std::size_t coded;
    };

    OfdmRungModel(RungCode rung, const phy::OfdmShape& shape, OfdmPowers powers);
    std::optional<MemberEstimate> estimate(const OfdmRungModel& source,
                                           const phy::OfdmDataEvidence& reading,
                                           Domain domain) const;

    RungCode rung_;
    std::size_t carriers_;
    phy::InformationCurve curve_;
    std::array<Bin, phy::kWideOfdm.carriers> bins_{};
};

}  // namespace ultra::rate
