#pragma once

// Tabulated bit-interleaved coded modulation information (docs/design/phy.md).
// Build once for an OFDM constellation. Neither direction allocates on lookup.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"

namespace ultra::phy {

enum class CurveLimit : std::uint8_t { None, Low, High, Invalid };

struct EquivalentSnr {
    double db;
    CurveLimit limit;
};

class InformationCurve {
   public:
    explicit InformationCurve(Modulation modulation);

    // Information per coded bit from linear Es/N0. Below the table use the
    // slope at zero. Above the table hold the last information value.
    double at(double snr) const;

    // Invert only the rising part of the table. At either limit report
    // the boundary in dB for all finite values at or beyond it.
    // Nonfinite information returns Invalid and a NaN reading.
    EquivalentSnr inverse(double information) const;

   private:
    double interpolate(std::size_t i, double t) const;

    std::vector<double> values_;
    std::vector<double> slopes_;
    std::size_t last_ = 0;  // end of the strictly increasing prefix
};

}  // namespace ultra::phy
