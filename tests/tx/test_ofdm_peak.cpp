#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

namespace {

// A wideband 16QAM frame whose air bits all carry one label: every data cell is that one point.
struct OneLabelFrame {
    phy::OfdmTables tables;
    std::vector<float> reference;
};

OneLabelFrame oneLabelFrame(std::uint8_t byte) {
    constexpr std::size_t kAirBits = std::size_t{4} * 600;
    OneLabelFrame out{.tables = phy::ofdmTables({.geometry = phy::kWideOfdm,
                                                 .modulation = Modulation::Qam16,
                                                 .pilot_spacing = 8,
                                                 .air_bits = kAirBits}),
                      .reference = {}};
    const std::vector<std::uint8_t> air(kAirBits / 8, byte);
    phy::ofdmModulate(out.tables, air, 0.1, out.reference);
    return out;
}

std::vector<float> scaled(const std::vector<float>& audio, float gain) {
    std::vector<float> out(audio);
    for (float& s : out)
        s *= gain;
    return out;
}

}  // namespace

// Codex on b47adbbc: a payload's own mean cell power, not the constellation's unit mean. Frames
// of one 16QAM point each (labels 10 and 15: one far from the origin, one near it, checked below)
// at the same gain read that point's power times the gain's square; a reading referenced to the
// constellation's mean would give the gain's square for both.
ULTRA_TEST(aPayloadsOwnPointsSetItsDeliveredPower) {
    const phy::Constellation qam = phy::constellationOf(Modulation::Qam16);
    CHECK(std::norm(qam.points[10]) > 1.5 && std::norm(qam.points[15]) < 0.5);
    for (const std::uint8_t byte : {std::uint8_t{0xAA}, std::uint8_t{0xFF}}) {
        const OneLabelFrame frame = oneLabelFrame(byte);
        const double point = std::norm(qam.points[byte & 0x0FU]);
        const DataCellPowers powers =
            dataCellPowers(frame.tables, scaled(frame.reference, 2.0F), frame.reference);
        CHECK_NEAR(powers.total, 4.0 * point, 1e-4 * point);
        CHECK_NEAR(powers.coherent, powers.total, 1e-6 * powers.total);
    }
}

// Codex on b47adbbc: a distortion-free copy leaves no residual. In float, summing the cross term
// over a frame cancels to about -60 dB of spurious distortion; in double it stays under -100.
ULTRA_TEST(aCleanCopyLeavesNoResidual) {
    const OneLabelFrame frame = oneLabelFrame(0x5A);
    const DataCellPowers powers =
        dataCellPowers(frame.tables, scaled(frame.reference, 0.1F), frame.reference);
    CHECK(powers.coherent > 0.0);
    CHECK((powers.total - powers.coherent) / powers.coherent < 1e-10);
}

}  // namespace ultra::tx
