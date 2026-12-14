#include "phy/ofdm_evidence.hpp"

#include <array>
#include <cmath>
#include <complex>
#include <limits>

#include "base/units.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

static_assert(kOfdmMemberCells <= std::numeric_limits<std::uint16_t>::max());
static_assert(kNarrowOfdm.carriers <= kWideOfdm.carriers);

bool fits(const OfdmTables& tables, const OfdmSoftCells& soft) {
    const auto& shape = tables.shape;
    if (!isValid(shape)) return false;
    const auto bits = static_cast<std::size_t>(bitsPerSymbol(shape.modulation));
    return shape.air_bits == kOfdmMemberCells * bits && soft.cells.size() == kOfdmMemberCells &&
           tables.constellation.bits == bits &&
           tables.constellation.points.size() == (std::size_t{1} << bits) &&
           tables.roles.size() == dataSymbols(shape) * shape.geometry.carriers;
}

bool valid(const CellStatistic& cell) {
    return cell.g >= 0.0F && std::isfinite(cell.g) && std::isfinite(cell.z.real()) &&
           std::isfinite(cell.z.imag());
}

using Point = std::complex<double>;

struct ErrorPower {
    double reference = 0.0;
    double error = 0.0;

    void add(Point received, Point sent) {
        reference += std::norm(sent);
        error += std::norm(received - sent);
    }

    double db() const {
        if (reference == 0.0) return std::numeric_limits<double>::quiet_NaN();
        if (error == 0.0) return std::numeric_limits<double>::infinity();
        return dbFromPowerRatio(reference / error);
    }
};

// The nearest constellation point is the maximum likelihood symbol, not
// necessarily the symbol assembled from independently marginalised bits.
Point nearest(const Constellation& constellation, Point received) {
    double best = std::numeric_limits<double>::infinity();
    Point chosen{};
    for (const auto point : constellation.points) {
        const double distance = std::norm(received - Point(point));
        if (distance < best) {
            best = distance;
            chosen = point;
        }
    }
    return chosen;
}

}  // namespace

OfdmDataEvidence ofdmDataEvidence(const OfdmTables& tables, const OfdmSoftCells& soft) {
    if (!fits(tables, soft)) return {};
    OfdmDataEvidence result;
    const std::size_t carriers = tables.shape.geometry.carriers;
    std::array<double, kWideOfdm.carriers> signal{};
    ErrorPower evm;
    std::size_t next = 0;
    for (std::size_t i = 0; i < tables.roles.size(); ++i) {
        const auto role = tables.roles[i];
        if (role == kPilotCell || role == kSpareCell) continue;
        if (static_cast<std::size_t>(role) != next || next >= soft.cells.size()) return {};
        const CellStatistic& cell = soft.cells[next++];
        if (!valid(cell)) return {};
        const std::size_t k = i % carriers;
        auto& bin = result.bins[k];
        ++bin.coded;
        if (cell.g == 0.0F) {
            ++bin.erased;
            continue;
        }
        signal[k] += cell.g;
        const Point received = Point(cell.z) / static_cast<double>(cell.g);
        evm.add(received, nearest(tables.constellation, received));
    }
    if (next != kOfdmMemberCells) return {};
    for (std::size_t k = 0; k < carriers; ++k) {
        auto& bin = result.bins[k];
        const int heard = bin.coded - bin.erased;
        if (heard > 0) bin.sinr = static_cast<float>(signal[k] / heard);
    }
    result.carriers = static_cast<std::uint32_t>(carriers);
    result.hard_evm_db = static_cast<float>(evm.db());
    return result;
}

double ofdmReferenceEvmDb(const OfdmTables& tables, const OfdmSoftCells& soft,
                          std::span<const std::uint8_t> air) {
    constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    if (!fits(tables, soft) || air.size() != tables.shape.air_bits / 8) return kNone;
    const std::size_t bits = tables.constellation.bits;
    ErrorPower evm;
    for (std::size_t i = 0; i < soft.cells.size(); ++i) {
        const CellStatistic& cell = soft.cells[i];
        if (!valid(cell)) return kNone;
        if (cell.g == 0.0F) continue;
        std::size_t label = 0;
        for (std::size_t b = i * bits; b < (i + 1) * bits; ++b)
            label = (label << 1U) | ((air[b / 8] >> (7 - b % 8)) & 1U);
        evm.add(Point(cell.z) / static_cast<double>(cell.g), tables.constellation.points[label]);
    }
    return evm.db();
}

}  // namespace ultra::phy
