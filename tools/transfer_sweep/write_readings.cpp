#include "transfer_sweep/write_readings.hpp"

#include <array>
#include <cstddef>
#include <iomanip>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "engine/data_reducers.hpp"
#include "phy/ofdm.hpp"
#include "rate/ofdm_reducer.hpp"

namespace ultra::sweep {
namespace {

using engine::TraceKind;

// The equivalent SNR at each rung; false for a member that left no reading.
bool equivalents(const rate::OfdmReducer& reducer, const phy::MemberInformation& information,
                 std::array<double, kOfdmRungCodes.size()>& db) {
    for (std::size_t i = 0; i < db.size(); ++i) {
        const auto x = reducer.equivalent(information, kOfdmRungCodes[i]);
        if (x.limit == phy::CurveLimit::Invalid) return false;
        db[i] = x.db;
    }
    return true;
}

// For each member read, the Settled of its burst, which follows it; null where the descriptor was
// lost, since its members may have been read in the wrong shape. A burst abandoned for the next
// chirp has the next one's number, so the walk back from a Settled ends at its slot 0.
std::vector<const engine::CallTrace*> burstsOf(std::span<const engine::CallTrace> receiver) {
    std::vector<const engine::CallTrace*> bursts(receiver.size(), nullptr);
    const engine::CallTrace* settled = nullptr;
    for (std::size_t i = receiver.size(); i > 0; --i) {
        const auto& row = receiver[i - 1];
        if (row.kind == TraceKind::Settled) settled = row.rung == row.read_rung ? &row : nullptr;
        if (row.kind != TraceKind::MemberRead || settled == nullptr) continue;
        if (row.call == settled->call && row.rx_burst == settled->rx_burst) bursts[i - 1] = settled;
        if (row.slot == 0) settled = nullptr;
    }
    return bursts;
}

}  // namespace

void writeReadingColumns(std::ostream& out) {
    out << "cell,seed,rx_burst,rung,slot,last,alone";
    for (const RungCode rung : kOfdmRungCodes)
        out << ",x_db_r" << static_cast<unsigned>(rung.value);
    out << '\n';
}

bool writeReadings(std::ostream& out, std::string_view call, Band band,
                   std::span<const engine::CallTrace> receiver) {
    const rate::OfdmReducer* reducer = engine::DataReducers::shared().reducerFor(phy::ofdmOf(band));
    if (reducer == nullptr) return false;
    const std::vector<const engine::CallTrace*> bursts = burstsOf(receiver);
    for (std::size_t i = 0; i < receiver.size(); ++i) {
        const engine::CallTrace* burst = bursts[i];
        std::array<double, kOfdmRungCodes.size()> db{};
        if (burst == nullptr || !isOfdm(burst->rung) ||
            !equivalents(*reducer, receiver[i].information, db))
            continue;
        const auto& row = receiver[i];
        out << call << row.rx_burst << ',' << static_cast<unsigned>(burst->rung.value) << ','
            << row.slot << ',' << (row.slot + 1 == burst->count + burst->failed) << ','
            << (row.read == engine::TraceRead::Decoded && row.count == 1);
        for (const double x : db)
            out << ',' << x;
        out << '\n';
    }
    return static_cast<bool>(out);
}

std::string readingRows(std::size_t cell, std::uint64_t seed, Band band,
                        std::span<const engine::CallTrace> receiver) {
    std::ostringstream rows;
    rows << std::setprecision(17);
    const std::string call = std::to_string(cell) + "," + std::to_string(seed) + ",";
    if (!writeReadings(rows, call, band, receiver))
        throw std::runtime_error("cannot write the readings");
    return rows.str();
}

}  // namespace ultra::sweep
