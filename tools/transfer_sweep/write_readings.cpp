#include "transfer_sweep/write_readings.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <map>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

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

// The Settled of each burst whose descriptor was read, by its call and number. Without it a
// burst's members may have been read in the wrong shape; an abandoned burst has none.
using Bursts = std::map<std::pair<std::uint32_t, std::uint32_t>, const engine::CallTrace*>;

Bursts burstsOf(std::span<const engine::CallTrace> receiver) {
    Bursts bursts;
    for (const engine::CallTrace& row : receiver)
        if (row.kind == TraceKind::Settled && row.rung == row.read_rung)
            bursts.insert_or_assign({row.call, row.rx_burst}, &row);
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
    const Bursts bursts = burstsOf(receiver);
    for (const engine::CallTrace& row : receiver) {
        if (row.kind != TraceKind::MemberRead) continue;
        const auto found = bursts.find({row.call, row.rx_burst});
        if (found == bursts.end()) continue;
        const engine::CallTrace* burst = found->second;
        std::array<double, kOfdmRungCodes.size()> db{};
        if (!isOfdm(burst->rung) || !equivalents(*reducer, row.information, db)) continue;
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
