#include "transfer_sweep/write_readings.hpp"

#include <array>
#include <cstddef>
#include <map>
#include <ostream>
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

}  // namespace

void writeReadingColumns(std::ostream& out) {
    out << "cell,seed,rx_burst,rung,slot,alone";
    for (const RungCode rung : kOfdmRungCodes)
        out << ",x_db_r" << static_cast<unsigned>(rung.value);
    out << '\n';
}

bool writeReadings(std::ostream& out, std::string_view call,
                   std::span<const engine::CallTrace> receiver) {
    const rate::OfdmReducer* reducer = engine::DataReducers::shared().reducerFor(phy::kWideOfdm);
    if (reducer == nullptr) return false;
    // A burst's rung is known once it settles, behind its members. Without its descriptor its
    // members may have been read in the wrong shape.
    std::map<std::pair<std::uint32_t, std::uint32_t>, RungCode> rungs;
    for (const auto& row : receiver)
        if (row.kind == TraceKind::Settled && row.rung == row.read_rung)
            rungs[{row.call, row.rx_burst}] = row.rung;
    for (const auto& row : receiver) {
        if (row.kind != TraceKind::MemberRead) continue;
        const auto rung = rungs.find({row.call, row.rx_burst});
        std::array<double, kOfdmRungCodes.size()> db{};
        if (rung == rungs.end() || !isOfdm(rung->second) ||
            !equivalents(*reducer, row.information, db))
            continue;
        out << call << row.rx_burst << ',' << static_cast<unsigned>(rung->second.value) << ','
            << row.slot << ',' << row.alone;
        for (const double x : db)
            out << ',' << x;
        out << '\n';
    }
    return static_cast<bool>(out);
}

}  // namespace ultra::sweep
