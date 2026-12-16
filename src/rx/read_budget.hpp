#pragma once

// A station's time to read what it receives (docs/design/rx.md, Read budget; engine.md, Decode
// costs): the answer needs a burst's last frame read decode_bound after its last sample, and each
// read costs the station's own CPU a declared time. Every time in samples of real time. The rule
// reads settings, never a clock, so a replay decides alike.

#include <algorithm>
#include <array>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "phy/robust_family.hpp"

namespace ultra::rx {

// An OFDM member's reads: `read` a front end and one refused decode on one grid, `reread` the soft
// re-read. Zero: free.
struct OfdmReadCosts {
    SampleTime read = 0;
    SampleTime reread = 0;
};

// A robust frame's decodes: `read` a reading and its first decode (the chirp's CFO, or the other),
// `pass` each further decode (a demapping pass, or a join's first). Zero: free.
struct RobustReadCosts {
    SampleTime read = 0;
    SampleTime pass = 0;
};

// Each robust modem's read costs, one row per entry of phy's robust-modem table, in
// phy::kRobustModulations' order: a frame is charged its own modem's row (rx.md, Read budget). An
// OFDM modulation has no row.
using RobustCostTable = std::array<RobustReadCosts, phy::kRobustModulations.size()>;

// Every row at `costs`: a budget that prices every robust modem alike (robust_fer's --read-budget,
// tests).
constexpr RobustCostTable sameForEveryModem(RobustReadCosts costs) {
    RobustCostTable table{};
    table.fill(costs);
    return table;
}

// `modulation`'s row; none for a modulation with no robust modem (never a silent {0, 0}).
constexpr std::optional<RobustReadCosts> robustCosts(const RobustCostTable& table,
                                                     Modulation modulation) {
    const std::optional<std::size_t> row = phy::robustModemRow(modulation);
    if (!row) return std::nullopt;
    return table[*row];
}

struct ReadBudget {
    SampleTime decode_bound = 0;
    OfdmReadCosts ofdm{};
    RobustCostTable robust{};
};

// What a frame may spend after its own last sample when `after` samples of its burst follow it on
// the air (rx.md, Read budget): B(m) = end(last) + decode_bound - end(m).
constexpr SampleTime frameBudget(const ReadBudget& budget, SampleTime after) {
    return std::max<SampleTime>(0, after + budget.decode_bound);
}

// One frame's reads against its budget (none: every read runs). The first read is charged and
// always runs; each further one is spent, and runs, only if what was spent plus its own cost fits
// (trySpend).
class FrameAllowance {
   public:
    FrameAllowance() = default;
    explicit FrameAllowance(std::optional<SampleTime> budget) : budget_(budget) {}

    void charge(SampleTime cost) { spent_ += cost; }
    bool trySpend(SampleTime cost) {
        if (budget_ && spent_ + cost > *budget_) return false;
        spent_ += cost;
        return true;
    }

   private:
    std::optional<SampleTime> budget_;
    SampleTime spent_ = 0;
};

}  // namespace ultra::rx
