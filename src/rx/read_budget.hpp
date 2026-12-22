#pragma once

// A station's time to read what it receives (docs/design/rx.md, Read budget; engine.md, Decode
// costs): the answer needs a burst's last frame read decode_bound after its last sample, and each
// read costs the station's own CPU a declared time. Every time in samples of real time. The rule
// reads settings, never a clock, so a replay decides alike.

#include <algorithm>
#include <array>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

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

// A read that must run: its frame's last sample, absolute, its cost, and when it must have ended.
struct ReservedRead {
    SampleTime ready = 0;
    SampleTime cost = 0;
    SampleTime deadline = 0;
};

// Such reads, in the order their frames end. An OFDM anchor's primaries not yet run are all due
// at the burst's last place plus decode_bound; a control frame's first read, decode_bound after
// its own end.
using Reservation = std::vector<ReservedRead>;

// One candidate's reads under an OFDM anchor on the station's one CPU (rx.md, Read budget), in
// absolute samples of real time: a read starts once its frame has arrived and the reads before it
// have ended. Alone, a member's reads fit its own airtime (the readers' asserts); beside a second
// hypothesis's they need not, so a further read runs only if every reserved read (the anchor's
// primaries, and the first reads of the control frames its chirp may head instead) still ends by
// its deadline after it, or no later than without it.
class ReadLedger {
   public:
    void run(SampleTime ready, SampleTime cost) {
        busy_ = std::max(busy_, ready) + cost;
        ended_ = std::max(ended_, input_) + cost;
    }
    // The stream has reached `input`: the reads run from here on start no earlier. Only delay()
    // reads it, never canRun.
    void arrive(SampleTime input) { input_ = input; }
    // How long after the input that has arrived the reads run so far end.
    SampleTime delay() const { return std::max<SampleTime>(0, ended_ - input_); }
    bool canRun(SampleTime ready, SampleTime cost, SampleTime limit,
                const Reservation& reserved) const {
        SampleTime with = std::max(busy_, ready) + cost;
        if (with > limit) return false;
        SampleTime without = busy_;
        auto anchor = reserved.begin();
        auto control = controls_.begin();
        while (anchor != reserved.end() || control != controls_.end()) {
            const bool anchors = control == controls_.end() ||
                                 (anchor != reserved.end() && anchor->ready <= control->ready);
            const ReservedRead& read = anchors ? *anchor++ : *control++;
            with = std::max(with, read.ready) + read.cost;
            without = std::max(without, read.ready) + read.cost;
            if (with > read.deadline && with > without) return false;
        }
        return true;
    }
    // The control frames' first reads, held beside every read's own reservation from here on.
    void expectControls(Reservation controls) { controls_ = std::move(controls); }
    bool tryRun(SampleTime ready, SampleTime cost, SampleTime limit, const Reservation& reserved) {
        if (!canRun(ready, cost, limit, reserved)) return false;
        run(ready, cost);
        return true;
    }

   private:
    Reservation controls_{};
    SampleTime busy_ = 0;
    SampleTime input_ = 0;
    SampleTime ended_ = 0;
};

// A frame's place in its candidate's ledger: the frame's last sample, absolute, and the anchor's
// primaries its further reads must leave on time. Without an anchor the ledger only records.
struct LedgerEntry {
    std::shared_ptr<ReadLedger> ledger;
    SampleTime ready = 0;
    Reservation reserved{};
    bool limits = true;
};

// One frame's reads against its budget (none: every read runs). The first read is charged and
// always runs; each further one is spent, and runs, only if what was spent plus its own cost fits
// (trySpend) and, under an OFDM anchor, its ledger lets it run.
class FrameAllowance {
   public:
    FrameAllowance() = default;
    explicit FrameAllowance(std::optional<SampleTime> budget,
                            std::optional<LedgerEntry> entry = std::nullopt)
        : budget_(budget), entry_(budget ? std::move(entry) : std::nullopt) {}

    void charge(SampleTime cost) {
        spent_ += cost;
        if (entry_) entry_->ledger->run(entry_->ready, cost);
    }
    // Whether trySpend would take `cost` now.
    bool affords(SampleTime cost) const {
        if (!budget_) return true;
        return spent_ + cost <= *budget_ &&
               (!entry_ || !entry_->limits ||
                entry_->ledger->canRun(entry_->ready, cost, entry_->ready + *budget_,
                                       entry_->reserved));
    }
    bool trySpend(SampleTime cost) {
        if (!affords(cost)) return false;
        charge(cost);
        return true;
    }

   private:
    std::optional<SampleTime> budget_;
    std::optional<LedgerEntry> entry_;
    SampleTime spent_ = 0;
};

}  // namespace ultra::rx
