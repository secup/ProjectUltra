#pragma once

// The cells of a sweep (docs/design/tools.md, transfer_sweep): every --snr-db (A to B) with every
// --snr-ba-db (B to A; without it, the cell's A-to-B SNR) and every --direction (ab: A sends the
// file to B, ba: B to A), each with the level scripts (--level, both ways unless --level-ba).

#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "sim/level_profile.hpp"
#include "sweep_common/options.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/calls.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

// Fills plan.cells from plan.cell and the command line; why not, when it is malformed.
std::optional<Refusal> configureCells(Plan& plan, const Options& options);

// Materialize the planned level once for this seed, before running either station.
TransferCell onSeed(const TransferCell& cell, std::uint64_t seed);

// Whole calls' own rules: each SNR within SPEC's matrix both ways, no two cells alike, an OFDM
// rung. A call's ceilings are at the highest SNR its data path reaches (its script's top).
std::optional<Refusal> callCellsRefusal(const std::vector<TransferCell>& cells);
std::optional<Ceilings> ceilingsOf(const TransferCell& cell);

// The columns that name a cell beyond its A-to-B SNR, headed kCellColumns: its direction, its
// B-to-A SNR and each way's level script ("none", its points as "T:DB T:DB ...", or a slow fade).
inline constexpr const char* kCellColumns = "direction,snr_ba_db,level_ab,level_ba";
void writeCellColumns(std::ostream& out, const TransferCell& cell);
std::string levelId(const sim::LevelProfile& level);

}  // namespace ultra::sweep
