#include "transfer_sweep/cells.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "engine/data_geometry.hpp"
#include "phy/ofdm.hpp"
#include "sim/random.hpp"

namespace ultra::sweep {

namespace {

// SPEC's matrix: a call's SNR, each way, from -12 to 25 dB.
constexpr double kLowestSnrDb = -12.0;
constexpr double kHighestSnrDb = 25.0;

// --direction's names, by the sender's station (TransferCell::sender).
constexpr std::array<std::string_view, 2> kDirections{"ab", "ba"};

std::optional<std::vector<std::size_t>> sendersOf(const std::string& list) {
    const auto items = parseList(list);
    if (!items) return std::nullopt;
    std::vector<std::size_t> senders;
    for (const std::string& item : *items) {
        const auto found = std::ranges::find(kDirections, item);
        if (found == kDirections.end()) return std::nullopt;
        senders.push_back(static_cast<std::size_t>(found - kDirections.begin()));
    }
    return senders;
}

std::optional<SlowFade> slowFadeOf(const std::string& text) {
    const auto colon = text.find(':');
    if (colon == std::string::npos) return std::nullopt;
    const auto sigma = parseNumber(text.substr(0, colon));
    const auto tau = parseNumber(text.substr(colon + 1));
    // The one-second innovation must not round to zero. Even a one-sigma excursion
    // must fit the simulator's power ratio before drawing a trace.
    if (!sigma || *sigma <= 0.0 || !std::isfinite(powerRatioFromDb(*sigma)) || !tau ||
        *tau <= 0.0 || std::exp(-1.0 / *tau) == 1.0)
        return std::nullopt;
    return SlowFade{*sigma, *tau};
}

// The physical cell, independent of grid order, worker, arm and interventions. Use the
// bits of each double (with one zero), so the name needs no platform decimal formatting.
std::string fadeStream(const TransferCell& cell) {
    const auto key = [](double x) {
        return std::to_string(std::bit_cast<std::uint64_t>(x == 0.0 ? 0.0 : x));
    };
    std::string name = "slow fade " + std::to_string(cell.sender);
    for (const auto& path : cell.paths)
        name += " " + key(path.snr_db);
    if (cell.fading) name += " " + key(cell.fading->delay_s) + " " + key(cell.fading->spread_hz);
    return name;
}

// Each B-to-A SNR given; none stands for the cell's A-to-B SNR.
std::optional<std::vector<std::optional<double>>> reverseSnrsOf(const std::string& list) {
    const auto values = parseNumbers(list);
    if (!values) return std::nullopt;
    return std::vector<std::optional<double>>(values->begin(), values->end());
}

// Every --snr-db with every --snr-ba-db and every --direction, nested in that order: the order of
// the rows and their files.
std::vector<TransferCell> gridOf(const TransferCell& base, const std::vector<double>& snrs,
                                 const std::vector<std::optional<double>>& reverse_snrs,
                                 const std::vector<std::size_t>& senders) {
    std::vector<TransferCell> cells;
    for (const double snr : snrs)
        for (const std::optional<double>& reverse_snr : reverse_snrs)
            for (const std::size_t sender : senders) {
                TransferCell& cell = cells.emplace_back(base);
                cell.paths[0].snr_db = snr;
                cell.paths[1].snr_db = reverse_snr.value_or(snr);
                cell.sender = sender;
            }
    return cells;
}

// The highest SNR a direction reaches: a script is linear between its points and held past its
// ends, so its top is its highest point.
double peakSnrDb(const PathSetting& path) {
    const auto& points = path.level.points();
    const double top_db =
        points.empty() ? 0.0 : std::ranges::max(points, {}, &sim::LevelPoint::db).db;
    return path.snr_db + top_db;
}

}  // namespace

std::optional<Refusal> configureCells(Plan& plan, const Options& options) {
    const auto snrs = parseOption(options, "snr-db", std::vector<double>{}, parseNumbers);
    if (!snrs || snrs->empty()) return Refusal{"--snr-db S[,S...]: the A-to-B SNRs in dB"};
    const auto reverse_snrs = parseOption(
        options, "snr-ba-db", std::vector<std::optional<double>>{std::nullopt}, reverseSnrsOf);
    if (!reverse_snrs) return Refusal{"--snr-ba-db S[,S...]: the B-to-A SNRs in dB"};
    const auto senders = parseOption(options, "direction", std::vector<std::size_t>{0}, sendersOf);
    if (!senders) return Refusal{"--direction ab|ba[,...]: the file goes A to B, or B to A"};
    const auto level = parseOption(options, "level", sim::LevelProfile{}, parseLevelScript);
    if (!level) return Refusal{"--level T:DB[,T:DB...]: dB at T s of air time, T from 0 rising"};
    const auto level_ba = parseOption(options, "level-ba", *level, parseLevelScript);
    if (!level_ba) return Refusal{"--level-ba T:DB[,T:DB...]: --level's form, for B to A"};
    if (const auto fade = options.find("slow-fade"); fade != options.end()) {
        if (options.contains("level") || options.contains("level-ba"))
            return Refusal{"--slow-fade replaces --level and --level-ba"};
        plan.cell.slow_fade = slowFadeOf(fade->second);
        if (!plan.cell.slow_fade)
            return Refusal{"--slow-fade SIGMA_DB:TAU_S: positive scale and correlation time"};
    }
    plan.cell.paths[0].level = *level;
    plan.cell.paths[1].level = *level_ba;
    plan.cells = gridOf(plan.cell, *snrs, *reverse_snrs, *senders);
    return std::nullopt;
}

TransferCell onSeed(const TransferCell& cell, std::uint64_t seed) {
    if (!cell.slow_fade) return cell;
    TransferCell call = cell;
    const auto [sigma, tau] = *cell.slow_fade;
    const auto random = sim::Random(seed).child(fadeStream(cell));
    const double duration_s = secondsFromSamples(samplesFromSeconds(cell.timeout_s));
    const auto level = sim::slowFade(random, sigma, tau, duration_s, 1.0);
    for (PathSetting& path : call.paths) {
        for (const auto& point : level.points()) {
            const double power = powerRatioFromDb(path.snr_db + point.db);
            if (!std::isfinite(power) || power <= 0.0)
                throw std::runtime_error("--slow-fade: level outside the power range");
        }
        path.level = level;
    }
    call.slow_fade.reset();
    return call;
}

std::optional<Ceilings> ceilingsOf(const TransferCell& cell) {
    return ceilings(cell.band, cell.first_rung, peakSnrDb(cell.paths.at(cell.sender)));
}

std::optional<Refusal> callCellsRefusal(const std::vector<TransferCell>& cells) {
    std::set<std::tuple<double, double, std::size_t>> seen;
    for (const TransferCell& cell : cells) {
        for (const PathSetting& path : cell.paths)
            if (path.snr_db < kLowestSnrDb || path.snr_db > kHighestSnrDb)
                return Refusal{"each SNR, both ways, within SPEC's matrix: -12 to 25 dB"};
        if (!seen.emplace(cell.paths[0].snr_db, cell.paths[1].snr_db, cell.sender).second)
            return Refusal{"two cells alike: --snr-db, --snr-ba-db and --direction repeat none"};
        if (!ceilingsOf(cell))
            return Refusal{"--rung: a DATA rung's code the band carries, or auto"};
    }
    return std::nullopt;
}

void writeCellColumns(std::ostream& out, const TransferCell& cell) {
    out << kDirections.at(cell.sender) << ',' << cell.paths[1].snr_db << ',';
    if (cell.slow_fade) {
        const auto [sigma, tau] = *cell.slow_fade;
        out << "slow-fade " << sigma << ':' << tau << ",slow-fade " << sigma << ':' << tau;
    } else {
        out << levelId(cell.paths[0].level) << ',' << levelId(cell.paths[1].level);
    }
}

// Every digit a double holds (as the records' other numbers), so two scripts never share an id.
std::string levelId(const sim::LevelProfile& level) {
    if (level.constant()) return "none";
    std::ostringstream id;
    id << std::setprecision(17);
    for (const sim::LevelPoint& point : level.points())
        id << (id.tellp() > 0 ? " " : "") << point.t_s << ':' << point.db;
    return id.str();
}

}  // namespace ultra::sweep
