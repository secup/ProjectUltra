#include <array>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <utility>

#include "sim/level_profile.hpp"
#include "sim/random.hpp"
#include "transfer_sweep/calls.hpp"

namespace ultra::sweep {

namespace {

// rate.md's slow level experiment changes one parameter at a time.
struct Profile {
    double sigma_db;
    double tau_s;
    const char* label;
};

constexpr std::array<Profile, 5> kProfiles{{
    {3.0, 60.0, "qsb-3-60"},
    {1.5, 60.0, "qsb-1.5-60"},
    {6.0, 60.0, "qsb-6-60"},
    {3.0, 30.0, "qsb-3-30"},
    {3.0, 120.0, "qsb-3-120"},
}};

double duration(const Plan& plan) {
    return airSeconds(samplesOf(plan.cell.timeout_s), 0.0);
}

bool explicitLevels(Plan& plan, const std::string& text) {
    const auto list = parseNumbers(text);
    if (!list || list->size() < 4 || list->size() % 2 != 0 || list->front() != 0.0) return false;
    std::vector<sim::LevelPoint> points;
    for (std::size_t i = 0; i < list->size(); i += 2) {
        const double t = (*list)[i];
        const double db = (*list)[i + 1];
        if (!points.empty() && t <= points.back().t_s) return false;
        // Explicit steps use the same SNR range as the stationary sweep.
        for (const double snr : plan.snrs)
            if (snr + db < -12.0 || snr + db > 25.0) return false;
        points.push_back({.t_s = t, .db = db});
    }
    if (points.back().t_s < duration(plan)) return false;
    plan.cell.level = sim::LevelProfile(std::move(points));
    plan.fading_name += "/levels";
    return true;
}

}  // namespace

bool configureLevels(Plan& plan, const Options& options) {
    if (options.contains("levels"))
        return !options.contains("qsb") && explicitLevels(plan, options.at("levels"));
    if (!options.contains("qsb")) return true;
    const auto values = parseNumbers(options.at("qsb"));
    if (!values || values->size() != 2) return false;
    for (const auto& profile : kProfiles) {
        if (profile.sigma_db != values->front() || profile.tau_s != values->back()) continue;
        plan.sigma_db = profile.sigma_db;
        plan.tau_s = profile.tau_s;
        plan.fading_name += "/";
        plan.fading_name += profile.label;
        return true;
    }
    return false;
}

sim::LevelProfile levelFor(const Plan& plan, std::uint64_t seed) {
    if (plan.sigma_db <= 0.0) return plan.cell.level;
    // The same one-second innovations for all arms and SNRs (rate.md).
    const auto stream = sim::Random(seed).child("transfer_sweep:level");
    return sim::slowFade(stream, plan.sigma_db, plan.tau_s, duration(plan), 1.0);
}

TransferCell trialFor(const Plan& plan, std::size_t row, std::uint64_t seed) {
    TransferCell cell = plan.cell;
    cell.snr_db = plan.snrs[row];
    cell.level = levelFor(plan, seed);
    // One shared trace per seed. A later SNR never overwrites the first.
    if (row == 0 && !cell.level.constant()) {
        const auto path = plan.output / ("levels-" + std::to_string(seed) + ".csv");
        std::ofstream out(path);
        out << "time_s,level_db\n" << std::setprecision(std::numeric_limits<double>::max_digits10);
        for (const auto& p : cell.level.points())
            out << p.t_s << ',' << p.db << '\n';
        out.close();
        if (!out) throw std::runtime_error("incomplete level trace");
    }
    return cell;
}

}  // namespace ultra::sweep
