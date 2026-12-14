#include "sync_cost/report.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>

#include "base/units.hpp"

namespace ultra::synccost {

namespace {

constexpr std::string_view kHeader =
    "rung,geometry,channel,order,dial_hz,clock_ppm,clip_ratio,passes,snr_db,seed,data_es_n0_db,"
    "false_events,acquired,acquired_wrong_order,acquired_attempts,acquired_alternate,"
    "handed,handed_wrong_order,handed_attempts,handed_alternate";

std::ofstream openCsv(const std::string& path) {
    if (path.empty()) return {};
    const bool append = std::filesystem::exists(path) && std::filesystem::file_size(path) > 0;
    if (append) {
        std::ifstream in(path, std::ios::binary);
        std::string line;
        if (!std::getline(in, line) || line != kHeader)
            throw std::runtime_error("incompatible outcomes header");
        in.seekg(-1, std::ios::end);
        if (in.get() != '\n') throw std::runtime_error("incomplete outcomes file");
    }
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(path, std::ios::app | std::ios::binary);
    if (!append) file << kHeader << '\n';
    return file;
}

std::string row(const Arm& arm) {
    constexpr std::array kNames{"success", "miss", "wrong_lock", "decode_failure", "wrong_accept"};
    return std::format("{},{},{},{}", kNames.at(static_cast<std::size_t>(arm.result)),
                       static_cast<int>(arm.wrong_order), arm.attempts,
                       static_cast<int>(arm.alternate));
}

std::string setupText(const Plan& plan) {
    const Setup& s = plan.setup;
    return std::format("{},{}/cp{},{},{},{},{},{},{}", s.rung.code.value,
                       s.geometry == phy::kWideOfdm ? "wide" : "narrow", s.geometry.cp_samples,
                       plan.fading, s.order == sync::ChirpOrder::DownUp ? "down-up" : "up-down",
                       s.dial_hz, s.clock_ppm, s.control.clip_ratio, s.control.iterations);
}

void measure(Runner& runner, const Plan& plan, double db, std::ofstream& file) {
    std::size_t acquired = 0, handed = 0;
    double power = 0.0;
    std::size_t extras = 0;
    for (std::uint64_t f = 0; f < plan.frames; ++f) {
        const auto seed = plan.seed + f;
        const Trial t = runner.run(seed, db);
        if (t.acquired.result == Result::Success) ++acquired;
        if (t.handed.result == Result::Success) ++handed;
        extras += t.false_events;
        power += powerRatioFromDb(t.es_n0_db);
        if (file.is_open())
            file << std::format("{},{},{},{},{},{},{}\n", setupText(plan), db, seed, t.es_n0_db,
                                t.false_events, row(t.acquired), row(t.handed));
    }
    if (file.is_open()) file.flush();
    const double mean = dbFromPowerRatio(power / static_cast<double>(plan.frames));
    std::cout << std::format("| {} | {:.3f} | acquired | {}/{} | {} |\n", db, mean, acquired,
                             plan.frames, extras);
    std::cout << std::format("| {} | {:.3f} | handed | {}/{} | 0 |\n", db, mean, handed,
                             plan.frames);
    std::cout.flush();
}

}  // namespace

void report(const Plan& plan) {
    auto file = openCsv(plan.outcomes);
    Runner runner(plan.setup);
    std::cout << std::format(
        "rung,geometry,channel,order,dial_hz,clock_ppm,clip_ratio,passes = {}"
        " starting at seed {}\n\n",
        setupText(plan), plan.seed);
    std::cout << "| PEP dB | data Es/N0 dB | arm | correct | false events |\n"
                 "|---:|---:|---|---:|---:|\n";
    for (const double db : plan.snrs)
        measure(runner, plan, db, file);
    if (file.is_open()) file.close();
}

}  // namespace ultra::synccost
