#include "sync_cost/report.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <span>
#include <stdexcept>
#include <string_view>

#include "base/units.hpp"
#include "sync/burst_places.hpp"
#include "sync_cost/noise.hpp"
#include "sync_cost/statistics.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::synccost {

namespace {

constexpr std::string_view kHeader =
    "rung,geometry,advance,channel,order,dial_hz,clock_ppm,acquire,place,prior_error_hz,clip_ratio,"
    "passes,final_limit,snr_db,seed,data_es_n0_db,"
    "false_events,acquired,acquired_wrong_order,acquired_attempts,acquired_alternate,"
    "handed,handed_wrong_order,handed_attempts,handed_alternate,companions,other_events,"
    "reversed,one_early,one_late,offset_33_43_hz,wrong_order_in_cp";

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

std::string row(const Events& e) {
    return std::format("{},{},{},{},{},{},{}", e.companions, e.other, e.reversed, e.early, e.late,
                       e.offset, e.wrong_order_in_cp);
}

std::string_view acquireName(Acquire acquire) {
    switch (acquire) {
        case Acquire::Chirp:
            return "chirp";
        case Acquire::Structure:
            return "structure";
        case Acquire::ShortChirp:
            return "short-chirp";
    }
    throw std::logic_error("unknown acquisition");
}

// Who places the frame; a structure frame has no chirp to place it.
std::string_view placeName(const Setup& setup) {
    if (setup.acquire == Acquire::Structure) return "none";
    return setup.lts_place ? "lts" : "chirp";
}

struct Counts {
    std::size_t success = 0, missed = 0, wrong_lock = 0, failed = 0, wrong_accept = 0;
    std::size_t wrong_order = 0, attempts = 0, retries = 0, wins = 0, retry_wrong = 0;
    double seconds = 0.0;

    std::size_t trials() const { return success + missed + wrong_lock + failed + wrong_accept; }

    void add(const Arm& arm) {
        switch (arm.result) {
            case Result::Success:
                ++success;
                if (arm.wrong_order) ++wrong_order;
                if (arm.alternate) ++wins;
                break;
            case Result::Miss:
                ++missed;
                break;
            case Result::WrongLock:
                ++wrong_lock;
                break;
            case Result::DecodeFailure:
                ++failed;
                break;
            case Result::WrongAccept:
                ++wrong_accept;
                if (arm.alternate) ++retry_wrong;
                break;
        }
        attempts += arm.attempts;
        if (arm.attempts > 1) ++retries;
        seconds += arm.seconds;
    }

    void print(std::string_view arm, double db, double data_db, const Events& events) const {
        const auto n = trials();
        const double frames = static_cast<double>(n);
        std::cout << std::format(
            "| {} | {:.3f} | {} | {}/{} | {:.5f} | {} | {} | {} | {} | {} ({}/{}) | {}/{}/{}/{} | "
            "{} | "
            "{} | {} | {}/{} | {} | "
            "{:.3f} |\n",
            db, data_db, arm, success, n, static_cast<double>(n - success) / frames, missed,
            wrong_lock, failed, wrong_accept, events.total(), events.companions, events.other,
            events.reversed, events.early, events.late, events.offset, events.wrong_order_in_cp,
            wrong_order, attempts, wins, retries, retry_wrong, 1000.0 * seconds / frames);
    }
};

std::string bounds(Interval interval) {
    if (interval.low == interval.high) return std::format("{:.4f}", interval.low);
    return std::format("[{:.4f}, {:.4f}]", interval.low, interval.high);
}

std::string judgment(const Plan& plan, const Estimate& result) {
    switch (verdict(result, plan.fading, plan.frames)) {
        case Verdict::Pass:
            return "PASS";
        case Verdict::Fail:
            return "FAIL";
        case Verdict::ReportOnly:
            return "unjudged";
        case Verdict::Refine:
            return std::format("unjudged, refine acquired {} and handed {} dB",
                               bounds(result.acquired_grid), bounds(result.handed_grid));
    }
    throw std::logic_error("unknown budget verdict");
}

void summary(const Plan& plan, const Estimate& result) {
    std::cout << std::format(
        "\n50% FER (PEP dB) acquired {}, handed {}, shift {} dB, upper 95% {} dB. "
        "Lower 95% {} dB. Unbracketed draws {}/{}. Including grid bounds {} dB. "
        "+0.5 dB budget {}.\n",
        bounds(result.acquired), bounds(result.handed), bounds(result.shift), result.upper95,
        result.lower95, result.unbracketed, kResamples, bounds(result.budget_bounds),
        judgment(plan, result));
    if (result.acquired_fer)
        std::cout << std::format("At {} dB, handed FER 0.1000, acquired FER {} (fitted).\n",
                                 bounds(result.low_fer_snr), bounds(*result.acquired_fer));
    else
        std::cout << std::format("Handed 10% FER unbracketed at {} dB.\n",
                                 bounds(result.low_fer_snr));
}

std::string_view floorJudgment(const Plan& plan, const Floor& floor) {
    if (floor.handed_errors) return "unjudged (handed errors)";
    if (floor.frames < kFloorFrames) return "unjudged (too few frames)";
    const auto& setup = plan.setup;
    const auto gate =
        floorVerdict(floor, plan.fading, setup.rung.code.value, setup.geometry == phy::kWideOfdm);
    if (gate == Verdict::ReportOnly) return "unjudged (outside gated cells)";
    return gate == Verdict::Pass ? "PASS" : "FAIL";
}

void reportFloor(const Plan& plan, std::span<const Point> points) {
    const auto floor = acquisitionFloor(points);
    if (!floor) {
        std::cout << std::format("Acquisition floor unjudged ({} dB PEP missing).\n", kFloorSnrDb);
        return;
    }
    std::cout << std::format(
        "Acquisition floor at {} dB PEP, seeds {} through {}, handed errors {}, handed-only wins "
        "{}/{}, one-sided 95% upper {:.6f}%. {}% budget {}.\n",
        kFloorSnrDb, plan.seed, plan.seed + (floor->frames - 1), floor->handed_errors,
        floor->handed_only, floor->frames, 100.0 * floor->upper95, 100.0 * kFloorBudget,
        floorJudgment(plan, *floor));
}

std::string setupText(const Plan& plan) {
    const Setup& s = plan.setup;
    const double limit =
        s.station ? tx::ofdmAirSettings(s.geometry, s.rung.code, 1.0).final_limit : 0.0;
    return std::format("{},{}/cp{},{},{},{},{},{},{},{},{},{},{},{}", s.rung.code.value,
                       s.geometry == phy::kWideOfdm ? "wide" : "narrow", s.geometry.cp_samples,
                       phy::defaultOfdmAdvance(s.geometry), plan.fading,
                       s.order == sync::ChirpOrder::DownUp ? "down-up" : "up-down", s.dial_hz,
                       s.clock_ppm, acquireName(s.acquire), placeName(s), s.prior_error_hz,
                       s.control.clip_ratio, s.control.iterations, limit);
}

Point measure(Runner& runner, const Plan& plan, double db, std::ofstream& file) {
    Point point{db, {}};
    Counts acquired, handed;
    double power = 0.0;
    Events events;
    for (std::uint64_t f = 0; f < plan.frames; ++f) {
        const auto seed = plan.seed + f;
        const Trial t = runner.run(seed, db);
        acquired.add(t.acquired);
        handed.add(t.handed);
        events.add(t.events);
        power += powerRatioFromDb(t.es_n0_db);
        point.seeds.push_back(
            {t.acquired.result == Result::Success, t.handed.result == Result::Success});
        if (file.is_open())
            file << std::format("{},{},{},{},{},{},{},{}\n", setupText(plan), db, seed, t.es_n0_db,
                                t.events.total(), row(t.acquired), row(t.handed), row(t.events));
    }
    if (acquired.trials() != plan.frames || handed.trials() != plan.frames)
        throw std::logic_error("each arm must score every transmission exactly once");
    if (file.is_open()) file.flush();
    const double mean = dbFromPowerRatio(power / static_cast<double>(plan.frames));
    acquired.print("acquired", db, mean, events);
    handed.print("handed", db, mean, {});
    std::cout.flush();
    return point;
}

}  // namespace

void checkCounts() {
    Counts counts;
    counts.add({Result::WrongAccept, false, 2, true});
    if (counts.trials() != 1 || counts.wrong_accept != 1 || counts.success != 0 ||
        counts.retry_wrong != 1 || counts.retries != 1 || counts.wins != 0)
        throw std::logic_error("a wrong accept on retry must count as one failure");
    counts.add({Result::Success, true, 2, true});
    counts.add({Result::Miss});
    counts.add({Result::WrongLock, true, 1});
    counts.add({Result::DecodeFailure, false, 2});
    if (counts.trials() != 5 || counts.success != 1 || counts.wrong_order != 1 ||
        counts.attempts != 7 || counts.retries != 3 || counts.wins != 1)
        throw std::logic_error("count transmissions separately from attempts");
}

void report(const Plan& plan) {
    auto file = openCsv(plan.outcomes);
    Runner runner(plan.setup);
    std::cout << std::format(
        "rung,geometry,advance,channel,order,dial_hz,clock_ppm,acquire,place,prior_error_hz,clip_"
        "ratio,"
        "passes,final_limit = {}"
        " starting at seed {}\n\n",
        setupText(plan), plan.seed);
    std::cout
        << "| PEP dB | data Es/N0 dB | arm | correct | FER | miss | wrong lock | decode failure "
           "| wrong accept | false events (companions/other) | reversed/early/late/33-43 Hz "
           "| wrong order within CP | correct, wrong order | FEC attempts | retry wins/tries "
           "| retry wrong accepts | CPU ms/frame |\n"
           "|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"
           "\n";
    std::vector<Point> points;
    points.reserve(plan.snrs.size());
    for (const double db : plan.snrs)
        points.push_back(measure(runner, plan, db, file));
    if (file.is_open()) file.close();
    summary(plan, estimate(points));
    reportFloor(plan, points);
    reportNoise(anchorOf(plan.setup), plan.seed, plan.noise_seconds);
}

}  // namespace ultra::synccost
