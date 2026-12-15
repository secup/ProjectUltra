#include "transfer_sweep/calls.hpp"

#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "base/units.hpp"
#include "engine/data_geometry.hpp"
#include "link/file_stream.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/jobs.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

bool configureCalls(Plan& plan, const Options& options) {
    if (!options.contains("arm"))
        return !options.contains("rung") && !options.contains("geometry") &&
               !options.contains("out") && !options.contains("qsb") &&
               !options.contains("levels") && !options.contains("rx-gain-db");
    if (!options.contains("rung") || !options.contains("out") || options.at("out").empty() ||
        (options.contains("geometry") && options.at("geometry") != "wide"))
        return false;
    plan.arm = options.at("arm");
    plan.output = options.at("out");
    if (plan.arm != "hold" && plan.arm != "commands") return false;
    if (options.contains("rx-gain-db")) {
        const auto db = parseNumber(options.at("rx-gain-db"));
        if (!db) return false;
        // A unit sample scaled by this ratio must fit the card's float format.
        const double gain = amplitudeRatioFromDb(*db);
        if (gain < std::numeric_limits<float>::min() || gain > std::numeric_limits<float>::max())
            return false;
        plan.cell.rx_gain_db = *db;
    }
    if (!options.contains("jobs")) plan.jobs = defaultJobs();
    if (!options.contains("seed")) plan.first_seed = 1001;
    if (!validCallSeeds(plan.first_seed, plan.seeds) || plan.cell.file_bytes > link::kMaxFileBytes)
        return false;
    if (plan.cell.timeout_s < 1.0 / kSampleRateHz ||
        plan.cell.timeout_s >=
            static_cast<double>(std::numeric_limits<long>::max()) / kSampleRateHz)
        return false;
    const auto code = parseCount(options.at("rung"));
    if (!code || *code > kMaxRungCode) return false;
    plan.cell.first_rung = RungCode{static_cast<std::uint8_t>(*code)};
    std::set<double> levels;
    for (const double snr : plan.snrs)
        if (snr < -12 || snr > 25 || !levels.insert(snr).second ||
            !ceilings(engine::kDataOfdmGeometry, plan.cell.first_rung, snr))
            return false;
    return configureLevels(plan, options);
}

namespace {

struct CellResult {
    Ceilings limits;
    CallSummary summary;
    std::size_t reread = 0;
    std::size_t rescued = 0;
};

struct CallDetail {
    TraceSummary trace;
    std::array<std::uint64_t, 2> clipped_samples;
};

std::optional<CellResult> measureCell(const Plan& plan, std::size_t row, std::ostream& detail) {
    const auto limits = ceilings(engine::kDataOfdmGeometry, plan.cell.first_rung, plan.snrs[row]);
    if (!limits) return std::nullopt;
    std::vector<CallSample> samples(plan.seeds);
    std::vector<CallDetail> calls(plan.seeds);
    runSeeds(samples.size(), plan.jobs, [&](std::size_t i) {
        const auto seed = plan.first_seed + i;
        const auto cell = trialFor(plan, row, seed);
        CallLog events;
        const auto run = runTransfer(cell, seed, &events);
        auto& sample = samples[i];
        sample.elapsed_s = run.elapsed_s;
        if (run.connected_s > 0.0) sample.connect_s = run.connected_s;
        if (run.delivered) sample.delivered_bytes = cell.file_bytes;
        const auto name = std::to_string(row) + "-" + std::to_string(seed) + ".csv";
        const auto verdict = fileVerdict(run);
        if (!verdict)
            throw std::runtime_error("accepted wrong bytes or inconsistent file queue in " + name);
        sample.file_verdict = *verdict;
        std::ofstream log(plan.output / name);
        auto trace = writeRecords(log, events, cell.file_bytes);
        if (!trace || (run.a_sent && trace->acknowledged != cell.file_bytes) ||
            (run.b_received && trace->covered != cell.file_bytes))
            throw std::runtime_error("invalid call log " + name);
        calls[i] = {std::move(*trace), run.clipped_samples};
        log.close();
        if (!log) throw std::runtime_error("incomplete call log");
    });
    const auto summary = summarize(samples);
    if (!summary) return std::nullopt;
    static constexpr auto kFiles = std::to_array<std::string_view>({"none", "exact", "corrupt"});
    CellResult result{*limits, *summary};
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto& sample = samples[i];
        const auto& [trace, clipped_samples] = calls[i];
        result.reread += trace.reread;
        result.rescued += trace.rescued;
        detail << row << ',' << plan.snrs[row] << ',' << plan.first_seed + i << ','
               << sample.elapsed_s << ',';
        if (sample.connect_s) detail << *sample.connect_s;
        detail << ',' << sample.delivered_bytes << ',' << trace.sent_rungs << ','
               << trace.acknowledged << ',' << trace.covered << ','
               << kFiles.at(static_cast<std::size_t>(sample.file_verdict)) << ',' << trace.reread
               << ',' << trace.rescued;
        if (plan.cell.rx_gain_db) detail << ',' << clipped_samples[0] << ',' << clipped_samples[1];
        detail << '\n';
    }
    return result;
}

void report(const Plan& plan, const std::vector<CellResult>& rows, std::ostream& out) {
    const bool varying = plan.sigma_db > 0.0 || !plan.cell.level.constant();
    const auto worst = std::ranges::min_element(
        rows, {}, [](const CellResult& row) { return row.summary.per_airtime.bps; });
    out << "shannon_bps,raw_bps,occupied_hz,arm,policy,trace,channel,snr_db,initial_rung,"
           "file_bytes,first_seed,seeds,mean_bps,mean_low95,mean_high95,pooled_bps,pooled_low95,"
           "pooled_high95,connect_s,failures,failed_s,worst,geometry,peak,dial_hz,clock_ppm,"
           "keying,timeout_samples,corrupt_files,reread,rescued"
        << (varying ? ",snr_reference" : "") << (plan.cell.rx_gain_db ? ",rx_gain_db" : "") << '\n'
        << std::setprecision(17);
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& [limit, s, reread, rescued] = rows[i];
        out << limit.shannon_bps << ',' << limit.raw_bps << ',' << limit.occupied_hz << ','
            << plan.arm << ",no_receiver_commands,call_trace," << plan.fading_name << ','
            << plan.snrs[i] << ',' << static_cast<unsigned>(plan.cell.first_rung.value) << ','
            << plan.cell.file_bytes << ',' << plan.first_seed << ',' << plan.seeds << ',';
        for (const auto& rate : {s.per_seed, s.per_airtime})
            out << rate.bps << ',' << rate.lower_bps << ',' << rate.upper_bps << ',';
        if (s.mean_connect_s) out << *s.mean_connect_s;
        const auto& radios = plan.cell.radios;
        out << ',' << s.failures << ',' << s.failed_s << ',' << (&rows[i] == &*worst) << ",wide,"
            << kPeak << ',' << radios.dial_hz << ',' << radios.clock_ppm << ','
            << (radios.vox ? "vox" : "ptt") << ',' << samplesOf(plan.cell.timeout_s) << ','
            << s.corrupt_files << ',' << reread << ',' << rescued
            << (varying ? ",pep_over_noise_3khz" : "");
        if (plan.cell.rx_gain_db) out << ',' << *plan.cell.rx_gain_db;
        out << '\n';
    }
}

}  // namespace

int measureCalls(const Plan& plan) {
    // One fresh directory per arm. Write the summary last so a failed
    // trial cannot masquerade as a complete sweep.
    if (!std::filesystem::create_directory(plan.output)) {
        std::cerr << "transfer_sweep: --out directory already exists\n";
        return 2;
    }
    std::vector<CellResult> rows;
    std::ofstream detail(plan.output / "calls.csv");
    if (!detail) return 2;
    detail << "cell,snr_db,seed,elapsed_s,connect_s,delivered_bytes,sent_rungs,acknowledged_bytes,"
              "covered_bytes,file_verdict,reread,rescued"
           << (plan.cell.rx_gain_db ? ",a_clipped_samples,b_clipped_samples" : "") << '\n'
           << std::setprecision(17);
    bool short_row = false;
    for (std::size_t i = 0; i < plan.snrs.size(); ++i) {
        const auto row = measureCell(plan, i, detail);
        if (!row || !detail) return 2;
        rows.push_back(*row);
        short_row = short_row || plan.seeds - row->summary.failures < plan.required;
    }
    detail.close();
    if (!detail) return 2;
    std::ofstream summary(plan.output / "summary.csv");
    report(plan, rows, summary);
    summary.close();
    if (!summary) return 2;
    return short_row ? 3 : 0;
}

}  // namespace ultra::sweep
