#include "transfer_sweep/calls.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "engine/data_geometry.hpp"
#include "engine/ofdm_wishes.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "sweep_common/if_filter.hpp"
#include "transfer_sweep/accounting.hpp"
#include "transfer_sweep/cells.hpp"
#include "transfer_sweep/jobs.hpp"
#include "transfer_sweep/trace.hpp"
#include "transfer_sweep/write_readings.hpp"

namespace ultra::sweep {

namespace {

// The options of whole calls alone.
constexpr std::array<const char*, 12> kCallOptions{
    "if-filter", "rung",     "geometry",  "out",  "snr-ba-db", "direction",
    "level",     "level-ba", "slow-fade", "wish", "timeline",  "readings"};

std::optional<std::vector<engine::ScriptedWish>> wishesOf(const std::string& text) {
    const auto items = parseList(text);
    if (!items) return std::nullopt;
    std::vector<engine::ScriptedWish> wishes;
    for (const auto& item : *items) {
        const auto colon = item.find(':');
        if (colon == std::string::npos) return std::nullopt;
        const auto burst = parseCount(item.substr(0, colon));
        const auto rung = parseCount(item.substr(colon + 1));
        if (!burst || *burst > std::numeric_limits<std::uint32_t>::max() || !rung ||
            *rung > kMaxRungCode)
            return std::nullopt;
        wishes.push_back(
            {static_cast<std::uint32_t>(*burst), RungCode{static_cast<std::uint8_t>(*rung)}});
    }
    if (!engine::validScriptedWishes(wishes)) return std::nullopt;
    return wishes;
}

std::string policyOf(const TransferCell& cell) {
    if (cell.ofdm_rate) return "provisional";
    if (cell.wishes.empty()) return "no_receiver_commands";
    std::string policy = "scripted";
    for (const auto& wish : cell.wishes)
        policy += " " + std::to_string(wish.settled_burst) + ":" + std::to_string(wish.rung.value);
    return policy;
}

constexpr const char* bandName(Band band) {
    return band == Band::Narrow ? "narrow" : "wide";
}

// The records' `geometry`: the band, then both receivers' IF filter when they have one.
std::string geometryText(const TransferCell& cell) {
    const std::string band = bandName(cell.band);
    const auto& filter = cell.radios.if_filter;
    return filter ? band + " " + ifFilterText(filter) : band;
}

// --geometry and --if-filter into the cell; why not, when one is malformed.
std::optional<Refusal> readBand(TransferCell& cell, const Options& options) {
    if (const auto found = options.find("geometry"); found != options.end()) {
        const auto band = std::ranges::find(kBands, found->second, bandName);
        if (band == kBands.end()) return Refusal{"--geometry wide|narrow"};
        cell.band = *band;
    }
    if (const auto found = options.find("if-filter"); found != options.end()) {
        cell.radios.if_filter = parseIfFilter(found->second);
        if (!cell.radios.if_filter) return Refusal{"--if-filter LOW,HIGH[,SKIRT[,TILT]] in Hz"};
    }
    return std::nullopt;
}

// A deadline of one sample at least, whose sample count a long holds.
bool validTimeout(double timeout_s) {
    return timeout_s >= 1.0 / kSampleRateHz &&
           timeout_s < static_cast<double>(std::numeric_limits<long>::max()) / kSampleRateHz;
}

struct CellResult {
    Ceilings limits;
    CallSummary summary;
    AuditTotals totals{};
    int status = 0;
};

struct CallDetail {
    CallStart start;
    StreamLayout stream{};
    bool short_done = false;
    bool fallback = false;
    bool first_burst = false;  // DATA went out before the caller connected
    std::string histogram;
    std::string sent_path;
    std::string readings;  // readings.csv's rows, with --readings
    Climbs climbs;
    std::string level = "none";
    double shannon_bps = 0.0;
    AuditResult audit{};
};

// calls.csv's rows for one cell, seed by seed.
void writeCalls(std::ostream& detail, const Plan& plan, std::size_t row,
                const std::vector<CallSample>& samples, const std::vector<CallDetail>& details) {
    const TransferCell& cell = plan.cells[row];
    const auto policy = policyOf(plan.cell);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto& sample = samples[i];
        detail << row << ',' << cell.paths[0].snr_db << ',' << plan.first_seed + i << ','
               << sample.elapsed_s << ',';
        if (sample.connect_s) detail << *sample.connect_s;
        detail << ',';
        if (sample.transfer_s) detail << *sample.transfer_s;
        const Climbs& climbs = details[i].climbs;
        detail << ',' << sample.delivered_bytes << ',' << details[i].histogram << ','
               << climbs.climbs << ',' << climbs.judged << ',' << climbs.failed << ','
               << climbs.repeated << ',' << climbs.drops << ',' << climbs.failed_cost << ','
               << climbs.repeat_cost << ',' << climbs.path << ',' << plan.arm << ',' << policy
               << ',';
        writeCellColumns(detail, cell);
        detail << ',' << geometryText(cell) << ',' << details[i].level;
        for (const auto rung : {details[i].start.picked_rung, details[i].start.first_sent_rung}) {
            detail << ',';
            if (rung != kNoRung) detail << static_cast<unsigned>(rung.value);
        }
        detail << ',' << details[i].short_done << ',' << details[i].fallback << ','
               << details[i].stream.bytes() << ',' << details[i].stream.header_bytes << ','
               << details[i].stream.item_bytes << ',' << details[i].sent_path << ','
               << details[i].start.later_short_bursts << ',' << details[i].first_burst << '\n';
    }
}

TransferResult measuredTransfer(const TransferCell& cell, std::uint64_t seed, CallDetail& detail,
                                std::vector<Record>& events, const std::filesystem::path& path) {
    const auto limits = ceilingsOf(cell);
    if (!limits) throw std::runtime_error("invalid per-seed ceiling");
    detail.shannon_bps = limits->shannon_bps;
    std::ofstream timeline;
    if (!path.empty()) {
        timeline.open(path);
        if (!timeline) throw std::runtime_error("cannot open air timeline");
    }
    RunAudit audit{*limits, path.empty() ? nullptr : &timeline};
    TransferResult result;
    try {
        result = runTransfer(cell, seed, &events, &audit);
    } catch (const std::exception& error) {
        throw std::runtime_error("seed " + std::to_string(seed) + " at " +
                                 std::to_string(cell.paths[0].snr_db) + " dB: " + error.what());
    }
    if (timeline.is_open()) {
        timeline.close();
        if (!timeline) throw std::runtime_error("cannot close air timeline");
    }
    detail.audit = audit.result;
    detail.stream = audit.stream;
    detail.sent_path = audit.sent_path;
    return result;
}

void measureSeed(const Plan& plan, std::size_t row, std::size_t i, CallSample& sample,
                 CallDetail& detail) {
    const TransferCell& cell = plan.cells[row];
    const auto seed = plan.first_seed + i;
    std::vector<Record> events;
    const auto call = onSeed(cell, seed);
    if (cell.slow_fade) detail.level = levelId(call.paths[0].level);
    const auto name = std::to_string(row) + "-" + std::to_string(seed) + ".csv";
    const auto path = plan.timeline ? plan.output / ("timeline-" + name) : std::filesystem::path{};
    const auto run = measuredTransfer(call, seed, detail, events, path);
    detail.start = run.start;
    detail.short_done = run.calls.front().short_done;
    detail.fallback = run.calls.front().fallback;
    detail.first_burst = run.calls.front().first_burst;
    detail.histogram = rungHistogram(events);
    const auto climbs = climbsOf(run.receiver_trace, detail.stream);
    if (!climbs) throw std::runtime_error("invalid call trace");
    detail.climbs = *climbs;
    sample.elapsed_s = run.elapsed_s;
    if (run.connected_s > 0.0) sample.connect_s = run.connected_s;
    if (run.delivered) {
        sample.delivered_bytes = cell.file_bytes;
        sample.transfer_s = run.sent_s - run.connected_s;
    }
    if (plan.readings) detail.readings = readingRows(row, seed, cell.band, run.receiver_trace);
    if (!plan.timeline) return;
    std::ofstream log(plan.output / name);
    if (!writeRecords(log, events, detail.stream)) throw std::runtime_error("invalid call log");
    log.close();
    if (!log) throw std::runtime_error("incomplete call log");
}

std::optional<CellResult> measureCell(const Plan& plan, std::size_t row, std::ostream& detail,
                                      std::ostream& readings) {
    const TransferCell& cell = plan.cells[row];
    auto limits = ceilingsOf(cell);
    if (!limits) return std::nullopt;
    std::vector<CallSample> samples(plan.seeds);
    std::vector<CallDetail> details(plan.seeds);
    runSeeds(samples.size(), plan.jobs,
             [&](std::size_t i) { measureSeed(plan, row, i, samples[i], details[i]); });
    const auto summary = summarize(samples);
    if (!summary) return std::nullopt;
    if (cell.slow_fade)
        limits->shannon_bps =
            std::ranges::max_element(details, {}, &CallDetail::shannon_bps)->shannon_bps;
    writeCalls(detail, plan, row, samples, details);
    for (const CallDetail& call : details)
        readings << call.readings;
    CellResult result{*limits, *summary};
    for (std::size_t i = 0; i < details.size(); ++i) {
        const auto& audit = details[i].audit;
        if (audit.totals.calls != 1) throw std::logic_error("missing air audit");
        writeVerdict(std::cout, audit, row, plan.first_seed + i, i + 1);
        result.totals.add(audit.totals);
        if (!result.status) result.status = audit.exitCode();
    }
    return result;
}

void report(const Plan& plan, const std::vector<CellResult>& rows, std::ostream& out) {
    const auto worst = std::ranges::min_element(
        rows, {}, [](const CellResult& row) { return row.summary.per_airtime.bps; });
    out << "shannon_bps,raw_bps,occupied_hz,arm,policy,trace,channel,snr_db,initial_rung,"
           "file_bytes,first_seed,seeds,mean_bps,mean_low95,mean_high95,pooled_bps,pooled_low95,"
           "pooled_high95,connect_s,transfer_bps,failures,failed_s,worst,geometry,peak,dial_hz,"
           "clock_ppm,keying,timeout_samples,ofdm_window,caller_short,callee_short,"
        << kCellColumns;
    writeAuditColumns(out);
    out << '\n' << std::setprecision(17);
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& limit = rows[i].limits;
        const auto& s = rows[i].summary;
        out << limit.shannon_bps << ',';
        if (limit.raw_bps) out << *limit.raw_bps;  // none when the answerer picks (--rung auto)
        out << ',' << limit.occupied_hz << ',' << plan.arm << ',' << policyOf(plan.cell)
            << ",station_only," << plan.fading_name << ',' << plan.cells[i].paths[0].snr_db << ',';
        if (plan.cell.first_rung == kNoRung)
            out << "auto";
        else
            out << static_cast<unsigned>(plan.cell.first_rung.value);
        out << ',' << plan.cell.file_bytes << ',' << plan.first_seed << ',' << plan.seeds << ',';
        for (const auto& rate : {s.per_seed, s.per_airtime})
            out << rate.bps << ',' << rate.lower_bps << ',' << rate.upper_bps << ',';
        if (s.mean_connect_s) out << *s.mean_connect_s;
        out << ',';
        if (s.transfer_bps) out << *s.transfer_bps;
        const auto& radios = plan.cell.radios;
        out << ',' << s.failures << ',' << s.failed_s << ',' << (&rows[i] == &*worst) << ','
            << geometryText(plan.cell) << ',' << kPeak << ',' << radios.dial_hz << ','
            << radios.clock_ppm << ',' << (radios.vox ? "vox" : "ptt") << ','
            << samplesOf(plan.cell.timeout_s) << ','
            << engine::dataWindow(plan.cell.band, kOfdmRungCodes.front()) << ','
            << plan.cell.short_attempts[0] << ',' << plan.cell.short_attempts[1] << ',';
        writeCellColumns(out, plan.cells[i]);
        writeAuditTotals(out, rows[i].totals);
        out << '\n';
    }
}

}  // namespace

// --rung's value: a rung's code, or auto for the answerer's pick (rate's connect pick, kNoRung, as
// for a station left to it). None if it names neither.
std::optional<RungCode> firstRungOf(const std::string& name) {
    if (name == "auto") return kNoRung;
    const auto code = parseCount(name);
    if (!code || *code == 0 || *code > kMaxRungCode) return std::nullopt;
    return RungCode{static_cast<std::uint8_t>(*code)};
}

std::optional<Refusal> configureCalls(Plan& plan, const Options& options) {
    if (plan.cell.file_bytes > link::kMaxFileBytes)
        return Refusal{"--file-bytes past link's largest file"};
    if (!options.contains("arm")) {
        const bool stray = std::ranges::any_of(
            kCallOptions, [&options](const char* key) { return options.contains(key); });
        if (stray)
            return Refusal{
                "--rung, --geometry, --if-filter, --out, --snr-ba-db, --direction, --level, "
                "--level-ba, --slow-fade, --wish, --timeline and --readings belong to whole "
                "calls: they need --arm"};
        return std::nullopt;
    }
    if (!options.contains("rung") || !options.contains("out") || options.at("out").empty())
        return Refusal{"--arm needs --rung and --out"};
    // A short attempt and its fallback belong to the same call. The audit covers one pair.
    if (plan.cell.contention != Contention::None)
        return Refusal{"--arm requires one call: --contention none"};
    if (auto refusal = readBand(plan.cell, options)) return refusal;
    plan.arm = options.at("arm");
    plan.output = options.at("out");
    if (const auto found = options.find("timeline"); found != options.end()) {
        if (found->second != "0" && found->second != "1") return Refusal{"--timeline 0|1"};
        plan.timeline = found->second == "1";
    }
    if (const auto found = options.find("readings"); found != options.end()) {
        if (found->second != "0" && found->second != "1") return Refusal{"--readings 0|1"};
        plan.readings = found->second == "1";
    }
    if (plan.arm != "hold" && plan.arm != "commands") return Refusal{"--arm hold|commands"};
    if (!options.contains("jobs")) plan.jobs = defaultJobs();
    if (!options.contains("seed")) plan.first_seed = 1001;
    if (!validCallSeeds(plan.first_seed, plan.seeds))
        return Refusal{"--seeds 5 or more, from a --seed whose block misses 54201-55400"};
    if (!validTimeout(plan.cell.timeout_s))
        return Refusal{"--timeout-s from one sample to the sample count's range"};
    const std::optional<RungCode> first = firstRungOf(options.at("rung"));
    if (!first) return Refusal{"--rung: a DATA rung's code, or auto"};
    if (const auto script = options.find("wish"); script != options.end()) {
        if (plan.arm != "hold") return Refusal{"--wish requires --arm hold"};
        const auto wishes = wishesOf(script->second);
        if (!wishes)
            return Refusal{"--wish BURST:RUNG[,...]: increasing bursts from 1, OFDM rungs"};
        plan.cell.wishes = *wishes;
    }
    plan.cell.first_rung = *first;
    if (plan.arm == "commands") plan.cell.ofdm_rate = provisionalOfdmPolicy(plan.cell.band);
    plan.cell.receiver_commands = plan.arm == "commands";
    return std::nullopt;
}

rate::OfdmRatePolicy provisionalOfdmPolicy(Band band) {
    const RungCode rung = kOfdmRungCodes.front();  // a band's members are all as long
    const std::size_t window = engine::dataWindow(band, rung);
    const double member_s = secondsFromSamples(engine::dataBurstSamples(band, rung, window)) /
                            static_cast<double>(window);
    return {.horizon_s = 60.0,
            .cost = {.up_s = member_s, .down_s = member_s, .retry_up_s = member_s},
            .bound = {}};
}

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
    detail << "cell,snr_db,seed,elapsed_s,connect_s,transfer_s,delivered_bytes,sent_rungs,climbs,"
              "judged_climbs,failed_climbs,repeated_climbs,drops,failed_climb_cost_bytes,"
              "repeated_climb_cost_bytes,settled_rungs,arm,policy,"
           << kCellColumns
           << ",geometry,level_trace,picked_rung,first_sent_rung,short_done,fallback,"
              "stream_bytes,header_bytes,item_bytes,sent_path,later_short_bursts,first_burst\n"
           << std::setprecision(17);
    std::ofstream readings;
    if (plan.readings) {
        readings.open(plan.output / "readings.csv");
        writeReadingColumns(readings);
    }
    bool short_row = false;
    for (std::size_t i = 0; i < plan.cells.size(); ++i) {
        const auto row = measureCell(plan, i, detail, readings);
        if (!row || !detail || (plan.readings && !readings)) return 2;
        rows.push_back(*row);
        short_row = short_row || plan.seeds - row->summary.failures < plan.required;
    }
    detail.close();
    if (!detail) return 2;
    if (plan.readings) {
        readings.close();
        if (!readings) return 2;
    }
    std::ofstream summary(plan.output / "summary.csv");
    report(plan, rows, summary);
    summary.close();
    if (!summary) return 2;
    for (const auto& row : rows)
        if (row.status) return row.status;
    return short_row ? 3 : 0;
}

}  // namespace ultra::sweep
