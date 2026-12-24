// One generation per process. Two production stations share a single simulation
// of the air. Only synthetic content is generated, in a fresh working directory.
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include "base/rung.hpp"
#include "batch_report.hpp"
#include "case_contract.hpp"
#include "engine/data_geometry.hpp"
#include "parity_call.hpp"
#include "payload.hpp"
#include "sweep_common/if_filter.hpp"
#include "transfer_sweep/calls.hpp"
#include "v2_bounds.hpp"

namespace ultra::parity {

namespace {

template <class T>
T number(std::string_view field) {
    T value{};
    const char* begin = field.data();
    const char* end = begin + field.size();
    const auto result = std::from_chars(begin, end, value);
    if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(static_cast<double>(value)))
        throw std::invalid_argument("invalid numeric field");
    return value;
}

// LOW/HIGH[/SKIRT[/TILT]]: sweep::parseIfFilter's text with slashes, so a plan's CSV field can
// carry it. "none" is no filter.
std::optional<sim::IfFilter> filterOf(std::string text) {
    if (text == "none") return std::nullopt;
    if (text.find(',') != std::string::npos) throw std::invalid_argument("invalid IF filter");
    std::ranges::replace(text, '/', ',');
    auto filter = sweep::parseIfFilter(text);
    if (!filter) throw std::invalid_argument("invalid IF filter");
    return filter;
}

Case parse(char** argv) {
    const std::string_view generation = argv[1];
    const std::string_view kind = argv[2];
    const auto bytes = number<std::size_t>(argv[3]);
    const auto seed = number<std::uint64_t>(argv[4]);
    const auto band = bandOf(argv[5]);
    const auto fading = sweep::fadingOf(argv[6]);
    const double snr = number<double>(argv[7]);
    const double dial = number<double>(argv[8]);
    const auto* costs = costProfile(argv[10]);
    const auto timeout = number<unsigned>(argv[11]);
    const bool mixed = generation == "v2-first" || generation == "v2-last";
    if ((mixed ? kind != "file" && kind != "log" : generation != "v1" && generation != "v2") ||
        !seed || (seed >= 54201 && seed <= 55400) || !band || !fading || snr < -30.0 ||
        snr > 40.0 || std::abs(dial) > 100.0 || !costs || !timeout || timeout > 86400)
        throw std::invalid_argument("unsupported comparison cell");
    Case request{};
    request.seed = seed;
    request.costs = costs;
    auto payload = payloadFor(kind, bytes, seed);
    request.file = payload.file;
    request.payload = std::move(payload.bytes);
    auto& cell = request.cell;
    cell.band = *band;
    cell.paths[0].snr_db = cell.paths[1].snr_db = snr;
    cell.fading = *fading;
    cell.radios.dial_hz = dial;
    cell.radios.if_filter = filterOf(argv[9]);
    request.if_filter = argv[9];
    cell.file_bytes = bytes;
    cell.timeout_s = static_cast<double>(timeout);
    cell.first_rung = kNoRung;
    cell.short_attempts = {1, 1};
    cell.ofdm_rate = engine::ofdmRatePolicy(cell.band);
    request.directory = std::filesystem::absolute(argv[12]);
    if (!std::filesystem::create_directory(request.directory))
        throw std::runtime_error("require a new output directory");
    return request;
}

// Write the actual connected setup and completed DATA turns first. A final
// call.csv marks the whole observation complete, including this companion file.
void writeSetup(const Case& c, const V2Evidence& v2, Verdict verdict, std::string_view kind) {
    const auto bounds = boundsOf(c.cell, v2, verdict);
    const auto pending = c.directory / "v2.partial";
    std::ofstream out(pending);
    out << "seed,kind,bytes,band,policy,costs,setup,fallback,stream_bytes,picked_rung,first_sent_"
           "rung";
    for (const auto& rung : kRungs)
        out << ",bursts_r" << static_cast<unsigned>(rung.code.value);
    out << ",occupied_hz,shannon_bps,capacity_bytes";
    for (const auto& rung : kRungs)
        out << ",members_r" << static_cast<unsigned>(rung.code.value);
    for (const auto& rung : kRungs)
        out << ",raw_bps_r" << static_cast<unsigned>(rung.code.value);
    out.precision(17);
    out << '\n'
        << c.seed << ',' << kind << ',' << c.payload.size() << ',' << bandName(c.cell.band) << ','
        << v2.policy << ',' << v2.costs << ',' << v2.setup << ',' << v2.fallback << ','
        << v2.stream_bytes << ',' << static_cast<unsigned>(v2.picked_rung.value) << ','
        << static_cast<unsigned>(v2.first_sent_rung.value);
    for (const auto& rung : kRungs)
        out << ',' << v2.bursts.at(rung.code.value);
    out << ',' << bounds.occupied_hz << ',' << bounds.shannon_bps << ',' << bounds.capacity_bytes;
    for (const auto& rung : kRungs)
        out << ',' << v2.members.at(rung.code.value);
    for (const auto& rung : kRungs) {
        out << ',';
        if (v2.members.at(rung.code.value)) out << bounds.raw_bps.at(rung.code.value);
    }
    out << '\n';
    out.close();
    if (!out) throw std::runtime_error("cannot write setup record");
    std::filesystem::rename(pending, c.directory / "v2.csv");
}

void report(const Case& c, const Result& r, char** argv) {
    if (r.v2.has_value() != (std::string_view(argv[1]) == "v2"))
        throw std::runtime_error("inconsistent setup evidence");
    if (r.v2) writeSetup(c, *r.v2, r.verdict, argv[2]);
    const auto pending = c.directory / "call.partial";
    std::ofstream out(pending);
    out.precision(17);
    out << "generation,kind,bytes,seed,band,fading,snr_db,dial_hz,if_filter,costs,limit,caller_up,"
           "peer_"
           "up,caller_down,peer_down,"
           "confirmed,received,caller_failed,peer_failed,confirmations,receipts,matches,elapsed,"
           "timeout,delivered,filter_outside_a,filter_outside_b,first_data\n"
        << argv[1] << ',' << argv[2] << ',' << c.payload.size() << ',' << c.seed << ',' << argv[5]
        << ',' << argv[6] << ',' << c.cell.paths[0].snr_db << ',' << c.cell.radios.dial_hz << ','
        << c.if_filter << ',' << (r.v2 ? r.v2->costs : "none") << ','
        << timeoutSamples(c.cell.timeout_s) << ',' << r.sender.connected << ','
        << r.receiver.connected << ',' << r.sender.disconnected << ',' << r.receiver.disconnected
        << ',' << r.sender.success << ',' << r.receiver.success << ',' << r.sender.failed << ','
        << r.receiver.failed << ',' << r.sender.successes << ',' << r.receiver.successes << ','
        << r.matches << ',' << r.verdict.elapsed << ',' << r.verdict.timeout << ','
        << r.verdict.delivered << ',' << r.outside_a << ',' << r.outside_b << ','
        << (r.v2 ? r.v2->first_data : -1) << '\n';
    out.close();
    if (!out) throw std::runtime_error("cannot write call record");
    std::filesystem::rename(pending, c.directory / "call.csv");
}

}  // namespace

int execute(char** argv) {
    const auto scenario = parse(argv);
    const std::string_view generation = argv[1];
    if (generation == "v2-first" || generation == "v2-last") {
        const auto order =
            generation == "v2-first" ? QueueOrder::StatusFirst : QueueOrder::StatusLast;
        runBatch(scenario, order, argv[2], argv[6]);
        return 0;
    }
    const auto result = std::string_view(argv[1]) == "v1" ? runV1(scenario) : runV2(scenario);
    report(scenario, result, argv);
    // A failed call is a valid observation. A failed experiment has no valid record.
    return 0;
}

}  // namespace ultra::parity

int main(int argc, char** argv, char** environment) {
    if (argc != 13) {
        std::fputs(
            "parity_call v1|v2 file|message|status|log BYTES SEED wide|narrow "
            "awgn|good|moderate|poor "
            "SNR_DB DIAL_HZ IF_FILTER slowest|free TIMEOUT_S FRESH_DIR\n"
            "parity_call v2-first|v2-last file|log BYTES SEED wide|narrow awgn|good|moderate|poor "
            "SNR_DB DIAL_HZ IF_FILTER slowest|free TIMEOUT_S FRESH_DIR\n",
            stderr);
        return 2;
    }
    try {
        if (!ultra::parity::cleanEnvironment(environment))
            throw std::runtime_error("a clean comparison environment is required");
        return ultra::parity::execute(argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "parity_call failed: %s\n", e.what());
        return 1;
    }
}
