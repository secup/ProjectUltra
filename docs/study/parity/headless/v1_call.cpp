#include <algorithm>
#include <array>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <string_view>

#include "base/sample_time.hpp"
#include "observed_card.hpp"
#include "parity_call.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/scene.hpp"
#include "v1_card.hpp"
#include "v1_data.hpp"
#include "v1_receipt.hpp"

namespace ultra::parity {

namespace {

namespace fs = std::filesystem;

void start(V1Station* caller, const Case& scenario) {
    const auto& bytes = scenario.payload;
    const auto* data = reinterpret_cast<const char*>(bytes.data());
    if (!scenario.file) {
        const std::string text(data, bytes.size());
        if (text.find('\0') != std::string::npos || !pu_v1_dial_message(caller, text.c_str()))
            throw std::runtime_error("v1 message dial failed");
        return;
    }
    const auto path = scenario.directory / kV1Filename;
    std::ofstream out(path, std::ios::binary);
    out.write(data, static_cast<std::streamsize>(bytes.size()));
    out.close();
    if (!out || !pu_v1_dial_file(caller, path.string().c_str()))
        throw std::runtime_error("v1 file preparation or dial failed");
}

bool matches(const V1Card& receiver, const Case& scenario, const fs::path& folder) {
    std::size_t count = 0;
    int file = 0;
    const auto* data = pu_v1_result(receiver.station(), &count, &file);
    if (!data) throw std::runtime_error("missing v1 result");
    return v1Matches({std::string_view(data, count), file != 0}, scenario.file, scenario.payload,
                     folder);
}

void writeLevels(const Case& scenario, const V1Card& a, const V1Card& b) {
    std::ofstream out(scenario.directory / "levels.csv");
    out << std::setprecision(17) << "station,queued,samples,raw_peak,gain,played\n";
    for (const auto* station : {&a, &b}) {
        std::size_t i = 0;
        for (const KeyLevel& level : station->levels()) {
            out << (station == &a ? 'A' : 'B') << ',' << level.queued << ',' << level.count << ','
                << level.raw_peak << ',' << level.gain << ',' << (i < station->completed()) << '\n';
            ++i;
        }
    }
    out.close();
    if (!out) throw std::runtime_error("cannot save v1 peak levels");
}

void writeData(const Case& scenario, const V1Card& a, const V1Card& b, SampleTime cutoff) {
    std::ofstream out(scenario.directory / "v1_data.csv");
    out << std::setprecision(17) << kV1DataHeader;
    for (const auto* station : {&a, &b}) {
        const V1Data* data = nullptr;
        std::size_t count = 0;
        const auto levels = station->levels();
        if (!pu_v1_data(station->station(), levels.size(), &data, &count))
            throw std::runtime_error("v1 ledger and radio queue disagree");
        writeV1Rows(out, station == &a ? 'A' : 'B', levels, {data, count}, cutoff);
    }
    out.close();
    if (!out) throw std::runtime_error("cannot save v1 DATA ledger");
}

}  // namespace

Result runV1(const Case& scenario) {
    const auto& cell = scenario.cell;
    const auto configs = sweep::configsOf(cell, 2);
    const auto& names = sweep::kSceneCallsigns;
    const auto left = scenario.directory / "rx-a";
    const auto right = scenario.directory / "rx-b";
    if (!fs::create_directory(left) || !fs::create_directory(right))
        throw std::runtime_error("new v1 receiver folders required");
    // Only the caller chooses the band. The answerer follows its chirp.
    V1Card a(configs[0], names[0], names[1], left.string().c_str(), cell.band == Band::Narrow);
    V1Card b(configs[1], names[1], names[0], right.string().c_str());
    ObservedCard first(a, configs[0].card);
    ObservedCard second(b, configs[1].card);
    std::array<sim::CardClient*, 2> clients{&first, &second};
    auto air = sweep::airOf(cell, clients, scenario.seed);
    const auto limit = samplesFromSeconds(cell.timeout_s);
    start(a.station(), scenario);
    Result result{};
    do {
        air.run(std::min(kObserve, limit - air.now()));
        result.sender = v1End(a.report(), true);
        result.receiver = v1End(b.report(), false);
        if (!result.matches && by(result.receiver.success, limit))
            result.matches = matches(b, scenario, right);
    } while (!update(result, air.now(), limit));
    writeLevels(scenario, a, b);
    writeData(scenario, a, b, result.verdict.elapsed);
    result.outside_a = first.check(air.spans(0), air.now());
    result.outside_b = second.check(air.spans(1), air.now());
    return result;
}

}  // namespace ultra::parity
