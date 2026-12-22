// robust_fer --control short-chirp (docs/design/tools.md, robust_fer): the frames 3 and 4 of the
// short call, one shape per code, behind the short chirp and the full one on the same draws.

#include <iostream>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>

#include "robust_fer/control_sweep.hpp"
#include "robust_fer/measure_frames.hpp"
#include "robust_fer/plan.hpp"
#include "robust_fer/short_pair.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/statistics.hpp"
#include "wire/control_frame.hpp"

namespace ultra::robustfer {

namespace {

struct ChirpPlan {
    Plan sweep;
    wire::ControlCode code;
};

std::optional<ChirpPlan> chirpPlan(std::span<const std::string> args) {
    const std::map<std::string, wire::ControlCode> codes{{"224", wire::ControlCode::Bits224},
                                                         {"336", wire::ControlCode::Bits336}};
    const auto options = sweep::parseOptions(args, {"control", "code", "snr-db", "frames", "seed",
                                                    "jobs", "fading", "dial-hz", "clock-ppm"});
    if (!options) return std::nullopt;
    for (const auto* key : {"code", "snr-db", "seed", "frames", "fading"})
        if (!options->contains(key)) return std::nullopt;
    const auto code = codes.find(options->at("code"));
    Plan plan;
    if (code == codes.end() || !readSweep(*options, plan) || plan.snrs.empty()) return std::nullopt;
    return ChirpPlan{.sweep = plan, .code = code->second};
}

}  // namespace

int chirpSweep(std::span<const std::string> args) {
    const auto chirp = chirpPlan(args);
    if (!chirp) {
        std::cerr << "usage: robust_fer --control short-chirp --code 224|336 --fading CHANNEL "
                     "--snr-db S[,S...] --seed N --frames N [--jobs N] [--dial-hz D] "
                     "[--clock-ppm P]\n";
        return 2;
    }
    const Plan& plan = chirp->sweep;
    std::cout << "channel,snr_db,code,seed,named,reading_db,full,short\n";
    for (const double snr : plan.snrs) {
        const ChirpPoint point{.code = chirp->code,
                               .fading = plan.profile,
                               .snr_db = snr,
                               .dial_hz = plan.dial_hz,
                               .clock_ppm = plan.clock_ppm};
        const auto rows = measureFrames<ChirpRunner>(point, plan.frames, plan.seed, plan.jobs);
        auto seed = plan.seed;
        for (const ChirpResult& row : rows)
            std::cout << plan.fading << ',' << sweep::exact(snr) << ','
                      << (chirp->code == wire::ControlCode::Bits224 ? 224 : 336) << ',' << seed++
                      << ',' << row.named << ',' << sweep::exact(row.reading_db) << ',' << row.full
                      << ',' << row.brief << '\n';
    }
    if (!std::cout.flush()) throw std::runtime_error("short-chirp output failed");
    return 0;
}

}  // namespace ultra::robustfer
