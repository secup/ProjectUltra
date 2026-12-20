#include "robust_fer/chirp_row.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <optional>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "engine/receiver_request.hpp"
#include "robust_fer/measure_frames.hpp"
#include "robust_fer/plan.hpp"
#include "robust_fer/short_pair.hpp"
#include "robust_fer/traffic.hpp"
#include "sim/random.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/outcomes.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"

namespace ultra::robustfer {
namespace {

constexpr auto kHeader =
    "run_id,frame,code,channel,snr_db,dial_hz,seed,sig_decoded,reading_db,prior_error_hz,"
    "prior_bound_hz,full_found,full_decoded,short_found,short_decoded";

ShortFrame frameOf(const ChirpRowPoint& point, const sim::Random& trial,
                   const TrialStations& stations, sync::ChirpLength chirp) {
    return point.frame == 3 ? shortConnect(point.code, trial, stations, chirp)
                            : shortConnectAck(point.code, trial, stations, chirp);
}

ChirpArm armOf(const Reception& heard, const ShortFrame& sent, SampleTime period) {
    ChirpArm arm;
    for (const rx::RxEvent& event : heard.events)
        arm.found = arm.found || std::abs(static_cast<double>(event.evidence.start) -
                                          heard.chirp_start) <= kFoundToleranceSamples;
    arm.decoded = shortAccepted(heard, sent.code, sent.info, period, sent.chirp) != nullptr;
    return arm;
}

}  // namespace

ChirpRowResult ChirpRowRunner::run(std::uint64_t seed) const {
    const sim::Random trial(seed);
    const auto stations = drawStations(seed);
    const FrameSetup& channel = point_.channel;
    const SampleTime period = shortPeriod(channel);
    // The signature the receiving station hears first, on its own channel draw.
    const ShortFrame previous =
        shortSignature(point_.frame == 3 ? wire::SignatureKind::Call : wire::SignatureKind::Answer,
                       point_.code, trial, stations);
    double heard_offset_hz = 0.0;
    const Reception signature =
        readShort(previous, stations, channel, trial.child("signature air").next(),
                  [&](const sim::LinkTruth& link) { heard_offset_hz = link.dial_offset_hz; });
    const rx::RxEvent* source = shortAccepted(signature, previous.code, previous.info, period);
    ChirpRowResult result;
    if (source == nullptr) return result;
    // The station builds the prior when control handles the signature: its live report.
    const auto decided =
        signature.live.at(static_cast<std::size_t>(source - signature.events.data())).at;
    const sync::CfoPrior prior = engine::namedChirpPrior(Band::Wide,
                                                         {.start = source->evidence.start,
                                                          .cfo_hz = source->evidence.cfo_hz,
                                                          .span_hz = source->evidence.cfo_span_hz},
                                                         decided);
    result.signature = true;
    result.reading_db = source->evidence.channel_snr_db;
    result.prior_error_hz = prior.hz - heard_offset_hz;
    result.prior_bound_hz = prior.bound_hz;
    // Both arms on one draw of the frame's channel.
    const auto air = trial.child("frame air").next();
    for (const sync::ChirpLength chirp : {sync::ChirpLength::Full, sync::ChirpLength::Short}) {
        ShortFrame sent = frameOf(point_, trial, stations, chirp);
        if (chirp == sync::ChirpLength::Short) sent.request.short_chirp = prior;
        const Reception heard = readShort(sent, stations, channel, air);
        result.arms[chirp == sync::ChirpLength::Full ? 0 : 1] = armOf(heard, sent, period);
    }
    return result;
}

namespace {

struct RowPlan {
    Plan sweep;
    ChirpRowPoint point;
    std::string run;  // the rows' run id
};

std::optional<RowPlan> rowPlan(std::span<const std::string> args) {
    const auto options =
        sweep::parseOptions(args, {"control", "frame", "code", "fading", "snr-db", "seed", "frames",
                                   "jobs", "outcomes", "dial-hz"});
    if (!options) return std::nullopt;
    for (const auto* key : {"frame", "code", "fading", "snr-db", "seed", "frames", "outcomes"})
        if (!options->contains(key) || options->at(key).empty()) return std::nullopt;
    RowPlan row;
    row.sweep.dial_hz = 7.3;
    if (!readSweep(*options, row.sweep) || row.sweep.snrs.empty()) return std::nullopt;
    const std::string& frame = options->at("frame");
    const std::string& code = options->at("code");
    if ((frame != "3" && frame != "4") || (code != "224" && code != "336")) return std::nullopt;
    row.point.frame = frame == "3" ? 3 : 4;
    row.point.code = code == "224" ? wire::ControlCode::Bits224 : wire::ControlCode::Bits336;
    row.point.channel = setupOf(row.sweep, RungCode{1});
    return row;
}

// A trial's measurements: the signature's, blank without it, then each arm's.
void writeTrial(std::ostream& out, const ChirpRowResult& row) {
    out << static_cast<int>(row.signature) << ',';
    if (row.signature)
        out << row.reading_db << ',' << row.prior_error_hz << ',' << row.prior_bound_hz;
    else
        out << ",,";
    for (const ChirpArm& arm : row.arms)
        out << ',' << static_cast<int>(arm.found) << ',' << static_cast<int>(arm.decoded);
}

void writeRow(std::ostream& out, const RowPlan& plan, double snr_db, std::uint64_t seed,
              const ChirpRowResult& row) {
    out << plan.run << ',' << plan.point.frame << ','
        << (plan.point.code == wire::ControlCode::Bits224 ? 224 : 336) << ',' << plan.sweep.fading
        << ',' << snr_db << ',' << plan.sweep.dial_hz << ',' << seed << ',';
    writeTrial(out, row);
    out << '\n';
}

}  // namespace

int chirpRowSweep(std::span<const std::string> args) {
    auto plan = rowPlan(args);
    if (!plan) {
        std::fputs(
            "usage: robust_fer --control chirp-row --frame 3|4 --code 224|336 --fading CHANNEL "
            "--snr-db S[,S...] --seed N --frames N [--dial-hz D] [--jobs N] --outcomes FILE\n",
            stderr);
        return 2;
    }
    std::ofstream out;
    if (sweep::openAppend(plan->sweep.outcomes, kHeader, out)) {
        std::fputs("robust_fer: cannot append chirp-row outcomes\n", stderr);
        return 4;
    }
    plan->run = sweep::runId();
    for (const double snr_db : plan->sweep.snrs) {
        ChirpRowPoint point = plan->point;
        point.channel.snr_db = snr_db;
        const auto rows = measureFrames<ChirpRowRunner>(point, plan->sweep.frames, plan->sweep.seed,
                                                        plan->sweep.jobs);
        auto seed = plan->sweep.seed;
        for (const auto& row : rows)
            writeRow(out, *plan, snr_db, seed++, row);
    }
    out.close();
    if (!out) throw std::runtime_error("writing chirp-row outcomes failed");
    return 0;
}

// The plan's checks, then one live trial of each frame at a strong AWGN point: the signature
// decodes, the prior lies within its bound of the offset heard, and both arms decode the frame
// (the station's Short arming end to end, which no session test reaches while frames 3 and 4 are
// named Full).
void checkChirpRow() {
    const auto require = [](bool ok, const char* reason) {
        if (!ok) throw std::runtime_error(reason);
    };
    std::vector<std::string> args{
        "--control", "chirp-row", "--frame", "3",     "--code",   "336", "--fading",   "awgn",
        "--snr-db",  "6",         "--seed",  "93001", "--frames", "1",   "--outcomes", "unused"};
    const std::optional<RowPlan> parsed = rowPlan(args);
    if (!parsed) throw std::runtime_error("valid chirp-row plan refused");
    RowPlan plan = *parsed;
    plan.run = "r";
    require(plan.sweep.dial_hz == 7.3, "the chirp-row dial defaults to 7.3 Hz");
    std::ostringstream line;
    writeRow(line, plan, 6.0, 93001, {});
    require(line.str() == "r,3,336,awgn,6,7.3,93001,0,,,,0,0,0,0\n", "chirp-row row format");
    args[3] = "5";
    require(!rowPlan(args), "frame 5 accepted");
    args[3] = "4";
    args[5] = "100";
    require(!rowPlan(args), "code 100 accepted");
    args[5] = "224";
    for (const int frame : {3, 4}) {
        ChirpRowPoint point = plan.point;
        point.frame = frame;
        point.code = frame == 3 ? wire::ControlCode::Bits336 : wire::ControlCode::Bits224;
        point.channel.snr_db = 6.0;
        const ChirpRowResult result = ChirpRowRunner(point).run(93001);
        require(result.signature, "the strong signature failed");
        require(std::abs(result.prior_error_hz) < result.prior_bound_hz, "prior misses the truth");
        require(result.arms[0].decoded && result.arms[1].decoded,
                "a strong frame 3 or 4 failed behind a chirp");
    }
}

}  // namespace ultra::robustfer
