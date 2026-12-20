#include "robust_fer/chirp_row.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <functional>
#include <optional>
#include <ostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "audio/playout.hpp"
#include "engine/receiver_request.hpp"
#include "engine/station_settings.hpp"
#include "link/turn_timing.hpp"
#include "robust_fer/measure_frames.hpp"
#include "robust_fer/plan.hpp"
#include "robust_fer/reception.hpp"
#include "robust_fer/short_pair.hpp"
#include "robust_fer/traffic.hpp"
#include "session/call_control.hpp"
#include "sim/random.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/outcomes.hpp"
#include "sweep_common/stations.hpp"
#include "sweep_common/statistics.hpp"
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

// The deaf-after a station of these settings announces (StationCore's call settings).
SampleTime announcedDeaf(const engine::StationSettings& settings, SampleTime period) {
    return session::announcedDeafAfter(audio::deafAfterBound(settings.keying, period));
}

// The call's timing after the signature, from its end on the peer's clock, at the earliest the
// protocol allows (where the two fades correlate most): the receiving station's reply after the
// peer's deaf-after and the guard (link::replyNotBefore), then the peer's frame after the
// replier's. The reply is the answer signature before frame 3, frame 3 (behind the full chirp)
// before frame 4.
struct CallTimes {
    SampleTime reply_start;
    SampleTime reply_samples;
    SampleTime frame_start;
};
CallTimes callTimes(const ChirpRowPoint& point, const engine::StationSettings& receiving,
                    const engine::StationSettings& peer, SampleTime period) {
    const auto spec = tx::shortCallCode(point.code);
    if (!spec) throw std::invalid_argument("unassigned short call code");
    const SampleTime reply =
        point.frame == 3
            ? tx::signatureSamples(Band::Wide, wire::SignatureKind::Answer)
            : tx::robustFrameSamples(Band::Wide, tx::kControlModulation, spec->air_bits);
    const SampleTime start = link::replyNotBefore(0, announcedDeaf(peer, period));
    return {.reply_start = start,
            .reply_samples = reply,
            .frame_start = link::replyNotBefore(start + reply, announcedDeaf(receiving, period))};
}

// The peer: the station that sent the signature and sends the frame.
engine::StationSettings peerStation(const ShortFrame& previous, const TrialStations& stations,
                                    const FrameSetup& channel, std::uint64_t seed) {
    auto settings = sweep::stationSettings(previous.to_caller ? kReceiver : kSender,
                                           stationConfigs(channel)[0], seed);
    settings.callsign = previous.to_caller ? stations.callee : stations.caller;
    return settings;
}

// What every arm of a trial shares up to the frame's chirp.
struct ArmSetup {
    const ShortFrame& previous;
    const engine::StationSettings& station;  // the receiving station's
    CallTimes times;
    std::uint64_t seed;  // the path's
};

// One arm: what the station made of the signature, and of the frame after it.
struct ArmRun {
    std::optional<SampleTime> decided;  // when control accepted the signature
    double reading_db = 0.0;
    double cfo_hz = 0.0;
    sync::CfoPrior prior{};
    double heard_offset_hz = 0.0;
    ChirpArm arm{};
};

// The station's control step on the signature: its first decoded frame must be the signature,
// reported before the station keys its reply (the reply carries the name); then it names the
// frame's chirp from that event and listens for the frame.
class SignatureControl {
   public:
    SignatureControl(const ArmSetup& setup, ShortFrame& sent, rx::RobustReceiver& receiver)
        : setup_(setup), sent_(sent), receiver_(receiver) {}
    void link(const sim::LinkTruth& truth) {
        const auto end = static_cast<SampleTime>(setup_.previous.audio.size());
        start_ = heardAt(truth, 0);
        reply_from_ = heardAt(truth, end + setup_.times.reply_start);
        reply_to_ = heardAt(truth, end + setup_.times.reply_start + setup_.times.reply_samples);
        run.heard_offset_hz = truth.dial_offset_hz;
    }
    bool keyed(SampleTime at) const {
        const auto k = static_cast<double>(at);
        return k >= reply_from_ && k < reply_to_;
    }
    void events(std::span<const rx::RxEvent> events, SampleTime at) {
        seen_ += events.size();
        if (done_) return;
        for (const rx::RxEvent& event : events) {
            if (event.kind != rx::RxEventKind::FrameDecoded) continue;
            done_ = true;
            const bool accepted = isShortFrame(event, setup_.previous.code, setup_.previous.info) &&
                                  std::abs(static_cast<double>(event.evidence.start) - start_) <=
                                      kFoundToleranceSamples &&
                                  static_cast<double>(at) <= reply_from_;
            if (accepted) accept(event, at);
            return;
        }
    }
    std::size_t switched = 0;  // events reported before the frame's acceptance began
    ArmRun run;

   private:
    void accept(const rx::RxEvent& event, SampleTime at) {
        run.decided = at;
        run.reading_db = event.evidence.channel_snr_db;
        run.cfo_hz = event.evidence.cfo_hz;
        run.prior = engine::namedChirpPrior(Band::Wide,
                                            {.start = event.evidence.start,
                                             .cfo_hz = event.evidence.cfo_hz,
                                             .span_hz = event.evidence.cfo_span_hz},
                                            at);
        sent_.request.from = at;
        if (sent_.chirp == sync::ChirpLength::Short) sent_.request.short_chirp = run.prior;
        engine::applyAcceptance(
            receiver_, sent_.request,
            {wire::hashCallsign(setup_.station.callsign), engine::readBudget(setup_.station)});
        switched = seen_;
    }

    const ArmSetup& setup_;
    ShortFrame& sent_;
    rx::RobustReceiver& receiver_;
    double start_ = 0.0;
    double reply_from_ = 0.0;
    double reply_to_ = 0.0;
    std::size_t seen_ = 0;
    bool done_ = false;
};

// The frame's part of the run: the events after the switch, timed from the frame's chirp.
ChirpArm frameArm(const Reception& heard, std::size_t switched, const ShortFrame& sent,
                  double chirp_start, SampleTime period) {
    Reception frame;
    frame.events.assign(heard.events.begin() + static_cast<std::ptrdiff_t>(switched),
                        heard.events.end());
    const std::size_t live = std::min(switched, heard.live.size());
    frame.live.assign(heard.live.begin() + static_cast<std::ptrdiff_t>(live), heard.live.end());
    frame.chirp_start = chirp_start;
    ChirpArm arm;
    for (const rx::RxEvent& event : frame.events)
        arm.found = arm.found || std::abs(static_cast<double>(event.evidence.start) -
                                          chirp_start) <= kFoundToleranceSamples;
    arm.decoded = shortAccepted(frame, sent.code, sent.info, period, sent.chirp) != nullptr;
    return arm;
}

// The signature, the station's reply (deaf), then the frame behind `chirp`, on one path from one
// seed, heard as the station hears them.
ArmRun runArm(const ChirpRowPoint& point, const ArmSetup& setup, ShortFrame sent) {
    const SampleTime period = shortPeriod(point.channel);
    std::vector<float> stream = setup.previous.audio;
    const auto end = static_cast<SampleTime>(stream.size());
    stream.resize(static_cast<std::size_t>(end + setup.times.frame_start));
    stream.insert(stream.end(), sent.audio.begin(), sent.audio.end());
    rx::RobustReceiver receiver = shortReceiver(setup.previous, setup.station);
    SignatureControl control(setup, sent, receiver);
    sim::LinkTruth truth{};
    const Reception heard =
        throughAir(point.channel, setup.seed, stream, receiver,
                   AirHooks{.on_link =
                                [&](const sim::LinkTruth& link) {
                                    truth = link;
                                    control.link(link);
                                },
                            .on_events = [&](std::span<const rx::RxEvent> events,
                                             SampleTime at) { control.events(events, at); },
                            .keyed = [&](SampleTime at) { return control.keyed(at); }});
    if (control.run.decided)
        control.run.arm = frameArm(heard, control.switched, sent,
                                   heardAt(truth, end + setup.times.frame_start), period);
    return control.run;
}

}  // namespace

ChirpRowResult ChirpRowRunner::run(std::uint64_t seed) const {
    const sim::Random trial(seed);
    const auto stations = drawStations(seed);
    const ShortFrame previous =
        shortSignature(point_.frame == 3 ? wire::SignatureKind::Call : wire::SignatureKind::Answer,
                       point_.code, trial, stations);
    const auto air = trial.child("air").next();
    const engine::StationSettings station = shortStation(previous, stations, point_.channel, air);
    const engine::StationSettings peer = peerStation(previous, stations, point_.channel, air);
    const ArmSetup setup{.previous = previous,
                         .station = station,
                         .times = callTimes(point_, station, peer, shortPeriod(point_.channel)),
                         .seed = air};
    // Both arms on one path: the same signature, gap and channel up to the frame's chirp.
    std::array<ArmRun, 2> runs;
    for (const sync::ChirpLength chirp : {sync::ChirpLength::Full, sync::ChirpLength::Short})
        runs[chirp == sync::ChirpLength::Full ? 0 : 1] =
            runArm(point_, setup, frameOf(point_, trial, stations, chirp));
    if (runs[0].decided != runs[1].decided || runs[0].reading_db != runs[1].reading_db ||
        runs[0].cfo_hz != runs[1].cfo_hz)
        throw std::runtime_error("the arms heard different signatures");
    ChirpRowResult result;
    if (!runs[0].decided) return result;
    result.signature = true;
    result.reading_db = runs[0].reading_db;
    result.prior_error_hz = runs[1].prior.hz - runs[1].heard_offset_hz;
    result.prior_bound_hz = runs[1].prior.bound_hz;
    result.arms = {runs[0].arm, runs[1].arm};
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
        out << sweep::exact(row.reading_db) << ',' << sweep::exact(row.prior_error_hz) << ','
            << sweep::exact(row.prior_bound_hz);
    else
        out << ",,";
    for (const ChirpArm& arm : row.arms)
        out << ',' << static_cast<int>(arm.found) << ',' << static_cast<int>(arm.decoded);
}

void writeRow(std::ostream& out, const RowPlan& plan, double snr_db, std::uint64_t seed,
              const ChirpRowResult& row) {
    out << plan.run << ',' << plan.point.frame << ','
        << (plan.point.code == wire::ControlCode::Bits224 ? 224 : 336) << ',' << plan.sweep.fading
        << ',' << sweep::exact(snr_db) << ',' << sweep::exact(plan.sweep.dial_hz) << ',' << seed
        << ',';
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
    // Two points a millionth of a dB apart write apart, each back as itself (Codex on ae19b00b).
    for (const double snr_db : {1.000001, 1.000002}) {
        std::ostringstream point;
        writeRow(point, plan, snr_db, 93001, {});
        require(point.str().find("," + sweep::exact(snr_db) + ",") != std::string::npos &&
                    std::stod(sweep::exact(snr_db)) == snr_db,
                "a point's SNR does not read back exactly");
    }
    require(sweep::exact(1.000001) != sweep::exact(1.000002), "two points write alike");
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
