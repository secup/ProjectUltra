#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <initializer_list>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/air.hpp"
#include "sim/path.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/stations.hpp"
#include "tools/live_call.hpp"
#include "transfer_sweep/cells.hpp"
#include "transfer_sweep/run.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

namespace {

// A station's card that plays silence and never keys.
class Quiet : public sim::CardClient {
   public:
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        std::ranges::fill(played, 0.0F);
        return false;
    }
};

// A station that keys and plays a 1500 Hz tone, under the radios' 0.5 peak, over [from, to) of its
// card's samples: another arm's traffic, keyed elsewhere than the quiet arm's.
class Tone : public sim::CardClient {
   public:
    Tone(SampleTime from, SampleTime to) : from_(from), to_(to) {}
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        const auto end = position_ + static_cast<SampleTime>(played.size());
        const bool keyed = end > from_ && position_ < to_;
        for (float& sample : played) {
            const bool on = position_ >= from_ && position_ < to_;
            const double phase =
                2.0 * std::numbers::pi * 1500.0 * static_cast<double>(position_) / kSampleRateHz;
            sample = on ? static_cast<float>(0.4 * std::sin(phase)) : 0.0F;
            ++position_;
        }
        return keyed;
    }

   private:
    SampleTime from_;
    SampleTime to_;
    SampleTime position_ = 0;
};

// The cells a command line asks for; none when it is refused.
std::vector<TransferCell> cellsOf(const Options& options, const TransferCell& base = {}) {
    Plan plan;
    plan.cell = base;
    return configureCells(plan, options) ? std::vector<TransferCell>{} : plan.cells;
}

// The air transfer_sweep runs a cell's call on, between the two clients.
struct CellAir {
    CellAir(const TransferCell& cell, std::array<sim::CardClient*, 2> clients, std::uint64_t seed)
        : air(airOf(cell, clients, seed)) {}
    sim::Air air;
};

// The answerer's pick reaches the caller before its first DATA. Compare the logged key-down to
// both runs, including the one that kept no station log.
void checkAutomaticStart(const TransferResult& result, const TransferResult& plain,
                         std::span<const Record> log) {
    const auto sent = std::ranges::find(log, Observation::DataSent, &Record::kind);
    CHECK(sent != log.end());
    if (sent == log.end()) return;
    CHECK(sent->station == 'B' && isOfdm(sent->rung));
    for (const TransferResult* call : {&result, &plain}) {
        CHECK(call->calls.size() == 1 && call->calls.front().same_setup);
        CHECK(call->start.picked_rung == sent->rung);
        CHECK(call->start.first_sent_rung == sent->rung);
    }
}

// The same call with and without the trace. FrameSent counts key-downs, the cards time them.
void checkAirtime(const TransferResult& result, const TransferResult& plain) {
    CHECK(plain.delivered && result.elapsed_s == plain.elapsed_s);
    CHECK(result.sender_keydowns == plain.sender_keydowns);
    CHECK(result.receiver_keydowns == plain.receiver_keydowns);
    CHECK(result.calls.size() == 1 && plain.calls.size() == 1);
    if (result.calls.size() != 1 || plain.calls.size() != 1) return;
    const auto& call = result.calls.front();
    CHECK(call.airtime_caller_s > 0.0 && call.airtime_callee_s > 0.0);
    CHECK(call.airtime_caller_s == plain.calls.front().airtime_caller_s);
    CHECK(call.airtime_callee_s == plain.calls.front().airtime_callee_s);
}

constexpr SampleTime kQuarterSecond = 12'000;  // a whole number of the paths' 48-sample level steps

}  // namespace

ULTRA_TEST(aLevelScriptReadsWholeOrNotAtAll) {
    const auto script = parseLevelScript("0:0,2.5:-12,4:3");
    CHECK(script.has_value());
    if (!script) return;
    CHECK(script->points().size() == 3 && script->dbAt(1.25) == -6.0);
    CHECK(levelId(*script) == "0:0 2.5:-12 4:3");
    CHECK(levelId(sim::LevelProfile{}) == "none");
    for (const char* bad : {"", "0:0,", "0:0,,1:2", "0", "0:x", "1:0,1:-3", "2:0,1:-3", "-1:0",
                            "0:0:1", "0:nan", " 0:0"})
        CHECK(!parseLevelScript(bad));
}

ULTRA_TEST(theLevelScriptsReachTheAirAtTheirAirTimesBothWays) {
    const auto cells =
        cellsOf({{"snr-db", "10"}, {"level", "0.5:0,2.5:-12"}, {"level-ba", "1:3,2:-6"}});
    CHECK(cells.size() == 1);
    if (cells.size() != 1) return;
    const auto ab = parseLevelScript("0.5:0,2.5:-12").value_or(sim::LevelProfile{});
    const auto ba = parseLevelScript("1:3,2:-6").value_or(sim::LevelProfile{});
    CHECK(!ab.constant() && !ba.constant());
    Quiet a;
    Quiet b;
    CellAir channel(cells.front(), {&a, &b}, 7);
    sim::Air& air = channel.air;
    // The gains at the first sample, each at its script's level at t = 0.
    const std::array<double, 2> first{std::abs(air.path(0, 1)->frequencyResponse(1500.0)),
                                      std::abs(air.path(1, 0)->frequencyResponse(1500.0))};
    for (int step = 0; step < 11; ++step) {  // to 2.75 s: past both scripts' last points
        air.run(kQuarterSecond);
        // The level in force on the air's clock: the paths' last level step, 1 ms before now.
        const double t_s =
            static_cast<double>(air.now() - static_cast<SampleTime>(sim::Path::kLevelStepSamples)) /
            kSampleRateHz;
        for (const auto& [from, script] :
             {std::pair{std::size_t{0}, ab}, std::pair{std::size_t{1}, ba}}) {
            const sim::Path& path = *air.path(from, 1 - from);
            CHECK_NEAR(path.levelDb(), script.dbAt(t_s), 1e-9);
            // and in the gain the sender's signal meets (AWGN: no taps)
            CHECK_NEAR(20.0 * std::log10(std::abs(path.frequencyResponse(1500.0)) / first.at(from)),
                       script.dbAt(t_s) - script.dbAt(0.0), 1e-9);
        }
    }
    // --level alone scripts both ways.
    const auto both = cellsOf({{"snr-db", "10"}, {"level", "0:0,1:-6"}});
    CHECK(both.size() == 1 && levelId(both.front().paths[0].level) == "0:0 1:-6" &&
          levelId(both.front().paths[1].level) == "0:0 1:-6");
}

ULTRA_TEST(eachDirectionRunsAtItsOwnSnr) {
    const auto cells = cellsOf({{"snr-db", "10,4"}, {"snr-ba-db", "-2"}});
    CHECK(cells.size() == 2);
    for (std::size_t i = 0; i < cells.size(); ++i) {
        const double ab_db = i == 0 ? 10.0 : 4.0;
        Quiet a;
        Quiet b;
        const CellAir channel(cells[i], {&a, &b}, 7);
        CHECK(channel.air.truth(0, 1).snr_db == ab_db && channel.air.truth(1, 0).snr_db == -2.0);
        // Both transmitters and noise floors alike: on the air the A-to-B gain stands above the
        // B-to-A gain by the two SNRs' difference.
        const double gain_ratio = std::abs(channel.air.path(0, 1)->frequencyResponse(1500.0)) /
                                  std::abs(channel.air.path(1, 0)->frequencyResponse(1500.0));
        CHECK_NEAR(20.0 * std::log10(gain_ratio), ab_db + 2.0, 1e-9);
    }
    // Without --snr-ba-db each cell runs its --snr-db both ways.
    for (const TransferCell& cell : cellsOf({{"snr-db", "10,4"}}))
        CHECK(cell.paths[1].snr_db == cell.paths[0].snr_db);
}

// Two arms on one seed and one script: whatever each station sends, and whenever, both
// directions' channel is the same at every air time, fading and level alike. Another seed is
// another channel, so the comparison can fail.
ULTRA_TEST(armsOnOneSeedMeetOneChannel) {
    TransferCell base;
    base.fading = sim::kItuGood;
    const auto cells = cellsOf(
        {{"snr-db", "6"}, {"snr-ba-db", "0"}, {"level", "0:0,1:-10,1.5:2"}, {"level-ba", "0.5:4"}},
        base);
    CHECK(cells.size() == 1);
    if (cells.size() != 1) return;
    Quiet quiet_a;
    Quiet quiet_b;
    Tone early(4'800, 28'800);  // A: 0.1-0.6 s of its card's clock
    Tone late(48'000, 72'000);  // B: 1-1.5 s
    Quiet other_a;
    Quiet other_b;
    CellAir quiet(cells.front(), {&quiet_a, &quiet_b}, 1001);
    CellAir busy(cells.front(), {&early, &late}, 1001);
    CellAir other(cells.front(), {&other_a, &other_b}, 1002);
    // Both paths' responses across the band, exactly equal.
    const auto same = [](const CellAir& left, const CellAir& right) {
        bool equal = true;
        for (const auto& [from, to] : {std::pair<std::size_t, std::size_t>{0, 1}, {1, 0}})
            for (const double hz : {500.0, 1500.0, 2500.0})
                equal = equal && left.air.path(from, to)->frequencyResponse(hz) ==
                                     right.air.path(from, to)->frequencyResponse(hz);
        return equal;
    };
    other.air.run(kQuarterSecond);
    for (int step = 0; step < 8; ++step) {
        quiet.air.run(kQuarterSecond);
        busy.air.run(kQuarterSecond);
        CHECK(same(quiet, busy));
        if (step == 0) CHECK(!same(quiet, other));
    }
    // Under live scripts: 2 s in, A to B holds its last point, B to A its only one.
    CHECK_NEAR(quiet.air.path(0, 1)->levelDb(), 2.0, 1e-9);
    CHECK_NEAR(quiet.air.path(1, 0)->levelDb(), 4.0, 1e-9);
}

ULTRA_TEST(theSlowMeanIsReciprocalAndIndependentOfTraffic) {
    TransferCell base;
    base.timeout_s = 2.25;
    base.fading = sim::kItuGood;
    const auto cells = cellsOf({{"snr-db", "6"}, {"slow-fade", "3:60"}}, base);
    CHECK(cells.size() == 1);
    if (cells.empty()) return;
    const auto hold = onSeed(cells.front(), 1001);
    const auto commands = onSeed(cells.front(), 1001);
    const auto other = onSeed(cells.front(), 1002);
    const auto& level = hold.paths[0].level;
    CHECK(level.points().size() == 4);
    CHECK(levelId(level) == levelId(hold.paths[1].level));
    CHECK(levelId(level) == levelId(commands.paths[0].level));
    CHECK(levelId(level) != levelId(other.paths[0].level));
    Quiet a;
    Quiet b;
    Tone early(4'800, 28'800);
    Tone late(48'000, 72'000);
    CellAir quiet(hold, {&a, &b}, 1001);
    CellAir busy(commands, {&early, &late}, 1001);
    for (int step = 0; step < 9; ++step) {
        quiet.air.run(kQuarterSecond);
        busy.air.run(kQuarterSecond);
        const auto at = quiet.air.now() - static_cast<SampleTime>(sim::Path::kLevelStepSamples);
        for (std::size_t from = 0; from < 2; ++from) {
            const auto* path = busy.air.path(from, 1 - from);
            CHECK_NEAR(path->levelDb(), level.dbAt(secondsFromSamples(at)), 1e-9);
            CHECK(path->frequencyResponse(1500.0) ==
                  quiet.air.path(from, 1 - from)->frequencyResponse(1500.0));
        }
    }
}

ULTRA_TEST(aSweepFadePreservesTheStationaryLawAndCorrelationTime) {
    // The statistical check in test_level_profile, through the tool's own option and stream.
    TransferCell base;
    base.timeout_s = 100'000.0;
    const auto cells = cellsOf({{"snr-db", "0"}, {"slow-fade", "6:30"}}, base);
    CHECK(cells.size() == 1);
    if (cells.empty()) return;
    const auto call = onSeed(cells.front(), 1001);
    const auto& points = call.paths[0].level.points();
    CHECK(points.size() == 100'001);
    if (points.size() != 100'001) return;
    constexpr double kSigma = 6.0;
    constexpr std::size_t kTau = 30;
    const auto n = static_cast<double>(points.size());
    double sum = 0.0;
    double square = 0.0;
    for (const auto& point : points) {
        sum += point.db;
        square += point.db * point.db;
    }
    const double mean = sum / n;
    const double sd = std::sqrt(square / n - mean * mean);
    const double a = std::exp(-1.0 / kTau);
    const double effective = n * (1.0 - a) / (1.0 + a);
    CHECK_NEAR(mean, 0.0, 4.0 * kSigma / std::sqrt(effective));
    CHECK_NEAR(sd, kSigma, 4.0 * kSigma / std::sqrt(2.0 * effective));
    double product = 0.0;
    for (std::size_t i = kTau; i < points.size(); ++i)
        product += (points[i].db - mean) * (points[i - kTau].db - mean);
    const double correlation = product / (n - kTau) / (sd * sd);
    CHECK_NEAR(correlation, std::exp(-1.0), 4.0 * std::sqrt((1.0 + std::exp(-2.0)) / effective));
}

ULTRA_ISOLATED_TEST(aScriptedClimbReachesTheReceiverWhenBSends) {
    if (skipLiveCall()) return;
    Plan plan;
    // Four KiB spans the first window and needs fewer turns if the climb takes effect.
    plan.cell.file_bytes = 4096;
    plan.cell.timeout_s = 300.0;
    const Options options{{"arm", "hold"}, {"rung", "4"},    {"out", "unused"},
                          {"wish", "1:5"}, {"snr-db", "25"}, {"direction", "ba"}};
    CHECK(!configureCalls(plan, options));
    CHECK(!configureCells(plan, options));
    CHECK(plan.cells.size() == 1);
    if (plan.cells.size() != 1) return;
    const auto& scripted = plan.cells.front();
    CHECK(!scripted.ofdm_rate && !scripted.receiver_commands && scripted.wishes.size() == 1);
    Plan commands;
    CHECK(!configureCalls(commands, {{"arm", "commands"}, {"rung", "4"}, {"out", "unused"}}));
    CHECK(commands.cell.ofdm_rate && commands.cell.receiver_commands);
    TransferCell hold = scripted;
    hold.wishes.clear();
    const auto a = runTransfer(hold, 1001);
    std::vector<Record> log;
    const auto b = runTransfer(scripted, 1001, &log);
    CHECK(a.delivered && b.delivered);
    CHECK(a.start.picked_rung == kNoRung && a.start.first_sent_rung == RungCode{4});
    CHECK(b.start.picked_rung == kNoRung && b.start.first_sent_rung == RungCode{4});
    CHECK(a.connected_s == b.connected_s);
    CHECK(b.sender_ack_windows < a.sender_ack_windows);

    // On this clean path every burst's descriptor reaches A, including the change B made.
    std::vector<RungCode> sent;
    std::vector<RungCode> heard;
    for (const Record& record : log) {
        if (record.kind == Observation::DataSent) {
            CHECK(record.station == 'B');
            sent.push_back(record.rung);
        } else if (record.kind == Observation::Descriptor) {
            CHECK(record.station == 'A');
            heard.push_back(record.rung);
        } else {
            CHECK(record.rung == kNoRung);
        }
    }
    CHECK(!sent.empty() && sent.front() == RungCode{4} && sent.back() == RungCode{5});
    CHECK(heard == sent);
}

// --direction ba: B calls A and sends the file. Each card is half the offset off, B fast, so the
// sender's verdict reads on B's clock.
// The hold arm reaches the receiver's station (Codex on #348): on a clean 25 dB call from rung 3,
// the first ACK commands rung 4 in the commands arm and nothing in hold. The scripted climb above
// cannot tell: its script acts with the receiver's commands off or on. The CLI forces a whole
// call's start only on an OFDM rung (auto may start robust, at the answerer's pick), so the plan is
// configured at rung 4 and the robust start set on its cell.
ULTRA_ISOLATED_TEST(theHoldArmsFirstAckCommandsNothing) {
    if (skipLiveCall()) return;
    for (const std::string_view arm : {std::string_view{"hold"}, std::string_view{"commands"}}) {
        Plan plan;
        plan.cell.file_bytes = 150;
        plan.cell.timeout_s = 120.0;
        const Options options{{"arm", std::string(arm)},
                              {"rung", "4"},
                              {"snr-db", "25"},
                              {"direction", "ba"},
                              {"out", "unused"}};
        CHECK(!configureCalls(plan, options));
        CHECK(!configureCells(plan, options));
        CHECK(plan.cells.size() == 1);
        if (plan.cells.size() != 1) continue;
        TransferCell cell = plan.cells.front();
        cell.first_rung = RungCode{3};
        const TransferResult run = runTransfer(onSeed(cell, 1001), 1001);
        CHECK(run.delivered);
        const auto ack = std::ranges::find_if(run.receiver_trace, [](const engine::CallTrace& r) {
            return r.kind == engine::TraceKind::AckSent;
        });
        CHECK(ack != run.receiver_trace.end());
        if (ack == run.receiver_trace.end()) continue;
        CHECK(ack->word_set);
        CHECK(ack->word.rung == (arm == "hold" ? kNoRung : RungCode{4}));
    }
}

ULTRA_ISOLATED_TEST(theFileGoesFromBToAWhenBSends) {
    if (skipLiveCall()) return;
    TransferCell base;
    base.radios.clock_ppm = 100.0;
    base.file_bytes = 150;
    base.timeout_s = 120.0;  // three times the ~37 s such a call takes from A (16.7 s to connect)
    base.first_rung = kNoRung;  // let A pick on the Connect sent by B
    const auto cells = cellsOf({{"snr-db", "15"}, {"direction", "ba"}}, base);
    CHECK(cells.size() == 1 && cells.front().sender == 1);
    if (cells.size() != 1) return;
    std::vector<Record> log;
    const TransferResult result = runTransfer(cells.front(), 1001, &log);
    CHECK(result.delivered);
    const auto plain = runTransfer(cells.front(), 1001);
    checkAutomaticStart(result, plain, log);
    checkAirtime(result, plain);
    // Each event's stations, by its kind: B called and sent, A took the file.
    const auto stations = [&log](Observation kind) {
        std::vector<char> found;
        for (const Record& record : log)
            if (record.kind == kind) found.push_back(record.station);
        return found;
    };
    const auto callers = stations(Observation::Calling);  // a CONNECT and any retries
    CHECK(!callers.empty() && std::ranges::count(callers, 'B') == std::ssize(callers));
    CHECK(stations(Observation::FileSent) == std::vector<char>{'B'});
    CHECK(stations(Observation::FileReceived) == std::vector<char>{'A'});
    const auto sent = std::ranges::find(log, Observation::FileSent, &Record::kind);
    if (sent != log.end()) {
        CHECK(result.sent_s == airSeconds(sent->at, 50.0));
    }
    // The result names the roles: its sender's counts are B's records, its receiver's A's. Only
    // the sender hears ACK windows, so read by station its count would be A's, none.
    const auto count = [&stations](char station, std::initializer_list<Observation> kinds) {
        std::ptrdiff_t found = 0;
        for (const Observation kind : kinds)
            found += std::ranges::count(stations(kind), station);
        return found;
    };
    CHECK(result.sender_keydowns == count('B', {Observation::Sent, Observation::DataSent}));
    CHECK(result.receiver_keydowns == count('A', {Observation::Sent, Observation::DataSent}));
    CHECK(stations(Observation::DataSent) == std::vector<char>{'B'});
    CHECK(result.sender_ack_windows > 0 &&
          result.sender_ack_windows == count('B', {Observation::Answered, Observation::Rejected,
                                                   Observation::Missed, Observation::Late}));
    CHECK(result.sender_ack_answered == count('B', {Observation::Answered}));
}

}  // namespace ultra::sweep
