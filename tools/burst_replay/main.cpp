#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "burst_replay/replay.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rx/data_shape.hpp"
#include "sweep_common/options.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"

namespace ultra::replay {
namespace {

// Isolate the cost of extra reads. The sweep's radio, turn and transmitted
// samples stay fixed. Only the receiving station's decode costs change.
bool configureReads(Schedule& schedule, const sweep::Options& options) {
    if (!options.contains("reads") || options.at("reads") == "unrestricted") return true;
    if (options.at("reads") != "slowest") return false;
    const auto& plan = schedule.plan;
    const auto radio = sweep::stationConfig(plan.cell.radios, 1.0);
    auto station = sweep::stationSettings("W1AW", radio, plan.first_seed);
    station.decode_costs = engine::kSlowestStationDecodeCosts;
    const auto& costs = station.decode_costs;
    station.decode_bound = costs.read_bound;
    const auto period = static_cast<SampleTime>(radio.card.period_samples);
    if (!engine::validStationSettings(station) || !engine::withinAnswerEnvelope(station, period))
        return false;
    schedule.read_budget =
        rx::OfdmReadBudget{.decode_bound = station.decode_bound,
                           .costs = {.read = costs.read_bound, .reread = costs.reread_bound}};
    return true;
}

tx::OfdmBurstLayout layout(RungCode rung) {
    const auto shape = rx::ofdmDataShape(engine::kDataOfdmGeometry, rung);
    if (!shape) throw std::logic_error("missing wide DATA shape");
    return tx::ofdmBurstLayout(shape->shape, engine::dataWindow(rung), true);
}

// Validate every arm before writing even the header. Same member count, first
// boundary and stride give the same slot times throughout the burst.
bool align(Schedule& schedule) {
    const auto radio = sweep::stationConfig({}, -1.0);
    const auto deaf = audio::deafAfterBound(sweep::stationKeying(radio.keying, radio.card),
                                            static_cast<SampleTime>(radio.card.period_samples));
    // An isolated worker uses its own rung as the reference for all checks.
    const auto first = schedule.only == kNoRung ? phy::kOfdmDataRungs.front() : schedule.only;
    const auto base = layout(first);
    // rx budgets each member independently. Even a primary, alternate and
    // soft re-read together must finish within one member's airtime.
    if (schedule.read_budget) {
        const auto costs = schedule.read_budget->costs;
        if (2 * costs.read + costs.reread > static_cast<SampleTime>(base.places.member_samples))
            return false;
    }
    const auto turn = engine::turnSamples(first, deaf, deaf);
    if (turn <= static_cast<SampleTime>(base.total)) throw std::logic_error("short turn");
    schedule.turn_samples = static_cast<std::size_t>(turn);
    for (const auto rung : phy::kOfdmDataRungs) {
        const auto arm = layout(rung);
        if (engine::fullBurstSamples(rung) != static_cast<SampleTime>(arm.total) ||
            arm.total != base.total || arm.lead != base.lead ||
            arm.places.memberStart(0) != base.places.memberStart(0) ||
            arm.places.member_samples != base.places.member_samples ||
            arm.places.members != base.places.members ||
            engine::turnSamples(rung, deaf, deaf) != turn)
            throw std::logic_error("wide DATA schedules differ");
        if (schedule.bursts > wire::kStreamLimit / payloadBytes(rung) / arm.places.members)
            return false;
    }
    schedule.plan.cell.timeout_s =
        sweep::airSeconds(turn * static_cast<SampleTime>(schedule.bursts), 0.0);
    return true;
}

std::optional<Schedule> parse(const sweep::Options& options) {
    if (!options.contains("snr-db") || !options.contains("seed") || !options.contains("bursts"))
        return std::nullopt;
    const auto seed = sweep::parseCount(options.at("seed"));
    const auto count = sweep::parseCount(options.at("bursts"));
    const auto snr = sweep::parseNumber(options.at("snr-db"));
    const auto dial = sweep::parseNumber(options.contains("dial-hz") ? options.at("dial-hz") : "0");
    // transfer_sweep's upper bound, extended down to ofdm_fer's weakest signal.
    if (!seed || !sweep::unreservedSeeds(*seed, 1) || !count || *count == 0 ||
        *count > wire::kStreamLimit || !snr || *snr < -60 || *snr > 25 || !dial ||
        std::abs(*dial) > sync::kMaxChirpCfoHz)
        return std::nullopt;
    Schedule schedule{};
    if (options.contains("rung")) {
        const auto value = sweep::parseCount(options.at("rung"));
        if (!value) return std::nullopt;
        for (const auto rung : phy::kOfdmDataRungs)
            if (*value == rung.value) schedule.only = rung;
        if (schedule.only == kNoRung) return std::nullopt;
    }
    schedule.bursts = static_cast<std::size_t>(*count);
    auto& plan = schedule.plan;
    if (options.contains("fading")) plan.fading_name = options.at("fading");
    const auto fading = sweep::fadingOf(plan.fading_name);
    if (!fading) return std::nullopt;
    plan.first_seed = *seed;
    plan.cell.fading = *fading;
    plan.cell.radios.dial_hz = *dial;
    plan.cell.snr_db = *snr;
    if (!configureReads(schedule, options) || !align(schedule) ||
        !sweep::configureLevels(plan, options))
        return std::nullopt;
    plan.cell.level = sweep::levelFor(plan, *seed);
    return schedule;
}

}  // namespace
}  // namespace ultra::replay

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        const auto options = ultra::sweep::parseOptions(
            args, {"seed", "bursts", "snr-db", "fading", "qsb", "dial-hz", "rung", "reads"});
        const auto schedule = options ? ultra::replay::parse(*options) : std::nullopt;
        if (!schedule) {
            std::fputs(
                "usage: burst_replay --seed N --bursts N --snr-db S "
                "[--fading NAME] [--qsb SD,TAU] [--dial-hz HZ] [--rung R] "
                "[--reads unrestricted|slowest]\n",
                stderr);
            return 2;
        }
        ultra::replay::replay(*schedule);
        if (!std::cout.flush()) throw std::runtime_error("incomplete output");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "burst_replay: %s\n", e.what());
    } catch (...) {
        std::fputs("burst_replay: unknown error\n", stderr);
    }
    return 1;
}
