// What a station's settings must hold before it is built (station_settings.hpp,
// validStationSettings), how late they let it answer (answerLateness), and the read budget they
// give its OFDM bursts.

#include "engine/station_settings.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_reducers.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_lag.hpp"
#include "rx/read_budget.hpp"
#include "session/call_control.hpp"
#include "session/report_lag.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/clock_tracker.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

std::optional<SampleTime> shortCallReportLag(const StationSettings& settings, Band band) {
    if (settings.short_attempts == 0) return std::nullopt;
    return session::maxReportLag(tx::signatureSamples(band, wire::SignatureKind::Call),
                                 sync::ClockTracker::kMaxPlausibleSlope, kAnalyticDelayBound);
}

namespace {

SampleTime answeredFrameLagOn(Band band) {
    std::vector<rx::BurstExpectation> frames;
    for (const auto& shapes : {controlShapes(), shortCallShapes()})
        for (const rx::RobustShape& shape : shapes)
            frames.push_back({.member = shape, .members = 1});
    for (const RungCode rung : robustRungsOf(band))
        frames.push_back(
            {.member = rx::robustDataShape(*rungOfCode(rung)), .members = dataWindow(band, rung)});
    return rx::frameDecisionLag(band, frames);
}

}  // namespace

SampleTime answeredFrameLag(const StationSettings& settings) {
    // Building the bands' readers is work for once, not for every check of a station's settings.
    static const std::array<SampleTime, kBands.size()> lags = [] {
        std::array<SampleTime, kBands.size()> each{};
        std::ranges::transform(kBands, each.begin(), answeredFrameLagOn);
        return each;
    }();
    SampleTime longest = 0;
    for (std::size_t k = 0; k < kBands.size(); ++k)
        if (listensOn(settings, kBands.at(k))) longest = std::max(longest, lags.at(k));
    return longest;
}

namespace {

// A positive window; a limit, if any, with a fraction in (0, 1] (NaN fails both comparisons) and a
// positive longest key-down.
bool validDuty(const StationSettings& settings) {
    if (settings.duty_window <= 0) return false;
    if (!settings.duty_limit) return true;
    const DutyLimit& limit = *settings.duty_limit;
    return limit.fraction > 0.0 && limit.fraction <= 1.0 && limit.longest > 0;
}

// An OFDM member's worst chain, two reads and a re-read, fits in one member's air, so no member
// waits on the one before (rx.md, Read budget; rx asserts it). Compared with what is left, so no
// sum can wrap.
bool membersReadInTheirAir(const rx::OfdmReadCosts& costs, Band band) {
    return std::ranges::all_of(kOfdmRungCodes, [&costs, band](RungCode rung) {
        const SampleTime air = dataBurstSamples(band, rung, 2) - dataBurstSamples(band, rung, 1);
        return costs.read <= air / 2 && costs.reread <= air - 2 * costs.read;
    });
}

// What a call on `band` needs of the settings, beyond what every call does.
bool validOnBand(const StationSettings& settings, Band band) {
    if (!membersReadInTheirAir(settings.decode_costs.ofdm, band)) return false;
    // A station answering short calls must report a signature's chirp in time to answer it.
    if (const auto lag = shortCallReportLag(settings, band);
        lag && !sync::ChirpDetector::reportLagWithin(sync::chirpOf(band), *lag))
        return false;
    if (!settings.ofdm_rate) return true;
    // rate's own check, on inputs otherwise valid: the engine keeps no copy of its rules.
    const phy::OfdmGeometry& geometry = phy::ofdmOf(band);
    const rate::OfdmReducer* reducer = DataReducers::shared().reducerFor(geometry);
    if (reducer == nullptr) return false;
    rate::LadderRate full_rate{};
    full_rate.fill(1.0);
    return rate::OfdmController::make(*reducer, {.geometry = geometry,
                                                 .first = kOfdmRungCodes.front(),
                                                 .full_rate = full_rate,
                                                 .frame_bytes = {},
                                                 .bursts = {},
                                                 .policy = *settings.ofdm_rate})
        .has_value();
}

}  // namespace

bool validStationSettings(const StationSettings& settings) {
    // First: every lookup by band below throws for a value outside the enum.
    if (std::ranges::find(kBands, settings.band) == kBands.end()) return false;
    const DecodeCosts& c = settings.decode_costs;
    // The bound covers one first read of every modem: a burst's last frame always gets its first.
    bool costs_valid = c.ofdm.read >= 0 && c.ofdm.reread >= 0;
    SampleTime first_read = c.ofdm.read;
    for (const rx::RobustReadCosts& row : c.robust) {
        costs_valid = costs_valid && row.read >= 0 && row.pass >= 0;
        first_read = std::max(first_read, row.read);
    }
    if (settings.longest_wait && *settings.longest_wait <= 0) return false;
    if (!costs_valid || settings.decode_bound < first_read || settings.render_bound < 0 ||
        settings.frame_render_bound <= 0 || settings.short_attempts < 0 ||
        settings.render_costs.frame < 0 ||
        (settings.render_costs.stall && settings.render_costs.stall->cost < 0) ||
        !validDuty(settings))
        return false;
    if (!validScriptedWishes(settings.scripted_ofdm_wishes)) return false;
    // The pick (kNoRung) or a rung the band carries: a session publishes its call's first rung.
    if (settings.data_rung != kNoRung && !carries(settings.band, settings.data_rung)) return false;
    return std::ranges::all_of(kBands, [&settings](Band band) {
        return !listensOn(settings, band) || validOnBand(settings, band);
    });
}

namespace {

// answerLateness's terms, each a span of the answer's path (station_core.hpp). The key-up's own two
// terms are given apart, so validStationSettings bounds both before it adds them.
struct AnswerTerms {
    std::array<SampleTime, 6> path;
    std::array<SampleTime, 2> key_up;
};

AnswerTerms answerTerms(const StationSettings& settings, SampleTime period) {
    const audio::KeyingTiming& k = settings.keying;
    const bool vox = k.method == audio::KeyingMethod::Vox;
    // Until the chirp: the PTT command and the T/R switch, or the lead-in the VOX swallows.
    const std::array<SampleTime, 2> key_up =
        vox ? std::array<SampleTime, 2>{k.vox_attack, tx::voxLeadInSamples(0)}  // attack, ramps
            : std::array<SampleTime, 2>{k.command_latency, k.tx_delay};
    return {.path = {k.input_latency, answeredFrameLag(settings), settings.decode_bound, period,
                     period, k.output_latency},
            .key_up = key_up};
}

// answerLateness, or nothing when a term is negative or the total passes the protocol's envelope.
// Each term is compared with what is left before it is spent, so no sum can wrap.
std::optional<SampleTime> checkedLateness(const StationSettings& settings, SampleTime period) {
    // A negative render bound would hide behind the key-up in the max below.
    if (period <= 0 || settings.render_bound < 0) return std::nullopt;
    const AnswerTerms terms = answerTerms(settings, period);
    SampleTime left = session::kMaxAnswerLateness;
    const auto spend = [&left](SampleTime term) {
        if (term < 0 || term > left) return false;
        left -= term;
        return true;
    };
    for (const SampleTime term : terms.path)
        if (!spend(term)) return std::nullopt;
    // The longer of the render and the key-up, which must itself fit what is left.
    for (const SampleTime part : terms.key_up)
        if (part < 0 || part > left) return std::nullopt;
    if (!spend(std::max(settings.render_bound, terms.key_up[0] + terms.key_up[1])))
        return std::nullopt;
    return session::kMaxAnswerLateness - left;
}

// Whether the radio's timing is a radio's: no span negative, and the deaf-after audio derives from
// it (audio::deafAfterBound) no longer than a frame can announce. Each span is bounded first, so
// the bound's sum cannot wrap.
bool validKeying(const audio::KeyingTiming& k, SampleTime period) {
    for (const SampleTime span : {k.output_latency, k.input_latency, k.command_latency, k.tx_delay,
                                  k.ptt_tail, k.vox_attack, k.vox_hang, k.rx_recovery})
        if (span < 0) return false;
    if (k.command_spread < 0 || k.command_spread > k.command_latency) return false;
    if (k.output_spread < 0 || k.output_spread > k.output_latency) return false;
    for (const SampleTime span :
         {k.ptt_tail, k.command_spread, k.output_spread, k.vox_hang, k.rx_recovery})
        if (span > session::kMaxDeafAfter) return false;
    return audio::deafAfterBound(k, period) <= session::kMaxDeafAfter;
}

}  // namespace

SampleTime renderAllowance(const StationSettings& settings, SampleTime period) {
    SampleTime left = session::kMaxAnswerLateness;
    for (const SampleTime term : answerTerms(settings, period).path)
        left -= term;
    return left;
}

SampleTime answerLateness(const StationSettings& settings, SampleTime period) {
    const AnswerTerms terms = answerTerms(settings, period);
    SampleTime late = std::max(settings.render_bound, terms.key_up[0] + terms.key_up[1]);
    for (const SampleTime term : terms.path)
        late += term;
    return late;
}

bool withinAnswerEnvelope(const StationSettings& settings, SampleTime period) {
    return checkedLateness(settings, period).has_value();
}

bool validStationSettings(const StationSettings& settings, SampleTime period) {
    // The envelope first: it bounds the period and the latencies the deaf-after reads.
    return withinAnswerEnvelope(settings, period) && validKeying(settings.keying, period) &&
           validStationSettings(settings);
}

rx::ReadBudget readBudget(const StationSettings& settings) {
    return {.decode_bound = settings.decode_bound,
            .ofdm = settings.decode_costs.ofdm,
            .robust = settings.decode_costs.robust};
}

SampleTime leadInOf(const audio::KeyingTiming& keying) {
    return keying.method == audio::KeyingMethod::Vox ? tx::voxLeadInSamples(keying.vox_attack) : 0;
}

}  // namespace ultra::engine
