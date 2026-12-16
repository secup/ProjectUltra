// What a station's settings must hold before it is built (station_core.hpp, validStationSettings),
// how late they let it answer (answerLateness), and the read budget they give its OFDM bursts.

#include <algorithm>
#include <array>
#include <optional>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_reducers.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/read_budget.hpp"
#include "session/call_control.hpp"

namespace ultra::engine {

bool validStationSettings(const StationSettings& settings) {
    const DecodeCosts& c = settings.decode_costs;
    // The bound covers one first read of every modem: a burst's last frame always gets its first.
    bool costs_valid = c.ofdm.read >= 0 && c.ofdm.reread >= 0;
    SampleTime first_read = c.ofdm.read;
    for (const rx::RobustReadCosts& row : c.robust) {
        costs_valid = costs_valid && row.read >= 0 && row.pass >= 0;
        first_read = std::max(first_read, row.read);
    }
    if (!costs_valid || settings.decode_bound < first_read || settings.render_bound < 0)
        return false;
    if (!validScriptedWishes(settings.scripted_ofdm_wishes)) return false;
    if (!settings.ofdm_rate) return true;
    // rate's own check, on inputs otherwise valid: the engine keeps no copy of its rules.
    const rate::OfdmReducer* reducer = DataReducers::shared().reducerFor(kDataOfdmGeometry);
    if (reducer == nullptr) return false;
    rate::PerOfdmRung full_rate{};
    full_rate.fill(1.0);
    return rate::OfdmController::make(*reducer, {.geometry = kDataOfdmGeometry,
                                                 .first = phy::kOfdmDataRungs.front(),
                                                 .full_rate = full_rate,
                                                 .policy = *settings.ofdm_rate})
        .has_value();
}

namespace {

// answerLateness's terms, each a span of the answer's path (station_core.hpp). The key-up's own two
// terms are given apart, so validStationSettings bounds both before it adds them.
struct AnswerTerms {
    std::array<SampleTime, 7> path;
    std::array<SampleTime, 2> key_up;
};

AnswerTerms answerTerms(const StationSettings& settings, SampleTime period) {
    const audio::KeyingTiming& k = settings.keying;
    const bool vox = k.method == audio::KeyingMethod::Vox;
    // Until the chirp: the PTT command and the T/R switch, or the lead-in the VOX swallows.
    const std::array<SampleTime, 2> key_up =
        vox ? std::array<SampleTime, 2>{k.vox_attack, kVoxLeadInMargin}
            : std::array<SampleTime, 2>{k.command_latency, k.tx_delay};
    return {.path = {k.input_latency, kReceiverStep, kAnalyticDelayBound, settings.decode_bound,
                     period, period, k.output_latency},
            .key_up = key_up};
}

}  // namespace

SampleTime answerLateness(const StationSettings& settings, SampleTime period) {
    const AnswerTerms terms = answerTerms(settings, period);
    SampleTime late = std::max(settings.render_bound, terms.key_up[0] + terms.key_up[1]);
    for (const SampleTime term : terms.path)
        late += term;
    return late;
}

bool validStationSettings(const StationSettings& settings, SampleTime period) {
    if (!validStationSettings(settings) || period <= 0) return false;
    const AnswerTerms terms = answerTerms(settings, period);
    SampleTime left = session::kMaxAnswerLateness;
    const auto spend = [&left](SampleTime term) {
        if (term < 0 || term > left) return false;
        left -= term;
        return true;
    };
    for (const SampleTime term : terms.path)
        if (!spend(term)) return false;
    // The longer of the render and the key-up, which must itself fit what is left.
    for (const SampleTime part : terms.key_up)
        if (part < 0 || part > left) return false;
    return spend(std::max(settings.render_bound, terms.key_up[0] + terms.key_up[1]));
}

bool withinAnswerEnvelope(const StationSettings& settings, SampleTime period) {
    return answerLateness(settings, period) <= session::kMaxAnswerLateness;
}

rx::ReadBudget readBudget(const StationSettings& settings) {
    return {.decode_bound = settings.decode_bound,
            .ofdm = settings.decode_costs.ofdm,
            .robust = settings.decode_costs.robust};
}

}  // namespace ultra::engine
