#include "rate/ofdm_controller.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace ultra::rate {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool nonNegative(double value) {
    return !std::isnan(value) && value >= 0.0;
}

bool usable(const OfdmControllerConfig& config) {
    const auto finite = [](double v) { return nonNegative(v) && std::isfinite(v); };
    return std::ranges::all_of(config.full_rate, finite) && finite(config.policy.horizon_s) &&
           finite(config.policy.cost.up_s) && finite(config.policy.cost.down_s) &&
           finite(config.policy.cost.retry_up_s) &&
           std::ranges::all_of(config.policy.bound, nonNegative);
}

}  // namespace

std::optional<PerOfdmRung> memberLogits(const OfdmReducer& reducer, const OfdmAnchors& anchors,
                                        const phy::MemberInformation& member) {
    PerOfdmRung z{};
    for (std::size_t i = 0; i < kOfdmRungs; ++i) {
        const phy::EquivalentSnr x = reducer.equivalent(member, kOfdmRungCodes[i]);
        if (x.limit == phy::CurveLimit::Invalid || !std::isfinite(x.db)) return std::nullopt;
        z[i] = decodeLogit(anchors[i], x.db);
    }
    return z;
}

std::optional<PerOfdmRung> memberOdds(const OfdmReducer& reducer, const OfdmAnchors& anchors,
                                      const phy::MemberInformation& member) {
    std::optional<PerOfdmRung> p = memberLogits(reducer, anchors, member);
    if (!p) return std::nullopt;
    for (double& z : *p)
        z = 1.0 / (1.0 + std::exp(-z));
    return p;
}

std::optional<OfdmController> OfdmController::make(const OfdmReducer& reducer,
                                                   const OfdmControllerConfig& config) {
    const std::optional<OfdmAnchors> anchors = ofdmAnchors(config.geometry);
    if (!anchors || !isOfdm(config.first) || !usable(config)) return std::nullopt;
    return OfdmController(reducer, config, *anchors);
}

OfdmController::OfdmController(const OfdmReducer& reducer, const OfdmControllerConfig& config,
                               const OfdmAnchors& anchors)
    : reducer_(&reducer), config_(config), anchors_(anchors), settled_(config.first) {}

OfdmController::Weighed OfdmController::weigh(const OfdmBurstView& burst) const {
    Weighed weighed;
    std::size_t members = 0;
    std::size_t carried = 0;  // members with a carrier SNR: the only votes across
    for (const OfdmSlot& slot : burst.slots) {
        weighed.accepted = weighed.accepted || slot.accepted;
        const std::optional<PerOfdmRung> p = memberOdds(*reducer_, anchors_, slot.information);
        if (!p) continue;  // missing evidence: no reading, no vote
        for (std::size_t i = 0; i < kOfdmRungs; ++i)
            weighed.p[ladderIndex(kOfdmRungCodes[i])] += (*p)[i];
        ++members;
        weighed.valid_reading = true;
        // The robust rungs from the same member's carrier SNR, carried over from the read rung's
        // scale (decodeOdds). An LTS the meter reads none is below its resolution (rx.md, What
        // the LTS meter reads), no evidence at a robust rung: no vote across.
        const std::optional<double> carrier = slot.carrier_snr_db;
        if (!carrier) continue;
        const FrameReading reading{.rung = burst.read_rung,
                                   .bit_information = kNaN,
                                   .carrier_snr_db = *carrier,
                                   .decoded = slot.accepted};
        for (const RobustCurves& robust : kRobustCurves)
            weighed.p[ladderIndex(robust.rung)] += decodeOdds(reading, robust.rung);
        ++carried;
    }
    // An announced member rx never reported delivered nothing at any rung.
    std::size_t erased = 0;
    if (burst.descriptor && burst.announced > burst.slots.size())
        erased = burst.announced - burst.slots.size();
    if (members + erased == 0) return weighed;
    for (const RungCode rung : kOfdmRungCodes)
        weighed.p[ladderIndex(rung)] /= static_cast<double>(members + erased);
    for (const RobustCurves& robust : kRobustCurves) {
        double& odds = weighed.p[ladderIndex(robust.rung)];
        odds = carried == 0 ? 0.0 : odds / static_cast<double>(carried + erased);
    }
    weighed.counted = true;
    return weighed;
}

void OfdmController::settle(RungCode rung, bool accepted) {
    const std::size_t before = ladderIndex(settled_);
    const std::size_t now = ladderIndex(rung);
    if (now > before && !accepted) {
        failed_ = rung;  // a failed climb: the next attempt starts from fresh evidence
        bursts_ = 0;
        next_ = 0;
    } else if (rung == failed_ && accepted) {
        failed_ = kNoRung;
    }
    settled_ = rung;
}

void OfdmController::enter(RungCode rung) {
    assert(isOfdm(rung));
    settled_ = rung;
    bursts_ = 0;
    next_ = 0;
}

void OfdmController::remember(const Weighed& weighed) {
    window_[next_] = weighed.p;
    next_ = (next_ + 1) % kOfdmWindowBursts;
    bursts_ = std::min(bursts_ + 1, kOfdmWindowBursts);
}

double OfdmController::meanRate(std::size_t index) const {
    double sum = 0.0;
    for (std::size_t b = 0; b < bursts_; ++b)
        sum += window_[b][index];
    return config_.full_rate[index] * sum / static_cast<double>(bursts_);
}

// The cost is time lost against an instant change (rate.md: measured against an already-at-r
// reference), so it is priced at the rate the link would have delivered in it: r's.
double OfdmController::meanSurplus(std::size_t s, std::size_t r, double cost_s) const {
    const double candidate = meanRate(r);
    return config_.policy.horizon_s * (candidate - meanRate(s)) - cost_s * candidate;
}

RungCode OfdmController::choose(bool may_climb) {
    const std::size_t s = ladderIndex(settled_);
    std::size_t best = s;
    double best_surplus = 0.0;  // hold wins ties
    for (std::size_t r = 0; r < s; ++r) {
        const double surplus = meanSurplus(s, r, config_.policy.cost.down_s);
        if (surplus > best_surplus) {
            best = r;
            best_surplus = surplus;
        }
    }
    const std::size_t up = s + 1;
    const double bound = config_.policy.bound[bursts_ - 1];
    if (may_climb && up < kLadderRungs && std::isfinite(bound)) {
        const bool retry = kRungs[up].code == failed_;
        const double surplus =
            meanSurplus(s, up, retry ? config_.policy.cost.retry_up_s : config_.policy.cost.up_s);
        const double scale = std::max(meanRate(s), meanRate(up));
        if (surplus - bound * scale > 0.0 && surplus > best_surplus) best = up;
    }
    return best == s ? kNoRung : kRungs[best].code;  // hold: no wish
}

RungCode OfdmController::burst(const OfdmBurstView& burst) {
    if (!burst.descriptor || !isOfdm(*burst.descriptor)) {
        // Lost: no prediction (its members may be wrong-shape reads) and no wish. A member
        // accepted at the read rung still proves where the sender is, the engine's proof
        // (data_receiver.cpp) that link's commander follows: the controller settles there too, or
        // a later wish would be measured from a rung the sender has left.
        const bool proven = std::ranges::any_of(burst.slots, &OfdmSlot::accepted);
        if (proven && isOfdm(burst.read_rung)) settle(burst.read_rung, true);
        return kNoRung;
    }
    const Weighed weighed = weigh(burst);
    const bool own_shape = burst.read_rung == *burst.descriptor;
    settle(*burst.descriptor, weighed.accepted);
    if (own_shape && weighed.counted) remember(weighed);
    if (bursts_ == 0) return kNoRung;  // no usable evidence: no ranking, recovery is link's
    return choose(own_shape && weighed.valid_reading && weighed.accepted);
}

double OfdmController::expected(RungCode rung) const {
    const std::size_t index = ladderIndex(rung);
    if (index == kLadderRungs || bursts_ == 0) return kNaN;
    return meanRate(index);
}

}  // namespace ultra::rate
