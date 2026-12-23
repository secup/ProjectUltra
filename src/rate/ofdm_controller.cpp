#include "rate/ofdm_controller.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace ultra::rate {

namespace {

bool nonNegative(double value) {
    return !std::isnan(value) && value >= 0.0;
}

bool usable(const OfdmControllerConfig& config) {
    const auto finite = [](double v) { return nonNegative(v) && std::isfinite(v); };
    return std::ranges::all_of(config.full_rate, finite) &&
           std::ranges::all_of(config.frame_bytes, finite) &&
           std::ranges::all_of(
               config.bursts,
               [&](const RungBursts& b) { return finite(b.member_s) && finite(b.overhead_s); }) &&
           finite(config.policy.horizon_s) && finite(config.policy.cost.up_s) &&
           finite(config.policy.cost.down_s) && finite(config.policy.cost.retry_up_s) &&
           std::ranges::all_of(config.policy.bound, nonNegative);
}

double powerRatio(double db) {
    return std::pow(10.0, db / 10.0);
}

double decibels(double ratio) {
    return 10.0 * std::log10(ratio);
}

double odds(double logit) {
    return 1.0 / (1.0 + std::exp(-logit));
}

// The member's AWGN-equivalent SNR in dB at every OFDM rung; nullopt when any is invalid.
std::optional<PerOfdmRung> memberSnrDb(const OfdmReducer& reducer,
                                       const phy::MemberInformation& member) {
    PerOfdmRung db{};
    for (std::size_t i = 0; i < kOfdmRungs; ++i) {
        const phy::EquivalentSnr x = reducer.equivalent(member, kOfdmRungCodes[i]);
        if (x.limit == phy::CurveLimit::Invalid || !std::isfinite(x.db)) return std::nullopt;
        db[i] = x.db;
    }
    return db;
}

// A carrier SNR read at `from`, as a power ratio on the robust rung `to`'s scale; 0 without a
// reading or a shift between the two scales.
double robustPower(std::optional<double> carrier_snr_db, RungCode from, RungCode to) {
    const std::optional<CarrierScale> source = carrierScale(from);
    const std::optional<CarrierScale> target = carrierScale(to);
    if (!carrier_snr_db || !source || !target) return 0.0;
    const std::optional<double> shift = carrierShiftDb(*source, *target);
    return shift ? powerRatio(*carrier_snr_db + *shift) : 0.0;
}

struct Mean {
    double sum = 0.0;
    std::size_t count = 0;
    void add(std::optional<double> value) {
        if (!value) return;
        sum += *value;
        ++count;
    }
    double value() const { return count == 0 ? 0.0 : sum / static_cast<double>(count); }
};

}  // namespace

std::optional<PerOfdmRung> memberLogits(const OfdmReducer& reducer, const OfdmAnchors& anchors,
                                        const phy::MemberInformation& member) {
    std::optional<PerOfdmRung> z = memberSnrDb(reducer, member);
    if (!z) return std::nullopt;
    for (std::size_t i = 0; i < kOfdmRungs; ++i)
        (*z)[i] = decodeLogit(anchors[i], (*z)[i]);
    return z;
}

std::optional<PerOfdmRung> memberOdds(const OfdmReducer& reducer, const OfdmAnchors& anchors,
                                      const phy::MemberInformation& member) {
    std::optional<PerOfdmRung> p = memberLogits(reducer, anchors, member);
    if (!p) return std::nullopt;
    for (double& z : *p)
        z = odds(z);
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
    for (const OfdmSlot& slot : burst.slots) {
        weighed.accepted = weighed.accepted || slot.accepted;
        const std::optional<PerOfdmRung> snr_db = memberSnrDb(*reducer_, slot.information);
        if (!snr_db) continue;  // missing evidence: no reading, no vote
        weighed.valid_reading = true;
        Copy copy;
        for (std::size_t i = 0; i < kOfdmRungs; ++i)
            copy.power[ladderIndex(kOfdmRungCodes[i])] = powerRatio((*snr_db)[i]);
        // The robust rungs read the member's carrier SNR, moved to each one's scale
        // (decode_odds.hpp; no shift, no odds there). An LTS the meter reads none is below its
        // resolution (rx.md, What the LTS meter reads), no evidence.
        copy.robust_vote = slot.carrier_snr_db.has_value();
        for (const RobustCurves& robust : kRobustCurves)
            copy.power[ladderIndex(robust.rung)] =
                robustPower(slot.carrier_snr_db, burst.read_rung, robust.rung);
        weighed.copies.push_back(copy);
    }
    // An announced member rx never reported delivered nothing at any rung and left no copy.
    if (burst.descriptor && burst.announced > burst.slots.size())
        weighed.copies.resize(weighed.copies.size() + burst.announced - burst.slots.size(),
                              Copy{.robust_vote = true});
    return weighed;
}

void OfdmController::settle(RungCode rung, bool accepted) {
    const std::size_t before = ladderIndex(settled_);
    const std::size_t now = ladderIndex(rung);
    if (now > before && !accepted) {
        // A failed climb: the next attempt starts from fresh evidence. The lowest failed rung
        // stands until one carries at or above it.
        if (failed_ == kNoRung || now < ladderIndex(failed_)) failed_ = rung;
        window_.clear();
    } else if (failed_ != kNoRung && now >= ladderIndex(failed_) && accepted) {
        failed_ = kNoRung;  // it carries there, or above it
    }
    settled_ = rung;
}

void OfdmController::enter(RungCode rung) {
    assert(isOfdm(rung));
    settled_ = rung;
    window_.clear();
}

void OfdmController::remember(Weighed weighed) {
    window_.push_back(std::move(weighed.copies));
    if (window_.size() > kOfdmWindowBursts) window_.pop_front();
    for (std::size_t i = 0; i < kLadderRungs; ++i)
        sends_[i] = sends(i);
}

std::optional<double> OfdmController::joinedOdds(std::size_t index, const Copy& a,
                                                 const Copy* b) const {
    const RungCode rung = kRungs[index].code;
    const std::optional<RobustCurves> robust = robustCurves(rung);
    if (robust && (!a.robust_vote || (b != nullptr && !b->robust_vote))) return std::nullopt;
    const double power = a.power[index] + (b != nullptr ? b->power[index] : 0.0);
    if (power <= 0.0) return 0.0;
    if (robust) return robust->carrier_snr_db.at(decibels(power));
    const std::optional<std::size_t> ofdm = ofdmRungIndex(rung);
    return ofdm ? odds(decodeLogit(anchors_[*ofdm], decibels(power))) : 0.0;
}

// 1 + F1 + F2 + F3 + ...: Fk, the chance that k joined copies still fail, over the window's
// members (F2 over its pairs), the rest estimated from their ratio (rate.md, Sends a frame takes).
FrameSends OfdmController::sends(std::size_t index) const {
    Mean once;
    Mean twice;
    for (auto burst = window_.begin(); burst != window_.end(); ++burst)
        for (auto a = burst->begin(); a != burst->end(); ++a) {
            once.add(joinedOdds(index, *a, nullptr));
            for (auto other = burst; other != window_.end(); ++other)
                for (auto b = other == burst ? a : other->begin(); b != other->end(); ++b)
                    twice.add(joinedOdds(index, *a, &*b));
        }
    return frameSends(1.0 - once.value(), 1.0 - twice.value());
}

double OfdmController::recutBytes(const OfdmBurstView& burst) const {
    const std::size_t s = ladderIndex(settled_);
    const auto failed =
        static_cast<double>(std::ranges::count(burst.slots, false, &OfdmSlot::accepted));
    return failed * sends_[s].saved_by_copy * config_.frame_bytes[s] / sends_[s].mean +
           burst.unreported_bytes;
}

// The cost is time lost against an instant change (rate.md: measured against an already-at-r
// reference), so it is priced at the rate the link would have delivered in it: r's.
double OfdmController::meanSurplus(std::size_t s, std::size_t r, double cost_s) const {
    const double candidate = meanRate(r);
    const double steady =
        config_.policy.horizon_s * (candidate - meanRate(s)) - cost_s * candidate - recut_bytes_;
    if (!finish_s_) return steady;
    if (!std::isfinite((*finish_s_)[r])) return -std::numeric_limits<double>::infinity();
    // The channel is taken to last H: what is owed past it saves nothing.
    const double past_s = past_horizon_bytes_ * (1.0 / meanRate(s) - 1.0 / candidate);
    // One rate for every candidate, so that they rank by time.
    const double end = ((*finish_s_)[s] - (*finish_s_)[r] - past_s - cost_s) * meanRate(s);
    return steady + end_weight_ * (end - steady);
}

double OfdmController::finish(std::size_t index, std::span<const std::size_t> runs,
                              FramesOwed known) const {
    const double frame = config_.frame_bytes[index];
    if (frame <= 0.0) return std::numeric_limits<double>::infinity();
    double frames = 0.0;
    for (const std::size_t run : runs)
        frames += std::ceil(static_cast<double>(run) / frame);
    const auto owed = static_cast<std::size_t>(frames);
    const std::size_t held = std::min({known.held, owed, config_.bursts[index].window()});
    return finishSeconds(config_.bursts[index], sends_[index],
                         {.fresh = owed - held, .held = held, .unreported = known.unreported});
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
    const double bound = config_.policy.bound[window_.size() - 1];
    if (!may_climb || !std::isfinite(bound)) return best == s ? kNoRung : kRungs[best].code;
    for (std::size_t r = s + 1; r < kLadderRungs; ++r) {
        const bool retry = failed_ != kNoRung && r >= ladderIndex(failed_);
        const double surplus =
            meanSurplus(s, r, retry ? config_.policy.cost.retry_up_s : config_.policy.cost.up_s);
        const double scale = std::max(meanRate(s), meanRate(r));
        if (surplus - bound * scale > 0.0 && surplus > best_surplus) {
            best = r;
            best_surplus = surplus;
        }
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
    Weighed weighed = weigh(burst);
    const bool own_shape = burst.read_rung == *burst.descriptor;
    settle(*burst.descriptor, weighed.accepted);
    const bool may_climb = own_shape && weighed.valid_reading && weighed.accepted;
    if (own_shape && !weighed.copies.empty()) remember(std::move(weighed));
    if (window_.empty()) return kNoRung;  // no usable evidence: no ranking, recovery is link's
    const double rate = meanRate(ladderIndex(settled_));
    recut_bytes_ = recutBytes(burst);
    finish_s_.reset();
    if (burst.owed && rate > 0.0) {
        const std::vector<std::size_t>& hold = burst.owed->hold;
        const auto bytes =
            static_cast<double>(std::accumulate(hold.begin(), hold.end(), std::size_t{0}));
        const double horizon = config_.policy.horizon_s * rate;
        past_horizon_bytes_ = std::max(0.0, bytes - horizon);
        end_weight_ = horizon > 0.0 ? std::max(0.0, 1.0 - past_horizon_bytes_ / horizon) : 0.0;
        if (end_weight_ == 0.0) return choose(may_climb);
        // Hold keeps the failed copies; a change re-cuts, and they are lost.
        const std::size_t s = ladderIndex(settled_);
        const auto held =
            static_cast<std::size_t>(std::ranges::count(burst.slots, false, &OfdmSlot::accepted));
        const FramesOwed known{
            .fresh = 0, .held = held, .unreported = burst.owed->unreported_frames};
        LadderRate seconds{};
        for (std::size_t r = 0; r < kLadderRungs; ++r)
            seconds[r] = r == s ? finish(r, hold, known) : finish(r, burst.owed->change, {});
        finish_s_ = seconds;
    }
    return choose(may_climb);
}

double OfdmController::expected(RungCode rung) const {
    const std::size_t index = ladderIndex(rung);
    if (index == kLadderRungs || window_.empty()) return std::numeric_limits<double>::quiet_NaN();
    return meanRate(index);
}

}  // namespace ultra::rate
