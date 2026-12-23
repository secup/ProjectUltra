#include "engine/ofdm_wishes.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <optional>
#include <utility>

#include "engine/data_geometry.hpp"
#include "phy/ofdm_evidence.hpp"

namespace ultra::engine {

namespace {

// The bursts the sender makes at `rung`, from the rules it cuts them by.
rate::RungBursts rungBursts(const OfdmCall& call, RungCode rung) {
    const Band band = call.band;
    if (!bandCarries(band, rung)) return {};
    const std::size_t full = dataWindow(band, rung);
    const double turn_s = static_cast<double>(full) * frameBytes(band, rung) /
                          call.full_rate[rate::ladderIndex(rung)];
    const double burst_s = secondsFromSamples(dataBurstSamples(band, rung, full));
    const double member_s =
        full < 2 ? burst_s : burst_s - secondsFromSamples(dataBurstSamples(band, rung, full - 1));
    rate::RungBursts bursts{
        .member_s = member_s,
        .overhead_s = std::max(0.0, turn_s - static_cast<double>(full) * member_s)};
    const std::size_t window = streamWindow(band, rung, call.payload_bytes);
    // Behind the Full chirp: whether the sender may take the short one is its own to know.
    for (std::size_t due = 1; due <= window; ++due)
        bursts.fewest.push_back(
            std::min(window, tailFloor(band, rung, due, sync::ChirpLength::Full)));
    return bursts;
}

}  // namespace

std::optional<rate::OfdmController> ofdmController(
    const rate::OfdmReducer* reducer, const std::optional<rate::OfdmRatePolicy>& policy,
    const OfdmCall& call) {
    if (!reducer || !policy) return std::nullopt;
    rate::OfdmControllerConfig config{.geometry = phy::ofdmOf(call.band),
                                      .first = call.first,
                                      .full_rate = call.full_rate,
                                      .frame_bytes = {},
                                      .bursts = {},
                                      .policy = *policy};
    for (std::size_t i = 0; i < rate::kLadderRungs; ++i) {
        config.frame_bytes[i] = frameBytes(call.band, kRungs[i].code);
        config.bursts[i] = rungBursts(call, kRungs[i].code);
    }
    std::optional<rate::OfdmController> controller = rate::OfdmController::make(*reducer, config);
    assert(controller.has_value());
    return controller;
}

bool validScriptedWishes(std::span<const ScriptedWish> wishes) {
    std::uint32_t last = 0;
    for (const ScriptedWish& wish : wishes) {
        if (!isOfdm(wish.rung) || wish.settled_burst <= last) return false;
        last = wish.settled_burst;
    }
    return true;
}

std::vector<rate::OfdmSlot> ofdmSlots(std::span<const rx::RxEvent> events,
                                      const std::vector<bool>& refused,
                                      std::optional<std::size_t> announced) {
    std::vector<rate::OfdmSlot> slots;
    for (std::size_t i = 0; i < events.size(); ++i) {
        const rx::RxEvent& event = events[i];
        if (event.kind == rx::RxEventKind::DescriptorDecoded ||
            event.kind == rx::RxEventKind::DescriptorLost)
            continue;
        if (announced && event.member >= *announced) continue;
        const double carrier = event.evidence.carrier_snr_db;  // -inf: none
        slots.push_back(
            {.information = event.evidence.data_evidence.information,
             .carrier_snr_db = std::isfinite(carrier) ? std::optional(carrier) : std::nullopt,
             .accepted = event.kind == rx::RxEventKind::FrameDecoded && !refused[i]});
    }
    return slots;
}

OfdmWishes::OfdmWishes(std::optional<rate::OfdmController> controller,
                       std::vector<ScriptedWish> scripted)
    : controller_(std::move(controller)), scripted_(std::move(scripted)) {}

std::vector<ScriptedEvent> OfdmWishes::burst(link::RungCommander& commander,
                                             const rate::OfdmBurstView& burst,
                                             std::optional<RungCode> settled) {
    return close(commander, &burst, burst.descriptor.has_value(), settled);
}

std::vector<ScriptedEvent> OfdmWishes::descriptorOnly(link::RungCommander& commander,
                                                      RungCode rung) {
    return close(commander, nullptr, true, rung);
}

std::vector<ScriptedEvent> OfdmWishes::reconcile(const link::RungCommander& commander) {
    std::vector<ScriptedEvent> events;
    endPending(commander, std::nullopt, events);
    return events;
}

// A taken scripted wish ends when a burst settles at its rung (the commander followed it, so the
// command is carried) or when nothing outstanding names it any more and no flip back can restore
// it.
void OfdmWishes::endPending(const link::RungCommander& commander, std::optional<RungCode> settled,
                            std::vector<ScriptedEvent>& events) {
    if (!pending_) return;
    if (settled == pending_->rung) {
        events.push_back({pending_->settled_burst, pending_->rung, ScriptedOutcome::Carried});
        pending_.reset();
    } else if (commander.ackRung() != pending_->rung && !commander.provisional()) {
        // A provisional step (a flipped mark taken on its word) may still flip back and restore
        // the command: only a step that stands has dropped it.
        events.push_back({pending_->settled_burst, pending_->rung, ScriptedOutcome::Retired});
        pending_.reset();
    }
}

std::vector<ScriptedEvent> OfdmWishes::close(link::RungCommander& commander,
                                             const rate::OfdmBurstView* burst, bool descriptor,
                                             std::optional<RungCode> settled) {
    std::vector<ScriptedEvent> events;
    // Between OFDM rungs a decoded descriptor settles the burst outright: a command it did not
    // carry is retired, and only this burst's evidence may say it again (link.md).
    if (descriptor) commander.retire();
    endPending(commander, settled, events);
    // The controller weighs every burst, a scripted one too: its window stays the call's.
    const RungCode wish = controller_ && burst ? controller_->burst(*burst) : kNoRung;
    if (settled) {
        ++settled_bursts_;
        if (next_scripted_ < scripted_.size() &&
            scripted_[next_scripted_].settled_burst == settled_bursts_) {
            const ScriptedWish scripted = scripted_[next_scripted_++];
            const bool free = commander.ackRung() == kNoRung;
            commander.want(scripted.rung);
            const bool taken = free && commander.ackRung() == scripted.rung;
            events.push_back({scripted.settled_burst, scripted.rung,
                              taken ? ScriptedOutcome::Taken : ScriptedOutcome::Ignored});
            if (taken) pending_ = scripted;
            return events;  // the scripted wish replaces the controller's
        }
    }
    commander.want(wish);
    return events;
}

}  // namespace ultra::engine
