#include "audio/playout.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

namespace ultra::audio {

Playout::Playout(const KeyingTiming& timing, std::size_t queued)
    : timing_(timing), pending_(queued), reports_(queued) {}

bool Playout::submit(KeyDown&& key_down) {
    assert(key_down.lead_in < key_down.audio.size());
    assert(key_down.latest_start >= key_down.not_before);
    return pending_.tryPush(std::move(key_down));
}

bool Playout::takeReport(KeyDownReport& report) {
    return reports_.tryPop(report);
}

bool Playout::busy() const {
    // The queue first: a key-down the callback popped is already active.
    if (pending_.size() > 0) return true;
    return active_.load(std::memory_order_acquire);
}

bool Playout::readyToKey(SampleTime period_start) const {
    return !busy() && period_start > released_at_.load(std::memory_order_acquire);
}

bool Playout::heldLowAt(SampleTime period_start) const {
    return period_start <= released_at_.load(std::memory_order_acquire);
}

bool Playout::deaf(SampleTime t) const {
    return std::any_of(deaf_.begin(), deaf_.end(),
                       [t](const DeafSpan& span) { return t >= span.from && t < span.until; });
}

void Playout::goDeaf(SampleTime from) {
    DeafSpan& last = deaf_[deaf_last_];
    // A key-down before the receiver recovered from the last one: still the same deafness.
    if (last.until > last.from && from <= last.until) {
        last.until = kOpen;
        return;
    }
    deaf_last_ = (deaf_last_ + 1) % kDeafSpans;
    deaf_[deaf_last_] = DeafSpan{from, kOpen};
}

void Playout::startNext(SampleTime now, SampleTime end) {
    if (!active_.load(std::memory_order_relaxed) && !reporting_) {
        active_.store(true, std::memory_order_release);  // before the pop: see busy()
        if (pending_.tryPop(current_)) {
            keyed_ = false;
            played_ = 0;
            report_ = KeyDownReport{};  // the last one's went out: none of its fields carry over
        } else {
            active_.store(false, std::memory_order_release);
        }
    }
    // After a release PTT stays down for at least the period that starts at it: every reported
    // release is a falling edge the radio sees.
    if (!active_.load(std::memory_order_relaxed) || keyed_ ||
        now <= released_at_.load(std::memory_order_relaxed))
        return;
    // Card position of the first frame sample if nothing else held it back.
    const auto lead_in = static_cast<SampleTime>(current_.lead_in);
    const SampleTime wanted = current_.not_before - timing_.output_latency - lead_in;
    // The audio may follow the key by `lead`: under PTT, the command and the relay must reach the
    // radio first (both start at a period's start; the audio is late by the card's output
    // latency already). The radio keys in the last period that still lets the frames start on
    // time, or at once when none does.
    const SampleTime lead =
        ptt() ? std::max<SampleTime>(
                    0, timing_.command_latency + timing_.tx_delay - timing_.output_latency)
              : 0;
    if (end + lead <= wanted) return;
    audio_start_ = std::max(wanted, now + lead);
    if (audio_start_ + lead_in + timing_.output_latency > current_.latest_start) {
        expire();
        return;
    }
    goDeaf(ptt() ? now + timing_.command_latency : audio_start_ + timing_.output_latency);
    keyed_ = true;
}

void Playout::playInto(SampleTime now, std::span<float> played) {
    const auto lead_in = static_cast<SampleTime>(current_.lead_in);
    for (std::size_t i = 0; i < played.size() && played_ < current_.audio.size(); ++i) {
        const SampleTime t = now + static_cast<SampleTime>(i);
        if (t < audio_start_) continue;
        played[i] = current_.audio[played_++];
        if (played_ == current_.audio.size()) {
            report_.frame_start = audio_start_ + lead_in + timing_.output_latency;
            report_.frame_end = t + 1 + timing_.output_latency;
            // The radio must stay keyed until the tail has passed its input: the audio gets
            // there output_latency late, and the release command takes command_latency.
            ptt_until_ =
                t + 1 + timing_.output_latency + timing_.ptt_tail - timing_.command_latency;
        }
    }
}

void Playout::finish(SampleTime released) {
    report_.released = released;
    last_released_.store(released, std::memory_order_release);
    report_.hears_again = released + timing_.rx_recovery;
    report_.spent = std::move(current_.audio);
    deaf_[deaf_last_].until = report_.hears_again;
    keyed_ = false;
    reporting_ = true;
    active_.store(false, std::memory_order_release);  // after released_at_: see readyToKey()
}

// The current key-down cannot start in time: it goes back unkeyed, the line, the deaf spans and
// the release untouched.
void Playout::expire() {
    report_.expired = true;
    report_.spent = std::move(current_.audio);
    reporting_ = true;
    active_.store(false, std::memory_order_release);
}

SampleTime deafAfterBound(const KeyingTiming& timing, SampleTime period) {
    if (timing.method == KeyingMethod::Vox) return timing.vox_hang + timing.rx_recovery;
    // PTT falls at the first period end at or after both the frame's last period and the tail's
    // end less the command latency; the radio releases command_latency later.
    const SampleTime wait =
        std::max(timing.ptt_tail, timing.command_latency - timing.output_latency);
    return std::max<SampleTime>(wait, 0) + period - 1 + timing.rx_recovery;
}

bool Playout::period(SampleTime now, std::span<float> played) {
    const bool up = line(now, played);
    line_up_.store(up, std::memory_order_release);
    return up;
}

bool Playout::line(SampleTime now, std::span<float> played) {
    std::fill(played.begin(), played.end(), 0.0F);
    if (reporting_ && reports_.tryPush(std::move(report_))) reporting_ = false;
    const auto end = now + static_cast<SampleTime>(played.size());
    startNext(now, end);
    if (!keyed_) return false;
    playInto(now, played);
    if (played_ < current_.audio.size()) return ptt();
    if (!ptt()) {
        finish(report_.frame_end + timing_.vox_hang);
        return false;
    }
    // PTT falls at the first period start at or after the tail's end; the radio follows when
    // the command reaches it.
    if (end >= ptt_until_) {
        released_at_.store(end, std::memory_order_release);
        finish(end + timing_.command_latency);
    }
    return true;
}

}  // namespace ultra::audio
