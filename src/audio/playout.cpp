#include "audio/playout.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <utility>

namespace ultra::audio {

bool KeyDownAudio::append(std::span<const float> samples) {
    const std::size_t from =
        published_.load(std::memory_order_relaxed);    // only this thread moves it
    if (samples.size() > size() - from) return false;  // past the end, or closed
    std::copy(samples.begin(), samples.end(), samples_.begin() + static_cast<std::ptrdiff_t>(from));
    published_.store(from + samples.size(), std::memory_order_release);
    return true;
}

namespace {

// The least a PTT command takes to reach the radio.
SampleTime soonest(const KeyingTiming& timing) {
    return timing.command_latency - timing.command_spread;
}

}  // namespace

// Both start at a period's start; the audio is late by the card's output latency already.
SampleTime keyLead(const KeyingTiming& timing) {
    if (timing.method != KeyingMethod::Ptt) return 0;
    return std::max<SampleTime>(0,
                                timing.command_latency + timing.tx_delay - timing.soonestOutput());
}

SampleTime audioStart(const KeyingTiming& timing, SampleTime not_before, std::size_t lead_in,
                      SampleTime frames_ready, SampleTime now) {
    const auto lead_in_samples = static_cast<SampleTime>(lead_in);
    return std::max({not_before - timing.soonestOutput() - lead_in_samples, now + keyLead(timing),
                     frames_ready - lead_in_samples});
}

std::size_t voxLeadFor(const KeyingTiming& timing, SampleTime not_before, std::size_t lead_in,
                       SampleTime frames_ready, SampleTime now) {
    const SampleTime start = audioStart(timing, not_before, lead_in, 0, now);
    const SampleTime frames = std::max(start + static_cast<SampleTime>(lead_in), frames_ready);
    return static_cast<std::size_t>(frames - start);
}

Playout::Playout(const KeyingTiming& timing, std::size_t queued)
    : timing_(timing), pending_(queued), reports_(queued) {}

bool Playout::submit(KeyDown&& key_down) {
    // Frames after the lead-in, or none: a streamed burst its producer stopped before its first
    // frame closes at its lead-in, a clean end with an empty frame span.
    assert(key_down.audio && (key_down.lead_in < key_down.audio->size() ||
                              (key_down.lead_in == key_down.audio->size() &&
                               key_down.audio->published() == key_down.audio->size())));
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
            audio_ended_ = false;
            report_ = KeyDownReport{};
        } else {
            active_.store(false, std::memory_order_release);
        }
    }
    if (cutting() && active_.load(std::memory_order_relaxed) && !keyed_) {
        skip(now + static_cast<SampleTime>(current_.lead_in) + timing_.output_latency);
        return;
    }
    // After a release PTT stays down for at least the period that starts at it: every reported
    // release is a falling edge the radio sees.
    if (!active_.load(std::memory_order_relaxed) || keyed_ ||
        now <= released_at_.load(std::memory_order_relaxed))
        return;
    // Card position of the audio's first sample if nothing else held it back. The radio keys in
    // the last period that still lets the frames start on time, or at once when none does; the
    // audio then waits for the key lead and for the frames' render (audioStart). Under PTT the
    // line rises at the usual edge whatever the render, and zeros fill the wait.
    const SampleTime wanted =
        current_.not_before - timing_.soonestOutput() - static_cast<SampleTime>(current_.lead_in);
    if (end + keyLead(timing_) <= wanted) return;
    audio_start_ =
        audioStart(timing_, current_.not_before, current_.lead_in, current_.frames_ready, now);
    const SampleTime frames =
        audio_start_ + static_cast<SampleTime>(current_.lead_in) + timing_.output_latency;
    if (frames > current_.start_by) {
        skip(frames);
        return;
    }
    radiated_start_ = radiatedStart(audio_start_ + timing_.output_latency);
    publishOnAir(radiated_start_, kOpen);
    goDeaf(ptt() ? now + soonest(timing_) : audio_start_ + timing_.soonestOutput());
    keyed_ = true;
}

void Playout::playInto(SampleTime now, std::span<float> played) {
    // What the producer had published as the period began: a sample due past it is missing, and
    // the key-down ends there. It never resumes across the gap.
    const std::span<const float> ready = current_.audio->prefix();
    const std::size_t samples = current_.audio->size();
    for (std::size_t i = 0; i < played.size() && !audio_ended_; ++i) {
        const SampleTime t = now + static_cast<SampleTime>(i);
        if (t < audio_start_) continue;
        // A closed key-down's end, even one with nothing published (a stream stopped before its
        // first core), ends it cleanly; only a sample still to come is missing.
        if (played_ == samples) {
            endAudio(t);
            return;
        }
        if (played_ == ready.size()) {
            report_.first_missing = played_;
            endAudio(t);
            return;
        }
        played[i] = ready[played_++];
        if (played_ == samples) endAudio(t + 1);
    }
}

void Playout::endAudio(SampleTime next_card) {
    const SampleTime air_end = next_card + timing_.output_latency;
    const auto lead_in = static_cast<SampleTime>(current_.lead_in);
    report_.frame_start = audio_start_ + lead_in + timing_.output_latency;
    report_.scheduled_start = audioStart(timing_, current_.not_before, current_.lead_in,
                                         current_.frames_ready, current_.decided) +
                              lead_in + timing_.output_latency;
    // A fault inside a VOX lead-in sent no frame sample: the frames' span is empty.
    report_.frame_end = std::max(report_.frame_start, air_end);
    report_.on_air_start = radiated_start_;
    report_.on_air_end = std::max(report_.on_air_start, air_end);
    report_.planned_end = report_.frame_start +
                          static_cast<SampleTime>(current_.audio->capacity() - current_.lead_in);
    publishOnAir(report_.on_air_start, report_.on_air_end);
    audio_end_ = next_card;
    // The radio must stay keyed until the tail has passed its input: the audio gets there
    // output_latency late, and only the least a command takes can be counted on.
    ptt_until_ = next_card + timing_.output_latency + timing_.ptt_tail - soonest(timing_);
    audio_ended_ = true;
}

// What the card still holds plays into a radio that PTT has released, be it the end of a key-down
// already handed over whole; a VOX radio sends it.
void Playout::stopNow(SampleTime now) {
    if (!audio_ended_) endAudio(now);
    if (!ptt()) return;
    // The release may reach the radio at the soonest, so no frame past it counts as sent; the PA
    // may work until the latest.
    report_.frame_end =
        std::max(report_.frame_start, std::min(report_.frame_end, now + soonest(timing_)));
    report_.on_air_end =
        std::max(report_.on_air_start, std::min(report_.on_air_end, now + timing_.command_latency));
    publishOnAir(report_.on_air_start, report_.on_air_end);
    ptt_until_ = now;
}

SampleTime Playout::radiatedStart(SampleTime lead_air) {
    if (ptt()) return lead_air;
    // The radio keys anew only once it has released: audio arriving at the release sample itself
    // holds the key (sim::Keying, keyed while the last audio is no more than the hang ago). A
    // ramp's zero sample can move the radio's own edge by a sample; such ties keep the key, the
    // longer span, as the meter errs toward the PA.
    if (lead_air > last_released_.load(std::memory_order_relaxed)) vox_keyed_at_ = lead_air;
    const SampleTime frames = lead_air + static_cast<SampleTime>(current_.lead_in);
    return std::min(frames, std::max(lead_air, vox_keyed_at_ + timing_.vox_attack));
}

void Playout::publishOnAir(SampleTime start, SampleTime end) {
    const std::uint64_t version = on_air_version_.load(std::memory_order_relaxed);
    on_air_version_.store(version + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    on_air_start_.store(start, std::memory_order_relaxed);
    on_air_end_.store(end, std::memory_order_relaxed);
    on_air_version_.store(version + 2, std::memory_order_release);
}

Playout::OnAir Playout::onAir() const {
    for (;;) {
        const std::uint64_t before = on_air_version_.load(std::memory_order_acquire);
        const SampleTime start = on_air_start_.load(std::memory_order_relaxed);
        const SampleTime end = on_air_end_.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        if ((before & 1U) == 0 && on_air_version_.load(std::memory_order_relaxed) == before)
            return {start, end};
    }
}

// Nothing was keyed: the times are where its frames would have been, for the peer that waits there.
void Playout::skip(SampleTime frames) {
    const std::size_t length = current_.audio->capacity() - current_.lead_in;
    report_.on_air_start = frames;
    report_.on_air_end = frames;
    report_.frame_start = frames;
    report_.scheduled_start = audioStart(timing_, current_.not_before, current_.lead_in,
                                         current_.frames_ready, current_.decided) +
                              static_cast<SampleTime>(current_.lead_in) + timing_.output_latency;
    report_.frame_end = frames;
    report_.planned_end = frames + static_cast<SampleTime>(length);
    report_.released = frames;
    report_.hears_again = frames;
    report_.first_missing = 0;
    report_.skipped = true;
    report_.spent = std::move(current_.audio);
    reporting_ = true;
    active_.store(false, std::memory_order_release);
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

SampleTime deafAfterBound(const KeyingTiming& timing, SampleTime period) {
    // The peer heard the frame end up to the output's spread before this station counts it.
    const SampleTime after = timing.output_spread + timing.rx_recovery;
    if (timing.method == KeyingMethod::Vox) return timing.vox_hang + after;
    // PTT falls at the first period end at or after both the frame's last period and the tail's
    // end less the least a command takes; the radio releases command_latency later at the latest.
    const SampleTime wait = std::max(timing.ptt_tail + timing.command_spread,
                                     timing.command_latency - timing.output_latency);
    return std::max<SampleTime>(wait, 0) + period - 1 + after;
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
    if (cutting())
        stopNow(now);
    else
        playInto(now, played);
    if (!audio_ended_) return ptt();
    if (!ptt()) {
        // The radio hangs from the last sample it was given, lead-in included.
        finish(audio_end_ + timing_.output_latency + timing_.vox_hang);
        return false;
    }
    // PTT falls at the first period start at or after the tail's end, and never in a period that
    // played audio; the radio follows when the command reaches it. A key-down whose audio ended
    // at this period's start (a prefix missing there) falls now, as a whole one ending there
    // would have.
    if (audio_end_ <= now && now >= ptt_until_) {
        released_at_.store(now, std::memory_order_release);
        finish(now + timing_.command_latency);
        return false;
    }
    if (end >= ptt_until_) {
        released_at_.store(end, std::memory_order_release);
        finish(end + timing_.command_latency);
    }
    return true;
}

}  // namespace ultra::audio
