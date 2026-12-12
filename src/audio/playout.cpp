#include "audio/playout.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

namespace ultra::audio {

Playout::Playout(const KeyingTiming& timing, std::size_t queued)
    : timing_(timing), pending_(queued), reports_(queued) {}

bool Playout::submit(KeyDown&& key_down) {
    assert(!key_down.audio.empty());
    return pending_.tryPush(std::move(key_down));
}

bool Playout::takeReport(KeyDownReport& report) {
    return reports_.tryPop(report);
}

bool Playout::busy() const {
    return active_ || pending_.size() > 0;
}

void Playout::startNext(SampleTime now) {
    if (!active_ && !reporting_ && pending_.tryPop(current_)) {
        active_ = true;
        keyed_ = false;
        played_ = 0;
    }
    if (!active_ || keyed_) return;
    const bool ptt = timing_.method == KeyingMethod::Ptt;
    // PTT rises only at a period's start, and the audio follows it by the lead.
    if (ptt && now < current_.not_before - timing_.ptt_lead) return;
    keyed_ = true;
    audio_start_ = std::max(current_.not_before, ptt ? now + timing_.ptt_lead : now);
}

void Playout::playInto(SampleTime now, std::span<float> played) {
    for (std::size_t i = 0; i < played.size() && played_ < current_.audio.size(); ++i) {
        const SampleTime t = now + static_cast<SampleTime>(i);
        if (t < audio_start_) continue;
        if (played_ == 0) report_.first_audio = t;
        played[i] = current_.audio[played_++];
        if (played_ == current_.audio.size()) {
            report_.last_audio = t;
            ptt_until_ = t + 1 + timing_.ptt_tail;
        }
    }
}

void Playout::finish(SampleTime released) {
    report_.released = released;
    report_.spent = std::move(current_.audio);
    active_ = false;
    keyed_ = false;
    reporting_ = true;
}

bool Playout::period(SampleTime now, std::span<float> played) {
    std::fill(played.begin(), played.end(), 0.0F);
    if (reporting_ && reports_.tryPush(std::move(report_))) reporting_ = false;
    startNext(now);
    if (!keyed_) return false;
    playInto(now, played);
    const auto end = now + static_cast<SampleTime>(played.size());
    const bool ptt = timing_.method == KeyingMethod::Ptt;
    if (played_ < current_.audio.size()) return ptt;
    if (!ptt) {
        finish(report_.last_audio + 1);
        return false;
    }
    // PTT falls at the first period start at or after the tail's end.
    if (end >= ptt_until_) finish(end);
    return true;
}

}  // namespace ultra::audio
