#include "engine/frequency_watch.hpp"

#include "base/splitmix64.hpp"

namespace ultra::engine {

void FrequencyWatch::callBegins() {
    since_.reset();
    waited_ = 0;
    no_verdict_since_.reset();
}

bool FrequencyWatch::free(session::AirUse use, SampleTime now) {
    const bool opens = use == session::AirUse::Opens;
    if (!since_) since_ = now;
    asked_ = now;
    asked_now_ = true;
    if (reading_.use == rx::ChannelUse::Busy) {
        found_busy_ = true;
        slots_.reset();
    }
    if (reading_.use != rx::ChannelUse::Unknown)
        no_verdict_since_.reset();
    else if (!no_verdict_since_)
        no_verdict_since_ = now;
    if (receiving_ || reading_.use != rx::ChannelUse::Clear) return false;
    if (found_busy_ && !slots_)
        slots_ = static_cast<SampleTime>(splitmix64Next(rng_) % kSlots) * kSlot;
    return reading_.clear_for >= (opens ? first_clear_ : 0) + slots_.value_or(0);
}

session::CallFailure FrequencyWatch::hopeless(std::optional<SampleTime> longest) const {
    if (no_verdict_since_ && asked_ - *no_verdict_since_ >= kNoAudio)
        return session::CallFailure::NoAudio;
    return longest && waited() >= *longest ? session::CallFailure::FrequencyBusy
                                           : session::CallFailure::None;
}

void FrequencyWatch::endStep() {
    if (!asked_now_) {
        waited_ = waited();
        since_.reset();
        found_busy_ = false;
        slots_.reset();
        no_verdict_since_.reset();
    }
    asked_now_ = false;
}

}  // namespace ultra::engine
