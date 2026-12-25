// Listening before transmitting (docs/design/engine.md, Listening first): the receiving side feeds
// the sensor; control asks before it takes a job no other station waits for.

#include <cstddef>
#include <span>

#include "engine/station_impl.hpp"

namespace ultra::engine {

// The stream's next samples, parted where the radio stops hearing or hears again.
void StationCore::Impl::senseChannel(std::span<const float> samples) {
    if (!sense) return;
    std::size_t from = 0;
    while (from < samples.size()) {
        const bool heard = hears(rx_consumed + static_cast<SampleTime>(from));
        std::size_t to = from + 1;
        while (to < samples.size() && hears(rx_consumed + static_cast<SampleTime>(to)) == heard)
            ++to;
        sense->push(samples.subspan(from, to - from), heard);
        from = to;
    }
}

// Whether session's next job may key now. One that may not stays session's, except: a call that
// waited its longest, or that receives nothing, fails, and a lone Ident goes back to being owed, so
// that a call to this station finds nothing in its answer's way; it is asked for like the
// operator's.
bool StationCore::Impl::mayUseAir(const session::ControlJobInfo& job) {
    if (!sense || job.use == session::AirUse::Expected) return true;
    const bool ident = job.kind == session::ControlJob::Ident;
    if (!ident && call_anyway) return true;
    if (watch.free(job.use, step_from)) return true;
    if (ident) {
        calls->putIdentBack();
        ident_wished_until = step_from + kIdentWish;
    } else if (const auto why = watch.hopeless(settings.longest_wait);
               why != session::CallFailure::None) {
        calls->giveUp(why);
    }
    return false;
}

bool StationCore::callAnyway() {
    return impl_->command({.kind = Command::Kind::CallAnyway});
}

}  // namespace ultra::engine
