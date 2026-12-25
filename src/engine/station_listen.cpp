// Listening before transmitting (docs/design/engine.md, Listening first): the receiving side feeds
// the sensor; control asks before it takes a job no other station waits for.

#include <cstddef>
#include <span>

#include "engine/station_impl.hpp"

namespace ultra::engine {

// The stream's next samples, parted where the radio stops hearing or hears again. What was on the
// air before a change of frequency counts for nothing.
void StationCore::Impl::senseChannel(std::span<const float> samples) {
    if (!sense) return;
    if (const SampleTime from = frequency_from.load(std::memory_order_acquire);
        from != sensed_from) {
        sense.emplace(settings.band);
        sensed_from = from;
    }
    const auto counts = [this](SampleTime at) { return airOf(at) >= sensed_from && hears(at); };
    std::size_t from = 0;
    while (from < samples.size()) {
        const bool heard = counts(rx_consumed + static_cast<SampleTime>(from));
        std::size_t to = from + 1;
        while (to < samples.size() && counts(rx_consumed + static_cast<SampleTime>(to)) == heard)
            ++to;
        sense->push(samples.subspan(from, to - from), heard);
        from = to;
    }
}

// A reading of the frequency the radio has left is none.
void StationCore::Impl::noteChannel(const RxItem& progress) {
    const bool current = progress.sensed_from == frequency_from.load(std::memory_order_acquire);
    watch.note(current ? progress.channel : rx::ChannelReading{}, progress.receiving);
}

// Whether what no station waits for may key: a station that does not listen first keeps off a frame
// it hears.
bool StationCore::Impl::nobodyHeard() {
    return sense ? watch.free(session::AirUse::Opens, step_from) : !receiving;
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

// The command's place in the queue parts the calls asked for before from those after.
bool StationCore::frequencyChanged() {
    impl_->frequency_from.store(now(), std::memory_order_release);
    return impl_->command({.kind = Command::Kind::FrequencyChanged});
}

bool StationCore::callAnyway() {
    return impl_->command({.kind = Command::Kind::CallAnyway});
}

}  // namespace ultra::engine
