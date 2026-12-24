#include "app/callers.hpp"

#include <algorithm>
#include <cmath>

#include "app/contact_log.hpp"

namespace ultra::app {

std::string Callers::take(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    if (event.kind == Kind::Connected) {
        std::erase_if(waiting_, [&event](const Caller& caller) {
            return wire::hashCallsign(caller.callsign) == event.peer;
        });
        return {};
    }
    if (!event.incoming) return {};
    const std::string name = callsignText(event.incoming->caller);
    const Caller* const known = find(name);
    if (event.kind == Kind::IncomingGone) {
        if (known == nullptr || known->seq != event.seq) return {};
        const bool accepted = known->accepted;
        forget(name);
        return name +
               (accepted ? " stopped calling before it could be answered" : " stopped calling");
    }
    if (event.kind != Kind::IncomingCall) return {};
    Caller caller{.callsign = event.incoming->caller,
                  .name = name,
                  .seq = event.seq,
                  .band = event.incoming->band,
                  .next_call_at = event.incoming->next_call_at};
    if (std::isfinite(event.incoming->channel_snr_db))
        caller.snr_db = event.incoming->channel_snr_db;
    if (known == nullptr) {
        waiting_.push_back(caller);
        return name + " is calling";
    }
    // Accepted by its seq: a call begun anew is another one.
    caller.accepted = known->accepted && known->seq == event.seq;
    *std::ranges::find(waiting_, name, &Caller::name) = caller;
    return {};
}

void Callers::look(SampleTime now) {
    for (Caller& caller : waiting_)
        caller.seconds_left =
            std::max(0.0, std::floor(secondsFromSamples(caller.next_call_at - now)));
}

const Caller* Callers::find(const std::string& name) const {
    const auto found = std::ranges::find(waiting_, name, &Caller::name);
    return found == waiting_.end() ? nullptr : &*found;
}

void Callers::accept(const std::string& name) {
    for (Caller& caller : waiting_)
        caller.accepted = caller.accepted || caller.name == name;
}

void Callers::forget(const std::string& name) {
    std::erase_if(waiting_, [&name](const Caller& caller) { return caller.name == name; });
}

void Callers::hungUp() {
    std::erase_if(waiting_, [](const Caller& caller) { return caller.accepted; });
}

}  // namespace ultra::app
