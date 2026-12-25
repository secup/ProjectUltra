#include "monitor/names.hpp"

#include <algorithm>

namespace ultra::monitor {

void Names::add(const wire::Callsign& callsign) {
    const Name name{.station = wire::hashCallsign(callsign),
                    .key = wire::callsignKey(callsign),
                    .callsign = callsign};
    if (std::erase_if(names_, [&](const Name& n) { return n.callsign == callsign; }) == 0) ++added_;
    if (names_.size() == kMaxNames) names_.erase(names_.begin());
    names_.push_back(name);
}

std::vector<Names::Name> Names::of(wire::StationHash station) const {
    std::vector<Name> found;
    for (const Name& name : names_)
        if (name.station == station) found.push_back(name);
    return found;
}

}  // namespace ultra::monitor
