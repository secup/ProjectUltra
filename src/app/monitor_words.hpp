#pragma once

// What the monitor hears, in an operator's words: the window and the command line show it alike.

#include <span>
#include <string>

#include "app/heard_list.hpp"
#include "monitor/heard.hpp"
#include "wire/station.hpp"

namespace ultra::app {

// The station's callsign, the first of `names` with its hash; without one the hash, "#B4DC2C".
std::string stationText(wire::StationHash station, std::span<const wire::Callsign> names);
// The same, with a name that is only remembered marked: "W1AW (remembered)".
std::string markedText(const HeardList& heard, wire::StationHash station);

// One event on one line: "VE2ABC to W1AW: frame 3, 314 bytes". Received text stays on that line
// and is cut to what a line holds.
std::string heardText(const monitor::Heard& heard, std::span<const wire::Callsign> names);
// What of it follows the stations: "frame 3, 314 bytes".
std::string whatText(const monitor::Heard& heard);

// What is on the air now: "Receiving", "Unreadable Signal, 8 s", or the sensor's word
// (channelText); empty before there is one.
std::string airText(const monitor::OnAir& air);

// A call by the callsigns its own frames proved, else by `names`, and how it went: "VE2ABC to W1AW:
// Disconnected, 17 frames received, 1 missed".
std::string callText(const monitor::CallRecord& call, std::span<const wire::Callsign> names);
// What of it follows the stations: "Disconnected, 17 frames received, 1 missed".
std::string howText(const monitor::CallRecord& call);
// "Disconnected"; "In progress" while it goes on.
std::string howEnded(const monitor::CallRecord& call);
// What of a stream was heard: "From VE2ABC: 4396 of 6026 bytes received (73 %), 1 gap, 0 items
// complete".
std::string streamText(const monitor::StreamRecord& stream, std::span<const wire::Callsign> names);

}  // namespace ultra::app
