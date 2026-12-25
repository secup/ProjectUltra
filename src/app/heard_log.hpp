#pragma once

// All that the monitor heard as one text, for the operator to keep.

#include <string>

#include "app/heard_list.hpp"

namespace ultra::app {

// A line for each transmission, then the calls and the stations, times in UTC. Received text stays
// on its line and is cut there, as in the list.
std::string heardLog(const HeardList& heard);

}  // namespace ultra::app
