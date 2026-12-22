#pragma once

#include <span>
#include <string>

#include "engine/call_trace.hpp"

namespace ultra::sweep {

// One sender's complete trace in recording order. Count reported DATA key-downs in runs
// ("3x2 command 4x1 local 3x1", "4x2 connect 1x3" where a full Connect replaced first bursts),
// empty without DATA. Inconsistent evidence throws runtime_error.
std::string sentPath(std::span<const engine::CallTrace> sender);

}  // namespace ultra::sweep
