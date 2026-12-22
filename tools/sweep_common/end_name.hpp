#pragma once

#include "engine/station_core.hpp"

namespace ultra::sweep {

// Why a transfer ended, in words; "none" while it has not failed.
const char* endName(engine::TransferEnd end);

}  // namespace ultra::sweep
