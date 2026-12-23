#pragma once

// A stretch of the receiver's input, in stream samples: `end` is one past its last.

#include "base/sample_time.hpp"

namespace ultra::rx {

struct StreamSpan {
    SampleTime start;
    SampleTime end;
};

}  // namespace ultra::rx
