#pragma once

#include "check.hpp"

namespace ultra::sweep {

// Keep the isolated names registered even when the stations are too slow for this job.
// Sanitizers exercise the calls even when the build keeps assertions enabled.
inline bool skipLiveCall() {
    constexpr bool kSkip = !test::kMeasuringBuild && !test::kSanitizerSized;
    if constexpr (kSkip) test::skip("whole station calls run in Release and sanitizer builds");
    return kSkip;
}

}  // namespace ultra::sweep
