#pragma once

// The sends a frame takes when its failed copies are joined (docs/design/rate.md, Sends a frame
// takes): a frame lost once is not lost, since the next copy adds to the one held.

#include <algorithm>
#include <limits>

namespace ultra::rate {

struct FrameSends {
    double mean;               // expected sends until it decodes; +inf where joining brings nothing
    double saved_by_copy;      // of them, how many one failed copy held at the receiver saves
    double first_fails = 0.0;  // the chance its first copy fails
    double another_fails = 0.0;  // and each later one, joined with those before it
};

// From the chance one copy fails and the chance two joined still fail: 1 + F1 + F2 + F3 + ... with
// the later terms taken to go on falling by F2 / F1: an estimate (rate.md, Sends a frame takes).
inline FrameSends frameSends(double one_fails, double two_fail) {
    if (one_fails <= 0.0) return {.mean = 1.0, .saved_by_copy = 0.0};
    if (two_fail >= one_fails)
        return {.mean = std::numeric_limits<double>::infinity(),
                .saved_by_copy = 0.0,
                .first_fails = one_fails,
                .another_fails = 1.0};
    const double after_failure = 1.0 / (1.0 - two_fail / one_fails);
    const double mean = 1.0 + one_fails * after_failure;
    return {.mean = mean,
            .saved_by_copy = std::max(0.0, mean - after_failure),
            .first_fails = one_fails,
            .another_fails = two_fail / one_fails};
}

}  // namespace ultra::rate
