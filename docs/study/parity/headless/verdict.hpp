#pragma once

#include <algorithm>
#include <cstdint>
#include <stdexcept>

#include "base/sample_time.hpp"

namespace ultra::parity {

// Both front ends use these stamps on the same 48 kHz card clock (zero ppm).
// Negative means absent. A resampling card can look ahead past the last air
// sample, so time eligibility must be decided from the event stamps.
struct End {
    SampleTime connected = -1;
    SampleTime disconnected = -1;
    SampleTime success = -1;
    SampleTime failed = -1;
    std::uint32_t successes = 0;
};

struct Verdict {
    SampleTime elapsed;
    bool timeout;
    bool delivered;
};

inline bool by(SampleTime event, SampleTime limit) {
    return event >= 0 && event <= limit;
}

inline SampleTime done(const End& end, SampleTime limit) {
    const bool success = by(end.success, limit);
    if (end.successes > 1 || (end.successes == 1) != (end.success >= 0))
        throw std::runtime_error("missing or duplicate application event");
    const bool left_before_success =
        end.disconnected >= end.connected && end.disconnected < end.success;
    if (success &&
        (!by(end.connected, end.success) || by(end.failed, limit) || left_before_success))
        throw std::runtime_error("inconsistent station verdict");
    if (success) return end.success;
    return by(end.failed, limit) ? end.failed : -1;
}

// As in transfer_sweep, a failed dial needs no answerer verdict. A peer
// that never accepted DATA can disconnect without a transfer failure.
// Content integrity is checked independently whenever the peer has a copy.
inline Verdict decide(const End& caller, const End& peer, SampleTime limit, bool identical,
                      bool at_limit = true) {
    if (limit <= 0) throw std::invalid_argument("bad call limit");
    const SampleTime a = done(caller, limit);
    SampleTime b = done(peer, limit);
    if (by(peer.success, limit) && !identical)
        throw std::runtime_error("application bytes or item identity disagree");
    if (by(caller.failed, limit) && !by(caller.connected, caller.failed))
        return {caller.failed, false, false};
    if (b < 0 && by(peer.disconnected, limit)) b = peer.disconnected;
    // A poll can see the caller first. At the cutoff or a terminal peer event,
    // an unbacked confirmation is an integrity fault, even on a silent peer.
    if (by(caller.success, limit) && !by(peer.success, limit) && (at_limit || b >= 0))
        throw std::runtime_error("unbacked sender confirmation");
    if (a < 0 || b < 0) return {limit, true, false};
    return {std::max(a, b), false,
            by(caller.success, limit) && by(peer.success, limit) && identical};
}

}  // namespace ultra::parity
