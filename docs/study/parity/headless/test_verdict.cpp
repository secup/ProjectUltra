#include <cstdio>
#include <stdexcept>

#include "verdict.hpp"

namespace {

using ultra::parity::decide;
using ultra::parity::End;
using ultra::parity::Verdict;

constexpr End kGood{.connected = 20, .success = 80, .successes = 1};

bool rejects(End a, End b, bool matches = true) {
    try {
        (void)decide(a, b, 100, matches);
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

bool run() {
    const End last{.connected = 22, .success = 100, .successes = 1};
    const End ahead{.connected = 22, .success = 101, .successes = 1};
    const End failed{.connected = 22, .failed = 90};
    const End idle{.connected = 22, .disconnected = 95};
    const End duplicate{.connected = 20, .success = 80, .successes = 2};
    const End contradictory{.connected = 20, .success = 80, .failed = 85, .successes = 1};
    const End stale{.connected = 20, .disconnected = 79, .success = 80, .successes = 1};
    const End redialed{.connected = 50, .disconnected = 49, .success = 80, .successes = 1};
    const End lookahead{.connected = 20, .success = 580, .successes = 1};
    const auto is = [](Verdict v, int elapsed, bool timeout, bool success) {
        return v.elapsed == elapsed && v.timeout == timeout && v.delivered == success;
    };
    return is(decide(last, kGood, 100, true), 100, false, true) &&
           is(decide(kGood, last, 100, true), 100, false, true) &&
           is(decide(ahead, kGood, 100, true), 100, true, false) &&
           is(decide(kGood, {}, 100, false, false), 100, true, false) &&
           rejects(kGood, ahead, false) && rejects(kGood, {}, false) &&
           rejects(kGood, lookahead, false) && rejects(kGood, stale) && rejects(stale, kGood) &&
           is(decide(redialed, kGood, 100, true), 80, false, true) &&
           is(decide(lookahead, kGood, 100, true), 100, true, false) &&
           is(decide({}, lookahead, 100, false), 100, true, false) &&
           is(decide({}, kGood, 100, true), 100, true, false) &&
           is(decide(failed, kGood, 100, true), 90, false, false) &&
           is(decide(failed, idle, 100, false), 95, false, false) &&
           is(decide({.failed = 50}, {}, 100, false), 50, false, false) && rejects(kGood, idle) &&
           rejects(kGood, duplicate) && rejects(contradictory, kGood) &&
           rejects(kGood, kGood, false) && rejects({}, kGood, false);
}

}  // namespace

int main() {
    if (run()) return 0;
    std::fputs("comparison verdict check failed\n", stderr);
    return 1;
}
