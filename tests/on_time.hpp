#pragma once

// Bounds on the wall clock, judged only where the clock can be: on a computer that wakes a sleeping
// thread late, every wait inside a library is longer too, and a bound tells nothing of our code. A
// virtual machine may turn a sleep of 10 ms into 90.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include "check.hpp"

namespace ultra::test {

// Measures how late this computer wakes a thread, all through a test, and judges at its end what
// the test expected of the clock.
class OnTime {
   public:
    using Ms = std::chrono::duration<double, std::milli>;
    static constexpr std::chrono::milliseconds kSleep{10};
    // Timers may be 5 ms late here by the system's own choice, 21 on Windows. A command waits eight
    // times at most, which at this much is 0.2 s of its second.
    static constexpr Ms kLate{25};

    OnTime() : sleeper_([this] { sleep(); }) {}
    ~OnTime() {
        over_ = true;
        sleeper_.join();
        if (latest_ > kLate) {
            std::printf("  times not judged: a sleep of 10 ms ended up to %.0f ms late\n",
                        latest_.count());
            return;
        }
        for (const Missed& one : missed_)
            fail(one.file, one.line, one.what);
    }
    OnTime(const OnTime&) = delete;
    OnTime& operator=(const OnTime&) = delete;

    void expect(bool held, const char* file, int line, const std::string& what) {
        if (!held) missed_.push_back({file, line, what});
    }

   private:
    struct Missed {
        const char* file;
        int line;
        std::string what;
    };
    void sleep() {
        while (!over_) {
            const auto from = std::chrono::steady_clock::now();
            std::this_thread::sleep_for(kSleep);
            latest_ = std::max(latest_, Ms(std::chrono::steady_clock::now() - from - kSleep));
        }
    }
    std::vector<Missed> missed_;
    Ms latest_{0};  // the thread's until it is joined
    std::atomic<bool> over_{false};
    std::thread sleeper_;
};

}  // namespace ultra::test

// Like CHECK, of what holds on a computer that keeps time.
#define CHECK_ON_TIME(on_time, ...) \
    (on_time).expect(static_cast<bool>(__VA_ARGS__), __FILE__, __LINE__, #__VA_ARGS__)
