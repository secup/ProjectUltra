#pragma once

// A radio opened as a frontend would, for the tests that play the station, the operator and the
// far end.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "audio/ptt.hpp"
#include "audio/ptt_line.hpp"
#include "base/sample_time.hpp"
#include "rig/radio.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

using Clock = std::chrono::steady_clock;

template <typename Holds>
bool until(const Holds& holds) {
    const auto end = Clock::now() + std::chrono::seconds(20);
    while (!holds()) {
        if (Clock::now() > end) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

template <typename Work>
double msOf(const Work& work) {
    const auto start = Clock::now();
    work();
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// What a frontend would open, and the station's leave to use it.
struct Opened {
    explicit Opened(const RadioConfig& config, RadioUse at_first = RadioUse::Free)
        : use(at_first),
          opened(Radio::open(
                     config, [this] { return use.load(); }, nullptr, error)
                     .value_or(OpenedRadio{})) {}
    Radio& radio() const { return *opened.radio; }
    audio::PttSwitch& keying() const { return *opened.keying; }
    explicit operator bool() const { return opened.radio != nullptr; }
    std::atomic<RadioUse> use;
    std::string error;
    OpenedRadio opened;  // empty when it could not be
};

// The radio's line as an app runs it, its station's PTT and card played by the test.
struct Line {
    explicit Line(std::unique_ptr<audio::PttSwitch> radio)
        : line(std::move(radio),
               {.edges = [this] { return edges.load(); }, .periods = [this] { return ++periods; }},
               {.longest = samplesFromMs(60'000), .stall = samplesFromMs(60'000)}) {}
    std::atomic<std::uint64_t> edges{0};
    std::atomic<std::uint64_t> periods{0};
    audio::PttLine line;
};

inline RadioConfig rigctldAt(std::uint16_t port, RadioKeying keying = RadioKeying::Cat) {
    return {.model = kRigctld, .tcp_port = port, .keying = keying};
}

// The line's thread between commands, until nothing the operator asked is left.
inline void finishWish(const Opened& net) {
    while (net.radio().state().busy)
        net.keying().rest();
}

}  // namespace ultra::rig
