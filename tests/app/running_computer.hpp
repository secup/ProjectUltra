#pragma once

// A computer whose sound card runs by itself, as a program's does, and hears faint noise. Its
// radio's transmit switch is the test's.

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "app/card.hpp"
#include "app/stop_signals.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "rig_switch.hpp"

namespace ultra::app {

// The system's request to end, as it reaches a program.
inline void requestStop() {
#if defined(_WIN32)
    askToStop();  // a console's event would reach the test's runner too
#else
    CHECK(std::raise(SIGTERM) == 0);
#endif
}

class RunningCard final : public Card {
   public:
    explicit RunningCard(audio::CardCallback& station) : station_(station) {}
    ~RunningCard() override { end(); }
    RunningCard(const RunningCard&) = delete;
    RunningCard& operator=(const RunningCard&) = delete;

    bool start(std::string& /*error*/) override {
        runs_ = true;
        thread_ = std::thread([this] { run(); });
        return true;
    }
    void stop() override { end(); }
    std::string fault() override { return {}; }
    std::uint64_t pttEdges() const override { return edges_; }
    std::uint64_t periods() const override { return periods_; }
    SampleTime stallBound() const override { return samplesFromSeconds(10.0); }
    std::string captureName() const override { return "running input"; }
    std::string playbackName() const override { return "running output"; }

   private:
    void run() {
        std::vector<float> heard(480);
        std::vector<float> played(480);
        std::uint64_t state = 1;
        bool keyed = false;
        auto next = std::chrono::steady_clock::now();
        while (runs_) {
            for (float& sample : heard)
                sample = static_cast<float>(splitmix64Next(state) >> 40U) * 1e-10F - 8e-4F;
            const bool ptt = station_.period(heard, played);
            if (ptt != keyed) ++edges_;
            keyed = ptt;
            ++periods_;
            next += std::chrono::milliseconds(10);
            std::this_thread::sleep_until(next);
        }
    }
    void end() {
        runs_ = false;
        if (thread_.joinable()) thread_.join();
    }

    audio::CardCallback& station_;
    std::atomic<bool> runs_{false};
    std::atomic<std::uint64_t> edges_{0};
    std::atomic<std::uint64_t> periods_{0};
    std::thread thread_;
};

inline Machine runningMachine(const std::shared_ptr<Rig>& rig) {
    return {.threading = engine::Threading::Threads,
            .open = [](const audio::SoundCardConfig&, audio::CardCallback& callback,
                       std::string&) { return std::make_unique<RunningCard>(callback); },
            .open_ptt = [rig](const audio::PttConfig&,
                              std::string&) { return std::make_unique<RigSwitch>(rig); },
            .seed = [] { return std::uint64_t{1}; }};
}

}  // namespace ultra::app
