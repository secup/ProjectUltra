#pragma once

// A rigctld on this computer that behaves as a test asks: it answers, is slow, is silent, or dies
// at a command. It speaks what Hamlib's network model asks of one.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ultra::rig {

class FakeRigctld {
   public:
    // Listening on this computer alone, on `port` or a free one.
    explicit FakeRigctld(std::uint16_t port = 0);
    ~FakeRigctld();
    FakeRigctld(const FakeRigctld&) = delete;
    FakeRigctld& operator=(const FakeRigctld&) = delete;

    std::uint16_t port() const { return port_; }

    // What it was asked since the last call, in order, and whether it answers.
    struct Asked {
        std::string line;
        bool answered;
    };
    std::vector<Asked> takeAsked();

    std::atomic<bool> silent{false};         // takes connections and commands, answers nothing
    std::atomic<bool> dies_at_key{false};    // closes the connection when it is told to key
    std::atomic<bool> refuses_key{false};    // answers the key-up with an error
    std::atomic<bool> mode_locked{false};    // says so, as rigctld does
    std::atomic<bool> knows_lock{true};      // or has no such command
    std::atomic<bool> knows_inputs{true};    // or only the plain PTT
    std::atomic<int> ptt{0};                 // the last PTT taken, by rigctld's number
    std::atomic<bool> tells_mode{true};      // or cannot read it
    std::atomic<int> delay_ms{0};            // before every answer
    std::atomic<bool> stuck{false};          // it transmits, whatever it is told
    std::atomic<int> lingers_ms{0};          // it transmits so long after its release
    std::atomic<bool> sticks_at_key{false};  // so from its next key-up on
    std::atomic<bool> keyed{false};          // the radio, as last told
    std::atomic<bool> muted{false};          // it takes the key command, and transmits nothing
    std::atomic<int> follows_late{0};        // so for that many askings, and transmits then
    std::atomic<bool> hangs_keyed{false};    // asked while keyed whether it transmits, no answer
    std::atomic<int> openings{0};  // by Hamlib, which asks for the radio's state once in each
    std::atomic<int> key_commands{0};
    std::atomic<int> reads{0};      // of PTT, frequency and mode
    std::atomic<int> ptt_reads{0};  // of PTT alone
    std::atomic<std::int64_t> hz{7'074'000};
    std::atomic<bool> lsb{false};

   private:
    struct Net;
    void run();
    void serve(std::intptr_t client);
    // The answer to `line`; empty: hang up on it.
    std::string answerTo(const std::string& line);
    std::unique_ptr<Net> net_;
    std::mutex asked_mutex_;
    std::vector<Asked> asked_;
    std::uint16_t port_ = 0;
    std::chrono::steady_clock::time_point released_{};  // the last time; the thread's own
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

}  // namespace ultra::rig
