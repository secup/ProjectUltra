#pragma once

// One radio through Hamlib: its connection and the commands on it, each bounded in time
// (docs/design/rig.md, How long a command takes). Used by one thread at a time.

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "audio/tcp_client.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"

namespace ultra::rig {

// The longest Hamlib waits for one answer, its own repeats switched off.
inline constexpr std::chrono::milliseconds kAnswer{400};
// The same while connecting: Hamlib asks a network radio three things before it gives a silent one
// up. The first connection, made before the radio is used, is given longer.
inline constexpr std::chrono::milliseconds kAnswerConnecting{200};
inline constexpr std::chrono::milliseconds kAnswerAtFirst{1000};
// What Hamlib sleeps as it closes a connection, and some more.
inline constexpr std::chrono::milliseconds kClosing{220};
// The longest a network radio's host may take to accept a connection.
inline constexpr std::chrono::milliseconds kReach{300};
// What a new connection and the command after it take with a far end that answers at once: 170 ms,
// and some more.
inline constexpr std::chrono::milliseconds kReopening{250};

// Whether a command that ended with Hamlib's `code` leaves the connection of no more use.
bool losesConnection(RadioPort port, int code);

class HamlibLink {
   public:
    // Checks `config` and looks its host up, once: a later connection waits for no look-up. None,
    // and `error`, when it cannot work.
    static std::unique_ptr<HamlibLink> make(const RadioConfig& config, std::string& error);
    ~HamlibLink();
    HamlibLink(const HamlibLink&) = delete;
    HamlibLink& operator=(const HamlibLink&) = delete;

    // Connects, waiting `answer` for each of the radio's answers. A connection still open stays.
    bool open(std::chrono::milliseconds answer);
    void close();
    bool isOpen() const { return rig_ != nullptr; }

    // Each false or none when the command failed: error() says why. A failure that leaves the
    // connection of no more use closes it.
    bool key(bool keyed);
    // Whether the radio says it transmits, or the line that keys it is up; none where the driver
    // cannot ask. It waits `answer` for the radio's.
    std::optional<bool> transmitting(std::chrono::milliseconds answer = kAnswer);
    std::optional<std::int64_t> frequencyHz();
    std::optional<std::string> mode();
    bool setFrequency(std::int64_t hz);
    // True once the radio reads back in that mode.
    bool setMode(const std::string& name);

    // How long after an answer that did not come the next command can have been carried out.
    std::chrono::milliseconds recovery() const;

    // The last command's failure in plain words, and whether the radio did answer it: a command
    // refused, not lost.
    const std::string& error() const { return error_; }
    bool answered() const { return answered_; }

   private:
    struct Handle;
    HamlibLink(RadioConfig config, const RadioModel& model);
    bool configure(std::chrono::milliseconds answer);
    bool reach();
    bool sendPtt(int ptt);
    bool settle(int code);
    std::string saidOf(int code) const;

    RadioConfig config_;
    const RadioModel& model_;
    std::string path_;  // what Hamlib opens
    std::shared_ptr<const audio::TcpClient::Addresses> at_;
    std::unique_ptr<Handle> rig_;
    std::string error_;
    bool answered_ = false;
    bool plain_ptt_ =
        false;  // a rigctld refused the PTT that names an input, and took the plain one
};

}  // namespace ultra::rig
