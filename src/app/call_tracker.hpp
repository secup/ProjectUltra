#pragma once

// What the engine's events say of the operator's calls: who is on the line, how it is heard, and
// what became of each message and file (docs/design/app.md, The tracker). It decides nothing.

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "app/contact_log.hpp"
#include "base/rung.hpp"
#include "engine/station_core.hpp"
#include "session/call_types.hpp"
#include "wire/station.hpp"

namespace ultra::app {

enum class CallPhase : std::uint8_t { Idle, Calling, Connected };

struct CallStatus {
    CallPhase phase = CallPhase::Idle;
    std::string peer;  // the call's other station; empty when the engine gave no name for it
    // The last decoded frame's: its channel SNR (dB in 3 kHz) and how far up it was heard, that
    // since the last dial (tuning.hpp says what it means to the operator).
    std::optional<double> snr_db;
    std::optional<double> cfo_hz;
    std::optional<RungCode> rung;  // the call's data rung, once an event gives it
    bool duty_exceeded = false;    // past the rig's rating, if the operator set one
};

class CallTracker {
   public:
    explicit CallTracker(ContactLog& log) : log_(log) {}

    // The operator dialled `to`, its call to carry the log's entries `batch`, in order. The engine
    // may hold the call back until the air is free: it is Calling from here.
    void dialled(const wire::Callsign& to, std::vector<std::uint64_t> batch);
    // The operator hung up: a dial the engine has not begun is over; it reports any other itself.
    void hungUp();
    void take(const engine::StationEvent& event);
    void received(engine::ReceivedItem item);
    void notice(const std::string& text) { notices_.push_back(text); }
    // The station is no more: a call still up is over.
    void stationGone();

    // Whether the call under way carries queued entry `id`, or may yet.
    bool carries(std::uint64_t id) const;
    const CallStatus& status() const { return status_; }
    // What happened, in plain words, oldest first.
    const std::vector<std::string>& notices() const { return notices_; }

   private:
    struct Dial {
        wire::StationHash to;
        std::vector<std::uint64_t> batch;
        std::size_t delivered = 0;  // the batch's first entries, received whole
        bool begun = false;         // the engine keyed its first request
        // The engine's sender took the batch: from here it is sent once, or lost.
        bool taken = false;
    };

    std::string nameOf(wire::StationHash station) const;
    void observe(const engine::StationEvent& event);
    void connected(const engine::StationEvent& event);
    void batchTaken();
    void itemSent();
    void transferFailed(const engine::StationEvent& event);
    void batchLost(const std::string& why);
    void callOver(const std::string& why);
    void heard(const engine::StationEvent& event);
    void controlSent(session::ControlJob job);

    ContactLog& log_;
    CallStatus status_;
    std::vector<std::string> notices_;
    std::optional<Dial> dial_;  // the operator's last, until its call is over
    bool answering_ = false;    // this station answered a caller since it last called
    std::map<std::uint32_t, std::string> names_;  // every station dialled, by its hash
};

}  // namespace ultra::app
