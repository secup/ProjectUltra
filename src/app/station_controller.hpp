#pragma once

// One operator's station: its settings, its sound card and its StationCore, run from one frontend
// thread (docs/design/app.md). A window, a host's TCP commands and a command line all drive this.

#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

#include "app/call_tracker.hpp"
#include "app/card.hpp"
#include "app/contact_log.hpp"
#include "app/heard_audio.hpp"
#include "app/operator_settings.hpp"
#include "app/received_constellation.hpp"
#include "engine/station_core.hpp"

namespace ultra::app {

enum class Power : std::uint8_t {
    Off,
    On,
    Stopping,  // hanging up: Off once its last frame has left the card
};

// The station as of the last update or command.
struct StationSnapshot {
    Power power = Power::Off;
    CallStatus call;
    bool transmitting = false;
    double duty = 0.0;            // keyed, over the operator's duty window
    std::uint64_t underruns = 0;  // transmissions cut short or late: any is this machine's fault
    std::string fault;            // why the station stopped, unasked; empty: it did not
    std::string capture;          // the devices opened, by name
    std::string playback;
};

class StationController {
   public:
    StationController(OperatorSettings settings, Machine machine);
    ~StationController();  // stops at once
    StationController(const StationController&) = delete;
    StationController& operator=(const StationController&) = delete;

    // Every command below: false, and `error` in plain words, when it is refused.

    // New settings, while the station is off.
    bool configure(const OperatorSettings& settings, std::string& error);
    const OperatorSettings& settings() const { return settings_; }

    bool start(std::string& error);
    // Answers no more, hangs up and lets the last frame out; update() turns it off. Behind a call
    // that must still close that can take minutes: stopAtOnce cuts it.
    void stop();
    void stopAtOnce();

    // Queues a message or a file for `to`: its next call takes it. The station may be off.
    bool sendText(const std::string& to, const std::string& text, std::string& error);
    bool sendFile(const std::string& to, const std::string& name, std::vector<std::uint8_t> bytes,
                  std::string& error);
    // Whether a call under way has `entry` still to deliver, or is about to take it.
    bool underWay(const LogEntry& entry) const;
    // Takes entries off the log. One still queued is never sent; one a call under way carries is
    // refused, and all of `ids` with it.
    bool remove(std::span<const std::uint64_t> ids, std::string& error);
    // Every queued entry, or `to`'s alone, but for those a call under way carries: a notice says
    // how many went and how many stayed. Refused when none can go.
    bool removeQueued(const std::string& to, std::string& error);
    // Queues what was sent, delivered or not, once more, as a new entry.
    bool sendAgain(std::uint64_t id, std::string& error);
    // The queued entries `to`'s next call takes, in order: as many as one call's stream holds.
    std::vector<std::uint64_t> nextBatch(const wire::Callsign& to) const;
    // Calls `to`, with that batch.
    bool call(const std::string& to, std::string& error);
    bool hangUp(std::string& error);
    bool takeCalls(bool on, std::string& error);

    // Takes what the station did since the last look. Often, and at least twenty times a second to
    // see a lost card soon; the station itself never waits for it.
    void update();
    // The oldest audio the station heard and nobody took: false when there is none. What a frontend
    // leaves for two seconds is lost to it.
    bool takeHeard(HeardBlock& block) { return heard_.tryPop(block); }
    const StationSnapshot& snapshot() const { return snapshot_; }
    const ContactLog& log() const { return log_; }
    // What happened since the controller was made, in plain words, oldest first.
    const std::vector<std::string>& notices() const { return tracker_.notices(); }
    // The OFDM constellation being received, to draw.
    const ReceivedConstellation& constellation() const { return constellation_; }

   private:
    class Station;

    bool queue(const std::string& to, LogEntry entry, std::string& error);
    // The core forgets what it holds queued for these entries' stations, so that none of them is
    // sent. False when it cannot be told now.
    bool takeBack(std::span<const std::uint64_t> ids);
    std::vector<std::uint64_t> handBatch(const wire::Callsign& to);
    void collect();
    void turnOff();
    void refresh();

    OperatorSettings settings_;
    Machine machine_;
    ContactLog log_;
    CallTracker tracker_{log_};
    StationSnapshot snapshot_;
    ReceivedConstellation constellation_;
    std::set<std::uint64_t> handed_;  // the log's queued entries this station's core holds
    bool hung_up_ = false;            // Stopping: the core has the commands to end
    HeardQueue heard_;                // the station's card fills it
    std::unique_ptr<Station> station_;
    std::unique_ptr<Card> card_;  // after the station it calls: destroyed first
};

}  // namespace ultra::app
