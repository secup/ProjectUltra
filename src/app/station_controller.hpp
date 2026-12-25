#pragma once

// One operator's station: its settings, its sound card and its StationCore, run from one frontend
// thread (docs/design/app.md). A window, a host's TCP commands and a command line all drive this.

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "app/call_tracker.hpp"
#include "app/callers.hpp"
#include "app/contact_log.hpp"
#include "app/event_feed.hpp"
#include "app/heard_audio.hpp"
#include "app/operator_settings.hpp"
#include "app/outbox.hpp"
#include "app/radio.hpp"
#include "app/received_constellation.hpp"
#include "app/transfer_speed.hpp"
#include "engine/send_time.hpp"
#include "engine/station_core.hpp"

namespace ultra::app {

enum class Power : std::uint8_t {
    Off,
    On,
    Stopping,  // hanging up: Off once its last frame has left the card
};

// A call's speed, in bits a second of the encoded stream: compressed content and its headers.
struct Speed {
    // What the call's rung (CallStatus::rung) carries with nothing lost, both turnarounds counted
    // (engine::fullRate). The other station is taken to hear again as soon as this one.
    std::optional<double> rung_bps;
    // What was received whole, over the time it took (TransferSpeed); the last transfer's between
    // two.
    std::optional<double> measured_bps;
};

// What the station hears of others on its frequency, and what it holds back for them.
struct Frequency {
    rx::ChannelReading reading;         // Clear: nothing was heard, which some signals are not
    std::optional<double> waiting_s{};  // how long a call, or in none the ID, has waited
};

// The station as of the last update or command.
struct StationSnapshot {
    Power power = Power::Off;
    CallStatus call;
    Speed speed;                         // in a call only
    std::optional<Frequency> frequency;  // of a station on that listens before it calls
    bool transmitting = false;
    double duty = 0.0;            // keyed, over the operator's duty window
    std::uint64_t underruns = 0;  // transmissions cut short or late: any is this machine's fault
    // The station transmitted without its callsign, and nothing will send it by itself: the
    // operator sends it (sendOwedIdent) or says it by voice.
    bool ident_owed = false;
    std::string fault;  // why the station stopped, unasked; empty: it did not
    // The radio does not answer its switch and may be transmitting: every frontend says so above
    // all else. It stands past the station's end: then only the operator's word ends it
    // (radioIsReleased), and no station starts before that.
    bool may_transmit = false;
    std::optional<double> slowest_command_ms;  // of the keying, once one was timed
    bool recording = false;  // everything heard and played goes to the operator's folder
    double recording_lost_s =
        0.0;  // silence stands in its files for what this disk was too slow for
    bool recording_failed = false;  // the folder took no more: nothing is recorded since
    std::string capture;            // the devices opened, by name
    std::string playback;
};

// How long the next call to a station should take.
struct Forecast {
    std::optional<double> snr_db;                // how that station was last heard; none: never
    std::optional<engine::SendEstimate> time{};  // none: not known, or nothing gets through
};

class StationController {
   public:
    StationController(OperatorSettings settings, Machine machine);
    ~StationController();  // stops at once
    StationController(const StationController&) = delete;
    StationController& operator=(const StationController&) = delete;

    // Every command below: false, and `error` in plain words, when it is refused.

    // New settings. A station that is on restarts on them if it is idle, and goes on answering as
    // it did; one that cannot is left off, with `error`.
    bool configure(const OperatorSettings& settings, std::string& error);
    const OperatorSettings& settings() const { return settings_; }
    const Machine& machine() const { return machine_; }

    bool start(std::string& error);
    // Answers no more, hangs up and lets the last frame out; update() turns it off. Behind a call
    // that must still close that can take minutes: stopAtOnce cuts it.
    void stop();
    void stopAtOnce();

    // Gives the sound card up to one who only listens (Monitoring). Refused while a stop would cut
    // something short, or the radio may be transmitting. Until comeBack() or stayOff() no station
    // starts.
    bool standAside(std::string& error);
    // The station as it was: if it was on, on again, answering as it did.
    bool comeBack(std::string& error);
    void stayOff() { aside_.reset(); }

    // The operator's word, and never a frontend's own conclusion: the radio that the station, now
    // off, could not release does not transmit.
    void radioIsReleased();

    // Queues a message or a file for `to`: its next call takes it. The station may be off.
    bool sendText(const std::string& to, const std::string& text, std::string& error);
    bool sendFile(const std::string& to, const std::string& name, std::vector<std::uint8_t> bytes,
                  std::string& error);
    // Takes entries off the log. One still queued is never sent, and goes once the station has let
    // go of it; one a call under way carries is refused, and all of `ids` with it.
    bool remove(std::span<const std::uint64_t> ids, std::string& error);
    // Every queued entry, or `to`'s alone, but for those a call under way carries: a notice says
    // how many went and how many stayed. Refused when none can go.
    bool removeQueued(const std::string& to, std::string& error);
    // Queues what was sent, delivered or not, once more, as a new entry.
    bool sendAgain(std::uint64_t id, std::string& error) { return outbox_.sendAgain(id, error); }
    // What waits to be sent, and what a call has a hold on.
    const Outbox& outbox() const { return outbox_; }
    // How long the call that takes what waits for `to` should last. The other station is taken to
    // hear again after its own signal as soon as this one does.
    Forecast forecast(const std::string& to);
    // Calls `to`, with what waits for it (Outbox::nextBatch).
    bool call(const std::string& to, std::string& error);
    bool hangUp(std::string& error);
    // The operator's stop: off the air by the card's next period, in the middle of whatever is
    // sent. The call ends without a word to the other station. The station stays on and answers
    // nobody until setAnswering. One that is already stopping, or takes no word any more, is turned
    // off instead: whatever happens, this ends the transmission.
    bool abort(std::string& error);
    // Sends the callsign the station owes (StationSnapshot::ident_owed) once nobody is heard; not
    // within a minute, it stays owed.
    bool sendOwedIdent(std::string& error);
    // The call being placed waits for the frequency no more, nor does any of its retries.
    bool callAnyway(std::string& error);
    // What a station that calls gets, from now on.
    bool setAnswering(session::Answering answering, std::string& error);
    // What a call gets now: what a frontend shows. After abort() that is Off, and the setting
    // stands: setAnswering(settings().answering) puts it back.
    session::Answering answering() const { return station_ ? answering_ : settings_.answering; }
    // The stations that call and wait for the operator (session::Answering::Ask), and the
    // operator's word on one of them. An accepted one is answered when it calls again.
    const std::vector<Caller>& callers() const { return callers_.waiting(); }
    bool acceptCall(const std::string& caller, std::string& error);
    bool refuseCall(const std::string& caller, std::string& error);
    // For that call alone (EventKind::Offered): refused once the caller has given it up or dialled
    // anew.
    bool acceptCall(const Offer& offer, std::string& error);
    bool refuseCall(const Offer& offer, std::string& error);

    // Takes what the station did since the last look. Often, and at least twenty times a second to
    // see a lost card soon; the station itself never waits for it.
    void update();
    // Everything the station does from here on, in order, each event once.
    EventFeed::Reader events() { return feed_.open(); }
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

    engine::StationCore* core();  // null while the station is off
    bool open(session::Answering answering, std::string& error);
    bool isIdle(const char* before, std::string& error);
    void collect();
    void take(const engine::StationEvent& event);
    void takeItem();
    void tellKeying(SampleTime latest);
    void measure(SampleTime now);
    void turnOff();
    bool lookAtRadio();
    void refresh();

    OperatorSettings settings_;
    Machine machine_;
    ContactLog log_;
    SampleTime deaf_after_ = 0;  // after its own signal, while the station is on
    TransferSpeed transfer_speed_;
    EventFeed feed_;
    CallTracker tracker_{log_, feed_};
    Outbox outbox_{log_, tracker_};
    Callers callers_{feed_};
    // forecast()'s last answer, and what it was worked out from.
    struct Worked {
        Forecast forecast;
        std::size_t bytes = 0;
    } worked_;
    session::Answering answering_ = session::Answering::Off;  // while the station is on
    bool keyed_ = false;                                      // as last told
    StationSnapshot snapshot_;
    ReceivedConstellation constellation_;
    // While it stands aside: how it was.
    struct Aside {
        bool on;
        session::Answering answering;
    };
    std::optional<Aside> aside_;
    bool hung_up_ = false;  // Stopping: the core has the commands to end
    HeardQueue heard_;      // the station's card fills it
    std::unique_ptr<Station> station_;
    std::unique_ptr<Radio> radio_;  // after the station it calls: destroyed first
};

}  // namespace ultra::app
