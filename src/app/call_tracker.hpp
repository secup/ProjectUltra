#pragma once

// What the engine's events say of the operator's calls: who is on the line, how it is heard, and
// what became of each message and file (docs/design/app.md, The tracker). It decides nothing.

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/contact_log.hpp"
#include "app/event_feed.hpp"
#include "base/rung.hpp"
#include "engine/station_core.hpp"
#include "wire/station.hpp"

namespace ultra::app {

enum class CallPhase : std::uint8_t { Idle, Calling, Connected };

struct CallStatus {
    CallPhase phase = CallPhase::Idle;
    std::uint32_t number = 0;  // the call's, as in its events; 0: no call
    // Idle, and answering a station that calls: nobody is told of that call before it is up.
    // hangUp() takes the answer back.
    bool answers = false;
    std::string peer;  // the call's other station; empty until its callsign is proven
    // The last decoded frame's: its channel SNR (dB in 3 kHz) and how far up it was heard, that
    // of this call's alone (tuning.hpp says what it means to the operator).
    std::optional<double> snr_db;
    std::optional<double> cfo_hz;
    std::optional<RungCode> rung;  // the call's latest data rung, once there is one
    // What the call moves now, in bytes of the encoded stream. `done` is 0 until a sender's first
    // receipt and a receiver's first whole frame. The call's own first burst counts from its start.
    std::optional<engine::TransferProgress> transfer;
    bool duty_exceeded = false;  // past the rig's rating, if the operator set one
};

class CallTracker {
   public:
    CallTracker(ContactLog& log, EventFeed& feed) : log_(log), feed_(feed) {}

    // A call's, never given before.
    std::uint32_t newNumber() { return next_number_++; }

    // The operator dialled `to` under `number` (newNumber); its request announces the queued
    // entries `batch`. The engine may hold the call back until the air is free: it is Calling from
    // here.
    void dialled(std::uint32_t number, const wire::Callsign& to, std::vector<std::uint64_t> batch);
    // The operator ended every call, `how`: HungUp or Aborted. A dial the engine has not begun no
    // longer shows; its end is still to come, as any other's.
    void hungUp(CallEnd how, const std::string& why = {});
    // The engine never got this dial: it ends here, `end` NotPlaced for `why`, or as the operator
    // ended it.
    void neverPlaced(std::uint32_t number, CallEnd end, const std::string& why);
    // Every event but those of the core's queue (Outbox).
    void take(const engine::StationEvent& event);
    // A call's sender took these entries (ItemsTaken): each has one outcome from here.
    void taken(const engine::StationEvent& event, std::vector<std::uint64_t> entries);
    // What the engine shows between events. It may be a step older or newer than they are.
    void look(const engine::StationStatus& now);
    // Booked to the call the item names, up or over.
    void received(engine::ReceivedItem item);
    void notice(const std::string& text) { notices_.push_back(text); }
    // The station is no more, and gives no more events: whatever is still open ends here.
    void stationGone();

    // Whether a dial under way has announced queued entry `id`.
    bool carries(std::uint64_t id) const;
    // The other station of the call `event` is of; empty when its callsign is not known.
    std::string stationOf(const engine::StationEvent& event) const;
    // The station's last signal heard, as its channel SNR; none when it never was.
    std::optional<double> heardSnrDb(const std::string& peer) const;
    const CallStatus& status() const { return status_; }
    // What happened, in plain words, oldest first.
    const std::vector<std::string>& notices() const { return notices_; }

   private:
    // From the operator's call to the engine's one end for its number.
    struct Dial {
        std::uint32_t number = 0;
        wire::StationHash to;
        std::string name;
        std::vector<std::uint64_t> announced;  // until its sender takes them
        bool begun = false;                    // the engine keyed its first request
        CallEnd left = CallEnd::None;          // how the operator ended it, if they did
        std::string left_why{};                // or the station for them
    };
    // The call that is up, `dial` 0 when it came in.
    struct Up {
        std::uint32_t dial = 0;
        std::uint32_t number = 0;  // the dial's, or its own
        wire::StationHash peer;
        std::string name;
        CallEnd left = CallEnd::None;
    };
    // What one turn of a call sends: its entries, the first `delivered` received whole.
    struct Batch {
        std::uint32_t call = 0;  // its number
        std::uint32_t dial = 0;
        std::uint16_t seq = 0;
        std::uint16_t turn = 0;
        std::vector<std::uint64_t> entries;
        std::size_t delivered = 0;
    };

    const Dial* dial(std::uint32_t number) const;
    const Dial* calling() const;
    std::string shownStation(const engine::StationEvent& event) const;
    std::uint32_t numberOf(const engine::StationEvent& event) const;
    CallEnd endOf(const engine::StationEvent& event, std::uint32_t number) const;
    void tellEnd(const engine::StationEvent& event);
    void noteEnd(const engine::StationEvent& event);
    void progress(std::uint64_t id, std::uint32_t call, Progress now, const std::string& why = {});
    std::vector<Batch>::iterator batchOf(const engine::StationEvent& event);
    void observe(const engine::StationEvent& event);
    void identified(const engine::StationEvent& event);
    void connected(const engine::StationEvent& event);
    void ended(const engine::StationEvent& event);
    void itemSent(const engine::StationEvent& event);
    void transferFailed(const engine::StationEvent& event);
    void fail(const Batch& batch, const std::string& why);
    void heard(const engine::StationEvent& event);
    void showCall();
    void showTransfer(const engine::StationStatus& now);

    ContactLog& log_;
    EventFeed& feed_;
    std::uint32_t next_number_ = 1;
    CallStatus status_;
    std::vector<std::string> notices_;
    std::vector<Dial> dials_;  // oldest first
    std::optional<Up> up_;
    std::vector<Batch> batches_;  // without an outcome yet, oldest first
    // The last transfer that failed: its call and why.
    std::uint32_t failed_call_ = 0;
    std::string failed_why_;
    std::map<std::uint32_t, std::string> names_;  // callsigns dialled or proven, by their hash
    std::map<std::uint32_t, double> snr_db_;      // by the same
    // The number of each call that came up, by its station's hash and its seq.
    std::map<std::pair<std::uint32_t, std::uint16_t>, std::uint32_t> calls_;
};

}  // namespace ultra::app
