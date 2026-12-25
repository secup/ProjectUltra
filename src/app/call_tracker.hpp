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
#include "wire/station.hpp"

namespace ultra::app {

enum class CallPhase : std::uint8_t { Idle, Calling, Connected };

struct CallStatus {
    CallPhase phase = CallPhase::Idle;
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
    explicit CallTracker(ContactLog& log) : log_(log) {}

    // The operator dialled `to` under `number`, never used before; its request announces the queued
    // entries `batch`. The engine may hold the call back until the air is free: it is Calling from
    // here.
    void dialled(std::uint32_t number, const wire::Callsign& to, std::vector<std::uint64_t> batch);
    // The operator hung up. A dial the engine has not begun no longer shows; its end is still to
    // come, as any other's.
    void hungUp();
    // Every event but those of the core's queue (Outbox).
    void take(const engine::StationEvent& event);
    // A call's sender took these entries (ItemsTaken): each has one outcome from here.
    void taken(const engine::StationEvent& event, std::vector<std::uint64_t> entries);
    // What the engine shows between events. It may be a step older or newer than they are.
    void look(const engine::StationStatus& now);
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
        bool hung_up = false;
    };
    // The call that is up, `dial` 0 when it came in.
    struct Up {
        std::uint32_t dial = 0;
        wire::StationHash peer;
        std::string name;
    };
    // What one turn of a call sends: its entries, the first `delivered` received whole.
    struct Batch {
        std::uint32_t dial = 0;
        std::uint16_t seq = 0;
        std::uint16_t turn = 0;
        std::vector<std::uint64_t> entries;
        std::size_t delivered = 0;
    };

    const Dial* dial(std::uint32_t number) const;
    const Dial* calling() const;
    std::vector<Batch>::iterator batchOf(const engine::StationEvent& event);
    void observe(const engine::StationEvent& event);
    void connected(const engine::StationEvent& event);
    void ended(const engine::StationEvent& event);
    void itemSent(const engine::StationEvent& event);
    void transferFailed(const engine::StationEvent& event);
    void fail(const Batch& batch, const std::string& why);
    void heard(const engine::StationEvent& event);
    void showCall();
    void showTransfer(const engine::StationStatus& now);

    ContactLog& log_;
    CallStatus status_;
    std::vector<std::string> notices_;
    std::vector<Dial> dials_;  // oldest first
    std::optional<Up> up_;
    std::vector<Batch> batches_;                  // without an outcome yet, oldest first
    std::map<std::uint32_t, std::string> names_;  // callsigns dialled or proven, by their hash
    std::map<std::uint32_t, double> snr_db_;      // by the same
};

}  // namespace ultra::app
