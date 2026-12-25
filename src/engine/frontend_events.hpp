#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <utility>

#include "audio/spsc_queue.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// Control produces and retries. The frontend only sees the published SPSC queue.
// A single ACK can release many item ends together when it closes a gap.
class FrontendEvents {
   public:
    explicit FrontendEvents(std::size_t capacity) : ready_(capacity) {}

    void emit(StationEvent&& event) {
        if (!keep(event.kind)) {
            if (held_.empty()) (void)ready_.tryPush(std::move(event));
            return;
        }
        const Held result(event);
        if (!held_.empty() || !ready_.tryPush(std::move(event))) held_.push_back(result);
    }

    void flush() {
        while (!held_.empty() && ready_.tryPush(held_.front().event()))
            held_.pop_front();
    }

    std::size_t poll(std::span<StationEvent> events) { return ready_.popSome(events); }

   private:
    // Drop monitoring data on overflow. Keep call boundaries and results in their
    // original order even if polling resumes midway through a control step.
    static bool keep(StationEventKind kind) {
        using Kind = StationEventKind;
        return kind == Kind::Calling || kind == Kind::Connected || kind == Kind::CallFailed ||
               kind == Kind::Disconnected || kind == Kind::IncomingCall ||
               kind == Kind::IncomingGone || kind == Kind::Yielded ||
               kind == Kind::PeerIdentified || kind == Kind::ItemsTaken ||
               kind == Kind::ItemsDropped || kind == Kind::FileSent || kind == Kind::FileReceived ||
               kind == Kind::TransferFailed || kind == Kind::IdentSettled;
    }

    // No frame evidence or decoder work is attached to a call or item result.
    struct Held {
        explicit Held(const StationEvent& e)
            : kind(e.kind),
              at(e.at),
              peer(e.peer),
              reason(e.transfer_end),
              failure(e.call_failure),
              ident_owed(e.ident_owed),
              seq(e.seq),
              rung(e.data_rung),
              code(e.short_code),
              short_call(e.short_call),
              end(e.item_end),
              items(e.items),
              incoming(e.incoming),
              dial(e.dial),
              turn(e.turn),
              callsign(e.callsign) {}

        StationEvent event() const {
            StationEvent e{};
            e.kind = kind;
            e.at = at;
            e.peer = peer;
            e.transfer_end = reason;
            e.call_failure = failure;
            e.ident_owed = ident_owed;
            e.seq = seq;
            e.data_rung = rung;
            e.short_code = code;
            e.short_call = short_call;
            e.item_end = end;
            e.items = items;
            e.incoming = incoming;
            e.dial = dial;
            e.turn = turn;
            e.callsign = callsign;
            return e;
        }

        StationEventKind kind;
        SampleTime at;
        wire::StationHash peer;
        TransferEnd reason;
        session::CallFailure failure;
        bool ident_owed;
        std::uint16_t seq;
        RungCode rung;
        std::optional<wire::ControlCode> code;
        bool short_call;
        std::uint32_t end;
        std::uint32_t items;
        std::optional<session::IncomingCall> incoming;
        std::uint32_t dial;
        std::uint16_t turn;
        std::optional<wire::Callsign> callsign;
    };

    audio::SpscQueue<StationEvent> ready_;
    std::deque<Held> held_;
};

}  // namespace ultra::engine
