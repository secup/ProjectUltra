#pragma once

// What a host sends in its call: the byte stream of its data connection, and between its bytes the
// messages and files of its commands, all in one order (docs/design/app.md, The TNC).
//
// This is the one place that knows how the stream crosses the air: as pieces of content with no
// name, each whole, in the station's queue. A live stream in the engine would replace it here.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <span>
#include <string>
#include <vector>

#include "app/event_feed.hpp"
#include "app/station_controller.hpp"
#include "app/tnc/replies.hpp"

namespace ultra::app::tnc {

class Outgoing {
   public:
    // The bytes taken from the host that the other station has not confirmed: never more.
    static constexpr std::size_t kCredit = 65536;

    Outgoing(StationController& station, Replies& replies) : station_(station), replies_(replies) {}

    // A call with `peer` is up: from here on there is something to write to.
    void begin(const std::string& peer);
    void write(std::span<const std::uint8_t> bytes, double now);
    std::size_t room() const { return kCredit - backlog(); }
    // The host's own bytes, not yet confirmed.
    std::size_t backlog() const { return staged_.size() + unconfirmed_; }
    // Behind every byte written before. False, and `error`, when it cannot go; else `id` names it.
    bool sendMessage(const std::string& text, std::uint64_t& id, std::string& error);
    bool sendFile(const std::string& path, std::string& queued_as, std::string& error);
    // Everything written goes now, not after the usual pause.
    void flush() { flush_ = true; }
    // Queues what is due. False once a piece of the stream did not arrive: no later byte may follow
    // the hole, so the call must end.
    bool update(double now);
    // What became of an entry (EventKind::Item).
    void told(const Event& item);
    bool empty() const { return staged_.empty() && sent_.empty(); }
    // The call is over: nothing written for it goes in another. The host's bytes that were not
    // confirmed, which may have arrived or not.
    std::size_t end();
    // Nothing of an earlier call is left in the station's queue.
    bool clear() const { return leftovers_.empty(); }

   private:
    struct Sent {
        std::uint64_t entry = 0;
        std::size_t stream_bytes = 0;  // of the stream; 0: a message or a file
        std::string file{};            // its name
    };

    void queueStaged();
    std::uint64_t lastEntry() const { return station_.log().entries().back().id; }
    void outcome(const Sent& sent, bool delivered);
    void removeLeftovers();

    StationController& station_;
    Replies& replies_;
    std::string peer_;
    std::vector<std::uint8_t> staged_;
    double first_at_ = 0.0;  // of the staged bytes
    double last_at_ = 0.0;
    bool flush_ = false;
    bool broken_ = false;
    std::size_t unconfirmed_ = 0;  // queued or on the air
    std::deque<Sent> sent_;
    std::vector<std::uint64_t> leftovers_;  // entries to take off the station's log
};

}  // namespace ultra::app::tnc
