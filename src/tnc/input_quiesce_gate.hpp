#pragma once

// ultra_tnc's receive-input quiesce at a session's end (BUG-TNC-SESSION-001: the capture stops while
// the modem resets its decoders, then what queued meanwhile is drained, never fed to the fresh
// decoders). begin()/end() run inside the protocol's connection callback - with the protocol mutex
// held, on whichever thread ended the session - so they never block: the thread that feeds the
// receiver asks beforeFeed() under its own input lock and skips, or drains first, accordingly.
// Until 2026-12-08 begin() locked the input mutex itself, while the feed path holds that mutex and
// can take the protocol mutex (the tone-ACK monitor's acceptance predicate): a deadlock
// (INV-LOCK-ORDER-FEED-001, test_tnc_lock_order).

#include <atomic>

namespace ultra::tnc {

class InputQuiesceGate {
public:
    enum class Feed { Skip, DrainThenFeed, Feed };

    // The session ended: feed nothing until end().
    void begin() { quiesced_.store(true, std::memory_order_release); }
    // The modem is reset: the next feed drains what queued meanwhile first.
    void end() {
        drain_pending_.store(true, std::memory_order_release);
        quiesced_.store(false, std::memory_order_release);
    }
    // On the feeding thread, under its input lock, before each feed.
    Feed beforeFeed() {
        if (quiesced_.load(std::memory_order_acquire)) return Feed::Skip;
        if (drain_pending_.exchange(false, std::memory_order_acq_rel)) return Feed::DrainThenFeed;
        return Feed::Feed;
    }

private:
    std::atomic<bool> quiesced_{false};
    std::atomic<bool> drain_pending_{false};
};

}  // namespace ultra::tnc
