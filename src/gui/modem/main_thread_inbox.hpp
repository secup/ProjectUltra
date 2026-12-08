#pragma once

// A request any thread may make, applied on one owner thread (the GUI's main/render thread).
// StationFrontend::queue_tx is called from whichever thread the protocol runs on - the modem's
// decode thread answers a PING with a PONG from inside its ping callback - while App's TX state
// (the carrier-sense defer queue, the key-down bookkeeping, the audio device) belongs to the main
// thread. A call on the owner thread applies at once, after whatever was posted before it (order
// kept); a call from any other thread is posted and applied by the owner's next drain().
// Audit 2026-12-08: App::deferred_tx_ was pushed on the decode thread and popped on the render
// thread with no lock.

#include <deque>
#include <mutex>
#include <thread>
#include <utility>

namespace ultra::gui {

template <typename Request>
class MainThreadInbox {
public:
    // The calling thread becomes the owner (call it on the main thread before any request).
    void bindToCurrentThread() { owner_ = std::this_thread::get_id(); }
    bool onOwnerThread() const { return std::this_thread::get_id() == owner_; }

    void post(Request request) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.push_back(std::move(request));
    }

    // On the owner thread: apply every posted request in order. `apply` runs without the lock,
    // so it may post again (that lands in the next drain).
    template <typename Apply>
    void drain(Apply&& apply) {
        std::deque<Request> batch;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            batch.swap(pending_);
        }
        for (auto& request : batch) apply(request);
    }

private:
    std::thread::id owner_{};
    std::mutex mutex_;
    std::deque<Request> pending_;
};

}  // namespace ultra::gui
