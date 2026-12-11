#pragma once

// A callback that one thread may replace while another calls it (INV-DECODER-CALLBACKS-001).
//
// ModemEngine's decoders call the engine's callbacks (the protocol's frame, group, rate and follow
// hooks) on their decode threads; the front end installs or replaces them on its own thread. A
// std::function assigned on one thread while another calls it is a data race: the call can read a
// torn target (BUG-DECODER-CALLBACK-REWIRE-RACE, H1). Here the target is an immutable
// std::function behind a shared_ptr: set() publishes a new one, get() copies the pointer, and the
// caller invokes its copy outside the lock.
//
// Ordering: the mutex is the only synchronisation. set() constructs the function before it takes
// the lock; its unlock synchronises-with the lock of any later get(), so a reader sees the target
// fully built. The reader's copy holds a reference (the control block's count is atomic), so a
// target replaced mid-call lives until that call returns, and the last owner destroys it after
// every use (the count's final decrement orders them). The lock is a leaf: nothing is called and
// nothing is destroyed while it is held (the replaced target is released after unlocking), so it
// cannot deadlock against the engine's or a decoder's locks, and a callback may replace its own
// slot. A call that races a set() runs the old target or the new one, never a mix.

#include <functional>
#include <memory>
#include <mutex>
#include <utility>

namespace ultra {
namespace gui {

// Function: the std::function type the setter takes (e.g. ModemEngine::FrameDataCallback).
template <typename Function>
class CallbackSlot {
public:
    CallbackSlot() = default;
    CallbackSlot(const CallbackSlot&) = delete;
    CallbackSlot& operator=(const CallbackSlot&) = delete;

    // Any thread. An empty function clears the slot.
    void set(Function fn) {
        std::shared_ptr<const Function> next;
        if (fn) next = std::make_shared<const Function>(std::move(fn));
        {
            std::lock_guard<std::mutex> lock(mutex_);
            current_.swap(next);
        }
        // `next` holds the replaced target: released here, after the unlock.
    }

    // Any thread: the current target (null when none), valid for as long as the caller holds it.
    std::shared_ptr<const Function> get() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return current_;
    }

    explicit operator bool() const { return get() != nullptr; }

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const Function> current_;
};

}  // namespace gui
}  // namespace ultra
