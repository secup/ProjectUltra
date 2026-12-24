#pragma once

// The newest value one thread has for another (docs/design/engine.md, Threads): where only the
// latest counts, unlike SpscQueue's every one in order. Three slots, all built at construction: one
// being filled, one being read, one between them. Neither side allocates, blocks or waits, and a
// value the consumer did not look at in time is replaced.
//
// The producer alone calls back/publish, the consumer alone take.

#include <array>
#include <atomic>
#include <cstdint>

namespace ultra::audio {

template <typename T>
class NewestSlot {
   public:
    // Producer: the slot to fill. It holds some older value.
    T& back() { return slots_[back_]; }
    // Producer: what back() was filled with becomes the newest.
    void publish() {
        back_ = middle_.exchange(static_cast<std::uint8_t>(back_ | kUnseen),
                                 std::memory_order_acq_rel) &
                kIndex;
    }

    // Consumer: the newest value, valid until the next take; null when none came since the last.
    const T* take() {
        if ((middle_.load(std::memory_order_relaxed) & kUnseen) == 0) return nullptr;
        front_ = middle_.exchange(front_, std::memory_order_acq_rel) & kIndex;
        return &slots_[front_];
    }

   private:
    static constexpr std::uint8_t kIndex = 3;
    static constexpr std::uint8_t kUnseen = 4;

    std::array<T, 3> slots_{};
    std::uint8_t back_ = 0;                // the producer's
    std::atomic<std::uint8_t> middle_{1};  // its slot, and whether the consumer has yet to see it
    std::uint8_t front_ = 2;               // the consumer's
};

}  // namespace ultra::audio
