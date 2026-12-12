#pragma once

// A bounded single-producer, single-consumer queue: how the modem's threads hand each other work
// without a lock (docs/design/engine.md). Every slot is allocated at construction; pushing and
// popping never allocate, block or wait, so the audio callback may use either end.
//
// The producer alone calls tryPush/pushSome; the consumer alone calls tryPop/popSome. Acquire and
// release on the two indices order each element's write before its read.

#include <atomic>
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

namespace ultra::audio {

template <typename T>
class SpscQueue {
   public:
    // Holds up to `capacity` elements.
    explicit SpscQueue(std::size_t capacity) : slots_(capacity + 1) {}

    SpscQueue(const SpscQueue&) = delete;
    SpscQueue& operator=(const SpscQueue&) = delete;

    std::size_t capacity() const { return slots_.size() - 1; }

    // Producer: false, and `value` untouched, when the queue is full.
    bool tryPush(T&& value) {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t next = advance(tail);
        if (next == head_.load(std::memory_order_acquire)) return false;
        slots_[tail] = std::move(value);
        tail_.store(next, std::memory_order_release);
        return true;
    }

    // Producer: copies as many of `values` as fit, in order; returns how many.
    std::size_t pushSome(std::span<const T> values) {
        std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t head = head_.load(std::memory_order_acquire);
        std::size_t pushed = 0;
        while (pushed < values.size() && advance(tail) != head) {
            slots_[tail] = values[pushed++];
            tail = advance(tail);
        }
        tail_.store(tail, std::memory_order_release);
        return pushed;
    }

    // Consumer: false when the queue is empty.
    bool tryPop(T& value) {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        if (head == tail_.load(std::memory_order_acquire)) return false;
        value = std::move(slots_[head]);
        head_.store(advance(head), std::memory_order_release);
        return true;
    }

    // Consumer: fills `values` from the front of the queue as far as it holds; returns how many.
    std::size_t popSome(std::span<T> values) {
        std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        std::size_t popped = 0;
        while (popped < values.size() && head != tail) {
            values[popped++] = std::move(slots_[head]);
            head = advance(head);
        }
        head_.store(head, std::memory_order_release);
        return popped;
    }

    // Either side: a count that was true at some instant during the call.
    std::size_t size() const {
        const std::size_t head = head_.load(std::memory_order_acquire);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        return tail >= head ? tail - head : tail + slots_.size() - head;
    }

   private:
    std::size_t advance(std::size_t index) const {
        return index + 1 == slots_.size() ? 0 : index + 1;
    }

    std::vector<T> slots_;              // one slot always empty: head == tail means empty
    std::atomic<std::size_t> head_{0};  // next to pop: the consumer's
    std::atomic<std::size_t> tail_{0};  // next to fill: the producer's
};

}  // namespace ultra::audio
