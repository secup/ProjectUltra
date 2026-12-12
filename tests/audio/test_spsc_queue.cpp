#include <cstddef>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "audio/spsc_queue.hpp"
#include "check.hpp"

namespace ultra::audio {

ULTRA_TEST(aQueueHoldsItsCapacityInOrder) {
    SpscQueue<int> queue(3);
    CHECK(queue.capacity() == 3);
    for (int i = 0; i < 3; ++i)
        CHECK(queue.tryPush(int{i}));
    CHECK(!queue.tryPush(int{9}));
    CHECK(queue.size() == 3);
    int value = -1;
    for (int i = 0; i < 3; ++i) {
        CHECK(queue.tryPop(value));
        CHECK(value == i);
    }
    CHECK(!queue.tryPop(value));
    CHECK(queue.size() == 0);
}

ULTRA_TEST(blockOperationsWrapAroundTheRing) {
    SpscQueue<float> queue(5);
    std::vector<float> out(4);
    for (int round = 0; round < 7; ++round) {
        const std::vector<float> in = {1.0F * static_cast<float>(round), 2.0F, 3.0F, 4.0F};
        CHECK(queue.pushSome(in) == 4);
        CHECK(queue.pushSome(in) == 1);  // one slot left
        CHECK(queue.popSome(out) == 4);
        CHECK(out == in);
        CHECK(queue.popSome(out) == 1);
        CHECK(out[0] == in[0]);
    }
}

ULTRA_TEST(aQueueMovesOwnership) {
    SpscQueue<std::unique_ptr<int>> queue(2);
    CHECK(queue.tryPush(std::make_unique<int>(7)));
    std::unique_ptr<int> value;
    CHECK(queue.tryPop(value));
    CHECK(value && *value == 7);
}

ULTRA_TEST(twoThreadsPassEveryElementOnce) {
    // Run under the thread sanitizer in CI: a missing acquire/release shows there.
    constexpr std::uint32_t kCount = 200000;
    SpscQueue<std::uint32_t> queue(64);
    std::thread producer([&queue] {
        std::uint32_t next = 0;
        while (next < kCount) {
            if (queue.tryPush(std::uint32_t{next})) ++next;
        }
    });
    std::uint32_t expected = 0;
    bool in_order = true;
    std::uint32_t value = 0;
    while (expected < kCount) {
        if (!queue.tryPop(value)) continue;
        in_order = in_order && value == expected;
        ++expected;
    }
    producer.join();
    CHECK(in_order);
}

}  // namespace ultra::audio
