#include <array>
#include <atomic>
#include <cstdint>
#include <thread>

#include "audio/newest_slot.hpp"
#include "check.hpp"

namespace ultra::audio {

ULTRA_TEST(aLateReaderGetsTheNewestOnce) {
    NewestSlot<int> slot;
    CHECK(slot.take() == nullptr);
    for (int value = 1; value <= 5; ++value) {
        slot.back() = value;
        slot.publish();
    }
    const int* newest = slot.take();
    CHECK(newest != nullptr && *newest == 5);
    CHECK(slot.take() == nullptr);
    slot.back() = 6;
    CHECK(slot.take() == nullptr);  // filled, not published
    slot.publish();
    newest = slot.take();
    CHECK(newest != nullptr && *newest == 6);
}

ULTRA_TEST(twoThreadsNeverShareASlot) {
    // Under the thread sanitizer a slot both sides touch shows; here a torn or older value does.
    constexpr std::uint32_t kCount = 200000;
    NewestSlot<std::array<std::uint32_t, 16>> slot;
    std::thread producer([&slot] {
        for (std::uint32_t value = 1; value <= kCount; ++value) {
            slot.back().fill(value);
            slot.publish();
        }
    });
    std::uint32_t last = 0;
    bool newer = true;
    bool whole = true;
    while (last < kCount) {
        const auto* taken = slot.take();
        if (taken == nullptr) continue;
        newer = newer && taken->front() > last;
        last = taken->front();
        for (const std::uint32_t value : *taken)
            whole = whole && value == last;
        if (!newer || !whole) break;
    }
    producer.join();
    CHECK(newer && whole);
}

}  // namespace ultra::audio
