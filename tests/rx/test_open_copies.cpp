// The copies of a burst read to its end whose verdict is still open (docs/design/rx.md, An OFDM
// member's copies).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

#include "check.hpp"
#include "copies_test.hpp"
#include "rx/member_copies.hpp"

namespace ultra::rx {

using namespace copies_test;

// A burst read to its end whose verdict is open serves the resend; its win confirms the copies. A
// second reading of the same air, a few samples off, adds nothing, confirmed or not, and serves
// where the first is dropped.
ULTRA_TEST(aStretchOfAirIsOneReceptionHoweverOftenRead) {
    constexpr FrameCut kCut{kRung, {}};
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    BurstCopies one = failing(copies, word);
    copies.offer(one);
    CHECK(copiesJoined(copies, kCut, word, kFirst) == 1);
    CHECK(copiesJoined(copies, kCut, word) == 2);
    {
        BurstCopies other = failing(copies, word, kCut, {40, 4840});
        copies.offer(other);
        CHECK(copiesJoined(copies, kCut, word) == 2);
        copies.close(false, std::move(one));
        CHECK(copiesJoined(copies, kCut, word) == 2);
        CHECK(copiesJoined(copies, kCut, word, kFirst) == 1);
        copies.close(false, std::move(other));
    }
    CHECK(copiesJoined(copies, kCut, word) == 2);
}

// Two bursts lost in a row, or two slots side by side, count once each, and either goes alone.
ULTRA_TEST(twoOpenBurstsCountOnceEach) {
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    std::optional first = failing(copies, word);
    copies.offer(*first);
    BurstCopies second = failing(copies, word, {kRung, {}}, {4799, 9600});
    copies.offer(second);
    CHECK(copiesJoined(copies, {kRung, {}}, word) == 3);
    first.reset();
    CHECK(copiesJoined(copies, {kRung, {}}, word) == 2);
}

// A reading dropped for another takes back what it offered, and it never pushed a copy out.
ULTRA_TEST(aDroppedReadingTakesItsCopiesBack) {
    MemberCopies copies;
    for (std::uint32_t word = 1; word <= MemberCopies::kCapacity; ++word)
        copies.close(false, failing(copies, softWord(word, 0.5F, 3)));
    const auto last = softWord(MemberCopies::kCapacity + 1, 0.5F, 3);
    {
        BurstCopies open = failing(copies, last);
        copies.offer(open);
        copies.close(false, BurstCopies(copies, {kRung, {}}));
        CHECK(copies.size() == MemberCopies::kCapacity + 1);
    }
    CHECK(copies.size() == MemberCopies::kCapacity);
    CHECK(!joins(copies, {kRung, {}}, last));
    CHECK(joins(copies, {kRung, {}}, softWord(1, 0.5F, 3)));
}

// The resend that decodes before the first burst's verdict ends its copy, whichever closes first,
// and no other frame's.
ULTRA_TEST(aDecodedResendEndsAnOpenBurstsCopy) {
    constexpr FrameCut kCut{kRung, std::uint8_t{1}};
    const auto other = softWord(2, 1.0F, 8);
    for (const bool resend_first : {true, false}) {
        MemberCopies copies;
        BurstCopies open = failing(copies, softWord(1, 1.0F, 8), kCut);
        open.failed(other);
        copies.offer(open);
        CHECK(joins(copies, kCut, softWord(1, 1.0F, 9)));
        BurstCopies resend(copies, kCut);
        resend.decoded(softWord(1, 32.0F, 2593), 0.75);
        if (!resend_first) copies.close(false, std::move(open));
        copies.close(true, std::move(resend));
        CHECK(copies.size() == 1 && joins(copies, kCut, other));
    }
}

}  // namespace ultra::rx
