#include <array>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/link_fixture.hpp"
#include "wire/ack_word.hpp"

namespace ultra::link {

// Adoption retires the old sequence numbers, even when their bytes never arrived.
// Only the new epoch's cumulative prefix and mask name bytes the receiver holds.
ULTRA_TEST(anAckAcrossARecutReportsOnlyTheNamedEpoch) {
    for (const auto seq : std::array<std::uint16_t, 2>{2, 3}) {
        ArqSender tx(2);
        ArqReceiver rx;
        tx.push(link_fixture::payloadOf(4));
        tx.push(link_fixture::payloadOf(5));
        CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 1}));
        tx.onNoAck();
        CHECK(tx.recut(1, 2));
        CHECK((tx.nextBurst() == std::vector<std::uint16_t>{2, 3}));
        CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
        CHECK(rx.receiveIn(tx.epoch(), seq, tx.piece(seq)));
        const auto offset = tx.piece(seq).offset;
        CHECK(tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold)));
        const auto& ranges = tx.newlyAcked();
        CHECK(ranges.size() == 1);
        if (ranges.size() == 1) {
            CHECK(ranges.front().offset == offset);
            CHECK(ranges.front().length == 1);
        }
        CHECK(tx.openEpochs() == 1 && tx.base() == rx.next());
        const auto next = tx.nextBurst();
        CHECK(!next.empty() && tx.piece(next.front()).offset == (seq == 2 ? 9U : 8U));
    }
}

// The sender can move first. The receiver still speaks for its own epoch when
// it misses the change, so a held piece there is a real claim.
ULTRA_TEST(anAckOfTheOldEpochCanStillReportAHeldPiece) {
    ArqSender tx(2);
    ArqReceiver rx;
    tx.push(link_fixture::payloadOf(4));
    tx.push(link_fixture::payloadOf(5));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 1}));
    CHECK(rx.receive(1, tx.piece(1)));
    tx.onNoAck();
    CHECK(tx.recut(1, 2));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{2, 3}));
    CHECK(tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold)));
    const auto& ranges = tx.newlyAcked();
    CHECK(ranges.size() == 1);
    if (ranges.size() == 1) {
        CHECK(ranges.front().offset == 10 && ranges.front().length == 2);
    }
    CHECK(tx.openEpochs() == 2 && tx.base() == 0);
}

// A descriptor alone can advance the group to a fresh origin. No bytes arrive.
ULTRA_TEST(adoptingAnEpochAloneClaimsNoBytes) {
    ArqSender tx(1);
    ArqReceiver rx;
    tx.push(link_fixture::payloadOf(4));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0}));
    tx.onNoAck();
    CHECK(tx.recut(1, 1));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{1}));
    CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
    CHECK(tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold)));
    CHECK(tx.newlyAcked().empty());
    CHECK(tx.burstsWithoutProgress() == 2 && tx.base() == 1);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{1}));
}

}  // namespace ultra::link
