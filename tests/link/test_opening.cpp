// The opening (docs/design/link.md): until the peer's first usable word, an OFDM burst that cannot
// carry all the transfer owes is short.

#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/link_fixture.hpp"
#include "link/turns.hpp"
#include "wire/ack_word.hpp"

using namespace ultra;
using namespace link_fixture;
using link::ArqSender;
using link::kOpeningSlots;

namespace {

constexpr std::size_t kW = 13;

struct Transfer {
    explicit Transfer(int frames, RungCode first = {4}, std::size_t window = kW)
        : arq(1), turns(arq, kA, rungs(first), fixedWindow(window), 0) {
        for (int n = 0; n < frames; ++n)
            arq.push(payloadOf(n));
    }

    static link::SenderRungs rungs(RungCode first) {
        return {.first = first,
                .capacity = {},
                .tail = {.burst =
                             [](RungCode, std::size_t n) {
                                 return SampleTime{70'000} + 61'056 * static_cast<SampleTime>(n);
                             },
                         .ack = [](RungCode) { return kAckSamples; },
                         .floor = [](RungCode, std::size_t, bool) { return std::size_t{5}; }},
                .opening = kOpeningSlots};
    }

    // The next burst's slots, on the air; its answer is still to come.
    std::size_t send() {
        const std::optional<link::BurstPlan> plan = turns.next(0);
        if (!plan) return 0;
        first_seq = plan->seqs.front();
        turns.sent(plan->not_before + 1'000'000);
        return plan->seqs.size();
    }

    // The peer holds everything before `next`, and names `rung`.
    bool answer(std::uint16_t next, RungCode rung = kNoRung) {
        return turns.acked({.type = wire::AckType::Ack,
                            .group = static_cast<std::uint8_t>(next & 0x3F),
                            .frame_mask = 0,
                            .rung = rung,
                            .drive = wire::DriveAdvice::Hold,
                            .move_epoch = 0},
                           turns.peerFreeAt() + 2'000'000);
    }

    ArqSender arq;
    link::SenderTurns turns;
    std::uint16_t first_seq = 0;
};

}  // namespace

ULTRA_TEST(theFirstBurstIsShortAndTheOneItsAnswerFollowsIsWhole) {
    Transfer transfer(40);
    CHECK(transfer.send() == kOpeningSlots && transfer.first_seq == 0);
    CHECK(transfer.answer(kOpeningSlots, RungCode{7}));
    CHECK(transfer.turns.rung() == RungCode{7});
    CHECK(transfer.send() == kW && transfer.first_seq == kOpeningSlots);
}

// Neither a missing answer nor one that does not count ends it, and the same frames go again.
ULTRA_TEST(anUnansweredOpeningGoesAgainAsShort) {
    Transfer transfer(40, RungCode{6});  // two misses step down one rung, still OFDM
    CHECK(transfer.send() == kOpeningSlots);
    transfer.turns.missed(kAckSamples);
    CHECK(transfer.send() == kOpeningSlots && transfer.first_seq == 0);
    CHECK(!transfer.answer(30));  // past what was sent
    CHECK(transfer.send() == kOpeningSlots && transfer.first_seq == 0);
    CHECK(transfer.answer(0));  // nothing arrived, but the peer was heard
    CHECK(transfer.send() == kW);
}

// One answered burst ends it for the call: a later miss resends the whole window.
ULTRA_TEST(aMissAfterAnAnswerKeepsTheWindow) {
    Transfer transfer(60);
    transfer.send();
    CHECK(transfer.answer(kOpeningSlots));
    CHECK(transfer.send() == kW);
    transfer.turns.missed(kAckSamples);
    CHECK(transfer.send() == kW && transfer.first_seq == kOpeningSlots);
}

// What one burst can carry is a tail's to size; a robust burst cannot announce fewer slots; a
// window under the opening's holds it.
ULTRA_TEST(onlyAnOfdmBurstWithMoreToComeOpensShort) {
    CHECK(Transfer(static_cast<int>(kW)).send() == kW);
    CHECK(Transfer(static_cast<int>(kW) + 1).send() == kOpeningSlots);
    CHECK(Transfer(40, kRung3).send() == kW);
    CHECK(Transfer(40, RungCode{4}, 2).send() == 2);
}
