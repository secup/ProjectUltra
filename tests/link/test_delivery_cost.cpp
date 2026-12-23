// What the receiver's price of a first turn charges per burst (link.md, The first rung).

#include <cmath>
#include <cstddef>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "wire/reply_timing.hpp"

using namespace ultra;

// What the last burst owes sets its own floor, never the price of the full bursts before it.
ULTRA_TEST(anEarlierFullTurnCostsTheSameWhateverTheTailOwes) {
    constexpr std::size_t kWindow = 13;
    constexpr std::size_t kBytes = 2;  // one frame's
    constexpr SampleTime kAck = 40'000;
    constexpr link::PeerTiming kTiming{.my_deaf_after = 4800, .peer_deaf_after = 9600};
    constexpr link::DeliveryInputs kInputs{.full_turn = 1'100'000, .member = {.loss = 0.25}};
    const auto burst = [](std::size_t slots) {
        return 68'000 + 61'056 * static_cast<SampleTime>(slots);
    };
    const link::SenderRungs rungs{
        .first = RungCode{4},
        .capacity = [](RungCode) { return kBytes; },
        .tail = {.burst = [&burst](RungCode, std::size_t slots) { return burst(slots); },
                 .ack = [](RungCode) { return kAck; },
                 .floor = [](RungCode, std::size_t due, bool) { return due == 1 ? 2U : 5U; }}};
    const auto samples = [&](std::size_t frames) {
        return link::deliveryCost(kBytes * frames, rungs, kWindow, kTiming, kInputs).samples;
    };
    const SampleTime retry = burst(5) + kAck + kTiming.my_deaf_after + kTiming.peer_deaf_after +
                             2 * wire::kReplyGuard + wire::kMaxAnswerLateness;
    const double lost = 1.0 - std::pow(1.0 - kInputs.member.loss, kWindow);
    const double turn = static_cast<double>(kInputs.full_turn) + lost * static_cast<double>(retry);
    for (const std::size_t due : {std::size_t{1}, std::size_t{2}, kWindow})
        for (const std::size_t full : {std::size_t{1}, std::size_t{2}})
            CHECK_NEAR(samples(full * kWindow + due) - samples(due),
                       static_cast<double>(full) * turn, 1e-6);
}

// One frame behind a Short chirp may go alone, but its resend goes behind a Full one, twice. The
// second copy costs a member and saves 0.09 of a round at the prior loss (a tenth, times the nine
// tenths that the copy arrives). `turn` is a round without its members, in members.
ULTRA_TEST(aLoneFramesRetryIsPricedAsItIsSent) {
    constexpr SampleTime kMember = 100'000;
    constexpr link::PeerTiming kTiming{.my_deaf_after = 4800, .peer_deaf_after = 9600};
    constexpr SampleTime kWaits = kTiming.my_deaf_after + kTiming.peer_deaf_after +
                                  2 * wire::kReplyGuard + wire::kMaxAnswerLateness;
    const auto slots = [&](SampleTime turn) {
        link::ArqSender arq(1);
        arq.push({.offset = 0, .bytes = {1, 2}});
        const link::SenderRungs rungs{
            .first = RungCode{4},
            .capacity = {},
            .tail = {.burst = [](RungCode,
                                 std::size_t n) { return kMember * static_cast<SampleTime>(n); },
                     .ack = [turn](RungCode) { return turn - kWaits; },
                     .floor = [](RungCode, std::size_t, bool brief) { return brief ? 1U : 2U; }}};
        link::SenderTurns turns(arq, kTiming, rungs, [](RungCode) { return std::size_t{13}; }, 0);
        turns.nameFirstChirp(true);
        const auto plan = turns.next(0);
        return plan ? plan->seqs.size() : 0;
    };
    // 0.09 x (9.6 + 2) members pays for the copy; 0.09 x (9.6 + 1) would not.
    CHECK(slots(960'000) == 2);
    CHECK(slots(900'000) == 1);
}
