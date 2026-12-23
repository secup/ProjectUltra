// The tail (docs/design/link.md, The tail): the chance a tail loses a piece in every copy, exact
// for the two-state loss chain; the slots that weigh it against a burst's air; the member losses
// the sender counts; and the sender's tail burst, its answer searched from both ends.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/link_fixture.hpp"
#include "link/tail.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "wire/ack_word.hpp"

using namespace ultra;
using namespace link_fixture;
using link::ArqSender;
using link::LossChain;

namespace {

// A wideband OFDM burst's air at n members (anchor, descriptor, tail and n members), and its ACK.
constexpr SampleTime wideBurst(std::size_t n) {
    return 69'740 + 61'056 * static_cast<SampleTime>(n);
}
constexpr SampleTime kRound = 2'000'000;  // another round, of the order of the real one

bool near(double a, double b) {
    return std::abs(a - b) <= 1e-12 * std::max(1.0, std::abs(b));
}

ArqSender queued(int frames) {
    ArqSender arq(1);
    for (int n = 0; n < frames; ++n)
        arq.push(payloadOf(n));
    return arq;
}

link::SenderRungs withTail(RungCode first) {
    return {.first = first,
            .capacity = {},
            .tail = {.burst = [](RungCode, std::size_t n) { return wideBurst(n); },
                     .ack = [](RungCode) { return kAckSamples; },
                     .floor = [](RungCode, std::size_t, bool) { return std::size_t{5}; }}};
}

// The fixture's rung 4 carries two stream bytes per frame. Its 13 slots take just under a
// million samples, leaving the rest of the turn for the ACK and the wait to key again.
link::SenderRungs wideRungs() {
    link::SenderRungs rungs = withTail(RungCode{4});
    rungs.capacity = capacityOf;
    return rungs;
}

constexpr link::DeliveryInputs kEstimate{.full_turn = 1'000'000, .member = {.loss = 0.25}};
// The retry adds both deaf times, two reply guards and the answer envelope to burst and ACK.
constexpr SampleTime kWait =
    kAckSamples + kA.my_deaf_after + kA.peer_deaf_after + SampleTime{2} * 480 + 72000;

// Loss probabilities in eighths. Give both transitions explicitly so the test does not
// reconstruct the chain from p and q. One bit per slot, low bit first, one means kept.
struct LossEighths {
    unsigned first;
    unsigned after_lost;
    unsigned after_kept;
};

std::uint64_t historyWeight(std::size_t kept, std::size_t slots, LossEighths loss) {
    std::uint64_t weight = 1;
    unsigned risk = loss.first;
    for (std::size_t slot = 0; slot < slots; ++slot) {
        const bool received = (kept & 1U) != 0;
        weight *= received ? 8 - risk : risk;
        risk = received ? loss.after_kept : loss.after_lost;
        kept >>= 1;
    }
    return weight;
}

// Fold whole rounds of copies onto the first, including a partial last round.
bool missesPiece(std::size_t kept, std::size_t due) {
    const auto all = (std::size_t{1} << due) - 1;
    std::size_t received = 0;
    for (; kept != 0; kept >>= due)
        received |= kept;
    return (received & all) != all;
}

}  // namespace

ULTRA_TEST(withoutCopiesEveryMemberMustSurviveTheChain) {
    // Half the first slots survive. After a success the chance of loss is 0.25.
    const double bad = link::tailLoss(16, 16, {.p = 0.5, .q = 0.75});
    CHECK(near(bad, 1.0 - 0.5 * std::pow(0.75, 15)));
    CHECK(link::tailLoss(16, 16, {.p = 0, .q = 0}) == 0);
    CHECK(link::tailLoss(16, 16, {.p = 1, .q = 1}) == 1);
}

ULTRA_TEST(theReceiverPricesTheSendersActualFirstTailAtItsOwnOdds) {
    const link::SenderRungs rungs = wideRungs();
    ArqSender arq = queued(3);
    link::SenderTurns sender(arq, kA, rungs, fixedWindow(13), 0);
    const auto plan = sender.next(0);
    const auto cost = link::deliveryCost(6, rungs, 13, kA, kEstimate);
    CHECK(cost.rounds == 1 && cost.last_slots == 5);
    CHECK(plan && plan->seqs.size() == cost.last_slots);
    // The receiver's loss would buy six slots. The sender's prior buys five, two copies
    // of each of the first two frames and just one of the third.
    constexpr SampleTime kRetry = wideBurst(5) + kWait;
    CHECK(link::tailSlots({.due = 3, .window = 13, .floor = 5}, {.p = 0.25, .q = 0.25}, wideBurst,
                          kRetry) == 6);
    const double failed = 1.0 - std::pow(1.0 - 0.25 * 0.25, 2) * 0.75;
    const double late = std::pow(0.25, 5) * (wideBurst(13) - wideBurst(5));  // lost whole
    CHECK(near(cost.samples, wideBurst(5) + failed * kRetry + late));
}

ULTRA_TEST(onlyBurstsBeforeTheLastPayTheWaitForTheNextTurn) {
    const link::SenderRungs rungs = wideRungs();
    const auto cost = [&](std::size_t bytes) {
        return link::deliveryCost(bytes, rungs, 13, kA, kEstimate);
    };
    const double resend = (1.0 - std::pow(0.75, 13)) * (wideBurst(5) + kWait);
    const auto one = cost(26);
    CHECK(one.rounds == 1 && one.last_slots == 13);
    CHECK(near(one.samples, wideBurst(13) + resend));
    const auto two = cost(52);
    CHECK(two.rounds == 2 && two.last_slots == 13);
    CHECK(near(two.samples, kEstimate.full_turn + resend + one.samples));
    // The next byte's turn: its one frame five times, waiting for W's end if all are lost.
    const auto three = cost(53);
    CHECK(three.rounds == 3 && three.last_slots == 5);
    const double last = wideBurst(5) + std::pow(0.25, 5) * (wideBurst(13) + kWait);
    CHECK(near(three.samples, 2 * (kEstimate.full_turn + resend) + last));
}

ULTRA_TEST(aCapBelowTheTailFloorAlsoCapsTheRetryCost) {
    const link::SenderRungs rungs = wideRungs();
    const auto cost = link::deliveryCost(4, rungs, 3, kA, kEstimate);
    CHECK(cost.rounds == 1 && cost.last_slots == 3);
    const double failed = 1.0 - (1.0 - 0.25 * 0.25) * 0.75;
    CHECK(near(cost.samples, wideBurst(3) + failed * (wideBurst(3) + kWait)));
    ArqSender arq = queued(2);
    link::SenderTurns sender(arq, kA, rungs, fixedWindow(3), 0);
    const auto plan = sender.next(0);
    CHECK(plan && plan->seqs.size() == cost.last_slots);
}

ULTRA_TEST(aRobustReferenceKeepsItsWholeWindowEvenForOneLastByte) {
    for (const RungCode rung : {kRung1, kRung2, kRung3}) {
        const std::size_t window = windowOf(rung);
        const link::SenderRungs rungs{
            .first = rung,
            .capacity = [](RungCode) { return std::size_t{50}; },
            .tail = {.burst = [](RungCode r, std::size_t) { return lengthOf(r); },
                     .ack = [](RungCode) { return kAckSamples; },
                     .floor = [](RungCode r, std::size_t, bool) { return windowOf(r); }}};
        const auto cost = link::deliveryCost(50 * window + 1, rungs, window, kA, kEstimate);
        CHECK(cost.rounds == 2 && cost.last_slots == window);
        const double air = static_cast<double>(lengthOf(rung));
        const double missed = 1.0 - std::pow(0.75, window) + std::pow(0.25, window);
        CHECK(near(cost.samples, kEstimate.full_turn + air + missed * (air + kWait)));
    }
}

ULTRA_TEST(tailLossMatchesEveryHistoryAcrossTheWholeWindow) {
    // The common denominator is 8^slots, so even sums over all histories are exact.
    static_assert(3 * link::kMaxWindow <= std::numeric_limits<double>::digits);
    constexpr std::array<LossEighths, 8> kChains{{
        {2, 2, 2},  // independent
        {2, 5, 1},  // occasional fades
        {6, 7, 3},  // persistent fades
        {4, 1, 7},  // a loss favours a success next
        {4, 0, 8},  // strict alternation
        {4, 8, 0},  // the first slot decides the whole burst
        {0, 0, 0},  // clear
        {8, 8, 8},  // total loss
    }};
    for (const auto loss : kChains) {
        const LossChain chain{.p = loss.first / 8.0, .q = loss.after_lost / 8.0};
        for (std::size_t slots = 1; slots <= link::kMaxWindow; ++slots) {
            std::array<std::uint64_t, link::kMaxWindow + 1> failed{};
            for (std::size_t kept = 0; kept < (std::size_t{1} << slots); ++kept) {
                const auto weight = historyWeight(kept, slots, loss);
                if (weight == 0) continue;
                for (std::size_t due = 1; due <= slots; ++due)
                    failed[due] += missesPiece(kept, due) ? weight : 0;
            }
            const double total = static_cast<double>(std::uint64_t{1} << (3 * slots));
            for (std::size_t due = 1; due <= slots; ++due)
                CHECK(link::tailLoss(due, slots, chain) ==
                      static_cast<double>(failed[due]) / total);
        }
    }
}

// Independent losses: a piece lost in all c copies is p^c, and two pieces fail apart.
ULTRA_TEST(independentLossesMultiplyPerCopy) {
    const LossChain flat{.p = 0.2, .q = 0.2};
    CHECK(near(link::tailLoss(1, 5, flat), std::pow(0.2, 5)));
    // Two pieces in five slots: three copies of the first, two of the second.
    CHECK(near(link::tailLoss(2, 5, flat), 1.0 - (1.0 - std::pow(0.2, 3)) * (1.0 - 0.04)));
    CHECK(near(link::tailLoss(3, 3, flat), 1.0 - std::pow(0.8, 3)));
}

// A fade spans neighbouring members: one piece's adjacent copies are all lost with p q^(c-1)
// (the chain's), forty times the independent figure at the losses measured on ITU Good (p 0.34,
// q 0.85).
ULTRA_TEST(aFadeCostsAdjacentCopiesTogether) {
    const LossChain good{.p = 0.34, .q = 0.85};
    CHECK(near(link::tailLoss(1, 5, good), 0.34 * std::pow(0.85, 4)));
    CHECK(link::tailLoss(1, 5, good) > 30.0 * std::pow(0.34, 5));
    // Round-robin puts a piece's copies two apart: P(lost two later | lost) = p + (1-p) l^2,
    // l = (q - p) / (1 - p).
    const double l = (0.85 - 0.34) / (1.0 - 0.34);
    const double two_apart = 0.34 + (1.0 - 0.34) * l * l;
    const double one = 0.34 * two_apart * two_apart;  // piece 0 in slots 0, 2, 4
    const double other = 0.34 * two_apart;            // piece 1 in slots 1, 3
    CHECK(link::tailLoss(2, 5, good) <= one + other);
    CHECK(link::tailLoss(2, 5, good) >= std::max(one, other));
}

// What the rule buys, against a round of 2 M samples: at the operating point one piece rides the
// floor, three get two copies each (one with a single copy is lost 1 time in 10), and seven fill
// the window. A fade that spans members costs adjacent copies together, so where independent
// losses at the same p stay at the floor, a costlier round buys the fading tail more copies.
ULTRA_TEST(theTailBuysCopiesWhereTheyPayForThemselves) {
    const LossChain prior{.p = 0.1, .q = 0.1};
    CHECK(link::tailSlots({.due = 1, .window = 13, .floor = 5}, prior, wideBurst, kRound) == 5);
    CHECK(link::tailSlots({.due = 3, .window = 13, .floor = 5}, prior, wideBurst, kRound) == 6);
    CHECK(link::tailSlots({.due = 5, .window = 13, .floor = 5}, prior, wideBurst, kRound) == 10);
    CHECK(link::tailSlots({.due = 7, .window = 13, .floor = 5}, prior, wideBurst, kRound) == 13);
    const LossChain good{.p = 0.34, .q = 0.85};
    const LossChain flat{.p = 0.34, .q = 0.34};
    CHECK(link::tailSlots({.due = 1, .window = 13, .floor = 5}, good, wideBurst, kRound) == 5);
    CHECK(link::tailSlots({.due = 1, .window = 13, .floor = 5}, good, wideBurst, 5 * kRound / 2) ==
          10);
    CHECK(link::tailSlots({.due = 1, .window = 13, .floor = 5}, flat, wideBurst, 5 * kRound / 2) ==
          5);
    // A floor above the window is the window.
    CHECK(link::tailSlots({.due = 1, .window = 3, .floor = 5}, prior, wideBurst, kRound) == 3);
}

// The sender's measured chain: members sent once, lost when the answer still names them, and
// neighbouring pairs; copied members say nothing. The prior is the operating point's, weight W.
ULTRA_TEST(memberLossesCountOnlyMembersSentOnce) {
    link::MemberLoss loss;
    LossChain c = loss.chain(13);
    CHECK(near(c.p, 0.1) && near(c.q, 0.1));
    // Slots: kept, lost, lost, (copied), lost.
    loss.count({true, true, true, false, true}, {false, true, true, false, true});
    c = loss.chain(10);
    CHECK(near(c.p, (3.0 + 1.0) / (4.0 + 10.0)));
    CHECK(near(c.q, (1.0 + 1.0) / (1.0 + 10.0)));  // one lost->lost pair; slot 4's is unknown
}

// ARQ's tail: due frames once every frame owed fits the reach; the burst filled to the slots.
ULTRA_TEST(theTailIsWhereEveryFrameOwedFitsTheReach) {
    ArqSender many = queued(20);
    many.setWindow(13);
    CHECK(!many.tailDue().has_value());
    ArqSender few = queued(3);
    few.setWindow(13);
    CHECK(few.tailDue() == std::optional<std::size_t>(3));
    const std::vector<std::uint16_t> burst = few.nextBurst(5);
    CHECK((burst == std::vector<std::uint16_t>{0, 1, 2, 0, 1}));
    CHECK(few.owes(0) && few.owes(2) && !few.owes(3));
}

// The sender's tail burst: five slots, not thirteen, its answer searched from its own end and
// from where thirteen would have ended; a miss frees the peer only past the later window.
ULTRA_TEST(aTailBurstsAnswerIsSearchedFromBothEnds) {
    ArqSender arq = queued(3);
    link::SenderTurns turns(arq, kA, withTail(kRung3), fixedWindow(13), 0);
    const std::optional<link::BurstPlan> plan = turns.next(0);
    CHECK(plan && plan->seqs.size() == 5);
    const SampleTime end = 1'000'000;
    const SampleTime w_end = end + wideBurst(13) - wideBurst(5);
    const link::ReplyWindow early = turns.sent(end, w_end);
    CHECK(early.earliest == link::replyWindow(end, kA.my_deaf_after).earliest);
    const std::optional<link::ReplyWindow> late = turns.lateWindow();
    CHECK(late.has_value());
    if (!late) return;
    CHECK(late->latest == link::replyWindow(w_end, kA.my_deaf_after).latest);
    turns.missed(kAckSamples);
    CHECK(turns.peerFreeAt() == link::afterLatestAnswer(*late, kAckSamples, kA.peer_deaf_after));
}

// Without tail costs every burst fills its W slots, as before.
ULTRA_TEST(withoutTailCostsEveryBurstFillsItsWindow) {
    ArqSender arq = queued(3);
    link::SenderTurns turns(arq, kA, {kRung3}, fixedWindow(13), 0);
    const std::optional<link::BurstPlan> plan = turns.next(0);
    CHECK(plan && plan->seqs.size() == 13);
}

// The loss counts read only members whose air the answer settles.
namespace {

wire::AckWord ackAt(std::uint16_t next, std::uint8_t epoch) {
    return {.type = wire::AckType::Ack,
            .group = static_cast<std::uint8_t>(next & 0x3F),
            .frame_mask = 0,
            .rung = kNoRung,
            .drive = wire::DriveAdvice::Hold,
            .move_epoch = epoch};
}

// One burst of `turns` on the air whole, its end at `end`.
std::vector<std::uint16_t> sendOne(link::SenderTurns& turns, SampleTime end) {
    const std::optional<link::BurstPlan> plan = turns.next(0);
    if (!plan) return {};
    turns.sent(end);
    return plan->seqs;
}

bool atPrior(const link::SenderTurns& turns) {
    const LossChain c = turns.memberLoss().chain(13);
    return near(c.p, 0.1) && near(c.q, 0.1);
}

}  // namespace

// The queue holds unsent frames with the same wire seqs as the first burst. Only the hole in the
// current window counts as lost, even after the ACK retires the frames before it.
ULTRA_TEST(queuedFramesBeyondASeqWrapDoNotCountAsMemberLosses) {
    constexpr int kSeqs = 1 << 16;
    ArqSender arq = queued(kSeqs + 13);
    link::SenderTurns turns(arq, kA, wideRungs(), fixedWindow(13), 0);
    link::ArqReceiver peer;
    const auto burst = sendOne(turns, 1'000'000);
    CHECK(burst.size() == 13);
    for (const auto seq : burst)
        if (seq != 11) CHECK(peer.receive(seq, arq.piece(seq)));
    CHECK(turns.acked(peer.ack(kNoRung, wire::DriveAdvice::Hold), 1'500'000));
    CHECK(arq.base() == 11);
    CHECK(!arq.owes(0) && !arq.owes(10));  // retired
    CHECK(arq.owes(11) && !arq.owes(12));  // a hole, then a selective ACK
    CHECK(!arq.owes(13));                  // unsent
    constexpr double kPrior = 13.0 * link::MemberLoss::kOperatingLoss;
    const LossChain loss = turns.memberLoss().chain(13);
    CHECK(near(loss.p, (1.0 + kPrior) / (13.0 + 13.0)));
    CHECK(near(loss.q, kPrior / (1.0 + 13.0)));  // the hole's neighbour arrived
}

// A retry after a missed answer: the answer that follows cannot tell which send it heard, so the
// retry's members count nothing; once it settles them, the next burst's count again.
ULTRA_TEST(aRetryAfterAMissedAnswerCountsNoMemberLoss) {
    ArqSender arq = queued(20);
    link::SenderTurns turns(arq, kA, withTail(kRung3), fixedWindow(13), 0);
    CHECK(sendOne(turns, 1'000'000).size() == 13);
    turns.missed(kAckSamples);
    const std::vector<std::uint16_t> retry = sendOne(turns, 4'000'000);
    CHECK(retry.size() == 13 && retry.front() == 0);
    CHECK(turns.acked(ackAt(5, 0), 4'500'000));  // eight still owed: lost twice, or once?
    CHECK(atPrior(turns));
    CHECK(!sendOne(turns, 8'000'000).empty());
    CHECK(turns.acked(ackAt(18, 0), 8'500'000));
    CHECK(turns.memberLoss().chain(13).p < 0.1);  // settled: members kept count again
}

// A burst cut short on the air: which members went out is unknown, so its answer counts none.
ULTRA_TEST(aBurstAiredInPartCountsNoMemberLoss) {
    ArqSender arq = queued(20);
    link::SenderTurns turns(arq, kA, withTail(kRung3), fixedWindow(13), 0);
    const std::optional<link::BurstPlan> plan = turns.next(0);
    CHECK(plan && plan->seqs.size() == 13);
    turns.partlyAired();
    turns.sent(1'000'000);
    CHECK(turns.acked(ackAt(5, 0), 1'500'000));
    CHECK(atPrior(turns));
}

// After a re-cut, an answer in the earlier epoch cannot name the new epoch's seqs (their members
// may be staged at the receiver): it counts none of them lost.
ULTRA_TEST(anAnswerInAnotherEpochCountsNoMemberLoss) {
    ArqSender arq(1);
    queueFile(arq, RungCode{5});
    link::SenderRungs rungs = withTail(RungCode{5});
    rungs.capacity = capacityOf;
    link::SenderTurns turns(arq, kA, std::move(rungs), fixedWindow(13), 0);
    // Two unheard windows step the sender down to rung 4, of another capacity: a re-cut.
    CHECK(sendOne(turns, 1'000'000).size() == 13);
    turns.missed(kAckSamples);
    CHECK(sendOne(turns, 4'000'000).size() == 13);
    turns.missed(kAckSamples);
    CHECK(turns.rung() == RungCode{4} && arq.epoch() == 1);
    const std::vector<std::uint16_t> fresh = sendOne(turns, 8'000'000);
    CHECK(fresh.size() == 13 && fresh.front() == 13);
    CHECK(turns.acked(ackAt(13, 0), 8'500'000));  // epoch 0 whole; epoch 1's members staged
    CHECK(atPrior(turns));
}
