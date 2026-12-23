// A failed DATA member's soft bits joined with its resend's (docs/design/rx.md, An OFDM member's
// copies).
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <utility>
#include <vector>

#include "base/arq_limits.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/copy_combiner.hpp"
#include "rx/member_copies.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/prior_pool.hpp"

namespace ultra::rx {

namespace {

constexpr RungCode kRung{5};
constexpr SampleTime kEnd = 4800;  // of a burst whose verdict is open
constexpr std::size_t kMembers = 4;
constexpr auto kOrder = sync::ChirpOrder::UpDown;
constexpr double kUnderDb = 4.0;  // rung 5 on AWGN, below its decode threshold

// +-`level` soft bits, their signs a codeword's stand-in drawn from `word`; every `wrong`-th one
// against it.
std::vector<float> softWord(std::uint32_t word, float level, std::size_t wrong) {
    std::vector<float> llrs(2592);
    std::uint32_t state = word;
    for (std::size_t i = 0; i < llrs.size(); ++i) {
        state = state * 1664525U + 1013904223U;
        const float bit = (state >> 31U) != 0 ? -level : level;
        llrs[i] = i % wrong == wrong - 1 ? -bit : bit;
    }
    return llrs;
}

struct Hearing {
    std::size_t decoded = 0;
    std::vector<RxEvent> events;
    std::optional<OfdmBurstReader> open;  // its verdict still to come
};

enum class Verdict : std::uint8_t { Won, Dropped, Open };

// The burst sent through its own noise from stream sample `at`, its reader on the call's `pool`: a
// reading that won closes it, as the receiver does with the one it keeps.
Hearing hear(const burst_test::Burst& sent, std::uint64_t seed,
             const std::shared_ptr<PriorPool>& pool, Verdict verdict = Verdict::Won,
             SampleTime at = 0) {
    const auto& g = phy::kWideOfdm;
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = kUnderDb, .dial_offset_hz = 7.3, .seed = seed});
    std::vector<dsp::Complex> analytic(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, analytic);
    const auto decoder = prepareOfdmBurst(burst_test::expect(g, kOrder, kMembers).ofdm_burst,
                                          sync::ofdmChirp(g), pool);
    CHECK(decoder != nullptr);
    Hearing result;
    if (!decoder) return result;
    const sync::ChirpDetection chirp{
        .start = at + static_cast<SampleTime>(sent.anchor + heard.delay),
        .start_fraction = 0.0,
        .cfo_hz = 7.3,
        .strength = 1.0,
        .order = kOrder};
    OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = chirp}, {}, filter.delaySamples());
    while (auto event = reader.next(analytic, static_cast<std::size_t>(at), true)) {
        if (event->kind == RxEventKind::FrameDecoded) {
            CHECK(event->info == sent.blocks[event->member]);
            ++result.decoded;
        }
        result.events.push_back(std::move(*event));
    }
    if (verdict == Verdict::Won) reader.close();
    if (verdict == Verdict::Open) result.open = std::move(reader);
    return result;
}

std::shared_ptr<PriorPool> newPool() {
    return std::make_shared<PriorPool>(PriorPath{{1}, {2}, phy::kWideOfdm.carriers});
}

// The call's channel evidence as `pool` holds it, without its copies.
std::shared_ptr<PriorPool> withoutCopies(const PriorPool& pool) {
    auto same = std::make_shared<PriorPool>(pool);
    same->copies() = {};
    return same;
}

BurstCopies failing(const MemberCopies& call, std::vector<float> llrs, FrameCut cut = {kRung, {}}) {
    BurstCopies burst(call, cut, 0);
    burst.failed(std::move(llrs));
    return burst;
}

bool joins(const MemberCopies& call, FrameCut cut, std::span<const float> llrs,
           SampleTime start = 0) {
    return BurstCopies(call, cut, start).join(llrs).has_value();
}

}  // namespace

// Copies of one word at one rung join and add; another word and another rung do not.
ULTRA_TEST(onlyTheSameWordAtTheSameRungJoins) {
    MemberCopies copies;
    const auto first = softWord(1, 0.5F, 3);
    const auto again = softWord(1, 0.75F, 4);
    CHECK(!joins(copies, {kRung, {}}, again));
    copies.close(false, failing(copies, first));
    copies.close(false, failing(copies, softWord(2, 0.5F, 3)));
    const auto joined = BurstCopies(copies, {kRung, {}}, 0).join(again);
    CHECK(joined.has_value());
    if (joined) {
        CHECK(joined->copies == 2);
        for (std::size_t i = 0; i < again.size(); ++i)
            CHECK(joined->llrs[i] == again[i] + first[i]);
    }
    CHECK(!joins(copies, {kRung, {}}, softWord(3, 0.75F, 4)));
    CHECK(!joins(copies, {RungCode{6}, {}}, again));
}

// A burst's own failed members join within it, and reach the call only when it closes.
ULTRA_TEST(aBurstKeepsItsOwnFailuresUntilItCloses) {
    MemberCopies copies;
    BurstCopies burst = failing(copies, softWord(1, 0.5F, 3));
    CHECK(burst.join(softWord(1, 0.75F, 4)).has_value());
    CHECK(copies.size() == 0);
    copies.close(true, std::move(burst));
    CHECK(copies.size() == 1);
}

// A decoded frame drops the copies proven to be it. One too weak to tell stays, though its few
// soft bits agree with the frame's.
ULTRA_TEST(onlyAProvenCopyIsDropped) {
    MemberCopies copies;
    std::vector<float> weak(2592, 0.0F);
    const auto word = softWord(1, 32.0F, 2593);
    for (std::size_t i = 0; i < 16; ++i)
        weak[i] = word[i] > 0.0F ? 0.1F : -0.1F;
    copies.close(true, failing(copies, softWord(1, 1.0F, 8)));
    copies.close(true, failing(copies, weak));
    CHECK(copies.size() == 2);
    BurstCopies burst(copies, {kRung, {}}, 0);
    burst.decoded(word, 0.75);
    copies.close(true, std::move(burst));
    CHECK(copies.size() == 1);
}

ULTRA_TEST(theOldestCopyMakesRoom) {
    MemberCopies copies;
    for (std::uint32_t word = 1; word <= MemberCopies::kCapacity + 1; ++word)
        copies.close(false, failing(copies, softWord(word, 0.5F, 3)));
    CHECK(copies.size() == MemberCopies::kCapacity);
    CHECK(!joins(copies, {kRung, {}}, softWord(1, 0.5F, 3)));
    CHECK(joins(copies, {kRung, {}}, softWord(2, 0.5F, 3)));
}

// Only proven bursts age a copy: it goes at the last one its frame could have been sent in, or at
// the first one read at another rung.
ULTRA_TEST(aCopyGoesWithItsLastSendOrItsRung) {
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    copies.close(true, failing(copies, word));
    for (int sends = 2; sends < kMaxSends; ++sends) {
        copies.close(true, BurstCopies(copies, {kRung, {}}, 0));
        copies.close(false, BurstCopies(copies, {RungCode{6}, {}}, 0));
    }
    CHECK(copies.size() == 1);
    copies.close(true, BurstCopies(copies, {kRung, {}}, 0));
    CHECK(copies.size() == 0);
    copies.close(true, failing(copies, word));
    copies.close(true, BurstCopies(copies, {RungCode{6}, {}}, 0));
    CHECK(copies.size() == 0);
}

// A re-cut keeps the rung but takes a new epoch: its frames are other codewords. A lost descriptor
// names no epoch, so its burst joins either.
ULTRA_TEST(aCopyOfAnEarlierEpochDoesNotJoin) {
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    copies.close(true, failing(copies, word, {kRung, std::uint8_t{1}}));
    CHECK(joins(copies, {kRung, std::uint8_t{1}}, word));
    CHECK(joins(copies, {kRung, {}}, word));
    CHECK(!joins(copies, {kRung, std::uint8_t{2}}, word));
    copies.close(false, BurstCopies(copies, {kRung, std::uint8_t{2}}, 0));
    CHECK(copies.size() == 1);
    copies.close(true, BurstCopies(copies, {kRung, std::uint8_t{2}}, 0));
    CHECK(copies.size() == 0);
}

// A copy whose burst never named its epoch may be of any: the first burst that names one tries it,
// and proven, ends it.
ULTRA_TEST(aCopyOfNoEpochEndsAtTheFirstNamedOne) {
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    copies.close(true, failing(copies, word));
    CHECK(joins(copies, {kRung, std::uint8_t{2}}, word));
    copies.close(true, BurstCopies(copies, {kRung, {}}, 0));
    CHECK(copies.size() == 1);
    copies.close(true, BurstCopies(copies, {kRung, std::uint8_t{2}}, 0));
    CHECK(copies.size() == 0);
}

// Two members' soft bits sharing one faint pattern are no copies, whatever their z (4 here, on 16
// bits). The floor is on M, 16 t^4, at 1.93: a pair just over it joins, one just under does not.
ULTRA_TEST(aFaintSharedPatternIsNoCopy) {
    const auto sharing = [](double m) {
        std::vector<float> llrs(5184, 0.0F);
        const double t = std::pow(m / 16.0, 0.25);
        std::fill_n(llrs.begin(), 16, static_cast<float>(2.0 * std::atanh(t)));
        return llrs;
    };
    const MemberCopies copies;
    const auto under = sharing(1.92);
    const auto over = sharing(1.94);
    const SoftSigns signs(under);
    CHECK(sameCodeword(signs, signs, CopyCombiner::kUnrelated) && !sameMember(signs, signs));
    BurstCopies burst(copies, {kRung, std::uint8_t{1}}, 0);
    burst.failed(under);
    CHECK(!burst.join(under));
    // The pair of one under and one over is under it too: only the held copy over it is added.
    burst.failed(over);
    const auto joined = burst.join(over);
    CHECK(joined.has_value());
    if (joined) CHECK(joined->copies == 2 && joined->llrs[0] == over[0] + over[0]);
}

// A reading open when the call's copies were cleared brings none back, joins none held since and
// ends none of them.
ULTRA_TEST(aReadingFromBeforeAClearLeavesTheCopiesAlone) {
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    BurstCopies open(copies, {kRung, std::uint8_t{1}}, 0);
    open.failed(softWord(2, 0.5F, 4));
    copies.clear();
    copies.close(true, std::move(open));
    CHECK(copies.size() == 0);
    BurstCopies late(copies, {kRung, std::uint8_t{2}}, 0);
    copies.clear();
    copies.close(true, failing(copies, word));
    CHECK(copies.size() == 1);
    CHECK(!late.join(word));
    copies.close(true, std::move(late));
    CHECK(copies.size() == 1);
}

// A burst read to its end whose verdict is open serves only a burst after it: another reading of
// its own samples joins none. Its win confirms the copies.
ULTRA_TEST(anOpenBurstsCopiesServeOnlyLaterBursts) {
    constexpr FrameCut kCut{kRung, {}};
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    BurstCopies open = failing(copies, word);
    copies.offer(open, kEnd);
    CHECK(!joins(copies, kCut, word, kEnd - 1));
    CHECK(joins(copies, kCut, word, kEnd));
    copies.close(false, std::move(open));
    CHECK(copies.size() == 1);
    CHECK(joins(copies, kCut, word));
}

// Two bursts lost in a row each count once in the third, and either goes alone.
ULTRA_TEST(twoOpenBurstsCountOnceEach) {
    MemberCopies copies;
    const auto word = softWord(1, 0.5F, 3);
    std::optional first = failing(copies, word);
    copies.offer(*first, 100);
    BurstCopies second = failing(copies, word);
    copies.offer(second, 200);
    const BurstCopies third(copies, {kRung, {}}, 200);
    const auto joined = [&] { return third.join(word).value_or(JoinedMember{}).copies; };
    CHECK(joined() == 3);
    first.reset();
    CHECK(joined() == 2);
}

// A reading dropped for another takes back what it offered, and it never pushed a copy out.
ULTRA_TEST(aDroppedReadingTakesItsCopiesBack) {
    MemberCopies copies;
    for (std::uint32_t word = 1; word <= MemberCopies::kCapacity; ++word)
        copies.close(false, failing(copies, softWord(word, 0.5F, 3)));
    const auto last = softWord(MemberCopies::kCapacity + 1, 0.5F, 3);
    {
        BurstCopies open = failing(copies, last);
        copies.offer(open, kEnd);
        copies.close(false, BurstCopies(copies, {kRung, {}}, 0));
        CHECK(copies.size() == MemberCopies::kCapacity + 1);
    }
    CHECK(copies.size() == MemberCopies::kCapacity);
    CHECK(!joins(copies, {kRung, {}}, last, kEnd));
    CHECK(joins(copies, {kRung, {}}, softWord(1, 0.5F, 3)));
}

// The resend that decodes before the first burst's verdict ends its copy too.
ULTRA_TEST(aDecodedResendEndsAnOpenBurstsCopy) {
    MemberCopies copies;
    BurstCopies open = failing(copies, softWord(1, 1.0F, 8));
    copies.offer(open, kEnd);
    BurstCopies resend(copies, {kRung, std::uint8_t{1}}, kEnd);
    resend.decoded(softWord(1, 32.0F, 2593), 0.75);
    copies.close(true, std::move(resend));
    copies.close(false, std::move(open));
    CHECK(copies.size() == 0);
}

// A repeated tail sends its frames again within the burst: two failures and the join that decodes
// leave nothing held, and a repeat that fails after its frame decoded is not kept.
ULTRA_TEST(aDecodedRepeatLeavesNoCopyOfItsBurst) {
    MemberCopies copies;
    BurstCopies burst(copies, {kRung, std::uint8_t{1}}, 0);
    burst.failed(softWord(1, 1.0F, 8));
    burst.failed(softWord(2, 1.0F, 8));
    const auto joined = burst.join(softWord(1, 1.0F, 9));
    CHECK(joined && joined->copies == 2);
    burst.decoded(softWord(1, 32.0F, 2593), 0.75);
    burst.failed(softWord(1, 1.0F, 7));
    copies.close(true, std::move(burst));
    CHECK(copies.size() == 1);
    CHECK(joins(copies, {kRung, std::uint8_t{1}}, softWord(2, 1.0F, 8)));
}

// Under a member's own threshold every send fails alone, on the call's channel evidence too, and
// the second decodes with the first: the sum has 3 dB more. A reading that did not win leaves the
// call no copy.
ULTRA_TEST(aResendDecodesWithItsFailedCopy) {
    const auto sent = burst_test::render(phy::kWideOfdm, kOrder, kMembers);
    std::size_t alone = 0;
    std::size_t joined = 0;
    for (std::uint64_t seed = 52021; seed <= 52024; ++seed) {
        const auto pool = newPool();
        alone += hear(sent, seed, pool, Verdict::Dropped).decoded;
        CHECK(pool->copies().size() == 0);
        alone += hear(sent, seed, pool).decoded;
        CHECK(pool->copies().size() == kMembers);
        alone += hear(sent, seed + 100, withoutCopies(*pool)).decoded;
        joined += hear(sent, seed + 100, pool).decoded;
        CHECK(pool->copies().size() < kMembers);
    }
    CHECK(alone == 0);
    CHECK(joined >= 15);
}

// The resend that comes before the first burst's verdict decodes with its copies, not alone, and
// not with those of a reading dropped before it.
ULTRA_TEST(aResendDecodesWithAnOpenBurstsCopies) {
    const auto sent = burst_test::render(phy::kWideOfdm, kOrder, kMembers);
    std::size_t joined = 0;
    for (std::uint64_t seed = 52021; seed <= 52024; ++seed) {
        const auto pool = newPool();
        Hearing first = hear(sent, seed, pool, Verdict::Open);
        CHECK(first.decoded == 0 && pool->copies().size() == kMembers);
        const auto again = [&](const std::shared_ptr<PriorPool>& with) {
            return hear(sent, seed + 100, with, Verdict::Dropped, samplesFromSeconds(20.0)).decoded;
        };
        CHECK(again(withoutCopies(*pool)) == 0);
        joined += again(pool);
        first.open.reset();
        CHECK(again(pool) == 0);
    }
    CHECK(joined >= 15);
}

// The sum confirms the payload, not where its sender stands: a burst decoded by joins alone, its
// descriptor lost, leaves a certified CFO as it was and reports no CFO span.
ULTRA_TEST(aJoinTeachesNoCfo) {
    const auto elsewhere =
        burst_test::render(phy::kWideOfdm, kOrder, kMembers,
                           {.descriptor = wire::ControlFrame{
                                0, {3}, {4}, burst_test::announce(kMembers, kRung).body}});
    const auto pool = newPool();
    pool->cfo().chirp(7.0, 5.0, 0);
    pool->cfo().accepted(
        std::vector<sync::CfoReading>{{.read_hz = 7.0, .measured_hz = 7.0, .sigma_hz = 0.05}}, 0);
    const auto before = pool->cfo().prior(samplesFromSeconds(1.0));
    CHECK(before && before->certified);
    CHECK(hear(elsewhere, 52021, pool).decoded == 0);
    const Hearing again = hear(elsewhere, 52121, pool);
    CHECK(again.events.front().kind == RxEventKind::DescriptorLost);
    CHECK(again.decoded > 0);
    for (const RxEvent& event : again.events) {
        if (event.kind != RxEventKind::FrameDecoded) continue;
        CHECK(event.copies == 2);
        CHECK(std::isnan(event.evidence.cfo_span_hz));
    }
    const auto after = pool->cfo().prior(samplesFromSeconds(1.0));
    CHECK(after && after->certified);
    if (before && after) CHECK(after->hz == before->hz && after->bound_hz == before->bound_hz);
}

}  // namespace ultra::rx
