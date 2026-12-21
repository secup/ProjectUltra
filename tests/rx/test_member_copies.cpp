// A failed DATA member's soft bits joined with its resend's (docs/design/rx.md, An OFDM member's
// copies).
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/member_copies.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/prior_pool.hpp"

namespace ultra::rx {

namespace {

constexpr RungCode kRung{5};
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

// The members decoded of the burst sent through its own noise, its reader on the call's `pool`.
std::size_t hear(const burst_test::Burst& sent, std::uint64_t seed, double snr_db,
                 const std::shared_ptr<PriorPool>& pool) {
    const auto& g = phy::kWideOfdm;
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = snr_db, .dial_offset_hz = 7.3, .seed = seed});
    std::vector<dsp::Complex> analytic(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, analytic);
    const auto decoder = prepareOfdmBurst(burst_test::expect(g, kOrder, kMembers).ofdm_burst,
                                          sync::ofdmChirp(g), pool);
    CHECK(decoder != nullptr);
    std::size_t decoded = 0;
    if (!decoder) return 0;
    const sync::ChirpDetection chirp{.start = static_cast<SampleTime>(sent.anchor + heard.delay),
                                     .start_fraction = 0.0,
                                     .cfo_hz = 7.3,
                                     .strength = 1.0,
                                     .order = kOrder};
    OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = chirp}, {}, filter.delaySamples());
    while (const auto event = reader.next(analytic, 0, true)) {
        if (event->kind != RxEventKind::FrameDecoded) continue;
        CHECK(event->info == sent.blocks[event->member]);
        ++decoded;
    }
    return decoded;
}

std::shared_ptr<PriorPool> newPool() {
    return std::make_shared<PriorPool>(PriorPath{{1}, {2}, phy::kWideOfdm.carriers});
}

}  // namespace

// Copies of one word at one rung join and add; another word, another rung and a released word do
// not.
ULTRA_TEST(onlyTheSameWordAtTheSameRungJoins) {
    MemberCopies copies;
    const auto first = softWord(1, 0.5F, 3);
    const auto again = softWord(1, 0.75F, 4);
    CHECK(!copies.join(kRung, again));
    copies.hold(kRung, first);
    copies.hold(kRung, softWord(2, 0.5F, 3));
    const auto joined = copies.join(kRung, again);
    CHECK(joined.has_value());
    if (joined)
        for (std::size_t i = 0; i < again.size(); ++i)
            CHECK((*joined)[i] == again[i] + first[i]);
    CHECK(!copies.join(kRung, softWord(3, 0.75F, 4)));
    CHECK(!copies.join(RungCode{6}, again));
    copies.release(kRung, again);
    CHECK(copies.size() == 1 && !copies.join(kRung, again));
}

ULTRA_TEST(theOldestCopyMakesRoom) {
    MemberCopies copies;
    for (std::uint32_t word = 1; word <= MemberCopies::kCapacity + 1; ++word)
        copies.hold(kRung, softWord(word, 0.5F, 3));
    CHECK(copies.size() == MemberCopies::kCapacity);
    CHECK(!copies.join(kRung, softWord(1, 0.5F, 3)));
    CHECK(copies.join(kRung, softWord(2, 0.5F, 3)).has_value());
}

// Under a member's own threshold every send fails alone, and the second decodes with the first: the
// sum has 3 dB more.
ULTRA_TEST(aResendDecodesWithItsFailedCopy) {
    const auto sent = burst_test::render(phy::kWideOfdm, kOrder, kMembers);
    std::size_t alone = 0;
    std::size_t joined = 0;
    for (std::uint64_t seed = 52021; seed <= 52024; ++seed) {
        const auto pool = newPool();
        alone += hear(sent, seed, kUnderDb, pool);
        CHECK(pool->copies().size() > 0);
        alone += hear(sent, seed + 100, kUnderDb, newPool());
        joined += hear(sent, seed + 100, kUnderDb, pool);
    }
    CHECK(alone == 0);
    CHECK(joined >= 15);
}

}  // namespace ultra::rx
