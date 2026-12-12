#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "check.hpp"
#include "sim/card.hpp"

namespace ultra::sim {

namespace {

constexpr std::size_t kPeriod = 480;
// Samples ahead of a step its resampled audio rings into: the card resampler's half width and more.
constexpr std::size_t kRinging = 64;

// Keys every other period and plays full scale while keyed, silence otherwise.
class AlternatingPtt : public CardClient {
   public:
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        const bool ptt = count_++ % 2 == 1;
        for (float& sample : played)
            sample = ptt ? 1.0F : 0.0F;
        return ptt;
    }

   private:
    std::size_t count_ = 0;
};

// Whether the audio crosses half scale in direction `rising` between samples j - 1 and j for some
// j within 1.5 samples of `at`.
bool crossesNear(std::span<const PlayedSample> air, double at, bool rising) {
    const auto first = static_cast<std::size_t>(std::max(1.0, std::ceil(at - 1.5)));
    for (std::size_t j = first; static_cast<double>(j) <= at + 1.5 && j < air.size(); ++j) {
        const bool was_high = air[j - 1].audio >= 0.5F;
        const bool is_high = air[j].audio >= 0.5F;
        if (was_high != is_high && is_high == rising) return true;
    }
    return false;
}

// Whether the PTT edge before sample m lies within one sample of an audio crossing of half scale in
// the same direction: audio rising where the key goes on, falling where it goes off. An edge with
// no such crossing (missing or reversed audio) is not aligned.
bool edgeAligned(std::span<const PlayedSample> air, std::size_t m) {
    return crossesNear(air, static_cast<double>(m), air[m].ptt);
}

std::vector<PlayedSample> keyedEvery(std::size_t samples, std::size_t shift, float level) {
    std::vector<PlayedSample> air(samples);
    for (std::size_t i = 0; i < samples; ++i) {
        air[i].ptt = (i / kPeriod) % 2 == 1;
        air[i].audio = ((i + shift) / kPeriod) % 2 == 1 ? level : 0.0F;
    }
    return air;
}

}  // namespace

// The alignment check itself: silent audio, audio a few samples off its key, and audio keyed the
// opposite way are refused; audio exactly with its key passes.
ULTRA_TEST(edgeAlignmentRefusesMissingOrShiftedAudio) {
    const std::size_t samples = 8 * kPeriod;
    for (std::size_t m = kPeriod; m < samples; m += kPeriod) {
        CHECK(edgeAligned(keyedEvery(samples, 0, 1.0F), m));
        CHECK(!edgeAligned(keyedEvery(samples, 0, 0.0F), m));
        CHECK(!edgeAligned(keyedEvery(samples, 3, 1.0F), m));
        CHECK(!edgeAligned(keyedEvery(samples, kPeriod, 1.0F), m));
    }
}

// The PTT line stays with the audio it keys, on any clock: the card's resampler emits a period's
// last outputs only during the next call, and each still carries its own period's PTT. Every
// edge lies within one sample of where the audio crosses half scale, at 0 and +-100 ppm.
ULTRA_TEST(pttStaysWithItsAudioAtAnyClock) {
    for (const double ppm : {0.0, 100.0, -100.0}) {
        AlternatingPtt client;
        VirtualCard card({.clock_ppm = ppm, .period_samples = kPeriod}, client);
        const std::size_t blocks = 40;
        std::vector<PlayedSample> air(blocks * kPeriod);
        const std::vector<float> silence(kPeriod, 0.0F);
        for (std::size_t block = 0; block < blocks; ++block) {
            card.hear(silence);
            card.play(std::span(air).subspan(block * kPeriod, kPeriod));
        }
        std::size_t edges = 0;
        for (std::size_t m = 1; m < air.size(); ++m) {
            if (air[m].ptt == air[m - 1].ptt) continue;
            ++edges;
            CHECK(edgeAligned(air, m));
        }
        CHECK(edges >= blocks - 4);
    }
}

namespace {

struct Played {
    std::vector<PlayedSample> air;
    std::size_t periods;  // callbacks run by then
};

// What an alternating client's card puts on the air over 40 periods' worth of air blocks.
Played playedThrough(double ppm, std::size_t output_latency) {
    AlternatingPtt client;
    VirtualCard card(
        {.clock_ppm = ppm, .period_samples = kPeriod, .output_latency_samples = output_latency},
        client);
    CHECK(card.outputLatencySamples() == output_latency);
    const std::size_t blocks = 40;
    Played played{.air = std::vector<PlayedSample>(blocks * kPeriod), .periods = 0};
    const std::vector<float> silence(kPeriod, 0.0F);
    for (std::size_t block = 0; block < blocks; ++block) {
        card.hear(silence);
        card.play(std::span(played.air).subspan(block * kPeriod, kPeriod));
    }
    played.periods = card.periodsRun();
    return played;
}

// The PTT line of `buffered` is `unbuffered`'s sample for sample; the buffer's span is silent (up
// to the resampler's ringing); and each of unbuffered's key edges has buffered's audio crossing
// `shift` air samples later, within 1.5.
void checkAudioDelayedPttNot(const Played& unbuffered, const Played& buffered, double shift) {
    std::size_t ptt_differs = 0;
    for (std::size_t m = 0; m < buffered.air.size(); ++m)
        ptt_differs += buffered.air[m].ptt != unbuffered.air[m].ptt ? 1 : 0;
    CHECK(ptt_differs == 0);
    for (std::size_t m = 0; static_cast<double>(m) + kRinging < shift; ++m)
        CHECK(std::abs(buffered.air[m].audio) < 1e-3F);
    std::size_t edges = 0;
    const auto size = static_cast<double>(unbuffered.air.size());
    for (std::size_t m = 1; static_cast<double>(m) + shift + 2.0 < size; ++m) {
        if (unbuffered.air[m].ptt == unbuffered.air[m - 1].ptt) continue;
        ++edges;
        CHECK(crossesNear(buffered.air, static_cast<double>(m) + shift, unbuffered.air[m].ptt));
    }
    CHECK(edges >= 10);
}

}  // namespace

// The output buffer delays the audio, never the PTT: a callback's PTT (CAT, RTS) leaves when the
// callback runs. With output_latency L the PTT line is the unbuffered card's sample for sample, the
// buffer's span is silent, and each key edge's audio crossing comes L card samples later
// (L / (1 + ppm) air samples). The callbacks keep the card's clock whatever the buffer: as many
// run over the same air, give or take the one the resampler's look-ahead calls early (a buffered
// card must not wait for its buffer to drain).
ULTRA_TEST(outputLatencyDelaysTheAudioNotThePtt) {
    for (const double ppm : {0.0, 100.0, -100.0}) {
        const Played unbuffered = playedThrough(ppm, 0);
        for (const std::size_t latency : {std::size_t{1237}, std::size_t{9600}}) {
            const Played buffered = playedThrough(ppm, latency);
            CHECK(buffered.periods + 1 >= unbuffered.periods &&
                  buffered.periods <= unbuffered.periods + 1);
            checkAudioDelayedPttNot(unbuffered, buffered,
                                    static_cast<double>(latency) / (1.0 + ppm * 1e-6));
        }
    }
}

namespace {

// Keys period n by a hash of n, so a sample stamped with another period's PTT shows.
class HashedPtt : public CardClient {
   public:
    static bool pttOf(std::size_t period) {
        return (static_cast<std::uint64_t>(period) * 0x9E3779B97F4A7C15ULL) >> 63 != 0;
    }
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        std::fill(played.begin(), played.end(), 0.0F);
        return pttOf(count_++);
    }

   private:
    std::size_t count_ = 0;
};

}  // namespace

// A one-sample period at +100 ppm skips a period: air sample 10,000 plays card position 10,001,
// whose callback has not run when sample 9,999's has. Every air sample still carries the PTT of
// the callback at its card position, through three skips, buffered output or not.
ULTRA_TEST(aOneSamplePeriodKeepsEveryPttAcrossSkips) {
    for (const double ppm : {100.0, -100.0}) {
        for (const std::size_t latency : {std::size_t{0}, std::size_t{1237}}) {
            HashedPtt client;
            VirtualCard card(
                {.clock_ppm = ppm, .period_samples = 1, .output_latency_samples = latency}, client);
            const std::size_t samples = 30'010;
            std::vector<PlayedSample> air(samples);
            const std::vector<float> silence(1, 0.0F);
            for (std::size_t m = 0; m < samples; ++m) {
                card.hear(silence);
                card.play(std::span(air).subspan(m, 1));
            }
            const double step = 1.0 + ppm * 1e-6;
            std::size_t wrong = 0;
            for (std::size_t m = 0; m < samples; ++m) {
                const auto position =
                    static_cast<std::size_t>(std::floor(static_cast<double>(m) * step));
                wrong += air[m].ptt != HashedPtt::pttOf(position) ? 1 : 0;
            }
            CHECK(wrong == 0);
        }
    }
}

}  // namespace ultra::sim
