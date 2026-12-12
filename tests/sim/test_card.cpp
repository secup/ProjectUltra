#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include "check.hpp"
#include "sim/card.hpp"

namespace ultra::sim {

namespace {

constexpr std::size_t kPeriod = 480;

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

// Whether the PTT edge before sample m lies within one sample of an audio crossing of half scale in
// the same direction: audio rising where the key goes on, falling where it goes off. An edge with
// no such crossing (missing or reversed audio) is not aligned.
bool edgeAligned(std::span<const PlayedSample> air, std::size_t m) {
    const bool rising = air[m].ptt;
    for (std::size_t j = (m > 1 ? m - 1 : 1); j <= m + 1 && j < air.size(); ++j) {
        const bool was_high = air[j - 1].audio >= 0.5F;
        const bool is_high = air[j].audio >= 0.5F;
        if (was_high != is_high && is_high == rising) return true;
    }
    return false;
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

}  // namespace ultra::sim
