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

}  // namespace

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
            // The audio's half-scale crossing nearest the edge.
            std::size_t crossing = m;
            for (std::size_t j = (m > 8 ? m - 8 : 1); j < m + 8 && j < air.size(); ++j) {
                if ((air[j - 1].audio < 0.5F) != (air[j].audio < 0.5F)) crossing = j;
            }
            CHECK(std::abs(static_cast<double>(crossing) - static_cast<double>(m)) <= 1.0);
        }
        CHECK(edges >= blocks - 4);
    }
}

}  // namespace ultra::sim
