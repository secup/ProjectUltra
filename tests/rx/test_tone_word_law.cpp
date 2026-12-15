// The tone word's noise law (rx/tone_word_law.hpp) against its definition: complex Gaussian DFT
// bins of white noise, each symbol's energy read on its own tone or on the strongest of its tones.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "base/ack_shape.hpp"
#include "check.hpp"
#include "phy/ack_tone.hpp"
#include "phy/fsk16.hpp"
#include "rx/tone_word_law.hpp"
#include "sim/random.hpp"

namespace ultra::rx {

namespace {

// One word's energy over the noise per bin, drawn bin by bin.
double drawWord(const ToneWordLaw& law, sim::Random& random) {
    double energy = 0.0;
    for (std::size_t k = 0; k < law.known; ++k)
        energy += std::norm(random.complexGaussian());
    for (std::size_t k = 0; k < law.unknown; ++k) {
        double strongest = 0.0;
        for (std::size_t tone = 0; tone < law.tones; ++tone)
            strongest = std::max(strongest, std::norm(random.complexGaussian()));
        energy += strongest;
    }
    return energy;
}

// Of `words` drawn words, how many exceed the law's level for `chance`: Binomial(words, chance)
// if the level is right, so within 3.3 standard deviations of words x chance but once in a
// thousand runs.
bool levelHolds(const ToneWordLaw& law, double chance, std::size_t words, std::uint64_t seed) {
    const double level = noiseLevel(law, chance);
    sim::Random random(seed);
    std::size_t above = 0;
    for (std::size_t w = 0; w < words; ++w)
        above += drawWord(law, random) > level ? 1 : 0;
    const double mean = static_cast<double>(words) * chance;
    const double deviation = 3.3 * std::sqrt(mean * (1.0 - chance));
    std::printf("level %.2f for %.0e: %zu of %zu above, %.0f expected\n", level, chance, above,
                words, mean);
    return std::abs(static_cast<double>(above) - mean) <= deviation;
}

}  // namespace

// The ACK's word, 12 sync symbols and 60 data symbols of 16 tones: its level at 1 % and at 0.1 %
// matches 40,000 drawn words (the saddlepoint's).
ULTRA_TEST(theWordsNoiseLevelMatchesDrawnWords) {
    const ToneWordLaw word{.known = phy::kAckSyncSymbols,
                           .unknown = phy::ackAirBits(AckShape::Full) / phy::kFsk16BitsPerSymbol,
                           .tones = phy::kFsk16Tones};
    CHECK(levelHolds(word, 1e-2, 40'000, 57401));
    CHECK(levelHolds(word, 1e-3, 40'000, 57402));
}

// The sync alone, Gamma(12, 1): its level at 0.1 % matches 200,000 drawn syncs (the exact tail's).
ULTRA_TEST(theSyncsNoiseLevelMatchesDrawnSyncs) {
    const ToneWordLaw sync{.known = phy::kAckSyncSymbols, .unknown = 0, .tones = phy::kFsk16Tones};
    CHECK(levelHolds(sync, 1e-3, 200'000, 57403));
}

// A rarer chance asks for a higher level, and a word's level lies above its sync's.
ULTRA_TEST(theNoiseLevelRisesAsTheChanceFalls) {
    const ToneWordLaw word{.known = 12, .unknown = 60, .tones = 16};
    const ToneWordLaw sync{.known = 12, .unknown = 0, .tones = 16};
    CHECK(noiseLevel(word, 1e-4) > noiseLevel(word, 1e-3));
    CHECK(noiseLevel(sync, 1e-4) > noiseLevel(sync, 1e-3));
    CHECK(noiseLevel(word, 1e-4) > noiseLevel(sync, 1e-4));
}

}  // namespace ultra::rx
