#include <algorithm>
#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <set>
#include <utility>
#include <vector>

#include "base/ack_shape.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "phy/ack_tone.hpp"
#include "phy/fsk16.hpp"
#include "phy/symbol_grid.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// The strongest tone of the symbol at `first` (real audio: its positive-frequency bins).
int strongestTone(const std::vector<float>& audio, std::size_t first) {
    const dsp::Fft fft(kRobustSymbolSamples);
    std::vector<dsp::Complex> work(kRobustSymbolSamples);
    for (std::size_t n = 0; n < work.size(); ++n)
        work[n] = dsp::Complex(audio[first + n], 0.0F);
    fft.forward(work);
    int best = 0;
    for (int tone = 1; tone < kFsk16Tones; ++tone) {
        const auto bin = [](int t) {
            return static_cast<std::size_t>(kFsk16FirstBin) +
                   static_cast<std::size_t>(kFsk16SpacingBins) * static_cast<std::size_t>(t);
        };
        if (std::norm(work[bin(tone)]) > std::norm(work[bin(best)])) best = tone;
    }
    return best;
}

}  // namespace

// Distinct tones, and every displacement between two of its symbols (symbols apart, tones apart)
// distinct: a shifted copy of the sync meets it on at most one symbol.
ULTRA_TEST(theSyncIsACostasArray) {
    const std::array<int, kAckSyncSymbols> tones = ackSyncTones();
    CHECK(std::set<int>(tones.begin(), tones.end()).size() == tones.size());
    CHECK(std::ranges::all_of(tones, [](int t) { return t >= 0 && t < kFsk16Tones; }));
    std::set<std::pair<std::size_t, int>> displacements;
    std::size_t pairs = 0;
    for (std::size_t i = 0; i < tones.size(); ++i) {
        for (std::size_t j = i + 1; j < tones.size(); ++j) {
            displacements.insert({j - i, tones[j] - tones[i]});
            ++pairs;
        }
    }
    CHECK(displacements.size() == pairs);
}

// Each shape is the sync's tones, then its coded bits as 16-FSK sends them; ackSamples gives its
// length: 72 and 42 symbols of 1024 samples.
ULTRA_TEST(anAckIsItsSyncThenItsBits) {
    constexpr std::array<std::size_t, 2> kSamples{73'728, 43'008};
    sim::Random random(5);
    for (const AckShape shape : {AckShape::Full, AckShape::Short}) {
        std::vector<std::uint8_t> bits(ackAirBits(shape));
        for (std::uint8_t& bit : bits)
            bit = random.uniform() < 0.5 ? 0 : 1;
        std::vector<float> audio;
        ackModulate(bits, 0.5, audio);
        CHECK(audio.size() == ackSamples(bits.size()));
        CHECK(audio.size() == kSamples[static_cast<std::size_t>(shape)]);
        const std::array<int, kAckSyncSymbols> tones = ackSyncTones();
        for (std::size_t k = 0; k < tones.size(); ++k)
            CHECK(strongestTone(audio, k * kRobustSymbolSamples) == tones[k]);
        std::vector<float> data;
        fsk16Modulate(bits, 0.5, data);
        CHECK(std::equal(
            data.begin(), data.end(),
            audio.begin() + static_cast<std::ptrdiff_t>(kAckSyncSymbols * kRobustSymbolSamples)));
    }
}

}  // namespace ultra::phy
