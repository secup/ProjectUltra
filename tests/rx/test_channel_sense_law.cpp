// The channel sensor's thresholds against the noise law they claim: each test, set to be wrong
// often, on white noise.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <numeric>
#include <span>
#include <vector>

#include "channel_signals.hpp"
#include "check.hpp"
#include "rx/sense_change.hpp"
#include "rx/sense_level.hpp"
#include "rx/sense_lines.hpp"
#include "rx/sense_prefix.hpp"
#include "rx/sense_spectrum.hpp"
#include "rx/sense_sweep.hpp"
#include "rx/sense_voice.hpp"

namespace {

using namespace ultra;
using namespace ultra::rx;

constexpr bool kMeasuring = ultra::test::kMeasuringBuild;

constexpr double kChance = 1e-2;
constexpr std::size_t kFrames = 8;
constexpr std::size_t kBlocks = 8;
constexpr std::size_t kVoiceBlocks = 13;

// Every test of the sensor on one stream, each wrong with probability kChance a block.
struct Tests {
    explicit Tests(Band band)
        : sent(sentBins(band)),
          spectrum(band),
          lines(kSenseBins, kBlocks, sent.first, sent.end),
          sweep(band, kFrames, kChance),
          chips(band, kBlocks, kFrames, kChance),
          prefix(band, kBlocks, kChance),
          level(kFrames, sent.count(), kChance),
          change(kFrames, kFrames * (kBlocks - 1), sent.count(), kChance),
          voice(band, kFrames, kVoiceBlocks, kChance),
          block_limit(lineLimit(kFrames)),
          window_limit(lineLimit(kFrames * kBlocks)),
          past(sent.count()) {}

    double lineLimit(std::size_t frames) const {
        return lineThreshold(frames, sent.count(), kChance / static_cast<double>(sent.count()));
    }

    void add() {
        lines.add(spectrum.power());
        sweep.add(spectrum.phases());
        chips.add(spectrum.phases());
        prefix.add(spectrum.phases());
        const auto band = spectrum.power().subspan(sent.first, sent.count());
        voice.add(spectrum.power());
        level.add(std::accumulate(band.begin(), band.end(), 0.0F));
    }

    void close() {
        lines.close();
        sweep.close();
        chips.close();
        prefix.close();
        voice.close();
        level.close(true);
    }

    bool line(std::span<const float> sums, double limit) const {
        for (std::size_t k = sent.first; k < sent.end; ++k)
            if (sums[k] > limit * noiseAbout(sums, k).value_or(0.0F)) return true;
        return false;
    }

    std::array<bool, 8> wrong() {
        for (std::size_t k = 0; k < past.size(); ++k)
            past[k] = lines.window()[sent.first + k] - lines.block()[sent.first + k];
        const auto block = lines.block().subspan(sent.first, sent.count());
        return {line(lines.block(), block_limit),
                line(lines.window(), window_limit),
                change.strength(block, past) > 1.0,
                sweep.strength() > 1.0,
                chips.strength() > 1.0,
                prefix.strength() > 1.0,
                level.strength() > 1.0,
                voice.strength() > 1.0};
    }

    SenseBins sent;
    SenseSpectrum spectrum;
    SpectrumBlocks lines;
    SweepSense sweep;
    ChipSense chips;
    PrefixSense prefix;
    LevelSense level;
    ChangeSense change;
    VoiceSense voice;
    double block_limit;
    double window_limit;
    std::vector<float> past;
};

ULTRA_TEST(channelSenseLaws) {
    const int looks = kMeasuring ? 20000 : 1500;
    for (const Band band : kBands) {
        Tests tests(band);
        std::array<int, 8> wrong{};
        sim::Random random(81451);
        std::vector<float> hop(kSenseHopSamples);
        for (int look = 0; look < looks;) {
            for (std::size_t frame = 0; frame < kFrames; ++frame) {
                for (float& x : hop)
                    x = static_cast<float>(random.gaussian());
                if (tests.spectrum.push(hop)) tests.add();
            }
            tests.close();
            if (!tests.lines.full()) continue;
            ++look;
            const auto now = tests.wrong();
            for (std::size_t i = 0; i < wrong.size(); ++i)
                wrong[i] += now[i] ? 1 : 0;
        }
        // Each at most its stated chance, three deviations of the count allowed.
        const double most = looks * kChance + 3.0 * std::sqrt(looks * kChance);
        for (const int n : wrong) {
            if (kMeasuring) std::printf("%.2f ", n / kChance / looks);
            CHECK(n <= most);
        }
        if (kMeasuring) std::printf("of the stated chance\n");
    }
}

}  // namespace
