#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "ofdm_fer/decode.hpp"
#include "ofdm_fer/frame.hpp"
#include "ofdm_fer/genie.hpp"
#include "ofdm_fer/recording.hpp"
#include "phy/ofdm.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::ofdmfer {
namespace {

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// Different arms set the two bounds. Every nonzero sample, even outside the PHY
// frame, must survive. Padding an identical signal must give the identical recording.
void checkPlacement() {
    const tx::OfdmFrameOnAir a{{1, 2, 3, 4, 5}, 2, 2, 0};
    const tx::OfdmFrameOnAir b{{2, 3, 4, 5, 6, 7}, 1, 2, 0};
    RecordingInterval interval{.nominal = 2};
    interval.include(a);
    interval.include(b);
    std::vector<float> left(3);
    std::vector<float> right(3);
    check(interval.append(a, left) == 5 && interval.append(b, right) == 5, "different CP origins");
    check(left == std::vector<float>({0, 0, 0, 1, 2, 3, 4, 5, 0, 0}), "lost precursor");
    check(right == std::vector<float>({0, 0, 0, 0, 2, 3, 4, 5, 6, 7}), "lost tail");
    std::vector<float> padded(3);
    check(interval.append({{1, 2, 3, 4, 5, 0, 0}, 2, 2, 0}, padded) == 5 && padded == left,
          "padding changed the recording");
}

void checkRefused(const tx::OfdmFrameOnAir& frame) {
    const RecordingInterval interval{.before = 1, .nominal = 2, .after = 1};
    std::vector<float> audio(3);
    try {
        interval.append(frame, audio);
    } catch (const std::invalid_argument&) {
        check(audio == std::vector<float>(3), "rejected render changed the recording");
        return;
    }
    throw std::runtime_error("accepted a render outside the agreed interval");
}

// Probe the real renderer with two different filter lengths, in both arm orders.
void checkProbe() {
    const phy::OfdmShape shape{.geometry = phy::kWideOfdm,
                               .modulation = Modulation::Qpsk,
                               .pilot_spacing = 8,
                               .air_bits = 648};
    const tx::OfdmPeakControl control{.clip_ratio = 2.1, .iterations = 0, .unit_gain = true};
    std::array arms{Arm{"short", TxRender{.control = control, .taps = {}}},
                    Arm{"long", TxRender{.control = control, .taps = {0, 1, 0}}}};
    for (int order = 0; order < 2; ++order) {
        alignRecordings(arms, shape);
        for (const Arm& arm : arms) {
            if (!arm.tx) throw std::runtime_error("TX arm missing after probe");
            const RecordingInterval& interval = arm.tx->interval;
            check(interval.before == 1 && interval.after == 1 &&
                      interval.nominal == phy::frameSamples(shape),
                  "TX arms do not share the probed recording interval");
        }
        std::swap(arms.front(), arms.back());
    }
}

// resoft's reliability bins on each operand widened: 4 - 2^-25 lies under the edge 4, which a float
// difference rounded onto it.
void checkReliabilityBins() {
    check(reliabilityBin(std::abs(scaledExtrinsic(4.0F, 0x1p-25F, 1.0))) == 4,
          "4 - 2^-25 binned at 4");
    check(reliabilityBin(std::abs(scaledExtrinsic(4.0F, 0.0F, 1.0))) == 5, "4 binned below it");
    check(reliabilityBin(0.0) == 0 && reliabilityBin(1e9) == kReliabilityEdges.size() - 1,
          "the end bins");
}

// The chain is what the cells sent explain: gain 0.5j here. What they do not, a distortion of power
// 0.04 uncorrelated with them, is left out of it.
void checkChain() {
    // The first cell is a pilot, and tells nothing of the data's chain.
    constexpr std::size_t kSymbols = 5;
    constexpr std::array<std::int32_t, kSymbols> kRoles{-1, 0, 1, 2, 3};
    constexpr std::array<float, kSymbols> kSent{9.0F, 1.0F, 1.0F, -1.0F, -1.0F};
    constexpr std::array<float, kSymbols> kDistortion{0.0F, 0.2F, -0.2F, 0.2F, -0.2F};
    phy::OfdmCells heard;
    heard.carriers = 1;
    heard.y.assign(phy::kLtsSymbols, {});
    std::vector<dsp::Complex> sent;
    for (std::size_t s = 0; s < kSymbols; ++s) {
        sent.emplace_back(kSent[s], 0.0F);
        heard.y.emplace_back(kDistortion[s], s == 0 ? 0.0F : 0.5F * kSent[s]);
    }
    heard.heard.assign(heard.y.size(), 1);
    Chain chain;
    chain.add(heard, sent, kRoles);
    check(std::abs(chain.gain(0) - std::complex<double>(0.0, 0.5)) < 1e-6, "the chain's gain");
    check(std::abs(chain.distortion(0) - 0.04) < 1e-6, "the chain's distortion");
}

// --noise full adds the same distortion to the noise handed over with either estimate.
void checkFullNoise() {
    FrameSetup setup{.geometry = phy::kWideOfdm,
                     .rung = *rungOfCode(RungCode{4}),
                     .pilot_spacing = phy::pilotSpacing(phy::kWideOfdm),
                     .fading = std::nullopt,
                     .snr_db = 6.0,
                     .prior = phy::kDesignChannel,
                     .dial_hz = 7.3};
    std::array arms{Arm{
        "clip",
        TxRender{.control = {.clip_ratio = 1.5, .iterations = 2, .unit_gain = true}, .taps = {}}}};
    alignRecordings(arms, setup.shape());
    setup.tx = arms.front().tx;
    const auto given = [&setup](EstimateSource estimate, NoiseSource noise) {
        setup.estimate = estimate;
        setup.noise = noise;
        return FrameRunner(setup).run(1).noise_given;
    };
    const double read = given(EstimateSource::Read, NoiseSource::Full) -
                        given(EstimateSource::Read, NoiseSource::Truth);
    const double truth = given(EstimateSource::Truth, NoiseSource::Full) -
                         given(EstimateSource::Truth, NoiseSource::Truth);
    check(read > 0.0, "the full noise holds the distortion");
    check(std::abs(read - truth) < 1e-9 * read, "with either estimate alike");
}

}  // namespace

int recordingSelfTest() {
    checkPlacement();
    checkChain();
    checkFullNoise();
    checkReliabilityBins();
    checkProbe();
    checkRefused({{1, 2, 3, 4}, 2, 2, 0});  // earlier precursor
    checkRefused({{1, 2, 3, 4}, 0, 2, 0});  // later tail
    checkRefused({{1, 2, 3}, 0, 3, 0});     // different nominal length
    checkRefused({{1, 2}, 1, 2, 0});        // truncated frame
    checkRefused({{1, 2}, std::numeric_limits<std::size_t>::max(), 2, 0});
    std::printf("self-test passed\n");
    return 0;
}

}  // namespace ultra::ofdmfer
