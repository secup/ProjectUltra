// The last phase correction and the certified stop after a join runs out of corrections.

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "joined_burst.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "tx/burst_stream.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"
#include "tx/stop_tail.hpp"

namespace ultra::tx {
namespace {

// Each isolated copy of the analytic taps needs one radial correction. Decreasing heights
// make every step strictly improve the peak, with even the smallest above tolerance.
detail::PhaseResult phaseTrain(int count) {
    const double level = limitLevel(phy::kWideOfdm, kBurstPeak);
    const auto taps = detail::analyticTaps(ofdmBurstTaps(phy::kWideOfdm));
    const float centre = std::abs(taps[taps.size() / 2]);
    std::vector<dsp::Complex> analytic;
    std::vector<float> audio;
    for (int i = count; i > 0; --i) {
        const auto scale = static_cast<float>(level * (1.0 + 2.0 * i * kLimitTolerance)) / centre;
        for (const auto tap : taps) {
            analytic.push_back(tap * scale);
            audio.push_back(analytic.back().real());
        }
    }
    const std::vector<bool> reference(audio.size(), false);
    return detail::correctPhase({taps, reference, 0, 0, level}, audio, analytic);
}

// Synthetic overload, not an OFDM payload. The two tails sum at one more peak than there
// are phase corrections. Each contribution alone is below the level (90% down towards 75%).
// A quiet in-band tone makes the released prefix sensitive to any whole-burst gain.
std::array<OfdmFrameOnAir, 2> overloadedJoin(std::size_t length, std::size_t reach, double level) {
    std::array<OfdmFrameOnAir, 2> frames{};
    for (auto& frame : frames) {
        frame.frame_start = reach / 2;
        frame.frame_samples = length;
        frame.samples.resize(length + reach);
        const double step = 2.0 * std::numbers::pi * kChannelCentreHz / kSampleRateHz;
        for (std::size_t i = reach; i < length; ++i)
            frame.samples[i] =
                static_cast<float>(level * 0.05 * std::sin(step * static_cast<double>(i)));
    }
    constexpr std::size_t kPeaks = kLimitRuns + 1;
    for (std::size_t k = 0; k < kPeaks; ++k) {
        const std::size_t at = (k + 1) * reach / (kPeaks + 1);
        const auto sample =
            static_cast<float>(level * (0.9 - 0.15 * static_cast<double>(k) / kPeaks));
        frames[0].samples[length + at] = sample;
        frames[1].samples[at] = sample;
    }
    return frames;
}

}  // namespace

ULTRA_TEST(theLastPhasePulseCanFinishButCannotCorrectOneMorePeak) {
    const auto last = phaseTrain(kLimitRuns);
    CHECK(!last.refused && last.corrections == kLimitRuns);
    CHECK(last.peak_over_level <= 1.0 + kLimitTolerance);
    const auto exhausted = phaseTrain(kLimitRuns + 1);
    CHECK(!exhausted.refused && exhausted.corrections == kLimitRuns);
    CHECK(exhausted.peak_over_level > 1.0 + kLimitTolerance);
}

ULTRA_TEST(anUncertifiableJoinStopsAtTheLastCertifiedPrefix) {
    const auto& geometry = phy::kWideOfdm;
    const auto& taps = ofdmBurstTaps(geometry);
    const double level = limitLevel(geometry, kBurstPeak);
    const auto frame = designFrame(geometry, RungCode{4});
    CHECK(frame.has_value());
    if (!frame) return;
    const auto length = phy::frameSamples(frame->tables.shape);
    const auto frames = overloadedJoin(length, taps.size() - 1, level);
    // assembleMembers is the batch sum before any gain applied by holdPeak.
    const auto batch = assembleMembers(frames, level, taps);
    CHECK(batch.join.runs == kLimitRuns && batch.join.phase_corrections == kLimitRuns);
    CHECK(!batch.join.reached && batch.join.peak_over_level > 1.0 + kLimitTolerance);
    CHECK(!certifyBurst(batch.samples, kBurstPeak).certified);

    BurstStream stream(kBurstPeak, geometry, taps);
    for (const auto& member : frames)
        stream.add(member);
    stream.finish();
    std::vector<float> sent;
    auto next = stream.next();
    while (next.step == BurstStream::Step::Release) {
        CHECK(!next.samples.empty());
        if (next.samples.empty()) return;
        sent.insert(sent.end(), next.samples.begin(), next.samples.end());
        next = stream.next();
    }
    CHECK(next.step == BurstStream::Step::Stop && !next.samples.empty());
    CHECK(sent.size() == stream.released() && !sent.empty() && sent.size() <= length);
    if (sent.empty() || sent.size() > length) return;
    CHECK(std::equal(sent.begin(), sent.end(), batch.samples.begin()));
    CHECK(next.samples == stopTail(batch.samples, sent.size(), taps));
    sent.insert(sent.end(), next.samples.begin(), next.samples.end());
    CHECK(certifyBurst(sent, kBurstPeak).certified);
    CHECK(stream.next().step == BurstStream::Step::End);
}

}  // namespace ultra::tx
