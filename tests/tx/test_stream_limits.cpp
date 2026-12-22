// The certified stop at a join the limit cannot bring to the PEP.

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

// Synthetic overload, not an OFDM payload: the two tails carry one tone far outside the band, each
// below the level and their sum far over it. The limit's pulses are in band, so no run removes it.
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
    constexpr double kOutsideHz = 9000.0;
    for (std::size_t n = 0; n < reach; ++n) {
        const double angle =
            2.0 * std::numbers::pi * kOutsideHz * static_cast<double>(n) / kSampleRateHz;
        const auto sample = static_cast<float>(level * 0.9 * std::sin(angle));
        frames[0].samples[length + n] = sample;
        frames[1].samples[n] = sample;
    }
    return frames;
}

}  // namespace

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
    CHECK(batch.join.runs == kLimitRuns);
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
    CHECK(envelopePeak(sent) <= kBurstPeak * (1.0 + kLimitTolerance));
    CHECK(stream.next().step == BurstStream::Step::End);
}

}  // namespace ultra::tx
