// The streamed burst with its production head (tx.md, Streaming is on): the anchor and
// descriptor, or the descriptor alone (S7's chirpless burst), then the members, every wideband
// OFDM rung on three seeds: the stream is ofdmBurst bit for bit, every core certified, the mask
// kept, also where the pass leaves a join over the level (counted); and a burst that cannot
// certify stops the stream where the batch burst holds (tx.md, Streaming is on, item 10).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "streamed_burst.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
constexpr std::size_t kMembers = 13;  // the widest wideband window's burst
constexpr std::uint64_t kSeeds[] = {7, 101, 202};

// A burst's frames as the engine feeds them: the head (with the anchor when `anchored`, and the
// descriptor), then each member after it.
struct HeadBurst {
    std::vector<std::uint8_t> descriptor;
    std::vector<std::vector<std::uint8_t>> members;
    std::vector<OfdmFrameOnAir> frames;
    OfdmBurstAirs airs() const {
        return {.descriptor = descriptor, .members = members, .anchored = anchored};
    }
    bool anchored = true;
};

HeadBurst headBurst(const BuiltFrame& frame, RungCode rung, bool anchored, std::uint64_t seed) {
    HeadBurst out;
    out.anchored = anchored;
    std::uint64_t state = seed;
    out.descriptor = seededAir(kDescriptorAirBits / 8, state);
    for (std::size_t k = 0; k < kMembers; ++k)
        out.members.push_back(seededAir(frame.air.size(), state));
    out.frames.push_back(
        ofdmBurstHead(frame.tables, rung, out.airs(), sync::ChirpOrder::UpDown, kPeak));
    for (const std::vector<std::uint8_t>& air : out.members)
        out.frames.push_back(ofdmBurstMember(frame.tables, rung, air, kPeak));
    return out;
}

// The join pass's stretches, each limited as limitJoins limits it: how many there are and how many
// the pass leaves over the level (refused, or its kept run's peak past the tolerance).
struct StretchCount {
    std::size_t stretches = 0;
    std::size_t unreached = 0;
};
StretchCount countStretches(std::span<const OfdmFrameOnAir> frames, double level,
                            std::span<const float> taps) {
    std::vector<float> audio;
    std::vector<SampleSpan> references;
    std::vector<SampleSpan> joins;
    std::size_t at = frames.front().frame_start;
    for (const OfdmFrameOnAir& f : frames) {  // assembleMembers' sum
        const std::size_t first = at - f.frame_start;
        if (audio.size() > first) joins.push_back({.start = first, .length = audio.size() - first});
        audio.resize(std::max(audio.size(), first + f.samples.size()), 0.0F);
        for (std::size_t n = 0; n < f.samples.size(); ++n)
            audio[first + n] += f.samples[n];
        references.push_back({.start = at, .length = f.lts_samples});
        at += f.frame_samples;
    }
    const std::vector<float> original = audio;
    const std::vector<bool> reference = detail::referenceMask(audio.size(), references);
    const std::vector<dsp::Complex> htaps = detail::analyticTaps(taps);
    const std::size_t reach = (htaps.size() - 1) / 2;
    StretchCount out;
    for (const detail::Stretch& s : detail::joinStretches(audio.size(), joins, reach)) {
        const detail::RunResult r = detail::limitStretch(
            {.original = original, .reference = reference, .htaps = htaps, .level = level}, s,
            audio);
        ++out.stretches;
        if (!r.outcome.reached) ++out.unreached;
    }
    return out;
}

}  // namespace

// Every wideband OFDM rung, both heads, three seeds: each burst's stretches counted. The stream
// is the batch burst bit for bit, never stops, every join reaches the PEP, every core certifies and
// the mask holds.
ULTRA_TEST(aStreamWithItsHeadIsTheBatchBurstOnEveryWidebandRung) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const std::vector<float>& taps = ofdmBurstTaps(g);
    const double level = limitLevel(g, kPeak);
    StretchCount total;
    std::size_t bursts = 0;
    for (const RungCode rung : kOfdmRungCodes) {
        const std::optional<BuiltFrame> frame = designFrame(g, rung);
        CHECK(frame.has_value());
        if (!frame) continue;
        for (const bool anchored : {true, false})
            for (const std::uint64_t seed : kSeeds) {
                const HeadBurst b = headBurst(*frame, rung, anchored, seed);
                const StretchCount count = countStretches(b.frames, level, taps);
                total.stretches += count.stretches;
                total.unreached += count.unreached;
                ++bursts;
                if (count.unreached > 0)
                    std::printf(
                        "rung %u %s seed %llu: %zu of %zu stretches unreached\n",
                        static_cast<unsigned>(rung.value), anchored ? "anchored" : "chirpless",
                        static_cast<unsigned long long>(seed), count.unreached, count.stretches);
                const OfdmBurst batch =
                    assembleBurst(frame->tables.shape, b.frames, b.airs(), kPeak);
                const Streamed s = streamed(b.frames, kPeak, g, taps);
                CHECK(!s.stopped && s.samples == batch.samples);
                CHECK(certifyBurst(s.samples, kPeak).certified);
                CHECK(envelopePeak(s.samples) <= kPeak * (1.0 + kLimitTolerance));
                CHECK(adjacentChannelDbc(s.samples, g) <= kMaskDbc);
            }
    }
    std::printf("wideband: %zu bursts, %zu stretches, %zu unreached\n", bursts, total.stretches,
                total.unreached);
    CHECK(bursts == 2 * std::size(kOfdmRungCodes) * std::size(kSeeds));
    // At least a join a member: the head's first, then each member's with the one before.
    CHECK(total.stretches >= bursts * kMembers && total.unreached == 0);
}

// A member a tenth over its limit: the burst no longer certifies at the PEP. The stream stops at
// its last certified core, what it sent certifies; the batch burst stands for that stop with its
// one gain (holdPeak), the only place it holds, and certifies.
ULTRA_TEST(aBurstThatCannotCertifyStopsTheStreamAndHoldsTheBatch) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const std::vector<float>& taps = ofdmBurstTaps(g);
    const std::optional<BuiltFrame> frame = designFrame(g, RungCode{4});
    CHECK(frame.has_value());
    if (!frame) return;
    HeadBurst b = headBurst(*frame, RungCode{4}, true, kSeeds[0]);
    for (float& x : b.frames[kMembers / 2].samples)
        x *= 1.1F;
    const OfdmMembers unheld = assembleMembers(b.frames, limitLevel(g, kPeak), taps);
    CHECK(!certifyBurst(unheld.samples, kPeak).certified);
    const OfdmBurst batch = assembleBurst(frame->tables.shape, b.frames, b.airs(), kPeak);
    CHECK(batch.samples != unheld.samples && certifyBurst(batch.samples, kPeak).certified);
    const Streamed s = streamed(b.frames, kPeak, g, taps);
    // The damage is mid-burst: the members before it go out, and what was sent keeps the PEP.
    CHECK(s.stopped && !s.samples.empty() && s.samples.size() < batch.samples.size());
    CHECK(certifyBurst(s.samples, kPeak).certified);
    CHECK(envelopePeak(s.samples) <= kPeak * (1.0 + kLimitTolerance));
}

}  // namespace ultra::tx
