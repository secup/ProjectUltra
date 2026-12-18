// The streamed burst with its production head (tx.md, Streaming is on): the anchor and
// descriptor, or the descriptor alone (S7's chirpless burst), then the members, every wideband
// OFDM rung on three seeds: the stream is ofdmBurst bit for bit, every core certified, the mask
// kept, also where the pass leaves a join over the level (counted); and a burst that cannot
// certify stops the stream where the batch burst holds (tx.md, Streaming is on, item 10).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/burst_stream.hpp"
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
        const detail::StretchResult r = detail::limitStretch(
            {.original = original, .reference = reference, .htaps = htaps, .level = level}, s,
            audio);
        ++out.stretches;
        if (r.phase.refused || r.phase.peak_over_level > 1.0 + kLimitTolerance) ++out.unreached;
    }
    return out;
}

// The stream fed the frames one at a time and drained after each: its samples, and whether it
// stopped.
struct Streamed {
    std::vector<float> samples;
    bool stopped = false;
};
Streamed streamed(std::span<const OfdmFrameOnAir> frames, const phy::OfdmGeometry& g,
                  std::span<const float> taps) {
    BurstStream s(kPeak, g, taps);
    Streamed out;
    auto drain = [&] {
        for (BurstStream::Next n = s.next();
             n.step != BurstStream::Step::Wait && n.step != BurstStream::Step::End; n = s.next()) {
            out.samples.insert(out.samples.end(), n.samples.begin(), n.samples.end());
            if (n.step == BurstStream::Step::Stop) {
                out.stopped = true;
                return;
            }
        }
    };
    for (const OfdmFrameOnAir& frame : frames) {
        s.add(frame);
        drain();
        if (out.stopped) return out;
    }
    s.finish();
    drain();
    return out;
}

}  // namespace

// Every wideband OFDM rung, both heads, three seeds: each burst's stretches counted. The stream
// is the batch burst bit for bit, never stops, every core certifies and the mask holds, also where
// the pass leaves a stretch over the level (8 of 780 stretches, at rungs 8, 11, 12 and 13): such a
// stretch lies in the reserve under the PEP, and the burst goes as it is either way.
ULTRA_TEST(aStreamWithItsHeadIsTheBatchBurstOnEveryWidebandRung) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const std::vector<float>& taps = ofdmBurstTaps(g);
    const double level = limitLevel(g, kPeak);
    StretchCount total;
    std::size_t bursts = 0;
    for (const RungCode rung : kOfdmRungCodes) {
        const std::optional<BuiltFrame> frame = designFrame(g, rung);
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
                const Streamed s = streamed(b.frames, g, taps);
                CHECK(!s.stopped && s.samples == batch.samples);
                CHECK(certifyBurst(s.samples, kPeak).certified);
                CHECK(adjacentChannelDbc(s.samples, g) <= kMaskDbc);
            }
    }
    std::printf("wideband: %zu bursts, %zu stretches, %zu unreached\n", bursts, total.stretches,
                total.unreached);
    CHECK(total.unreached > 0);  // the case is exercised, not only the reached joins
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
    const Streamed s = streamed(b.frames, g, taps);
    CHECK(s.stopped && s.samples.size() < batch.samples.size());
    CHECK(s.samples.empty() || certifyBurst(s.samples, kPeak).certified);
}

}  // namespace ultra::tx
