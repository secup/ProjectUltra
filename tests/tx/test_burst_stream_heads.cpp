// The streamed burst with its production head (tx.md, Before enabling streaming): the anchor and
// descriptor, or the descriptor alone (S7's chirpless burst), then the members, every wideband
// OFDM rung on three seeds. Where every join is reached the stream is ofdmBurst bit for bit, every
// core certified, the mask kept. A join the pass cannot bring to the level is counted: the batch
// burst then holds its whole peak by one gain, while the stream releases what its certified reads
// allow (tx.md, Streaming is on, item 10).

#include <algorithm>
#include <cmath>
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

double peakOf(std::span<const float> audio) {
    double peak = 0.0;
    for (const float x : audio)
        peak = std::max(peak, static_cast<double>(std::abs(x)));
    return peak;
}
int batch_reached(const OfdmMembers& m) {
    return m.join.reached ? 1 : 0;
}

}  // namespace

// Every wideband OFDM rung, both heads, three seeds: each burst's stretches counted; where every
// one is reached, the stream is the batch burst bit for bit and never stops, every core certifies
// and the mask holds. Where one is not (8 of 780 stretches, at rungs 8, 11, 12 and 13), the stretch
// lies in the reserve under the PEP: the stream sends the unheld sum whole, certified, under the
// mask, where the batch burst holds it ~0.04 dB lower.
ULTRA_TEST(aStreamWithItsHeadIsTheBatchBurstOnEveryWidebandRung) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const std::vector<float>& taps = ofdmBurstTaps(g);
    const double level = limitLevel(g, kPeak);
    StretchCount total;
    std::size_t bursts = 0;
    std::size_t stopped = 0;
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
                const OfdmBurst batch =
                    assembleBurst(frame->tables.shape, b.frames, b.airs(), kPeak);
                const Streamed s = streamed(b.frames, g, taps);
                CHECK(s.samples.size() <= batch.samples.size());
                if (count.unreached == 0) {
                    CHECK(!s.stopped && s.samples == batch.samples);
                    CHECK(certifyBurst(s.samples, kPeak).certified);
                    CHECK(adjacentChannelDbc(s.samples, g) <= kMaskDbc);
                } else {
                    // A stretch over the level: the batch burst holds its whole peak by one gain
                    // (holdPeak); the stream releases each core its certified read allows.
                    const OfdmMembers unheld = assembleMembers(b.frames, level, taps);
                    const Certificate cert = certifyBurst(s.samples, kPeak);
                    const double gain_db =
                        20.0 * std::log10(peakOf(batch.samples) / peakOf(unheld.samples));
                    std::printf(
                        "rung %u %s seed %llu: %zu of %zu stretches unreached; batch "
                        "reached %d, held %.3f dB; stream stopped %d, is unheld %d, "
                        "worst core %.5f of the peak, mask %.1f dBc\n",
                        static_cast<unsigned>(rung.value), anchored ? "anchored" : "chirpless",
                        static_cast<unsigned long long>(seed), count.unreached, count.stretches,
                        batch_reached(unheld), gain_db, s.stopped ? 1 : 0,
                        s.samples == unheld.samples ? 1 : 0, cert.worst_core_peak,
                        adjacentChannelDbc(s.samples, g));
                    stopped += s.stopped ? 1 : 0;
                    // Measured: such a stretch lies in the reserve, under the PEP. The stream
                    // sends the unheld sum whole (no stop, no lost airtime), every core
                    // certified; the batch burst is that sum held by a gain of ~0.04 dB.
                    CHECK(!s.stopped && s.samples == unheld.samples);
                    CHECK(cert.certified);
                    CHECK(adjacentChannelDbc(s.samples, g) <= kMaskDbc);
                }
            }
    }
    std::printf("wideband: %zu bursts, %zu stretches, %zu unreached, %zu streams stopped\n", bursts,
                total.stretches, total.unreached, stopped);
}

}  // namespace ultra::tx
