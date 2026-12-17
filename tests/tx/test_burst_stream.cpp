// The streamed burst (tx.md, Streaming a join; The safe stop): fed its frames one at a time, it
// releases cores before the burst is whole, the released samples are assembleMembers' bit for bit
// when nothing is refused, every armed stop is stopTail's at its boundary and ends inside the
// burst, and a core that cannot certify ends the stream at the last released one.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "joined_burst.hpp"
#include "phy/ofdm.hpp"
#include "tx/burst_stream.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/release_bound.hpp"
#include "tx/stop_tail.hpp"

namespace ultra::tx {

namespace {

struct Streamed {
    std::vector<float> samples;
    std::vector<std::vector<float>> stops;  // the armed stop after each released core
    std::vector<std::size_t> boundaries;    // where each released core ends
    std::size_t released_before_finish = 0;
    bool stopped = false;
};

// Runs a stream over `frames`, pulling every releasable core after each frame arrives, and arming
// a stop after each release (read back through stop(), on a copy so the stream goes on). Checks
// that no core waits once the frames reach past it by streamLookahead.
Streamed stream(std::span<const OfdmFrameOnAir> frames, double peak, const phy::OfdmGeometry& g,
                std::span<const float> taps) {
    BurstStream s(peak, g, taps);
    Streamed out;
    auto drain = [&] {
        while (true) {
            BurstStream::Next n = s.next();
            if (n.step == BurstStream::Step::Wait || n.step == BurstStream::Step::End) return;
            if (n.step == BurstStream::Step::Stop) {
                out.stopped = true;
                out.samples.insert(out.samples.end(), n.samples.begin(), n.samples.end());
                return;
            }
            out.samples.insert(out.samples.end(), n.samples.begin(), n.samples.end());
            out.boundaries.push_back(s.released());
            BurstStream copy = s;
            out.stops.push_back(copy.stop());
        }
    };
    // streamLookahead bounds the wait: once the frames reach a core's end plus it, that core is
    // out.
    const std::size_t lookahead = streamLookahead(taps.size());
    std::size_t at = frames.empty() ? 0 : frames.front().frame_start;
    for (const OfdmFrameOnAir& frame : frames) {
        s.add(frame);
        at += frame.frame_samples;
        drain();
        if (out.stopped) return out;
        CHECK(s.released() + kCertifiedCore + lookahead > at);
    }
    out.released_before_finish = s.released();
    s.finish();
    drain();
    return out;
}

struct Made {
    BurstCase c;
    Joined joined;
    double level;
};
std::optional<Made> made(const phy::OfdmGeometry& g, int rung, std::uint64_t seed = 7) {
    std::optional<BurstCase> c = burstCase(g, RungCode{static_cast<std::uint8_t>(rung)});
    if (!c) return std::nullopt;
    const double level = limitLevel(g, kBurstPeak);
    c->settings.taps = c->taps;
    c->settings.peak = level;
    Joined j = thirteenMembers(*c, seed);
    return Made{.c = std::move(*c), .joined = std::move(j), .level = level};
}

// Every armed stop is stopTail's at its boundary of the batch burst and ends inside it, so a
// key-down of the burst's length holds it; the last, at the burst's natural end, is empty.
void checkStops(const Streamed& s, std::span<const float> batch, std::span<const float> taps) {
    for (std::size_t k = 0; k < s.stops.size(); ++k) {
        const std::size_t boundary = s.boundaries[k];
        if (boundary == batch.size())
            CHECK(s.stops[k].empty());
        else
            CHECK(s.stops[k] == stopTail(batch, boundary, taps));
        CHECK(boundary + s.stops[k].size() <= batch.size());
    }
}

}  // namespace

// Nothing refused, the stream's samples are the batch join pass's bit for bit, most of them
// released before the last frame arrived; every armed stop is stopTail's at its boundary.
ULTRA_TEST(aStreamIsTheBatchBurstAndArmsEachStop) {
    struct Case {
        const phy::OfdmGeometry* geometry;
        int rung;
    };
    for (const Case k :
         {Case{&phy::kWideOfdm, 4}, Case{&phy::kWideOfdm, 5}, Case{&phy::kNarrowOfdm, 4}}) {
        std::optional<Made> m = made(*k.geometry, k.rung);
        CHECK(m.has_value());
        if (!m) continue;
        const OfdmMembers batch = assembleMembers(m->joined.members, m->level, m->c.taps);
        const Streamed s = stream(m->joined.members, kBurstPeak, *k.geometry, m->c.taps);
        std::printf("%s rung %d: %zu samples, %zu released before the last frame, %zu stops\n",
                    *k.geometry == phy::kNarrowOfdm ? "500 Hz" : "wide", k.rung, s.samples.size(),
                    s.released_before_finish, s.stops.size());
        CHECK(batch.join.reached);
        CHECK(!s.stopped);
        CHECK(s.samples == batch.samples);
        CHECK(s.released_before_finish > batch.samples.size() / 2);
        checkStops(s, batch.samples, m->c.taps);
    }
}

// The design spread holds ordinary data: a thirteen-member wideband burst at every OFDM rung, on
// seeds the old measured design never saw, streams to its end without a stop.
ULTRA_TEST(aThirteenMemberWidebandBurstStreamsWholeAtEveryRung) {
    for (int rung = 4; rung <= 13; ++rung) {
        for (const std::uint64_t seed : {101U, 202U}) {
            std::optional<Made> m = made(phy::kWideOfdm, rung, seed);
            CHECK(m.has_value());
            if (!m) continue;
            const Streamed s = stream(m->joined.members, kBurstPeak, phy::kWideOfdm, m->c.taps);
            const Certificate c = certifyBurst(s.samples, kBurstPeak);
            std::printf("wide rung %d seed %llu: B %.1f of %.1f, worst core %.4f, %s\n", rung,
                        static_cast<unsigned long long>(seed), c.spread,
                        spreadDesign(phy::kWideOfdm), c.worst_core_peak,
                        s.stopped ? "STOPPED" : "whole");
            CHECK(!s.stopped);
            CHECK(c.certified);
        }
    }
}

// A frame 10 % louder in the middle of the burst: the batch burst no longer certifies, so the
// stream stops before that frame's end (its quiet LTS may still go out: the certificate is the
// envelope's, not the frame's) with the last released core's stop, and what went out certifies.
ULTRA_TEST(aCoreThatCannotCertifyEndsTheStreamAtTheLastReleasedOne) {
    std::optional<Made> m = made(phy::kWideOfdm, 4);
    CHECK(m.has_value());
    if (!m) return;
    std::vector<OfdmFrameOnAir> frames = m->joined.members;
    constexpr std::size_t kLoud = 6;
    for (float& x : frames[kLoud].samples)
        x *= 1.1F;
    const OfdmMembers batch = assembleMembers(frames, m->level, m->c.taps);
    CHECK(!certifyBurst(batch.samples, kBurstPeak).certified);
    const std::size_t loud_end = batch.frame_starts[kLoud] + frames[kLoud].frame_samples;
    const Streamed s = stream(frames, kBurstPeak, phy::kWideOfdm, m->c.taps);
    CHECK(s.stopped);
    const std::size_t released = s.boundaries.empty() ? 0 : s.boundaries.back();
    std::printf("stopped after %zu samples (the loud frame: %zu to %zu)\n", released,
                batch.frame_starts[kLoud], loud_end);
    CHECK(released > 0 && released < loud_end);
    CHECK(certifyBurst(s.samples, kBurstPeak).certified);
}

// A burst over its PEP from the first core (frames limited for a PEP 10 % higher) stops before
// anything goes out.
ULTRA_TEST(aBurstThatCannotCertifyItsFirstCoreSendsNothing) {
    std::optional<Made> m = made(phy::kWideOfdm, 4);
    CHECK(m.has_value());
    if (!m) return;
    const Streamed s = stream(m->joined.members, kBurstPeak * 0.9, phy::kWideOfdm, m->c.taps);
    CHECK(s.stopped && s.samples.empty() && s.stops.empty());
}

// The burst's last quarter core louder by 10 %: the stream refuses its final core, one it reaches
// after the last frame is in (no lookahead left), and stops with the stop armed at the core before
// it, itself released after the last frame. That stop ends inside
// the burst, so the key-down (the burst's announced length) holds every sample sent, and what went
// out certifies. The 500 Hz band's stop is the longer, so both geometries.
ULTRA_TEST(aStopAfterTheLastFrameEndsInsideTheBurst) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        std::optional<Made> m = made(*g, 4);
        CHECK(m.has_value());
        if (!m) continue;
        std::vector<OfdmFrameOnAir> frames = m->joined.members;
        std::vector<float>& last = frames.back().samples;
        const std::size_t loud = std::min(last.size(), kCertifiedCore / 4);
        for (std::size_t n = last.size() - loud; n < last.size(); ++n)
            last[n] *= 1.1F;
        const OfdmMembers batch = assembleMembers(frames, m->level, m->c.taps);
        const Streamed s = stream(frames, kBurstPeak, *g, m->c.taps);
        const std::size_t released = s.boundaries.empty() ? 0 : s.boundaries.back();
        std::printf("%s: stopped at %zu (%zu released before the last frame), %zu sent of %zu\n",
                    *g == phy::kNarrowOfdm ? "500 Hz" : "wide", released, s.released_before_finish,
                    s.samples.size(), batch.samples.size());
        CHECK(s.stopped && released > s.released_before_finish);
        CHECK(s.samples.size() <= batch.samples.size());
        CHECK(certifyBurst(s.samples, kBurstPeak).certified);
    }
}

// A shortened core's stop lands inside the previous core's right guard: arming it must read that
// core again on the stopped burst. Two pulses at the end of the first core give it a peak; two more
// in its right guard partly cancel there, and the stop replaces the later one. The PEP sits between
// the first core's read on the burst and on the stopped burst at the same final B, so the stopped
// burst fails to certify only through that core: the stream must refuse the shortened core and
// stop after the first.
ULTRA_TEST(aShortenedCoresStopRereadsTheCoreBeforeIt) {
    const phy::OfdmGeometry& g = phy::kNarrowOfdm;
    const std::optional<BurstCase> c = burstCase(g, RungCode{4});
    CHECK(c.has_value());
    if (!c) return;
    const std::size_t core = kCertifiedCore;
    const std::size_t t = stopTailSamples(c->taps.size());
    const std::size_t n = 2 * core + 1;
    const std::size_t shortened_end = n - t;
    std::vector<float> x(n, 0.0F);
    x[core - 2] = 0.25F;
    x[core - 1] = 0.5F;
    x[core + t] = -0.25F;
    x[2 * core - 2] = 0.25F;
    std::vector<float> y(x.begin(), x.begin() + static_cast<std::ptrdiff_t>(shortened_end));
    const std::vector<float> tail = stopTail(x, shortened_end, c->taps);
    y.insert(y.end(), tail.begin(), tail.end());

    ReleaseBound sums(1.0);
    CHECK(sums.append(y));
    const double p = readCore(x, 0, core, 1.0).peak;
    const double q = readCore(y, 0, core, 1.0).peak;
    CHECK(q > p);
    const double peak = ((p + q) / 2 + certifiedFactor() * sums.spread()) / (1 + kLimitTolerance);
    CHECK(certifyBurst(x, peak).certified);
    CHECK(!certifyBurst(y, peak).certified);

    BurstStream bs(peak, g, c->taps);
    bs.add(OfdmFrameOnAir{.samples = x, .frame_start = 0, .frame_samples = n, .lts_samples = 0});
    bs.finish();
    const BurstStream::Next first = bs.next();
    CHECK(first.step == BurstStream::Step::Release && first.samples.size() == core);
    const BurstStream::Next second = bs.next();
    CHECK(second.step == BurstStream::Step::Stop);
    CHECK(bs.released() == core);
    CHECK(second.samples == stopTail(x, core, c->taps));
    std::vector<float> sent = first.samples;
    sent.insert(sent.end(), second.samples.begin(), second.samples.end());
    CHECK(certifyBurst(sent, peak).certified);
}

}  // namespace ultra::tx
