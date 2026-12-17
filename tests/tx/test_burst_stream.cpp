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

namespace {

// Thirteen members trimmed at the end so the last core decision has kCertifiedCore + `r` left, and
// the core before it 3 % louder over its last quarter, near the limit yet released (Codex on #330:
// a shortened core's stop lands inside that core's right guard).
std::optional<std::vector<OfdmFrameOnAir>> remainderCase(const Made& m, std::size_t r) {
    std::vector<OfdmFrameOnAir> frames = m.joined.members;
    const std::size_t length = assembleMembers(frames, m.level, m.c.taps).samples.size();
    const std::size_t trim = (length % kCertifiedCore + kCertifiedCore - r) % kCertifiedCore;
    OfdmFrameOnAir& last = frames.back();
    const std::size_t before = kCertifiedCore + r;  // the shortened core's start, from the end
    if (trim >= last.frame_samples || before + kCertifiedCore + trim > last.samples.size())
        return std::nullopt;
    last.samples.resize(last.samples.size() - trim);
    last.frame_samples -= trim;
    const std::size_t end = last.samples.size() - before;
    for (std::size_t n = end - kCertifiedCore / 4; n < end; ++n)
        last.samples[n] *= 1.03F;
    return frames;
}

// Every stop armed in `s` certifies on the stopped burst read whole; whether one was a shortened
// core's (a stop ending neither a full core nor the natural end).
bool stopsCertify(const Streamed& s) {
    bool shortened = false;
    for (std::size_t k = 0; k < s.stops.size(); ++k) {
        std::vector<float> stopped(
            s.samples.begin(), s.samples.begin() + static_cast<std::ptrdiff_t>(s.boundaries[k]));
        stopped.insert(stopped.end(), s.stops[k].begin(), s.stops[k].end());
        CHECK(certifyBurst(stopped, kBurstPeak).certified);
        shortened = shortened || (!s.stops[k].empty() && s.boundaries[k] % kCertifiedCore != 0);
    }
    return shortened;
}

}  // namespace

// Every stop the stream arms certifies on the stopped burst, read whole: the released audio, then
// the stop. Remainders 1, T - 1, T and T + 1 past a full core, with T the stop's length, put the
// last stop inside the previous core's right guard (r < T) or just past it.
ULTRA_TEST(everyArmedStopCertifiesOnTheStoppedBurst) {
    for (const phy::OfdmGeometry* g : {&phy::kWideOfdm, &phy::kNarrowOfdm}) {
        std::optional<Made> m = made(*g, 4);
        CHECK(m.has_value());
        if (!m) continue;
        const std::size_t t = stopTailSamples(m->c.taps.size());
        for (const std::size_t r : {std::size_t{1}, t - 1, t, t + 1}) {
            const std::optional<std::vector<OfdmFrameOnAir>> frames = remainderCase(*m, r);
            CHECK(frames.has_value());
            if (!frames) continue;
            const Streamed s = stream(*frames, kBurstPeak, *g, m->c.taps);
            const bool shortened = stopsCertify(s);
            CHECK(s.stopped || shortened == (r < t));
        }
    }
}

}  // namespace ultra::tx
