// CTest FadingVerdictPool: the session's channel class from its frames' fading evidence
// (INV-FADING-VERDICT-001, src/protocol/fading_verdict_pool.hpp): window, AWGN span, carry.
#include "protocol/fading_verdict_pool.hpp"
#include "protocol/engine_trace_codec.hpp"

#include <cmath>
#include <cstdio>

using namespace ultra;
using namespace ultra::protocol;
using fading_cfar::Verdict;

static int g_fail = 0;
#define CHECK(cond, msg)                                                  \
    do {                                                                  \
        if (!(cond)) {                                                    \
            std::printf("FAIL: %s (%s:%d)\n", msg, __FILE__, __LINE__);   \
            ++g_fail;                                                     \
        } else {                                                          \
            std::printf("PASS: %s\n", msg);                               \
        }                                                                 \
    } while (0)

// A frame with a design reading (MC-DPSK): a strong clean one reads z ~0 against Good's 7 +- 2.1.
static FadingEvidence designFrame(float z) {
    FadingEvidence e;
    e.measured = true;
    e.temporal_z = z;
    e.temporal_z_design = 7.0f;
    e.temporal_z_design_sd = 2.1f;
    return e;
}
// A frame with z only (OFDM until its design pair lands).
static FadingEvidence zFrame(float z) {
    FadingEvidence e;
    e.measured = true;
    e.temporal_z = z;
    return e;
}

int main() {
    const uint64_t tc = FadingVerdictPool::coherenceMs();
    CHECK(tc == 4230, "Tc of the design channel (0.1 Hz) is 4.23 s");
    CHECK(FadingVerdictPool::awgnSpanMs() == 2 * tc && FadingVerdictPool::windowMs() == 4 * tc,
          "AWGN span 2 Tc, window 4 Tc");

    {
        FadingVerdictPool p;
        FadingEvidence none;
        CHECK(!p.add(none, 0, true, true) && p.size() == 0, "an unmeasured frame is not pooled");
        FadingEvidence nan_z;
        nan_z.measured = true;
        CHECK(!p.add(nan_z, 0, false, true) && p.size() == 0, "a frame without z is not pooled");
        CHECK(p.verdict() == Verdict::Unknown, "no evidence -> UNKNOWN");
    }

    {
        // One strong clean frame proves AWGN for its window, but not across two fades.
        FadingVerdictPool p;
        p.add(designFrame(-0.3f), 1000, true, true);
        CHECK(p.state().window.verdict == Verdict::Awgn, "one strong clean frame: the window reads AWGN");
        CHECK(p.verdict() == Verdict::Unknown, "... but spans 0 s < 2 Tc -> UNKNOWN");
        p.add(designFrame(0.2f), 6000, true, true);
        CHECK(p.verdict() == Verdict::Unknown, "5 s span < 2 Tc -> UNKNOWN");
        p.add(designFrame(-0.1f), 10000, true, true);
        CHECK(p.verdict() == Verdict::Awgn && !p.state().carried, "9 s span >= 2 Tc -> AWGN");

        // OFDM frames (z only, null) follow: the proving frames age out of the window, the proof holds.
        uint64_t t = 10000;
        for (int i = 0; i < 30; ++i) {
            t += 1000;
            p.add(zFrame((i % 2) ? 0.4f : -0.4f), t, true, true);
        }
        CHECK(p.state().window.verdict == Verdict::Unknown, "z-only window cannot prove AWGN itself");
        CHECK(p.verdict() == Verdict::Awgn && p.state().carried, "the proof carries");

        // One frame at 4 sigma among the window's null frames is not a contradiction.
        t += 1000;
        p.add(zFrame(4.0f), t, true, true);
        CHECK(p.verdict() == Verdict::Awgn, "one 4-sigma frame in a full window keeps AWGN");

        // A channel that starts fading: the window says FADING, the proof is gone.
        int n = 0;
        while (p.verdict() != Verdict::Fading && n < 20) {
            t += 1000;
            p.add(zFrame(3.0f), t, true, true);
            ++n;
        }
        CHECK(p.verdict() == Verdict::Fading && !p.awgnProven(), "a fading window contradicts AWGN");
        CHECK(n > 1, "... on pooled evidence, not the first frame");

        // The fading frames age out with null z-only frames: UNKNOWN, not the old AWGN.
        for (int i = 0; i < 40; ++i) {
            t += 1000;
            p.add(zFrame(0.0f), t, true, true);
        }
        CHECK(p.verdict() == Verdict::Unknown, "after FADING, z-only null frames give UNKNOWN");

        p.clear();
        CHECK(p.size() == 0 && p.verdict() == Verdict::Unknown && !p.awgnProven(), "clear() forgets all");
    }

    {
        // Before any proof, FADING decides on one frame.
        FadingVerdictPool p;
        p.add(zFrame(5.0f), 0, false, false);
        CHECK(p.verdict() == Verdict::Fading, "first frame z 5 -> FADING");
        CHECK(p.state().failed_frames == 1, "a failed frame counts as failed");
    }

    {
        // Below the decode knee, clean frames over any span never prove AWGN.
        FadingVerdictPool p;
        for (uint64_t t = 0; t <= 12000; t += 3000) p.add(designFrame(0.0f), t, true, false);
        CHECK(p.verdict() == Verdict::Unknown, "clean frames below the knee -> UNKNOWN");
        CHECK(p.state().awgn_span_ms == 0, "below-knee frames give no AWGN span");
    }

    {
        // Out-of-order times count at the newest seen: the span reads short, never long.
        FadingVerdictPool p;
        p.add(designFrame(0.0f), 20000, true, true);
        p.add(designFrame(0.0f), 5000, true, true);
        CHECK(p.state().awgn_span_ms == 0 && p.verdict() == Verdict::Unknown, "a late frame adds no span");
    }

    {
        // A burst of OFDM frames at one instant is bounded.
        FadingVerdictPool p;
        for (int i = 0; i < 300; ++i) p.add(zFrame(0.0f), 1000, true, true);
        CHECK(p.size() == FadingVerdictPool::kCapacity, "the pool holds at most kCapacity frames");
    }

    {
        // The trace record carries the whole evidence and the call's arguments, so a replay feeds the
        // pool exactly what the recording did.
        trace::FrameFadingObs o;
        o.evidence = designFrame(1.25f);
        o.evidence.temporal_z_design_skew = -0.9f;
        o.evidence.index = 0.4f;
        o.evidence.symbols = 81;
        o.evidence.carriers = 8;
        o.modem_ms = 123456789012ull;
        o.decoded = false;
        o.above_knee = true;
        trace::BodyWriter w;
        o.encode(w);
        const Bytes body = w.take();
        trace::BodyReader r(body);
        const trace::FrameFadingObs d = trace::FrameFadingObs::decode(r);
        CHECK(r.ok() && d.evidence.measured && d.evidence.temporal_z == 1.25f &&
                  d.evidence.temporal_z_design == 7.0f && d.evidence.temporal_z_design_sd == 2.1f &&
                  d.evidence.temporal_z_design_skew == -0.9f && d.evidence.index == 0.4f &&
                  std::isnan(d.evidence.frequency) && d.evidence.symbols == 81 && d.evidence.carriers == 8 &&
                  d.modem_ms == o.modem_ms && !d.decoded && d.above_knee,
              "FrameFading trace record round-trips");
    }

    {
        // The decision cells ride the record when set; a record without them keeps the old bytes.
        trace::FrameFadingObs o;
        o.evidence = designFrame(0.5f);
        trace::BodyWriter w0;
        o.encode(w0);
        const Bytes old_body = w0.take();
        o.evidence.decision_cells = 2592;
        trace::BodyWriter w1;
        o.encode(w1);
        const Bytes new_body = w1.take();
        trace::BodyReader r0(old_body), r1(new_body);
        const auto d0 = trace::FrameFadingObs::decode(r0);
        const auto d1 = trace::FrameFadingObs::decode(r1);
        CHECK(new_body.size() == old_body.size() + 4 && r0.ok() && r1.ok() && r0.atEnd() && r1.atEnd() &&
                  d0.evidence.decision_cells == 0 && d1.evidence.decision_cells == 2592,
              "decision_cells round-trips; a record without it is byte-identical to an older one");
    }

    {
        // The effect-size floor (fading_cfar.hpp): z_design / decision_cells. A strong clean link whose
        // frames read z 3.5 against a design of 8000 over 2000 cells (floor 4) is no evidence of fading;
        // without the cell count the same frames read FADING.
        FadingVerdictPool with, without;
        for (uint64_t t = 0; t <= 9000; t += 1000) {
            FadingEvidence e = designFrame(3.5f);
            e.temporal_z_design = 8000.0f;
            e.temporal_z_design_sd = 4000.0f;
            without.add(e, t, true, true);
            e.decision_cells = 2000;
            with.add(e, t, true, true);
        }
        CHECK(without.verdict() == Verdict::Fading, "z 3.5 on every frame, no floor -> FADING");
        CHECK(with.verdict() != Verdict::Fading && with.state().window.verdict != Verdict::Fading,
              "the same frames over a floor of 4 -> not FADING");
        FadingVerdictPool real;
        for (uint64_t t = 0; t <= 9000; t += 1000) {
            FadingEvidence e = designFrame(6000.0f);
            e.temporal_z_design = 8000.0f;
            e.temporal_z_design_sd = 4000.0f;
            e.decision_cells = 2000;
            real.add(e, t, true, true);
        }
        CHECK(real.verdict() == Verdict::Fading, "a real fade (z at 0.75 of its design) is far above the floor");
    }

    std::printf("%s (%d failures)\n", g_fail ? "FAILED" : "ALL PASSED", g_fail);
    return g_fail ? 1 : 0;
}
