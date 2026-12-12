// CTest FadingCfar: the three-state channel class (INV-FADING-CFAR-001, src/protocol/fading_cfar.hpp).
#include "protocol/fading_cfar.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace ultra::protocol::fading_cfar;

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

// Frames above their rung's decode knee unless a case says otherwise.
static Verdict run(std::vector<Evidence> v) {
    for (Evidence& e : v) e.above_knee = true;
    return classify(v.data(), v.size()).verdict;
}

int main() {
    // No evidence: unknown, and unknown reads as fading.
    CHECK(run({}) == Verdict::Unknown, "no frames -> UNKNOWN");
    CHECK(treatAsFading(Verdict::Unknown) && treatAsFading(Verdict::Fading) && !treatAsFading(Verdict::Awgn),
          "only AWGN takes the AWGN branch");
    CHECK(run({{NAN, 7.0f, 2.0f}, {NAN, NAN, NAN}}) == Verdict::Unknown, "unmeasured frames carry no evidence");

    // A strong clean frame (10 dB DBPSK CONNECT: z -0.3 against Good's 7.0 +- 2.1) rules fading out alone.
    CHECK(run({{-0.3f, 7.0f, 2.1f}}) == Verdict::Awgn, "one strong clean frame -> AWGN");
    // A weak clean frame (z_design 2 +- 1.2) cannot; eight of them can (16 - 3 sqrt(8 x 1.44) = 5.8 > 0).
    CHECK(run({{0.0f, 2.0f, 1.2f}}) == Verdict::Unknown, "one weak frame -> UNKNOWN");
    std::vector<Evidence> weak8(8, Evidence{0.0f, 2.0f, 1.2f});
    CHECK(run(weak8) == Verdict::Awgn, "eight weak clean frames -> AWGN");

    // Fading: one frame over 3, or several modest ones pooled (Stouffer: 4 x 1.8 / 2 = 3.6).
    CHECK(run({{5.0f, 7.0f, 2.1f}}) == Verdict::Fading, "z 5 -> FADING");
    CHECK(run({{1.8f, 2.0f, 1.2f}}) == Verdict::Unknown, "z 1.8 alone -> UNKNOWN");
    std::vector<Evidence> mod4(4, Evidence{1.8f, 2.0f, 1.2f});
    CHECK(run(mod4) == Verdict::Fading, "four z 1.8 frames pooled -> FADING");

    // A frame at the design channel's low tail (z 3 below its design mean, 1.4 sd) is not AWGN.
    CHECK(run({{4.0f, 7.0f, 2.1f}}) != Verdict::Awgn, "z within 3 sd of Good's reading -> not AWGN");

    // The design reading's heavy lower tail moves the AWGN bound: against 8.2 +- 1.6 with skew -1.3
    // (clamped to -1) z must read below 8.2 + 1.6 (-3 - 1.33) = 1.19; the residual -4.3 frame of the
    // validation (z 1.22) that a symmetric bound (3.35) called AWGN stays UNKNOWN.
    CHECK(run({{1.22f, 8.21f, 1.62f, -1.3f}}) == Verdict::Unknown, "skewed design: z 1.22 vs 8.2 +- 1.6 -> UNKNOWN");
    CHECK(run({{1.22f, 8.21f, 1.62f}}) == Verdict::Awgn, "the same frame without skew would read AWGN");
    CHECK(run({{0.3f, 8.21f, 1.62f, -1.3f}}) == Verdict::Awgn, "skewed design: z 0.3 -> AWGN");
    // Skew beyond -1 is clamped (the first-order term overshoots): g -2 moves the point as g -1 does,
    // 8.2 + 1.6 (-3 - 1.33) = 1.19.
    CHECK(run({{1.0f, 8.21f, 1.62f, -2.0f}}) == Verdict::Awgn, "skew -2 clamped to -1: z 1.0 -> AWGN");
    CHECK(run({{1.3f, 8.21f, 1.62f, -2.0f}}) == Verdict::Unknown, "skew -2 clamped to -1: z 1.3 -> UNKNOWN");

    // Frames without a design (an OFDM member before its static profile): z counts, AWGN needs a design.
    CHECK(run({{0.0f, NAN, NAN}}) == Verdict::Unknown, "no design -> never AWGN");
    CHECK(run({{4.0f, NAN, NAN}}) == Verdict::Fading, "no design, z 4 -> FADING");
    std::vector<Evidence> mixed_v{{0.0f, NAN, NAN, NAN, true}, {-0.3f, 7.0f, 2.1f, NAN, true}};
    const Result mixed = classify(mixed_v.data(), 2);
    CHECK(mixed.frames == 2 && mixed.verdict == Verdict::Awgn, "AWGN test over the frames with a design");

    // Below the decode knee a decoded frame is a survivor: it may say FADING, never AWGN.
    std::vector<Evidence> below{{-0.3f, 7.0f, 2.1f}};
    CHECK(classify(below.data(), 1).verdict == Verdict::Unknown, "clean frame below the knee -> UNKNOWN");
    std::vector<Evidence> below_f{{5.0f, 7.0f, 2.1f}};
    CHECK(classify(below_f.data(), 1).verdict == Verdict::Fading, "z 5 below the knee -> FADING");
    std::vector<Evidence> part{{-0.3f, 7.0f, 2.1f, NAN, false}, {-0.3f, 7.0f, 2.1f, NAN, true}};
    const Result pr = classify(part.data(), 2);
    CHECK(pr.frames == 2 && pr.verdict == Verdict::Awgn, "AWGN test over the frames above the knee");

    // The effect-size floor: FADING on the excess over it, sum (z - z_floor) / sqrt(N) > 3. AWGN is
    // judged on z itself.
    {
        Evidence e{5.0f, NAN, NAN, NAN, true};
        std::vector<Evidence> v{e};
        CHECK(classify(v.data(), 1).verdict == Verdict::Fading, "z 5, no floor -> FADING");
        v[0].z_floor = 2.5f;
        CHECK(classify(v.data(), 1).verdict == Verdict::Unknown, "z 5 over a floor of 2.5 -> UNKNOWN");
        v[0].z_floor = NAN;
        CHECK(classify(v.data(), 1).verdict == Verdict::Fading, "a NaN floor is no floor");
        std::vector<Evidence> clean{{0.2f, 8.0f, 2.0f, NAN, true, 0.5f}};
        CHECK(classify(clean.data(), 1).verdict == Verdict::Awgn, "a floor leaves the AWGN test alone");
    }

    std::printf("%s (%d failures)\n", g_fail ? "FAILED" : "ALL PASSED", g_fail);
    return g_fail ? 1 : 0;
}
