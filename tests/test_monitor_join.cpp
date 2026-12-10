// Joining mid-QSO, the codec side (INV-MONITOR-SEED-001, src/gui/modem/monitor_seed_book.hpp,
// docs/MONITOR_MODE_DESIGN_2026_12_07.md "Step 5"). A compact OFDM DATA frame carries no address:
// its turbo CRC-32C is XORed with its direction's seed (INV-OFDM-FRAME-001), so a monitor that did
// not hear the session's CONNECT decodes against the seeds it knows and solves the seed of a frame
// none verifies.
//
//  1. turbo::decode: a frame sent with seed S verifies with S among extra_crc_seeds (the index is
//     named); without it, a CONVERGED decode solves S (crc32c(info) XOR the transmitted CRC); with
//     neither option set the decode is the station's, unchanged (no solve, no extra match).
//  2. ofdm_frame::decodeSeedSearch: verified with a hypothesis -> the station's frame bit for bit;
//     no hypothesis -> a CANDIDATE carrying S and the frame's header, rebuilt to the station's
//     frame with the right addresses; a partly filled frame's pad is checked; the v2 layout still
//     verifies plain; solve off -> nothing.
//  3. False accept, measured (the hard rule: a solved seed is a candidate, never a frame):
//     - noise blocks (no signal) and frames near the waterfall, decoded with 64 wrong hypotheses
//       and the solve on: no decode verifies, and every candidate IS the frame that was sent
//       (its seed and its information bytes);
//     - another session's frames: never verified with this session's seeds; their candidates
//       carry their own session's seed.
//     The analytic bound per candidate (wrong codeword): header CRC-16 XOR the seed's low 16 bits
//     (2^-16) x a length that fits and the PRBS pad after it (sum over lengths ~2^-16) ~ 2^-32;
//     MonitorStation then needs an independent 32-bit match (a second frame of the seed with
//     another seq, or a heard pair's seed) before anything is shown.
//  4. mcdpsk_frame::decodeSeedSearch (BUG-MONITOR-MCDPSK-NO-JOIN), at every MC-DPSK rung: verified
//     with a hypothesis -> the station's frame bit for bit; no hypothesis -> a candidate carrying
//     the MC-DPSK seed, rebuilt to the station's frame; solve off -> nothing; the frame-shape test
//     (VERSION_V2, a length that fits, the zero pad) fails on one pad bit; and the MC-DPSK seed maps
//     to the direction's OFDM seed (one seed space for the monitor's book). Noise and other
//     sessions' frames: nothing verifies, every candidate is the frame that was sent.
#include "fec/turbo_codec.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <span>
#include <string>
#include <vector>

using namespace ultra;
namespace v2 = ultra::protocol::v2;
namespace of = ultra::protocol::ofdm_frame;
namespace turbo = ultra::fec::turbo;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

const uint32_t kA = v2::hashCallsign("ALPHA");
const uint32_t kB = v2::hashCallsign("BRAVO");
const uint32_t kC = v2::hashCallsign("CHARLIE");
const uint32_t kD = v2::hashCallsign("DELTA");
constexpr int kAirBlockBits = static_cast<int>(v2::LDPC_CODEWORD_BITS);

std::vector<float> clean(const Bytes& air, size_t bits) {
    std::vector<float> llr(bits);
    for (size_t i = 0; i < bits; ++i) llr[i] = ((air[i / 8] >> (7 - (i % 8))) & 1) ? -8.0f : 8.0f;
    return llr;
}

// BPSK over AWGN at Es/N0 `esn0` (linear), exact LLRs.
std::vector<float> awgn(const Bytes& air, size_t bits, double esn0, std::mt19937_64& rng) {
    const double s2 = 1.0 / (2.0 * esn0);
    std::normal_distribution<double> nd(0.0, std::sqrt(s2));
    std::vector<float> llr(bits);
    for (size_t i = 0; i < bits; ++i) {
        const double y = (((air[i / 8] >> (7 - (i % 8))) & 1) ? -1.0 : 1.0) + nd(rng);
        llr[i] = static_cast<float>(std::clamp(2.0 * y / s2, -20.0, 20.0));
    }
    return llr;
}

Bytes randomBytes(std::mt19937_64& rng, size_t n) {
    Bytes b(n);
    for (auto& x : b) x = static_cast<uint8_t>(rng() & 0xFF);
    return b;
}

size_t compactCapacity(CodeRate rate, int cw) { return of::infoBytesFor(rate, cw) - of::kHeaderBytes; }

// A compact DATA frame src -> dst on the air, as a session sends it.
Bytes compactAir(const std::string& src, const std::string& dst, uint16_t seq, const Bytes& payload,
                 CodeRate rate, int cw) {
    const auto frame =
        v2::makeFixedDataFrame(src, dst, seq, payload, rate, cw, compactCapacity(rate, cw));
    const auto air = of::encode(frame.serialize(), rate, cw, of::Position{});
    return air ? *air : Bytes{};
}

const char* rateName(CodeRate r) {
    switch (r) {
        case CodeRate::R1_4: return "R1/4";
        case CodeRate::R1_2: return "R1/2";
        case CodeRate::R2_3: return "R2/3";
        case CodeRate::R3_4: return "R3/4";
        default: return "?";
    }
}

// ---------------------------------------------------------------------------------------------
void testTurboSeeds() {
    std::printf("\n--- turbo::decode: extra seeds and the seed solve ---\n");
    std::mt19937_64 rng(11);
    const CodeRate rate = CodeRate::R1_2;
    const int cw = 4;
    const size_t info = of::infoBytesFor(rate, cw);
    const uint32_t S = of::sessionCrcSeed(kA, kB);
    const Bytes data = randomBytes(rng, info);
    const Bytes air = turbo::encode(data, cw * kAirBlockBits, S);
    const auto llr = clean(air, static_cast<size_t>(cw * kAirBlockBits));
    const std::span<const float> sp(llr.data(), llr.size());
    {
        turbo::DecodeOptions o;
        const auto r = turbo::decode(sp, info, o);
        check(!r.crc_ok && !r.seed_solved && r.matched_extra_seed < 0,
              "the station's decode without the seed: fails, nothing solved, nothing matched");
    }
    {
        turbo::DecodeOptions o;
        o.crc_seed = S;
        const auto r = turbo::decode(sp, info, o);
        check(r.crc_ok && r.matched_extra_seed < 0 && r.info_bytes == data,
              "with the session's seed: verified, as on a station");
    }
    {
        const uint32_t extra[] = {S ^ 1u, 0x12345678u, S};
        turbo::DecodeOptions o;
        o.extra_crc_seeds = std::span<const uint32_t>(extra, 3);
        const auto r = turbo::decode(sp, info, o);
        check(r.crc_ok && r.matched_extra_seed == 2 && r.info_bytes == data,
              "S third among extra seeds: verified, index 2 named");
    }
    {
        const uint32_t extra[] = {S ^ 1u};
        turbo::DecodeOptions o;
        o.extra_crc_seeds = std::span<const uint32_t>(extra, 1);
        o.solve_crc_seed = true;
        const auto r = turbo::decode(sp, info, o);
        check(!r.crc_ok && r.seed_solved && r.solved_crc_seed == S && r.stop == turbo::Stop::Stuck &&
                  r.info_bytes == data,
              "no matching seed, solve on: the converged decode solves S (a candidate, not a pass)");
    }
    {
        turbo::DecodeOptions o;
        o.solve_crc_seed = true;
        o.early_fail = false;  // never declared converged
        const auto r = turbo::decode(sp, info, o);
        check(!r.crc_ok && !r.seed_solved, "the solve needs convergence (Stop::Stuck)");
    }
}

// ---------------------------------------------------------------------------------------------
void testSeedSearch() {
    std::printf("\n--- ofdm_frame::decodeSeedSearch: verified, candidate, pad, v2 layout ---\n");
    std::mt19937_64 rng(12);
    const uint32_t S = of::sessionCrcSeed(kA, kB);
    struct G {
        CodeRate rate;
        int cw;
    };
    const G geos[] = {{CodeRate::R1_4, 2}, {CodeRate::R1_2, 4}, {CodeRate::R2_3, 8}, {CodeRate::R3_4, 8}};
    const of::SeedHypothesis hyps[] = {{of::sessionCrcSeed(kC, kD), kC, kD},
                                       {of::sessionCrcSeed(kB, kA), kB, kA},
                                       {S, kA, kB}};
    int verified = 0, rebuilt = 0, candidates = 0, nothing = 0, pads = 0, cases = 0, pad_cases = 0;
    for (const G& g : geos) {
        const size_t cap = compactCapacity(g.rate, g.cw);
        for (size_t len : {cap, cap / 3}) {
            ++cases;
            const Bytes air = compactAir("ALPHA", "BRAVO", 0x0102, randomBytes(rng, len), g.rate, g.cw);
            const auto llr = clean(air, static_cast<size_t>(g.cw * kAirBlockBits));
            const auto station = of::decode(llr, g.rate, g.cw, kA, kB, true);
            const auto v = of::decodeSeedSearch(llr, g.rate, g.cw, hyps, true);
            if (station.ok && v.decoded.ok && v.decoded.compact && v.matched == 2 && !v.candidate &&
                v.decoded.frame == station.frame) {
                ++verified;
            }
            const auto c = of::decodeSeedSearch(
                llr, g.rate, g.cw, std::span<const of::SeedHypothesis>(hyps, 2), true);
            if (!c.decoded.ok && c.candidate && c.candidate_seed == S &&
                c.candidate_header.seq == 0x0102 && c.candidate_header.length == len) {
                ++candidates;
                if (of::rebuildFrame(c.candidate_info, c.candidate_header, g.cw, kA, kB) ==
                    station.frame) {
                    ++rebuilt;
                }
            }
            const auto n = of::decodeSeedSearch(
                llr, g.rate, g.cw, std::span<const of::SeedHypothesis>(hyps, 2), false);
            if (!n.decoded.ok && !n.candidate) ++nothing;
            if (len < cap && c.candidate) {
                ++pad_cases;
                Bytes bad = c.candidate_info;
                bad.back() ^= 0x01;
                if (of::padMatches(c.candidate_info, c.candidate_header) &&
                    !of::padMatches(bad, c.candidate_header)) {
                    ++pads;
                }
            }
        }
    }
    check(verified == cases, "a hypothesis verifies: the station's frame, bit for bit (" +
                                 std::to_string(verified) + "/" + std::to_string(cases) + ")");
    check(candidates == cases, "no hypothesis: a candidate with S, seq and length (" +
                                   std::to_string(candidates) + "/" + std::to_string(cases) + ")");
    check(rebuilt == cases, "the candidate rebuilt with the right addresses is the station's frame");
    check(nothing == cases, "solve off: no frame, no candidate");
    check(pad_cases > 0 && pads == pad_cases, "a partly filled frame: its PRBS pad checked, one bit off fails");

    const auto v2frame =
        v2::makeFixedDataFrame("ALPHA", "BRAVO", 5, randomBytes(rng, 20), CodeRate::R1_2, 4);
    const Bytes air = v2::encodeTurboFixedFrame(v2frame.serialize(), CodeRate::R1_2, 4);
    const auto r = of::decodeSeedSearch(clean(air, 4 * kAirBlockBits), CodeRate::R1_2, 4,
                                        std::span<const of::SeedHypothesis>(hyps, 3), true);
    check(r.decoded.ok && !r.decoded.compact && !r.candidate && r.matched < 0,
          "the v2 layout (plain CRC) verifies as on a station, no candidate");
}

// ---------------------------------------------------------------------------------------------
void testFalseAccept() {
    std::printf("\n--- False accept: noise, the waterfall, another session ---\n");
    std::mt19937_64 rng(13);
    std::vector<of::SeedHypothesis> wrong;
    for (int i = 0; i < 64; ++i) {
        const uint32_t s = static_cast<uint32_t>(rng());
        wrong.push_back({s != 0 ? s : 1u, 0x111111u + static_cast<uint32_t>(i), 0x222222u});
    }
    const std::span<const of::SeedHypothesis> wrong_span(wrong.data(), wrong.size());
    struct G {
        CodeRate rate;
        int cw;
        double esn0_lo;  // Es/N0 (linear) near this geometry's waterfall
    };
    // Turbo waterfalls (BPSK, AWGN; turbo_codec.hpp's measurements): Eb/N0 ~ 0.5-2.5 dB.
    const G geos[] = {{CodeRate::R1_4, 4, 0.26}, {CodeRate::R1_2, 8, 0.56},
                      {CodeRate::R2_3, 8, 0.92}, {CodeRate::R3_4, 8, 1.22}};

    // (a) Noise: no signal at all.
    constexpr int kNoiseBlocks = 150;
    size_t noise_decodes = 0, noise_solved = 0, noise_ok = 0, noise_candidates = 0;
    double seed_search_ms = 0.0, station_ms = 0.0;
    for (const G& g : geos) {
        const size_t bits = static_cast<size_t>(g.cw * kAirBlockBits);
        const size_t info = of::infoBytesFor(g.rate, g.cw);
        std::normal_distribution<double> nd(0.0, 4.0);
        for (int b = 0; b < kNoiseBlocks; ++b) {
            std::vector<float> llr(bits);
            for (auto& x : llr) x = static_cast<float>(nd(rng));
            ++noise_decodes;
            turbo::DecodeOptions o;
            o.solve_crc_seed = true;
            auto t0 = std::chrono::steady_clock::now();
            const auto raw = turbo::decode(std::span<const float>(llr.data(), llr.size()), info, o);
            station_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if (raw.seed_solved) ++noise_solved;
            t0 = std::chrono::steady_clock::now();
            const auto r = of::decodeSeedSearch(llr, g.rate, g.cw, wrong_span, true);
            seed_search_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if (r.decoded.ok) ++noise_ok;
            if (r.candidate) ++noise_candidates;
        }
    }
    std::printf("  noise: %zu blocks, %zu converged (seed solved), %zu candidates, %zu verified; "
                "%.2f ms per decode (seed search, 64 seeds) vs %.2f ms (plain)\n",
                noise_decodes, noise_solved, noise_candidates, noise_ok,
                seed_search_ms / static_cast<double>(noise_decodes),
                station_ms / static_cast<double>(noise_decodes));
    check(noise_ok == 0, "noise: no block verifies (64 wrong seeds + the plain CRC)");
    check(noise_candidates == 0, "noise: no candidate passes its header CRC, length and pad");

    // (b) Frames near the waterfall, 64 wrong hypotheses, solve on: what is not the sent frame?
    constexpr int kFrames = 120;
    const uint32_t S = of::sessionCrcSeed(kA, kB);
    size_t frames = 0, ok = 0, station_ok = 0, true_candidates = 0, false_candidates = 0;
    for (const G& g : geos) {
        const size_t cap = compactCapacity(g.rate, g.cw);
        const size_t bits = static_cast<size_t>(g.cw * kAirBlockBits);
        for (double esn0 : {g.esn0_lo, g.esn0_lo * 1.15}) {
            size_t geo_station = 0, geo_cand = 0;
            for (int f = 0; f < kFrames; ++f) {
                const size_t len = (f % 3 == 0) ? cap / 2 : cap;
                const Bytes air = compactAir("ALPHA", "BRAVO", static_cast<uint16_t>(f), randomBytes(rng, len),
                                             g.rate, g.cw);
                const auto sent =
                    of::decodeSeedSearch(clean(air, bits), g.rate, g.cw, {}, true);  // the sent info
                const auto llr = awgn(air, bits, esn0, rng);
                ++frames;
                if (of::decode(llr, g.rate, g.cw, kA, kB, true).ok) {
                    ++station_ok;
                    ++geo_station;
                }
                const auto r = of::decodeSeedSearch(llr, g.rate, g.cw, wrong_span, true);
                if (r.decoded.ok) ++ok;
                if (r.candidate) {
                    ++geo_cand;
                    if (r.candidate_seed == S && sent.candidate && r.candidate_info == sent.candidate_info) {
                        ++true_candidates;
                    } else {
                        ++false_candidates;
                    }
                }
            }
            std::printf("  %s cw=%d Es/N0 %.2f dB: station decodes %zu/%d, candidates %zu/%d\n",
                        rateName(g.rate), g.cw, 10.0 * std::log10(esn0), geo_station, kFrames,
                        geo_cand, kFrames);
        }
    }
    std::printf("  waterfall: %zu frames, station decodes %zu, candidates %zu true / %zu false, %zu "
                "verified with a wrong seed\n",
                frames, station_ok, true_candidates, false_candidates, ok);
    check(ok == 0, "waterfall: no frame verifies with a wrong seed");
    check(false_candidates == 0, "waterfall: every candidate is the frame that was sent");
    check(station_ok > 0 && station_ok < frames,
          "the sweep straddles the waterfall (some frames decode, some fail)");
    check(true_candidates > 0, "candidates are found below the station's sure decodes too");

    // (c) Another session's frames: C -> D decoded with A <-> B's seeds.
    const of::SeedHypothesis ab[] = {{S, kA, kB}, {of::sessionCrcSeed(kB, kA), kB, kA}};
    const uint32_t cd = of::sessionCrcSeed(kC, kD);
    size_t other_ok = 0, other_cand = 0, other_cand_cd = 0;
    for (int f = 0; f < 40; ++f) {
        const G& g = geos[f % 4];
        const size_t bits = static_cast<size_t>(g.cw * kAirBlockBits);
        const Bytes air = compactAir("CHARLIE", "DELTA", static_cast<uint16_t>(f),
                                     randomBytes(rng, compactCapacity(g.rate, g.cw)), g.rate, g.cw);
        const auto llr = (f % 2 == 0) ? clean(air, bits) : awgn(air, bits, g.esn0_lo * 1.3, rng);
        const auto r = of::decodeSeedSearch(llr, g.rate, g.cw, ab, true);
        if (r.decoded.ok) ++other_ok;
        if (r.candidate) {
            ++other_cand;
            if (r.candidate_seed == cd) ++other_cand_cd;
        }
    }
    check(other_ok == 0, "another session's frames never verify with this session's seeds");
    check(other_cand > 0 && other_cand_cd == other_cand,
          "their candidates carry their own session's seed (" + std::to_string(other_cand_cd) + "/" +
              std::to_string(other_cand) + ")");
}

// ---------------------------------------------------------------------------------------------
void testMcDpskSeedSearch() {
    std::printf("\n--- mcdpsk_frame::decodeSeedSearch: verified, candidate, shape, seed space ---\n");
    namespace mf = ultra::protocol::mcdpsk_frame;
    std::mt19937_64 rng(31);
    const uint32_t S = mf::sessionCrcSeed(kA, kB);
    check(of::ofdmSeedOfMcDpskSeed(S) == of::sessionCrcSeed(kA, kB) &&
              of::mcDpskSeedOfOfdmSeed(of::sessionCrcSeed(kA, kB)) == S,
          "the MC-DPSK seed maps to the direction's OFDM seed and back");
    const mf::SeedHypothesis hyps[] = {{mf::sessionCrcSeed(kC, kD), kC, kD},
                                       {mf::sessionCrcSeed(kB, kA), kB, kA},
                                       {S, kA, kB}};
    struct G {
        Modulation mod;
        int cw;
    };
    const G geos[] = {{Modulation::MFSK16, 3}, {Modulation::MFSK16_FAST, 3}, {Modulation::DQPSK, 4},
                      {Modulation::DQPSK, 3}};
    int cases = 0, verified = 0, candidates = 0, rebuilt = 0, nothing = 0, shapes = 0;
    for (const G& g : geos) {
        const size_t cap = mf::payloadCapacity(g.cw, CodeRate::R1_4);
        for (size_t len : {cap, cap / 3, size_t{1}}) {
            ++cases;
            const auto frame =
                v2::DataFrame::makeData("ALPHA", "BRAVO", 0x0203, randomBytes(rng, len)).serialize();
            const auto air = mf::encode(frame, g.cw, CodeRate::R1_4, g.mod);
            if (!air) continue;
            const auto llr = clean(*air, static_cast<size_t>(mf::airBitsFor(g.cw, g.mod)));
            const auto station = mf::decode(llr, g.cw, CodeRate::R1_4, g.mod, kA, kB);
            const auto v = mf::decodeSeedSearch(llr, g.cw, CodeRate::R1_4, g.mod, hyps, true);
            if (station.ok && v.decoded.ok && v.matched == 2 && !v.candidate &&
                v.decoded.v2_frame == station.v2_frame) {
                ++verified;
            }
            const auto c = mf::decodeSeedSearch(llr, g.cw, CodeRate::R1_4, g.mod,
                                                std::span<const mf::SeedHypothesis>(hyps, 2), true);
            if (!c.decoded.ok && c.candidate && c.candidate_seed == S) {
                ++candidates;
                if (mf::rebuildFrame(c.candidate_info, g.cw, CodeRate::R1_4, kA, kB) == station.v2_frame) {
                    ++rebuilt;
                }
                Bytes bad = c.candidate_info;
                bad.back() ^= 0x01;
                Bytes nov2 = c.candidate_info;
                nov2[0] &= static_cast<uint8_t>(~v2::Flags::VERSION_V2);
                if (len < cap && mf::candidateFrameShape(c.candidate_info, g.cw, CodeRate::R1_4) &&
                    !mf::candidateFrameShape(bad, g.cw, CodeRate::R1_4) &&
                    !mf::candidateFrameShape(nov2, g.cw, CodeRate::R1_4)) {
                    ++shapes;
                }
            }
            const auto n = mf::decodeSeedSearch(llr, g.cw, CodeRate::R1_4, g.mod,
                                                std::span<const mf::SeedHypothesis>(hyps, 2), false);
            if (!n.decoded.ok && !n.candidate) ++nothing;
        }
    }
    const auto frac = [&](int n) { return " (" + std::to_string(n) + "/" + std::to_string(cases) + ")"; };
    check(cases == 12 && verified == cases, "a hypothesis verifies: the station's frame, bit for bit" + frac(verified));
    check(candidates == cases, "no hypothesis: a candidate carrying the MC-DPSK seed" + frac(candidates));
    check(rebuilt == cases, "the candidate rebuilt with the right addresses is the station's frame" + frac(rebuilt));
    check(nothing == cases, "solve off: no frame, no candidate" + frac(nothing));
    check(shapes == 8, "frame shape: one pad bit or the VERSION_V2 bit off fails (" +
                           std::to_string(shapes) + "/8 partly filled frames)");

    // Noise, and another session's frames near the waterfall: nothing verifies with a wrong seed,
    // every candidate is the frame that was sent (its own seed, its own bytes).
    std::vector<mf::SeedHypothesis> wrong;
    for (int i = 0; i < 64; ++i) {
        wrong.push_back({static_cast<uint32_t>(rng() | 1u), kC, kD});
    }
    int noise_ok = 0, noise_cand = 0, other_ok = 0, other_bad_cand = 0, other_cand = 0;
    std::normal_distribution<double> nd(0.0, 1.0);
    for (int t = 0; t < 40; ++t) {
        const G& g = geos[static_cast<size_t>(t) % 4];
        std::vector<float> llr(static_cast<size_t>(mf::airBitsFor(g.cw, g.mod)));
        for (auto& x : llr) x = static_cast<float>(4.0 * nd(rng));
        const auto r = mf::decodeSeedSearch(llr, g.cw, CodeRate::R1_4, g.mod, wrong, true);
        if (r.decoded.ok) ++noise_ok;
        if (r.candidate) ++noise_cand;
        const size_t len = 1 + static_cast<size_t>(rng() % mf::payloadCapacity(g.cw, CodeRate::R1_4));
        const auto air = mf::encode(
            v2::DataFrame::makeData("CHARLIE", "DELTA", static_cast<uint16_t>(t), randomBytes(rng, len))
                .serialize(),
            g.cw, CodeRate::R1_4, g.mod);
        if (!air) continue;
        const auto noisy = awgn(*air, static_cast<size_t>(mf::airBitsFor(g.cw, g.mod)), 0.35, rng);
        const auto o = mf::decodeSeedSearch(noisy, g.cw, CodeRate::R1_4, g.mod,
                                            std::span<const mf::SeedHypothesis>(hyps + 1, 2), true);
        if (o.decoded.ok) ++other_ok;
        if (o.candidate) {
            ++other_cand;
            const auto sent = mf::decode(clean(*air, noisy.size()), g.cw, CodeRate::R1_4, g.mod, kC, kD);
            if (o.candidate_seed != mf::sessionCrcSeed(kC, kD) ||
                mf::rebuildFrame(o.candidate_info, g.cw, CodeRate::R1_4, kC, kD) != sent.v2_frame) {
                ++other_bad_cand;
            }
        }
    }
    check(noise_ok == 0 && noise_cand == 0, "noise (40 blocks, 64 wrong seeds, solving): nothing");
    check(other_ok == 0, "another session's frames never verify with these seeds");
    check(other_cand > 0 && other_bad_cand == 0, "...and each of their " + std::to_string(other_cand) +
                                   " candidates is the frame that was sent, with its own seed");
}

}  // namespace

int main() {
    testTurboSeeds();
    testSeedSearch();
    testFalseAccept();
    testMcDpskSeedSearch();
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
