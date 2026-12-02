// INV-MCDPSK-DATA-COMBINE-001: failed compact MC-DPSK DATA frames are matched by content and
// combined (gui/modem/mcdpsk_data_combiner). Proves, through the real modulator, demodulator and
// turbo codec (PEP-referenced SNR, noise in 3 kHz, white over the 48 kHz band):
//   1. the end-of-turn flag changes a frame's codeword by ONE fixed pattern whatever its content
//      (the code is affine), at every MC-DPSK rung;
//   2. the identity statistic (encoder 2's parity) proposes copies of one frame and keeps different
//      frames apart - including a file of constant bytes, whose frames differ only in seq;
//   3. combining recovers frames one copy cannot: 16-FSK (joint tone posterior) and DBPSK (LLR sum);
//   4. copies sent with different end-of-turn flags combine, and the frame comes up with the NEW
//      copy's flag;
//   5. a decoded frame retires its held copies; another frame's stay; a failed resend of a decoded
//      frame is held like any copy, never handed up on its z alone;
//   6. one reception is never combined with itself.
#include "gui/modem/mcdpsk_data_combiner.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "psk/multi_carrier_dpsk.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace ultra;
namespace v2 = ultra::protocol::v2;
namespace mcf = ultra::protocol::mcdpsk_frame;

namespace {
int g_fail = 0;
#define CHECK(cond, msg)                                         \
    do {                                                         \
        if (!(cond)) {                                           \
            ++g_fail;                                            \
            std::printf("FAIL: %s (line %d)\n", msg, __LINE__);  \
        }                                                        \
    } while (0)

constexpr int kCodewords = 3;
constexpr CodeRate kRate = CodeRate::R1_4;

// Gaussian from std::mt19937's raw output (fully specified), Box-Muller: std::normal_distribution
// differs between standard libraries and would make the thresholds platform-dependent.
double gaussian(std::mt19937& rng) {
    constexpr double kTwoPi = 6.283185307179586;
    const double u1 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    const double u2 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
}

MultiCarrierDPSKConfig configFor(Modulation mod) {
    MultiCarrierDPSKConfig cfg = mc_dpsk_presets::robust();
    cfg.mfsk_tones = isMfskModulation(mod) ? 16 : 0;
    cfg.bits_per_symbol = (mod == Modulation::DQPSK) ? 2 : 1;
    return cfg;
}

Bytes dataFrame(uint16_t seq, uint8_t flags, std::mt19937* rng, uint8_t fill = 0) {
    Bytes payload(mcf::payloadCapacity(kCodewords, kRate));
    for (auto& b : payload) b = rng ? static_cast<uint8_t>((*rng)() & 0xFF) : fill;
    auto f = v2::DataFrame::makeData("ALPHA", "BRAVO", seq, payload, kRate);
    f.flags = flags;
    return f.serialize();
}

McDpskDataCombiner::Geometry geometry(Modulation mod) {
    const auto f = v2::DataFrame::deserialize(dataFrame(1, v2::Flags::VERSION_V2, nullptr));
    McDpskDataCombiner::Geometry g;
    g.codewords = kCodewords;
    g.rate = kRate;
    g.modulation = mod;
    g.src_hash = f->src_hash;
    g.dst_hash = f->dst_hash;
    return g;
}

// The frame as the receiver rebuilds it (mcdpsk_frame::decode of its perfect codeword): what a
// decode, combined or not, hands up.
Bytes rebuilt(const Bytes& frame, Modulation mod) {
    const auto air = mcf::encode(frame, kCodewords, kRate, mod);
    const auto f = v2::DataFrame::deserialize(frame);
    std::vector<float> llr;
    for (size_t i = 0; i < static_cast<size_t>(mcf::airBitsFor(kCodewords, mod)); ++i) {
        llr.push_back((((*air)[i / 8] >> (7 - (i % 8))) & 1u) ? -20.0f : 20.0f);
    }
    return mcf::decode(llr, kCodewords, kRate, mod, f->src_hash, f->dst_hash).v2_frame;
}

struct Copy {
    std::vector<float> soft;
    MultiCarrierDPSKDemodulator::MfskObservation obs;
};

// One reception of `frame` at `mod`: modulated, noise added at a PEP-referenced SNR, demodulated.
Copy receive(const Bytes& frame, Modulation mod, double snr_db, std::mt19937& rng) {
    const auto cfg = configFor(mod);
    const auto air = mcf::encode(frame, kCodewords, kRate, mod);
    MultiCarrierDPSKModulator modulator(cfg);
    const Samples ref = modulator.generateReferenceSymbol();
    const Samples data = modulator.modulate(*air);
    // Peak envelope: a constant-envelope tone at the chirp amplitude for 16-FSK; the data's own peak
    // for DPSK (a peak-limited transmitter scales every burst to the same peak).
    double peak = 0.0;
    for (float v : data) peak = std::max(peak, static_cast<double>(std::abs(v)));
    const double pep = peak * peak / 2.0;
    const double noise_3k = pep / std::pow(10.0, snr_db / 10.0);
    const double sigma = std::sqrt(noise_3k * (cfg.sample_rate / 2.0) / 3000.0);
    Copy c;
    MultiCarrierDPSKDemodulator demod(cfg);
    Samples rx(data.size());
    for (size_t i = 0; i < data.size(); ++i) rx[i] = static_cast<float>(data[i] + sigma * gaussian(rng));
    if (isMfskModulation(mod)) {
        c.soft = demod.demodulateMfskSoft(SampleSpan(rx.data(), rx.size()));
        c.obs = demod.lastMfskObservation();
    } else {
        Samples rref(ref.size());
        for (size_t i = 0; i < ref.size(); ++i) rref[i] = static_cast<float>(ref[i] + sigma * gaussian(rng));
        demod.setReference(SampleSpan(rref.data(), rref.size()));
        c.soft = demod.demodulateDataOnly(SampleSpan(rx.data(), rx.size()));
    }
    return c;
}

bool decodesAlone(const Copy& c, Modulation mod, const McDpskDataCombiner::Geometry& g) {
    return mcf::decode(c.soft, kCodewords, kRate, mod, g.src_hash, g.dst_hash).ok;
}

constexpr uint64_t kApart = 20ULL * 48000ULL;  // copies of a frame arrive a resend round apart

// Fraction of trials in which `copies` failed receptions of one frame decode through the combiner
// (only trials whose first copy fails alone count: the combiner sees failed frames only).
double combinedRate(Modulation mod, double snr_db, int copies, int trials, std::mt19937& rng,
                    double* alone_rate = nullptr, double* oracle_rate = nullptr) {
    const auto g = geometry(mod);
    int ok = 0, counted = 0, alone = 0, attempts = 0, oracle_ok = 0;
    for (int t = 0; t < trials; ++t) {
        const Bytes frame = dataFrame(static_cast<uint16_t>(100 + t),
                                      v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG, &rng);
        McDpskDataCombiner comb;
        bool done = false;
        bool first_failed = true;
        std::vector<Copy> all;  // every copy received, for the oracle (all combined, no matching)
        for (int k = 0; k < copies && !done; ++k) {
            const Copy c = receive(frame, mod, snr_db, rng);
            all.push_back(c);
            if (k == 0) {
                ++attempts;
                if (decodesAlone(c, mod, g)) {
                    ++alone;
                    first_failed = false;
                    break;
                }
            }
            if (decodesAlone(c, mod, g)) continue;  // a later copy alone: not the combiner's credit
            const auto out = comb.onFailed(g, c.soft, isMfskModulation(mod) ? &c.obs : nullptr,
                                           1000 + static_cast<uint64_t>(k) * kApart);
            if (out.ok) {
                CHECK(out.v2_frame == rebuilt(frame, mod), "a combined decode is the frame that was sent");
                done = true;
            }
        }
        if (!first_failed) continue;
        ++counted;
        if (done) ++ok;
        // Oracle: the same receptions plus fresh ones up to `copies`, all combined directly.
        while (static_cast<int>(all.size()) < copies) all.push_back(receive(frame, mod, snr_db, rng));
        std::vector<float> sum;
        if (isMfskModulation(mod)) {
            std::vector<const MultiCarrierDPSKDemodulator::MfskObservation*> obs;
            for (const auto& c : all) obs.push_back(&c.obs);
            sum = MultiCarrierDPSKDemodulator::jointMfskSoftBits(obs, 4);
        } else {
            sum.assign(all[0].soft.size(), 0.0f);
            for (const auto& c : all) {
                for (size_t i = 0; i < sum.size() && i < c.soft.size(); ++i) sum[i] += c.soft[i];
            }
        }
        if (mcf::decode(sum, kCodewords, kRate, mod, g.src_hash, g.dst_hash).ok) ++oracle_ok;
    }
    if (oracle_rate) *oracle_rate = counted ? static_cast<double>(oracle_ok) / counted : 0.0;
    if (alone_rate) *alone_rate = attempts ? static_cast<double>(alone) / attempts : 0.0;
    return counted ? static_cast<double>(ok) / counted : 0.0;
}

}  // namespace

int main() {
    std::mt19937 rng(20261202);
    const Modulation rungs[] = {Modulation::MFSK16, Modulation::MFSK16_FAST, Modulation::DBPSK,
                                Modulation::DQPSK};

    // 1. One flip pattern per geometry, whatever the content (the code is affine over GF(2)).
    for (const Modulation mod : rungs) {
        const auto& pattern = McDpskDataCombiner::turnEndFlipPattern(kCodewords, kRate, mod);
        CHECK(pattern.size() == static_cast<size_t>(mcf::airBitsFor(kCodewords, mod)),
              "the flip pattern spans the frame's air bits");
        size_t ones = 0;
        for (uint8_t b : pattern) ones += b;
        bool all_equal = true;
        for (int t = 0; t < 20; ++t) {
            const uint8_t base = static_cast<uint8_t>(v2::Flags::VERSION_V2 |
                                                      ((t & 1) ? v2::Flags::MORE_FRAG : 0) |
                                                      ((t & 2) ? v2::Flags::COMPRESSED : 0));
            std::mt19937 content(static_cast<uint32_t>(t + 1));
            const uint16_t seq = static_cast<uint16_t>(content() & 0xFFFF);
            const auto a = mcf::encode(dataFrame(seq, base, &content), kCodewords, kRate, mod);
            std::mt19937 same(static_cast<uint32_t>(t + 1));
            (void)same();
            const auto b = mcf::encode(
                dataFrame(seq, static_cast<uint8_t>(base | v2::Flags::PHYSICAL_BURST_END), &same),
                kCodewords, kRate, mod);
            for (size_t i = 0; a && b && i < pattern.size(); ++i) {
                const int bit = (((*a)[i / 8] ^ (*b)[i / 8]) >> (7 - (i % 8))) & 1;
                if (bit != pattern[i]) all_equal = false;
            }
        }
        std::printf("%-8s flip pattern: %zu of %zu air bits\n", modulationToString(mod), ones,
                    pattern.size());
        CHECK(all_equal, "the end-of-turn flag flips the same air bits in every frame");
        CHECK(ones > pattern.size() / 4, "the flag changes a large part of the codeword (recursive parity)");
    }

    // 2. Identity: copies of one frame vs different frames (random payloads, and a constant-byte
    //    file whose frames differ only in seq), each tested as sent and flipped, as the combiner does.
    for (const Modulation mod : {Modulation::MFSK16, Modulation::DBPSK}) {
        const auto g = geometry(mod);
        const auto& parity = McDpskDataCombiner::parityPositions(kCodewords, kRate, mod);
        const auto& flip = McDpskDataCombiner::turnEndFlipPattern(kCodewords, kRate, mod);
        const double snr = isMfskModulation(mod) ? -15.0 : -3.0;  // ~2 dB under one copy's threshold
        double max_diff = 0.0, min_same = 1e9;
        int same_matched = 0, same_n = 0;
        for (int t = 0; t < 30; ++t) {
            const bool constant_file = (t % 2) == 1;
            const uint8_t f0 = v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG;
            const Bytes a = constant_file ? dataFrame(static_cast<uint16_t>(t), f0, nullptr, 0x20)
                                          : dataFrame(static_cast<uint16_t>(t), f0, &rng);
            const Bytes b = constant_file ? dataFrame(static_cast<uint16_t>(t + 1), f0, nullptr, 0x20)
                                          : dataFrame(static_cast<uint16_t>(t + 1), f0, &rng);
            const Copy a1 = receive(a, mod, snr, rng);
            const Copy a2 = receive(a, mod, snr, rng);
            const Copy b1 = receive(b, mod, snr, rng);
            auto best = [&](const Copy& x, const Copy& y) {
                return std::max(McDpskDataCombiner::identityZ(x.soft, y.soft, {}, parity),
                                McDpskDataCombiner::identityZ(x.soft, y.soft, flip, parity));
            };
            const double zs = best(a1, a2), zd = best(a1, b1);
            max_diff = std::max(max_diff, zd);
            min_same = std::min(min_same, zs);
            ++same_n;
            if (zs >= McDpskDataCombiner::kTryZ) ++same_matched;
        }
        (void)g;
        std::printf("%-8s identity at %.0f dB: same frame min z %.1f (%d/%d >= try %.1f), different "
                    "frames max z %.1f (join %.1f)\n",
                    modulationToString(mod), snr, min_same, same_matched, same_n,
                    McDpskDataCombiner::kTryZ, max_diff, McDpskDataCombiner::kJoinZ);
        CHECK(max_diff < McDpskDataCombiner::kJoinZ, "different frames never join one cluster");
        CHECK(same_matched >= same_n * 8 / 10, "copies of one frame are tried together");
    }

    // 3. Combining gain, through the combiner (copies fed one by one, a resend round apart).
    struct Point {
        Modulation mod;
        double snr;
    };
    // One copy decodes from ~-13.5 dB (16-FSK) and ~-0.7 dB (DBPSK) on this channel.
    for (const Point p : {Point{Modulation::MFSK16, -14.5}, Point{Modulation::MFSK16, -16.0},
                          Point{Modulation::MFSK16, -17.5}, Point{Modulation::DBPSK, -2.0},
                          Point{Modulation::DBPSK, -3.5}, Point{Modulation::DBPSK, -5.0}}) {
        double alone = 0.0, oracle2 = 0.0, oracle4 = 0.0;
        const double two = combinedRate(p.mod, p.snr, 2, 24, rng, &alone, &oracle2);
        const double four = combinedRate(p.mod, p.snr, 4, 24, rng, nullptr, &oracle4);
        std::printf("%-8s %5.1f dB: one copy %3.0f %%, failed frames recovered by 2 copies %3.0f %% "
                    "(oracle %3.0f %%), by 4 copies %3.0f %% (oracle %3.0f %%)\n",
                    modulationToString(p.mod), p.snr, 100.0 * alone, 100.0 * two, 100.0 * oracle2,
                    100.0 * four, 100.0 * oracle4);
        // ~1 dB under one copy's threshold two copies suffice; ~2.5 dB under, four (+6 dB at most).
        if (p.snr == -14.5 || p.snr == -2.0) {
            CHECK(two >= 0.9, "two copies recover a frame ~1 dB under one copy's threshold");
        }
        if (p.snr == -16.0 || p.snr == -3.5) {
            CHECK(four >= 0.6 && four >= oracle4 - 0.35,
                  "four copies recover most frames ~2.5 dB under, near the all-copies oracle");
        }
    }

    // 4. Copies sent with different end-of-turn flags combine; the frame carries the new copy's flag.
    for (const Modulation mod : {Modulation::MFSK16, Modulation::DBPSK}) {
        const auto g = geometry(mod);
        const double snr = isMfskModulation(mod) ? -15.0 : -3.0;
        int recovered = 0, right_flag = 0, trials = 0;
        for (int t = 0; t < 16; ++t) {
            const uint8_t f0 = v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG;
            const uint8_t f1 = static_cast<uint8_t>(f0 | v2::Flags::PHYSICAL_BURST_END);
            std::mt19937 content(static_cast<uint32_t>(500 + t));
            const Bytes first = dataFrame(static_cast<uint16_t>(t), (t & 1) ? f1 : f0, &content);
            std::mt19937 content2(static_cast<uint32_t>(500 + t));
            const Bytes resend = dataFrame(static_cast<uint16_t>(t), (t & 1) ? f0 : f1, &content2);
            McDpskDataCombiner comb;
            const Copy c1 = receive(first, mod, snr, rng);
            if (decodesAlone(c1, mod, g)) continue;
            ++trials;
            comb.onFailed(g, c1.soft, &c1.obs, 1000);
            for (int k = 1; k < 4; ++k) {
                const Copy c2 = receive(resend, mod, snr, rng);
                if (decodesAlone(c2, mod, g)) break;
                const auto out = comb.onFailed(g, c2.soft, &c2.obs, 1000 + k * kApart);
                if (out.ok) {
                    ++recovered;
                    if (out.v2_frame == rebuilt(resend, mod)) ++right_flag;
                    break;
                }
            }
        }
        std::printf("%-8s mixed end-of-turn flags at %.0f dB: %d of %d recovered, %d with the resend's "
                    "flag\n",
                    modulationToString(mod), snr, recovered, trials, right_flag);
        CHECK(trials > 0 && recovered * 2 >= trials, "copies with different flags combine");
        CHECK(right_flag == recovered, "the frame comes up with the newest copy's end-of-turn flag");
    }

    // 5. A decoded frame retires its held copies; another frame's stay. A failed copy of a decoded
    //    frame is held, never handed up on its z alone.
    for (const Modulation mod : {Modulation::MFSK16, Modulation::DBPSK}) {
        const auto g = geometry(mod);
        const double snr = isMfskModulation(mod) ? -15.0 : -3.0;
        int retired = 0, kept_other = 0, handed_up = 0, tried = 0;
        for (int t = 0; t < 12; ++t) {
            const uint8_t f0 = v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG;
            const Bytes a = dataFrame(static_cast<uint16_t>(t), f0, &rng);
            const Bytes b = dataFrame(static_cast<uint16_t>(t + 40), f0, &rng);
            McDpskDataCombiner comb;
            const Copy ca = receive(a, mod, snr, rng);
            const Copy cb = receive(b, mod, snr, rng);
            if (decodesAlone(ca, mod, g) || decodesAlone(cb, mod, g)) continue;
            ++tried;
            if (comb.onFailed(g, ca.soft, &ca.obs, 1000).ok) ++handed_up;
            if (comb.onFailed(g, cb.soft, &cb.obs, 1000 + kApart).ok) ++handed_up;
            const size_t before = comb.heldCopies();
            comb.noteDecoded(g, rebuilt(a, mod), 1000 + 2 * kApart);
            if (comb.heldCopies() == before - 1) ++retired;
            if (comb.heldCopies() >= 1) ++kept_other;
            // A's resend fails alone after A decoded: held, not handed up.
            const Copy ca2 = receive(a, mod, snr, rng);
            if (!decodesAlone(ca2, mod, g) && comb.onFailed(g, ca2.soft, &ca2.obs, 1000 + 3 * kApart).ok &&
                comb.heldCopies() == 0) {
                ++handed_up;
            }
        }
        std::printf("%-8s decoded frame at %.0f dB: %d of %d retired their copy, %d kept the other "
                    "frame's\n",
                    modulationToString(mod), snr, retired, tried, kept_other);
        CHECK(tried > 0 && retired == tried, "a decoded frame retires its held copies");
        CHECK(kept_other == tried, "another frame's held copies stay");
        CHECK(handed_up == 0, "single failed copies are never handed up");
    }

    // 6. One reception is never combined with itself: the same copy twice at one position replaces
    //    itself instead of doubling its LLRs.
    {
        const Modulation mod = Modulation::MFSK16;
        const auto g = geometry(mod);
        int self_decodes = 0, tried = 0;
        for (int t = 0; t < 12; ++t) {
            const Bytes frame = dataFrame(static_cast<uint16_t>(t), v2::Flags::VERSION_V2, &rng);
            const Copy c = receive(frame, mod, -14.5, rng);
            if (decodesAlone(c, mod, g)) continue;
            ++tried;
            McDpskDataCombiner comb;
            comb.onFailed(g, c.soft, &c.obs, 5000);
            const auto out = comb.onFailed(g, c.soft, &c.obs, 5000 + 100);
            if (out.ok) ++self_decodes;
            CHECK(comb.heldCopies() == 1, "a re-demodulation of a reception replaces its copy");
        }
        std::printf("self-combining: %d of %d\n", self_decodes, tried);
        CHECK(self_decodes == 0, "a reception never combines with itself");
    }

    if (g_fail) {
        std::printf("%d check(s) FAILED\n", g_fail);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}
