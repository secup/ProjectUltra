// call_study: detection of the short call's signature through v2's simulated air (scratch).
//   call_study --test pd|null|near --channel awgn|good|moderate|poor --sync genie|real
//              --snr -18,-17 --trials 400 --seed0 56001 --jobs 4 --noise lead|known
//              [--worst] [--pair random|worst] [--null-s 60] [--journal FILE]
// Every trial is judged once, globally over the three CFO bins (0, +-4.8 Hz), and every rule
// decides on that one verdict, so the rules are paired trial for trial:
// - decode: the bounded decoder's best word over all bins is one of the callee's 16 and clears Z.
// - top7: the callee's best template clears Z and its tone is the strongest of 16 in at least 7
//   of the 13 segments of that template's bin (a neighbour shares at most 6).
// - veto (Mac): the callee's best template clears Z and no other word scores above both it and
//   Z_c, the noise law's quantile at 0.01 expected noise words over 2^28 words x 3 bins. The
//   rival is the best non-own word of the bounded search and of every distance-7 neighbour of the
//   callee's 16 words (16 x 1716 x 15), over all bins: an augmented rule, never a bound on a
//   bounded-only one (the journal keeps both maxima; audit_changed counts its effect). A rival
//   equal to the callee's best is inconclusive: rejected and counted.
// --noise lead: the noise mean from the 2 s idle lead (464 bins), so Z / 13 ~ F(26, 928) under
//   noise (Codex); --noise known: from a 300 s record of the receiver's own, Gamma(13, 1).
// pd: success is the callee's address AND the caller's deaf-after class; a class too low (it
//     would answer into a deaf receiver) and too high are counted apart.
// null: noise only, non-overlapping candidates; counts per seed (a seed's windows share one
//     noise estimate, so they are not independent trials).
// near: a call to a neighbour at distance 7, its leading coefficient a in 1..15; --pair random
//     draws the six shared segments and a, --pair worst takes the stress neighbour (Codex): of
//     all 1716 x 15, the largest gap between the shared and unique tones' mean phasors at the
//     channel's ray delay (journal: both tone groups' gains at that notch).

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <numbers>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "air.hpp"
#include "signature.hpp"
#include "sim/random.hpp"

using namespace cs;

namespace {

constexpr double kAlpha = 1e-6;
constexpr int kTemplates = 48;
constexpr double kNoiseWords = 268435456.0 * 3.0;  // 2^28 words x 3 bins
constexpr std::array<double, 3> kCfoBins{0.0, -4.8, 4.8};
constexpr std::array<const char*, 3> kRules{"decode", "top7", "veto"};

std::vector<double> parseList(const std::string& s) {
    std::vector<double> v;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ','))
        v.push_back(std::stod(item));
    return v;
}

// Every six-segment agreement set and its polynomial's values at the evaluation points.
struct Agreements {
    std::vector<std::array<int, 6>> sets;
    std::vector<Word> values;
};
const Agreements& agreements() {
    static const Agreements table = [] {
        Agreements t;
        for (unsigned mask = 0; mask < (1U << kSegments); ++mask) {
            if (std::popcount(mask) != 6) continue;
            std::array<int, 6> set{};
            int n = 0;
            for (int k = 0; k < kSegments; ++k)
                if (((mask >> k) & 1U) != 0) set[static_cast<std::size_t>(n++)] = k;
            t.sets.push_back(set);
            t.values.push_back(agreementPolynomial(set));
        }
        return t;
    }();
    return table;
}

struct Address {
    std::uint32_t hash = 0;
    int deaf = 0;
};

// The clustered address: the largest mean phasor at Good's delay over a fixed search.
Address clusteredAddress(double tau_s) {
    ultra::sim::Random random(0x5eed);
    Address best;
    double most = -1.0;
    for (int i = 0; i < 200000; ++i) {
        const Address a{static_cast<std::uint32_t>(random.next() & 0xFFFFFF),
                        static_cast<int>(random.next() & 0xF)};
        const double c = meanPhasor(encode(messageOf(a.hash, a.deaf)), tau_s);
        if (c > most) {
            most = c;
            best = a;
        }
    }
    return best;
}

// The stress neighbour at tau (Codex): of all 1716 x 15, the largest |s - u|, with s the mean
// phasor e^(-j 2 pi f tau) of the six shared tones and u that of the seven unique ones: on two
// equal rays at the phase that notches the unique tones hardest relative to the shared ones, the
// unique tones fade and the shared stay up. A static diagnostic, not a worst fading probability.
// Ties keep the first in (set, a) order.
struct Stress {
    Message message{};
    double g_unique = 0.0;  // the unique tones' gain at the notch against u, 1 - |u|
    double g_shared = 0.0;  // the shared tones' there, 1 - Re(s conj(u)) / |u|
};
Stress stressNeighbour(const Message& m, double tau_s) {
    const Agreements& t = agreements();
    Stress best;
    double most = -1.0;
    for (std::size_t si = 0; si < t.sets.size(); ++si)
        for (std::uint8_t a = 1; a < 16; ++a) {
            const Message n = neighbour(m, t.sets[si], a);
            const Word w = encode(n);
            std::complex<double> shared = 0.0, unique = 0.0;
            for (int k = 0; k < kSegments; ++k) {
                const std::complex<double> p = std::polar(
                    1.0, -2.0 * std::numbers::pi *
                             (kToneBase + kToneStep * w[static_cast<std::size_t>(k)]) * tau_s);
                const bool in =
                    std::find(t.sets[si].begin(), t.sets[si].end(), k) != t.sets[si].end();
                (in ? shared : unique) += p;
            }
            shared /= 6.0;
            unique /= 7.0;
            const double gap = std::abs(shared - unique);
            if (gap > most) {
                most = gap;
                best.message = n;
                const double u = std::abs(unique);
                best.g_unique = 1.0 - u;
                best.g_shared = u > 0.0 ? 1.0 - std::real(shared * std::conj(unique)) / u : 1.0;
            }
        }
    return best;
}

int topSegments(const Energies& e, const Word& w) {
    int n = 0;
    for (int k = 0; k < kSegments; ++k) {
        const auto& row = e[static_cast<std::size_t>(k)];
        const double own = row[w[static_cast<std::size_t>(k)]];
        n += std::all_of(row.begin(), row.end(), [own](double v) { return v <= own; }) ? 1 : 0;
    }
    return n;
}

// One candidate, over all bins.
struct Verdict {
    double own = 0.0;  // the callee's best template
    int own_deaf = -1;
    int own_top = 0;         // segments its tone tops, in its bin
    double own_weak7 = 0.0;  // its seven weakest segments' sum (erasure diagnostic, Codex)
    double winner = 0.0;     // the bounded decoder's best word
    bool winner_mine = false;
    int winner_deaf = -1;
    double searched = 0.0;  // the bounded search's best non-own word, over all bins
    double audited = 0.0;   // the best distance-7 neighbour of the callee's 16, over all bins
    double rival() const { return std::max(searched, audited); }
};

Verdict judge(std::span<const std::complex<float>> x, std::size_t first, double cfo_hz,
              double noise_bin, std::uint32_t hash) {
    std::array<Word, 16> mine{};
    for (int d = 0; d < 16; ++d)
        mine[static_cast<std::size_t>(d)] = encode(messageOf(hash, d));
    const Agreements& t = agreements();
    Verdict v;
    for (const double bin : kCfoBins) {
        const Energies e = measure(x, first, cfo_hz + bin, 0.0, noise_bin);
        for (int d = 0; d < 16; ++d) {
            const double z = score(e, mine[static_cast<std::size_t>(d)]);
            if (z > v.own) {
                v.own = z;
                v.own_deaf = d;
                v.own_top = topSegments(e, mine[static_cast<std::size_t>(d)]);
                std::array<double, kSegments> parts{};
                for (int k = 0; k < kSegments; ++k)
                    parts[static_cast<std::size_t>(k)] =
                        e[static_cast<std::size_t>(k)]
                         [mine[static_cast<std::size_t>(d)][static_cast<std::size_t>(k)]];
                std::sort(parts.begin(), parts.end());
                v.own_weak7 = 0.0;
                for (int k = 0; k < 7; ++k)
                    v.own_weak7 += parts[static_cast<std::size_t>(k)];
            }
        }
        const Word won = decode(e);
        const double z_won = score(e, won);
        if (z_won > v.winner) {
            v.winner = z_won;
            const auto it = std::find(mine.begin(), mine.end(), won);
            v.winner_mine = it != mine.end();
            v.winner_deaf = v.winner_mine ? static_cast<int>(it - mine.begin()) : -1;
        }
        v.searched = std::max(v.searched, score(e, decode(e, mine)));
        for (const Word& w : mine)
            for (const Word& dv : t.values)
                for (std::uint8_t a = 1; a < 16; ++a) {
                    double z = 0.0;
                    for (int k = 0; k < kSegments; ++k) {
                        const auto kk = static_cast<std::size_t>(k);
                        z += e[kk][static_cast<std::uint8_t>(w[kk] ^ gfMul(a, dv[kk]))];
                    }
                    v.audited = std::max(v.audited, z);
                }
    }
    return v;
}

struct Decision {
    bool accept = false;
    bool inconclusive = false;
    int deaf = -1;
};

// veto's rival: the augmented one (search and audit), or the bounded search's alone, which
// shows what the exhaustive audit changed; the bounded rule is never claimed from the augmented.
Decision decide(const Verdict& v, int rule, double z, double z_c, bool bounded = false) {
    Decision d;
    if (rule == 0) {  // decode
        d.accept = v.winner_mine && v.winner >= z;
        d.deaf = v.winner_deaf;
    } else if (rule == 1) {  // top7
        d.accept = v.own >= z && v.own_top >= 7;
        d.deaf = v.own_deaf;
    } else {  // veto
        const double rival = bounded ? v.searched : v.rival();
        if (v.own >= z) {
            d.inconclusive = rival == v.own;
            d.accept = !d.inconclusive && !(rival > v.own && rival > z_c);
        }
        d.deaf = v.own_deaf;
    }
    return d;
}

struct Tally {
    long trials = 0, chirp_miss = 0, detect = 0, search_loss = 0, audit_beat = 0, audit_changed = 0;
    std::array<long, 3> accept{}, success{}, deaf_low{}, deaf_high{}, inconclusive{};
    double own_sum = 0.0;
};

}  // namespace

int main(int argc, char** argv) {
    std::string test = "pd", channel = "awgn", sync = "genie", noise = "lead", pair = "random";
    std::string journal_path;
    std::vector<double> snrs{-16.0};
    int trials = 400, jobs = 4;
    std::uint64_t seed0 = 56001;
    bool clustered = false;
    double null_s = 60.0;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() { return std::string(argv[++i]); };
        if (a == "--test")
            test = next();
        else if (a == "--channel")
            channel = next();
        else if (a == "--sync")
            sync = next();
        else if (a == "--snr")
            snrs = parseList(next());
        else if (a == "--trials")
            trials = std::stoi(next());
        else if (a == "--seed0")
            seed0 = std::stoull(next());
        else if (a == "--jobs")
            jobs = std::stoi(next());
        else if (a == "--worst")
            clustered = true;
        else if (a == "--pair")
            pair = next();
        else if (a == "--noise")
            noise = next();
        else if (a == "--null-s")
            null_s = std::stod(next());
        else if (a == "--journal")
            journal_path = next();
        else {
            std::fprintf(stderr, "unknown argument %s\n", a.c_str());
            return 2;
        }
    }
    const ChannelKind kind = parseChannel(channel);
    const bool known = noise == "known";
    const int lead_bins = noiseOnly(0.0, 1).noise_bins;
    auto thresholdAt = [&](double alpha) {
        return known ? gammaThreshold(kSegments, alpha)
                     : ratioThreshold(kSegments, lead_bins, alpha);
    };
    const double z = thresholdAt(kAlpha / kTemplates);
    const double z_c = thresholdAt(0.01 / kNoiseWords);
    const double known_bin = known ? knownNoiseBin() : 0.0;
    const Address fixed = clustered ? clusteredAddress(0.0005) : Address{};
    std::FILE* journal = journal_path.empty() ? nullptr : std::fopen(journal_path.c_str(), "w");
    if (!journal_path.empty() && journal == nullptr) {
        std::fprintf(stderr, "cannot open journal %s\n", journal_path.c_str());
        return 3;
    }
    bool journal_ok = true;
    auto finish = [&]() {
        if (journal != nullptr && (std::fclose(journal) != 0 || !journal_ok)) {
            std::fprintf(stderr, "journal write failed\n");
            return 3;
        }
        return 0;
    };
    std::mutex lock;
    std::printf(
        "# call_study %s %s %s sync, %s noise (%d lead bins): Z %.4f, Z_c %.4f, seeds "
        "%llu+%d%s%s\n",
        test.c_str(), channel.c_str(), sync.c_str(), noise.c_str(), lead_bins, z, z_c,
        static_cast<unsigned long long>(seed0), trials,
        test == "near" ? (pair == "worst" ? ", worst pair" : ", random pair") : "",
        clustered ? ", clustered address" : "");
    std::printf("# thresholds exact: Z %.17g Z_c %.17g%s\n", z, z_c,
                known ? " (Gamma(13): an approximation, the known mean is itself measured)" : "");
    if (known) std::printf("# known noise bin mean %.17g\n", known_bin);
    if (journal != nullptr)
        journal_ok &= std::fprintf(journal, "# Z %.17g Z_c %.17g noise %s known_bin %.17g\n", z,
                                   z_c, noise.c_str(), known_bin) > 0;
    if (clustered) {
        const double c = meanPhasor(encode(messageOf(fixed.hash, fixed.deaf)), 0.0005);
        std::printf("# clustered address %06x deaf %d: |c| %.3f, two-ray branches %.3f at 0.5 ms\n",
                    fixed.hash, fixed.deaf, c, 2.0 / (1.0 + c * c));
    }
    if (journal != nullptr)
        journal_ok &=
            std::fprintf(journal,
                         "# test snr seed window chirp own_hash own_deaf sent_hash sent_deaf own "
                         "own_class own_top own_weak7 winner winner_mine winner_class searched "
                         "audited g_unique g_shared decode(acc class tie) top7(acc class tie) "
                         "veto(acc class tie) veto_bounded(acc class tie)\n") > 0;
    // One journal row: every score unrounded, every rule's decision.
    auto journalRow = [&](const char* name, double snr, std::uint64_t seed, long window, bool chirp,
                          const Address& me, const Message& sent, const Verdict& v, double gu,
                          double gs) {
        if (journal == nullptr) return;
        journal_ok &=
            std::fprintf(journal,
                         "%s %.2f %llu %ld %d %06x %d %06x %d %.17g %d %d %.17g %.17g %d %d %.17g "
                         "%.17g %.17g %.17g",
                         name, snr, static_cast<unsigned long long>(seed), window, chirp ? 1 : 0,
                         me.hash, me.deaf, hashOf(sent), static_cast<int>(sent[kMessage - 1]),
                         v.own, v.own_deaf, v.own_top, v.own_weak7, v.winner, v.winner_mine ? 1 : 0,
                         v.winner_deaf, v.searched, v.audited, gu, gs) > 0;
        for (int r = 0; r < 4; ++r) {
            const Decision d = decide(v, std::min(r, 2), z, z_c, r == 3);
            journal_ok &= std::fprintf(journal, " %d %d %d", d.accept ? 1 : 0, d.deaf,
                                       d.inconclusive ? 1 : 0) > 0;
        }
        journal_ok &= std::fprintf(journal, "\n") > 0;
    };

    if (test == "null") {
        const std::array<double, 4> alphas{1e-1, 1e-2, 1e-3, 1e-4};
        std::array<double, 4> z_at{};
        for (std::size_t q = 0; q < alphas.size(); ++q)
            z_at[q] = thresholdAt(alphas[q] / kTemplates);
        std::printf(
            "# per-seed counts only (a seed's windows share its noise estimate): seed windows "
            "own>z(1e-1..1e-4) winner>z(1e-1..1e-4) accept(decode top7 veto)\n");
        std::array<long, 4> own_total{}, winner_total{};
        std::array<long, 3> accept_total{};
        long windows_total = 0;
        std::atomic<int> next{0};
        auto worker = [&]() {
            for (int f = next++; f < trials; f = next++) {
                const std::uint64_t seed = seed0 + static_cast<std::uint64_t>(f);
                ultra::sim::Random random = ultra::sim::Random(seed).child("address");
                const auto hash = static_cast<std::uint32_t>(random.next() & 0xFFFFFF);
                const NoiseRecord rec = noiseOnly(null_s, seed);
                if (rec.noise_bins != lead_bins) std::abort();
                const double bin = known ? known_bin : rec.noise_bin;
                long windows = 0;
                std::array<long, 4> own{}, winner{};
                std::array<long, 3> accept{};
                std::vector<Verdict> verdicts;
                for (std::size_t s = rec.first; s + kSegment * kSegments <= rec.analytic.size();
                     s += kSegment * kSegments) {
                    const Verdict v = judge(rec.analytic, s, 7.3, bin, hash);
                    verdicts.push_back(v);
                    ++windows;
                    for (std::size_t q = 0; q < alphas.size(); ++q) {
                        own[q] += v.own >= z_at[q] ? 1 : 0;
                        winner[q] += v.winner >= z_at[q] ? 1 : 0;
                    }
                    for (int r = 0; r < 3; ++r)
                        accept[static_cast<std::size_t>(r)] += decide(v, r, z, z_c).accept ? 1 : 0;
                }
                const std::lock_guard<std::mutex> guard(lock);
                const Address me{hash, -1};
                for (std::size_t w = 0; w < verdicts.size(); ++w)
                    journalRow("null", 0.0, seed, static_cast<long>(w), true, me, Message{},
                               verdicts[w], -1.0, -1.0);
                std::printf("%llu %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld\n",
                            static_cast<unsigned long long>(seed), windows, own[0], own[1], own[2],
                            own[3], winner[0], winner[1], winner[2], winner[3], accept[0],
                            accept[1], accept[2]);
                windows_total += windows;
                for (std::size_t q = 0; q < 4; ++q) {
                    own_total[q] += own[q];
                    winner_total[q] += winner[q];
                }
                for (std::size_t r = 0; r < 3; ++r)
                    accept_total[r] += accept[r];
            }
        };
        std::vector<std::thread> pool;
        for (int j = 0; j < jobs; ++j)
            pool.emplace_back(worker);
        for (auto& t : pool)
            t.join();
        std::printf(
            "# sums of per-seed counts (not independent trials): windows %ld; own>z %ld %ld %ld "
            "%ld; winner>z %ld %ld %ld %ld; "
            "accepted decode %ld top7 %ld veto %ld\n",
            windows_total, own_total[0], own_total[1], own_total[2], own_total[3], winner_total[0],
            winner_total[1], winner_total[2], winner_total[3], accept_total[0], accept_total[1],
            accept_total[2]);
        return finish();
    }

    std::printf(
        "# snr rule trials chirp_miss detect accept success deaf_low deaf_high "
        "inconclusive search_loss audit_beat audit_changed p_success own_mean\n");
    for (const double snr : snrs) {
        Tally total;
        std::atomic<int> next{0};
        auto worker = [&]() {
            for (int f = next++; f < trials; f = next++) {
                const std::uint64_t seed = seed0 + static_cast<std::uint64_t>(f);
                ultra::sim::Random random = ultra::sim::Random(seed).child("address");
                Address me = fixed;
                if (!clustered) {
                    me.hash = static_cast<std::uint32_t>(random.next() & 0xFFFFFF);
                    me.deaf = static_cast<int>(random.next() & 0xF);
                }
                Message sent = messageOf(me.hash, me.deaf);
                double g_unique = -1.0, g_shared = -1.0;
                if (test == "near") {
                    if (pair == "worst") {
                        const Stress stress = stressNeighbour(sent, rayDelayS(kind));
                        sent = stress.message;
                        g_unique = stress.g_unique;
                        g_shared = stress.g_shared;
                    } else {
                        std::array<int, kSegments> idx{};
                        for (int k = 0; k < kSegments; ++k)
                            idx[static_cast<std::size_t>(k)] = k;
                        for (int k = kSegments - 1; k > 0; --k)
                            std::swap(idx[static_cast<std::size_t>(k)],
                                      idx[random.next() % static_cast<std::uint64_t>(k + 1)]);
                        std::array<int, 6> agree{};
                        std::copy_n(idx.begin(), 6, agree.begin());
                        const auto a = static_cast<std::uint8_t>(1 + random.next() % 15);
                        sent = neighbour(sent, agree, a);
                    }
                }
                const Heard heard =
                    transmit(modulate(encode(sent), 0.0), snr, kind, sync == "real", seed);
                Tally o;
                o.trials = 1;
                Verdict v;
                if (!heard.chirp_found) {
                    o.chirp_miss = 1;
                } else {
                    if (heard.noise_bins != lead_bins) std::abort();
                    v = judge(heard.analytic, heard.first, heard.cfo_hz,
                              known ? known_bin : heard.noise_bin, me.hash);
                    o.detect = v.own >= z ? 1 : 0;
                    o.search_loss = v.own > v.winner ? 1 : 0;
                    o.audit_beat = v.audited > v.searched ? 1 : 0;
                    o.audit_changed =
                        decide(v, 2, z, z_c).accept != decide(v, 2, z, z_c, true).accept ? 1 : 0;
                    o.own_sum = v.own;
                    for (int r = 0; r < 3; ++r) {
                        const auto rr = static_cast<std::size_t>(r);
                        const Decision d = decide(v, r, z, z_c);
                        o.accept[rr] = d.accept ? 1 : 0;
                        o.inconclusive[rr] = d.inconclusive ? 1 : 0;
                        // A near call always differs in address and class (the monic difference
                        // changes the deaf nibble too): every acceptance there is false, and
                        // success and the class errors are pd's alone.
                        const bool pd = test == "pd";
                        o.success[rr] = pd && d.accept && d.deaf == me.deaf ? 1 : 0;
                        o.deaf_low[rr] = pd && d.accept && d.deaf < me.deaf ? 1 : 0;
                        o.deaf_high[rr] = pd && d.accept && d.deaf > me.deaf ? 1 : 0;
                    }
                }
                const std::lock_guard<std::mutex> guard(lock);
                journalRow(test.c_str(), snr, seed, 0, heard.chirp_found, me, sent, v, g_unique,
                           g_shared);
                total.trials += o.trials;
                total.chirp_miss += o.chirp_miss;
                total.detect += o.detect;
                total.search_loss += o.search_loss;
                total.audit_beat += o.audit_beat;
                total.audit_changed += o.audit_changed;
                total.own_sum += o.own_sum;
                for (std::size_t r = 0; r < 3; ++r) {
                    total.accept[r] += o.accept[r];
                    total.success[r] += o.success[r];
                    total.deaf_low[r] += o.deaf_low[r];
                    total.deaf_high[r] += o.deaf_high[r];
                    total.inconclusive[r] += o.inconclusive[r];
                }
            }
        };
        std::vector<std::thread> pool;
        for (int j = 0; j < jobs; ++j)
            pool.emplace_back(worker);
        for (auto& t : pool)
            t.join();
        for (std::size_t r = 0; r < 3; ++r)
            std::printf(
                "%6.2f %-6s %4ld %4ld %4ld %4ld %4ld %3ld %3ld %3ld %4ld %4ld %4ld %.4f %.2f\n",
                snr, kRules[r], total.trials, total.chirp_miss, total.detect, total.accept[r],
                total.success[r], total.deaf_low[r], total.deaf_high[r], total.inconclusive[r],
                total.search_loss, total.audit_beat, total.audit_changed,
                static_cast<double>(total.success[r]) / static_cast<double>(total.trials),
                total.own_sum / static_cast<double>(std::max(1L, total.trials - total.chirp_miss)));
        std::fflush(stdout);
    }
    return finish();
}
