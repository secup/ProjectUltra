// call_study: detection of the short call's signature through v2's simulated air (scratch).
//   call_study --test pd|null|near --channel awgn|good|moderate|poor --sync genie|real
//              --snr -18,-17 --trials 400 --seed0 56001 --jobs 4 [--worst] [--null-s 60]
// pd:   the callee's acceptance of its own call (detect: its best template clears the threshold;
//       accept: the bounded decode returns its word too, and that word clears it).
// null: noise only; exceedances of its 48 templates' maximum and of the decoder's winner.
// near: a call to a neighbour at distance 7 (six shared tones); how often the callee accepts it.
//   --pair random (default): the six shared segments drawn per trial. --pair worst: of all 1716
//   six-segment sets, the neighbour whose 7 unique tones have the most coherent mean phasor at
//   the channel's ray delay, so on two equal rays they fade together while the shared ones stay.
// The threshold: 48 templates (16 deaf-after classes x 3 CFO bins) at 1e-6 per candidate.
// --rule decode (default): accept when the bounded decode returns the callee's word and it clears
//   the threshold. --rule top7: accept when the callee's best template clears the threshold and its
//   tone is the strongest of 16 in at least 7 of the 13 segments (a neighbour shares at most 6).
// --rule veto: accept when the callee's best template clears the threshold and no other word
//   (the bounded search's strongest competitor) scores above both it and Z_c, the Gamma(13, 1)
//   quantile at 0.01 expected noise words over 2^28 words x 3 bins (53.0): only a credible
//   competitor vetoes (Mac).

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <complex>
#include <cstdio>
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
constexpr std::array<double, 3> kCfoBins{0.0, -4.8, 4.8};

std::vector<double> parseList(const std::string& s) {
    std::vector<double> v;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ','))
        v.push_back(std::stod(item));
    return v;
}

struct Address {
    std::uint32_t hash = 0;
    int deaf = 0;
};

// The clustered address: the largest mean phasor at Good's delay over a fixed search.
Address worstAddress(double tau_s) {
    ultra::sim::Random random(0x5eed);
    Address best;
    double worst = -1.0;
    for (int i = 0; i < 200000; ++i) {
        const Address a{static_cast<std::uint32_t>(random.next() & 0xFFFFFF),
                        static_cast<int>(random.next() & 0xF)};
        const double c = meanPhasor(encode(messageOf(a.hash, a.deaf)), tau_s);
        if (c > worst) {
            worst = c;
            best = a;
        }
    }
    return best;
}

struct Outcome {
    int trials = 0, chirp_miss = 0, detect = 0, accept = 0, other = 0, deaf_ok = 0;
    int search_loss = 0;  // detected, not accepted, and its own word outscored the winner
    double z_sum = 0.0;
};

// The callee's verdict on one candidate: its 48 templates and the decoder, over the CFO bins.
struct Verdict {
    bool detect = false, accept = false, other = false;
    bool search_loss = false;  // a bin where its own word outscored the decoder's winner
    bool top7 = false;         // a bin where its best template clears and tops 7 segments
    int top7_deaf = -1;
    bool veto_ok = false;  // a bin where its best template clears and no credible word beats it
    int veto_deaf = -1;
    int deaf = -1;
    double z_max = 0.0;     // the best of its own templates
    double z_winner = 0.0;  // the decoder's winner, whoever it names
};

int topSegments(const Energies& e, const Word& w) {
    int n = 0;
    for (int k = 0; k < kSegments; ++k) {
        const auto& row = e[static_cast<std::size_t>(k)];
        const double own = row[w[static_cast<std::size_t>(k)]];
        bool top = true;
        for (const double v : row)
            top = top && v <= own;
        n += top ? 1 : 0;
    }
    return n;
}

// The six shared segments whose neighbour's seven unique tones fade most together.
std::array<int, 6> worstAgree(const Message& m, double tau_s) {
    std::array<int, 6> best{}, pick{};
    double most = -1.0;
    for (unsigned mask = 0; mask < (1U << kSegments); ++mask) {
        if (std::popcount(mask) != 6) continue;
        int n = 0;
        for (int k = 0; k < kSegments; ++k)
            if (((mask >> k) & 1U) != 0) pick[static_cast<std::size_t>(n++)] = k;
        const Word w = encode(neighbour(m, pick));
        std::complex<double> sum = 0.0;
        for (int k = 0; k < kSegments; ++k)
            if (((mask >> k) & 1U) == 0)
                sum += std::polar(
                    1.0, -2.0 * std::numbers::pi *
                             (kToneBase + kToneStep * w[static_cast<std::size_t>(k)]) * tau_s);
        if (std::abs(sum) > most) {
            most = std::abs(sum);
            best = pick;
        }
    }
    return best;
}

double competitorThreshold() {
    static const double z = gammaThreshold(kSegments, 0.01 / (268435456.0 * 3.0));
    return z;
}

Verdict judge(std::span<const std::complex<float>> x, std::size_t first, double cfo_hz,
              double noise_bin, std::uint32_t hash, double threshold) {
    std::array<Word, 16> mine{};
    for (int d = 0; d < 16; ++d)
        mine[static_cast<std::size_t>(d)] = encode(messageOf(hash, d));
    Verdict v;
    for (const double bin : kCfoBins) {
        const Energies e = measure(x, first, cfo_hz + bin, 0.0, noise_bin);
        double z_mine = 0.0;
        int best_deaf = 0;
        for (int d = 0; d < 16; ++d) {
            const double z = score(e, mine[static_cast<std::size_t>(d)]);
            if (z > z_mine) {
                z_mine = z;
                best_deaf = d;
            }
        }
        if (z_mine >= threshold && topSegments(e, mine[static_cast<std::size_t>(best_deaf)]) >= 7) {
            v.top7 = true;
            v.top7_deaf = best_deaf;
        }
        if (z_mine >= threshold) {
            const Word rival = decode(e, mine);
            const double z_rival = score(e, rival);
            if (!(z_rival > z_mine && z_rival > competitorThreshold())) {
                v.veto_ok = true;
                v.veto_deaf = best_deaf;
            }
        }
        v.z_max = std::max(v.z_max, z_mine);
        const Word won = decode(e);
        const double z = score(e, won);
        if (z_mine > z) v.search_loss = true;
        v.z_winner = std::max(v.z_winner, z);
        int deaf = -1;
        for (int d = 0; d < 16; ++d)
            if (won == mine[static_cast<std::size_t>(d)]) deaf = d;
        if (z < threshold) continue;
        if (deaf >= 0) {
            v.accept = true;
            v.deaf = deaf;
        } else {
            v.other = true;
        }
    }
    v.detect = v.z_max >= threshold;
    return v;
}

}  // namespace

int main(int argc, char** argv) {
    std::string test = "pd", channel = "awgn", sync = "genie";
    std::vector<double> snrs{-16.0};
    int trials = 400, jobs = 4;
    std::uint64_t seed0 = 56001;
    bool worst = false;
    std::string rule = "decode";
    std::string pair = "random";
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
            worst = true;
        else if (a == "--rule")
            rule = next();
        else if (a == "--pair")
            pair = next();
        else if (a == "--null-s")
            null_s = std::stod(next());
        else {
            std::fprintf(stderr, "unknown argument %s\n", a.c_str());
            return 2;
        }
    }
    const ChannelKind kind = parseChannel(channel);
    const double threshold = gammaThreshold(kSegments, kAlpha / kTemplates);
    const Address fixed = worst ? worstAddress(0.0005) : Address{};
    if (test == "near") std::printf("# pair %s\n", pair.c_str());
    std::printf("# rule %s, competitor Z_c %.3f\n", rule.c_str(), competitorThreshold());
    std::printf(
        "# call_study %s %s %s sync, threshold Z %.3f (48 templates at %.0e), seeds %llu+%d\n",
        test.c_str(), channel.c_str(), sync.c_str(), threshold, kAlpha,
        static_cast<unsigned long long>(seed0), trials);
    if (worst) {
        const Word w = encode(messageOf(fixed.hash, fixed.deaf));
        const double c = meanPhasor(w, 0.0005);
        std::printf("# worst address %06x deaf %d: |c| %.3f, two-ray branches %.3f at 0.5 ms\n",
                    fixed.hash, fixed.deaf, c, 2.0 / (1.0 + c * c));
    }

    if (test == "null") {
        // Noise only: non-overlapping candidates through a long record per seed.
        const std::array<double, 4> alphas{1e-1, 1e-2, 1e-3, 1e-4};
        std::array<double, 4> z_at{};
        for (std::size_t q = 0; q < alphas.size(); ++q)
            z_at[q] = gammaThreshold(kSegments, alphas[q] / kTemplates);
        std::array<std::atomic<long>, 4> own{}, winner{};
        std::atomic<long> candidates{0}, accepts{0};
        std::atomic<int> next{0};
        auto worker = [&]() {
            for (int f = next++; f < trials; f = next++) {
                const std::uint64_t seed = seed0 + static_cast<std::uint64_t>(f);
                ultra::sim::Random random = ultra::sim::Random(seed).child("address");
                const std::uint32_t hash = static_cast<std::uint32_t>(random.next() & 0xFFFFFF);
                const NoiseRecord rec = noiseOnly(null_s, seed);
                for (std::size_t s = rec.first; s + kSegment * kSegments <= rec.analytic.size();
                     s += kSegment * kSegments) {
                    const Verdict v = judge(rec.analytic, s, 7.3, rec.noise_bin, hash, threshold);
                    ++candidates;
                    if (rule == "top7" ? v.top7 : rule == "veto" ? v.veto_ok : v.accept) ++accepts;
                    for (std::size_t q = 0; q < alphas.size(); ++q) {
                        if (v.z_max >= z_at[q]) ++own[q];
                        if (v.z_winner >= z_at[q]) ++winner[q];
                    }
                }
            }
        };
        std::vector<std::thread> pool;
        for (int j = 0; j < jobs; ++j)
            pool.emplace_back(worker);
        for (auto& t : pool)
            t.join();
        std::printf("# candidates %ld, accepted %ld\n# alpha z own_rate winner_rate\n",
                    candidates.load(), accepts.load());
        for (std::size_t q = 0; q < alphas.size(); ++q)
            std::printf("%.0e %.3f %.6f %.6f\n", alphas[q], z_at[q],
                        static_cast<double>(own[q]) / static_cast<double>(candidates),
                        static_cast<double>(winner[q]) / static_cast<double>(candidates));
        return 0;
    }

    std::printf(
        "# snr trials chirp_miss detect accept other deaf_ok search_loss pd_accept z_mean\n");
    for (const double snr : snrs) {
        Outcome total;
        std::mutex lock;
        std::atomic<int> next{0};
        auto worker = [&]() {
            for (int f = next++; f < trials; f = next++) {
                const std::uint64_t seed = seed0 + static_cast<std::uint64_t>(f);
                ultra::sim::Random random = ultra::sim::Random(seed).child("address");
                Address me = fixed;
                if (!worst) {
                    me.hash = static_cast<std::uint32_t>(random.next() & 0xFFFFFF);
                    me.deaf = static_cast<int>(random.next() & 0xF);
                }
                Message sent = messageOf(me.hash, me.deaf);
                if (test == "near") {  // six shared segments, drawn per trial
                    std::array<int, kSegments> idx{};
                    for (int k = 0; k < kSegments; ++k)
                        idx[static_cast<std::size_t>(k)] = k;
                    for (int k = kSegments - 1; k > 0; --k)
                        std::swap(idx[static_cast<std::size_t>(k)],
                                  idx[random.next() % static_cast<std::uint64_t>(k + 1)]);
                    std::array<int, 6> agree{};
                    std::copy_n(idx.begin(), 6, agree.begin());
                    if (pair == "worst") agree = worstAgree(sent, rayDelayS(kind));
                    sent = neighbour(sent, agree);
                }
                const Heard heard =
                    transmit(modulate(encode(sent), 0.0), snr, kind, sync == "real", seed);
                Outcome o;
                o.trials = 1;
                if (!heard.chirp_found) {
                    o.chirp_miss = 1;
                } else {
                    const Verdict v = judge(heard.analytic, heard.first, heard.cfo_hz,
                                            heard.noise_bin, me.hash, threshold);
                    o.detect = v.detect;
                    o.accept = rule == "top7" ? v.top7 : rule == "veto" ? v.veto_ok : v.accept;
                    o.other = v.other;
                    o.deaf_ok = rule == "top7"   ? (v.top7 && v.top7_deaf == me.deaf)
                                : rule == "veto" ? (v.veto_ok && v.veto_deaf == me.deaf)
                                                 : (v.accept && v.deaf == me.deaf);

                    o.search_loss = v.detect && !v.accept && v.search_loss;
                    o.z_sum = v.z_max;
                }
                const std::lock_guard<std::mutex> guard(lock);
                total.trials += o.trials;
                total.chirp_miss += o.chirp_miss;
                total.detect += o.detect;
                total.accept += o.accept;
                total.other += o.other;
                total.deaf_ok += o.deaf_ok;
                total.search_loss += o.search_loss;
                total.z_sum += o.z_sum;
            }
        };
        std::vector<std::thread> pool;
        for (int j = 0; j < jobs; ++j)
            pool.emplace_back(worker);
        for (auto& t : pool)
            t.join();
        std::printf("%6.2f %5d %4d %5d %5d %4d %5d %4d %.4f %.2f\n", snr, total.trials,
                    total.chirp_miss, total.detect, total.accept, total.other, total.deaf_ok,
                    total.search_loss, static_cast<double>(total.accept) / total.trials,
                    total.z_sum / std::max(1, total.trials - total.chirp_miss));
        std::fflush(stdout);
    }
    return 0;
}
