// call_study: detection of the short call's signature through v2's simulated air (scratch).
//   call_study --test pd|null|near --channel awgn|good|moderate|poor --sync genie|real
//              --snr -18,-17 --trials 400 --seed0 56001 --jobs 4 --noise lead|known
//              [--worst] [--pair random|worst] [--null-s 60] [--journal FILE]
//              [--if LOW:HIGH:TRANSITION[:TILT]] (the receiving radio's IF filter, sim::IfFilter's
//              -6 dB edges and transition, Hz, and its tilt, the upper edge's gain over the lower,
//              dB; none by default)
//              [--reference flat|local|local87] (the noise reference, signature.hpp's Reference;
//              measured at each trial CFO bin) [--pins Z:DELTA_7:DELTA_13] (glrt's presence and
//              margins given, e.g. Codex's filtered levels, in place of the law's)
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
// - glrt (PLAN2.md): the callee's best template w0 clears Z, and D = Z(w0) - Z(w) clears delta_7
//   against the strongest word at distance 7 from w0 (all 25,740) and delta_13 against the
//   strongest at 8 or more (the decoder's candidates so filtered, and the callee's other 15
//   words), each rival at its own best bin with w0 at that bin. Otherwise undecided.
// --noise lead: the noise mean from the 2 s idle lead (464 bins), so Z / 13 ~ F(26, 928) under
//   noise (Codex); --noise known: from a 300 s record of the receiver's own, Gamma(13, 1).
// --reference: flat (one mean over the 16 tones: the law above), local (each tone's own mean, 29
//   bins), local87 (each tone's bin and its +-1 neighbours, 87 bins); every reference is measured
//   at each trial CFO bin, on the hypotheses' own frequency grid. Local margins are Codex's exact
//   proofs (PLAN2.md, the amendment); presence is 13 F(26, 2n) at the reference's n.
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
#include <utility>
#include <vector>

#include "air.hpp"
#include "signature.hpp"
#include "sim/random.hpp"

using namespace cs;

namespace {

constexpr double kAlpha = 1e-6;
constexpr int kTemplates = 48;
constexpr double kNoiseWords = 268435456.0 * 3.0;  // 2^28 words x 3 bins
constexpr std::array<const char*, 4> kRules{"decode", "top7", "veto", "glrt"};
constexpr int kGlrt = 3;
// glrt's margins {delta_7, delta_13} at alpha 1e-4 over 48 hypotheses (PLAN2.md, margin.py),
// rounded up at the sixth decimal; main checks them against the law.
constexpr double kGlrtAlpha = 1e-4;
constexpr std::array<int, 2> kMarginDistances{7, 13};
constexpr std::array<double, 2> kMarginsLead{21.565239, 27.253776};
// The local references' margins (Codex's exact proofs over every tone pattern of the RS code,
// cross-shared tones included, leakage to 0.1 at 0.8x-1.2x; ideal fixed-bin iid noise):
// production at 29 bins a tone; at 87, the ideal values before the filters' correlation (open).
constexpr std::array<double, 2> kMarginsLocal{31.596042, 44.362398};
constexpr std::array<double, 2> kMarginsLocal87{24.183158, 31.796486};
constexpr std::array<double, 2> kMarginsKnown{21.193541, 26.746727};
constexpr double kMarginRounding = 1e-6;

// A comma-separated list of finite numbers, each item read whole; empty when any item is not.
std::vector<double> parseList(const std::string& s) {
    std::vector<double> v;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) {
        std::size_t used = 0;
        double value = 0.0;
        try {
            value = std::stod(item, &used);
        } catch (const std::exception&) {
            return {};
        }
        if (used != item.size() || !std::isfinite(value)) return {};
        v.push_back(value);
    }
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

// A glrt comparator class's strongest word, at its own best bin.
struct Comparator {
    Word word{};
    int distance = -1;       // from w0
    int bin = -1;            // its best bin (kCfoBins' index)
    double z = -1.0;         // its Z there
    double d = 0.0;          // Z(w0) - Z(w) at its bin: the shared segments cancel
    double d_own_bin = 0.0;  // the same at w0's bin (journal)
};

// The sent word's metrics, from the trial's truth: no decision reads them (PLAN2.md).
struct Sent {
    bool known = false;
    double z = -1.0;         // its Z at its best bin
    int distance = -1;       // from w0
    int bin = -1;            // its best bin
    bool uncovered = false;  // its class's comparator below it
    // On the segments where w0 and it differ: w0's tone energy and its, at w0's bin and at its
    // own. eps is their ratio: leakage plus noise and selection, an observed counterpart only.
    std::array<double, 2> own_bin_energies{-1.0, -1.0};
    std::array<double, 2> sent_bin_energies{-1.0, -1.0};
    double epsOwnBin() const { return ratio(own_bin_energies); }
    double epsSentBin() const { return ratio(sent_bin_energies); }
    static double ratio(const std::array<double, 2>& e) { return e[1] > 0.0 ? e[0] / e[1] : -1.0; }
};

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
    Word w0{};  // the callee's best template
    int own_bin = -1;
    Comparator near, far;  // glrt's classes
    Sent sent;
};

// The strongest of `words` at its own best bin, with D against w0 at that bin and at w0's.
template <typename Each>
Comparator strongest(const std::array<Energies, 3>& e, const Word& w0, int own_bin, Each each) {
    Comparator c;
    for (int b = 0; b < 3; ++b)
        each([&](const Word& w) {
            const double z = score(e[static_cast<std::size_t>(b)], w);
            if (z > c.z) {
                c.z = z;
                c.word = w;
                c.bin = b;
            }
        });
    if (c.bin < 0) return c;
    c.distance = distance(c.word, w0);
    c.d = score(e[static_cast<std::size_t>(c.bin)], w0) - c.z;
    const Energies& own = e[static_cast<std::size_t>(own_bin)];
    c.d_own_bin = score(own, w0) - score(own, c.word);
    return c;
}

// Over the segments where a and b differ: a's tone energy and b's.
std::array<double, 2> differingEnergies(const Energies& e, const Word& a, const Word& b) {
    std::array<double, 2> sums{};
    for (int k = 0; k < kSegments; ++k) {
        const auto kk = static_cast<std::size_t>(k);
        if (a[kk] == b[kk]) continue;
        sums[0] += e[kk][a[kk]];
        sums[1] += e[kk][b[kk]];
    }
    return sums;
}

Verdict judge(std::span<const std::complex<float>> x, std::size_t first, double cfo_hz,
              const BinNoise& noise, std::uint32_t hash, const Word* sent = nullptr) {
    std::array<Word, 16> mine{};
    for (int d = 0; d < 16; ++d)
        mine[static_cast<std::size_t>(d)] = encode(messageOf(hash, d));
    const Agreements& t = agreements();
    for (const ToneNoise& bin : noise)
        for (const double level : bin)
            if (!(level > 0.0) || !std::isfinite(level)) std::abort();
    Verdict v;
    v.own = -1.0;  // so the first template, even at zero energy, selects w0 and its bin
    std::array<Energies, 3> energies{};
    for (std::size_t b = 0; b < kCfoBins.size(); ++b)
        energies[b] = measure(x, first, cfo_hz + kCfoBins[b], 0.0, noise[b]);
    for (std::size_t b = 0; b < kCfoBins.size(); ++b) {
        const Energies& e = energies[b];
        for (int d = 0; d < 16; ++d) {
            const double z = score(e, mine[static_cast<std::size_t>(d)]);
            if (z > v.own) {
                v.own = z;
                v.own_deaf = d;
                v.w0 = mine[static_cast<std::size_t>(d)];
                v.own_bin = static_cast<int>(b);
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
        const Word won = *decode(e);
        const double z_won = score(e, won);
        if (z_won > v.winner) {
            v.winner = z_won;
            const auto it = std::find(mine.begin(), mine.end(), won);
            v.winner_mine = it != mine.end();
            v.winner_deaf = v.winner_mine ? static_cast<int>(it - mine.begin()) : -1;
        }
        const auto other = decode(
            e, [&](const Word& w) { return std::find(mine.begin(), mine.end(), w) == mine.end(); });
        if (other) v.searched = std::max(v.searched, score(e, *other));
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
    // glrt's classes, by distance from the selected w0, each filtered before its maximum.
    v.near = strongest(energies, v.w0, v.own_bin, [&](const auto& visit) {
        for (const Word& dv : t.values)
            for (std::uint8_t a = 1; a < 16; ++a) {
                Word w = v.w0;
                for (int k = 0; k < kSegments; ++k) {
                    const auto kk = static_cast<std::size_t>(k);
                    w[kk] = static_cast<std::uint8_t>(w[kk] ^ gfMul(a, dv[kk]));
                }
                visit(w);
            }
    });
    // The far pool: every word the decoder generates at any bin, at distance 8 or more, and the
    // callee's other words; each is then scored at every bin (strongest), so a word generated at
    // one bin competes at all three. In generation order, bin by bin, so ties keep the first.
    auto far_enough = [&](const Word& w) { return distance(w, v.w0) >= 8; };
    std::vector<Word> pool;
    for (std::size_t b = 0; b < kCfoBins.size(); ++b)
        decode(energies[b], [&](const Word& w) {
            if (!far_enough(w)) return false;
            pool.push_back(w);
            return true;
        });
    for (const Word& w : mine)
        if (far_enough(w)) pool.push_back(w);
    v.far = strongest(energies, v.w0, v.own_bin, [&](const auto& visit) {
        for (const Word& w : pool)
            visit(w);
    });
    if (sent != nullptr) {  // the truth, after everything a decision reads
        Sent& s = v.sent;
        s.known = true;
        for (int b = 0; b < 3; ++b) {
            const double z = score(energies[static_cast<std::size_t>(b)], *sent);
            if (z > s.z) {
                s.z = z;
                s.bin = b;
            }
        }
        s.distance = distance(*sent, v.w0);
        if (s.distance > 0) {
            const Comparator& c = s.distance == kMarginDistances[0] ? v.near : v.far;
            s.uncovered = c.z < s.z;
            s.own_bin_energies =
                differingEnergies(energies[static_cast<std::size_t>(v.own_bin)], v.w0, *sent);
            s.sent_bin_energies =
                differingEnergies(energies[static_cast<std::size_t>(s.bin)], v.w0, *sent);
        }
    }
    return v;
}

struct Decision {
    bool accept = false;
    bool inconclusive = false;  // veto: a tie; glrt: undecided after presence
    int deaf = -1;
};

struct Levels {
    double z = 0.0, z_c = 0.0;
    std::array<double, 2> margins{};
};

// veto's rival: the augmented one (search and audit), or the bounded search's alone, which
// shows what the exhaustive audit changed; the bounded rule is never claimed from the augmented.
Decision decide(const Verdict& v, int rule, const Levels& levels, bool bounded = false) {
    const double z = levels.z, z_c = levels.z_c;
    Decision d;
    if (rule == 0) {  // decode
        d.accept = v.winner_mine && v.winner >= z;
        d.deaf = v.winner_deaf;
    } else if (rule == 1) {  // top7
        d.accept = v.own >= z && v.own_top >= 7;
        d.deaf = v.own_deaf;
    } else if (rule == kGlrt) {
        if (v.own >= z) {
            d.accept = v.near.d > levels.margins[0] && v.far.d > levels.margins[1];
            d.inconclusive = !d.accept;
        }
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
    std::array<long, 4> accept{}, success{}, deaf_low{}, deaf_high{}, inconclusive{};
    long uncovered = 0;
    double own_sum = 0.0, eps_max = -1.0;
};

}  // namespace

int main(int argc, char** argv) {
    std::string test = "pd", channel = "awgn", sync = "genie", noise = "lead", pair = "random";
    std::string journal_path, if_spec, pins_spec, reference_name = "flat";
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
        else if (a == "--snr") {
            snrs = parseList(next());
            if (snrs.empty()) {
                std::fprintf(stderr, "--snr: not a list of finite numbers\n");
                return 2;
            }
        } else if (a == "--trials")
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
        else if (a == "--if")
            if_spec = next();
        else if (a == "--reference")
            reference_name = next();
        else if (a == "--pins")
            pins_spec = next();
        else {
            std::fprintf(stderr, "unknown argument %s\n", a.c_str());
            return 2;
        }
    }
    const ChannelKind kind = parseChannel(channel);
    const bool known = noise == "known";
    IfChoice if_filter;
    if (!if_spec.empty()) {
        std::string list = if_spec;
        std::replace(list.begin(), list.end(), ':', ',');
        const std::vector<double> edges = parseList(list);
        if (edges.size() == 3 || edges.size() == 4)
            if_filter =
                ultra::sim::IfFilter::design({.low_hz = edges[0],
                                              .high_hz = edges[1],
                                              .transition_hz = edges[2],
                                              .tilt_db = edges.size() == 4 ? edges[3] : 0.0});
        if (!if_filter) {
            std::fprintf(stderr, "--if %s: not LOW:HIGH:TRANSITION[:TILT] of a valid filter\n",
                         if_spec.c_str());
            return 2;
        }
    }
    const std::array<std::pair<const char*, Reference>, 3> kReferences{
        {{"flat", Reference::Flat}, {"local", Reference::Local}, {"local87", Reference::Local87}}};
    const auto named = std::find_if(kReferences.begin(), kReferences.end(),
                                    [&](const auto& r) { return reference_name == r.first; });
    if (named == kReferences.end()) {
        std::fprintf(stderr, "--reference takes flat, local or local87\n");
        return 2;
    }
    const Reference reference_kind = named->second;
    const NoiseSums lead_shape = noiseOnly(0.0, 1, if_filter).noise[0];
    const int lead_bins = lead_shape.bins();
    // The bins one tone's noise level averages: the law's n.
    const int law_bins = reference_kind == Reference::Flat    ? lead_bins
                         : reference_kind == Reference::Local ? lead_shape.bins_per_tone
                                                              : 3 * lead_shape.bins_per_tone;
    const bool local = reference_kind != Reference::Flat;
    auto thresholdAt = [&](double alpha) {
        return known ? gammaThreshold(kSegments, alpha)
                     : ratioThreshold(kSegments, law_bins, alpha);
    };
    std::vector<double> pins;
    if (!pins_spec.empty()) {
        std::string list = pins_spec;
        std::replace(list.begin(), list.end(), ':', ',');
        pins = parseList(list);
        if (pins.size() != 3 || std::ranges::any_of(pins, [](double v) { return !(v > 0.0); })) {
            std::fprintf(stderr, "--pins %s: not Z:DELTA_7:DELTA_13 of positive levels\n",
                         pins_spec.c_str());
            return 2;
        }
    }
    const double z = pins.empty() ? thresholdAt(kAlpha / kTemplates) : pins[0];
    const double z_c = thresholdAt(0.01 / kNoiseWords);
    if (const std::optional<std::string> refusal = chainRefusal(if_filter)) {
        std::fprintf(stderr, "%s\n", refusal->c_str());
        return 2;
    }
    Levels levels{z, z_c,
                  known                                  ? kMarginsKnown
                  : reference_kind == Reference::Local   ? kMarginsLocal
                  : reference_kind == Reference::Local87 ? kMarginsLocal87
                                                         : kMarginsLead};
    if (!pins.empty()) levels.margins = {pins[1], pins[2]};
    // The pinned scalar margins hold the law at alpha / 48, and rounding moved them by less than
    // its unit. The local pins are Codex's exact proofs (no scalar law to check them against).
    const int margin_bins = known ? 0 : law_bins;
    for (std::size_t i = 0; i < 2 && pins.empty() && (known || !local); ++i) {
        const double target = kGlrtAlpha / kTemplates;
        const double m = levels.margins[i];
        if (marginTail(kMarginDistances[i], margin_bins, m) > target ||
            marginTail(kMarginDistances[i], margin_bins, m - kMarginRounding) <= target) {
            std::fprintf(stderr, "margin %zu (%.6f) disagrees with its law\n", i, m);
            return 4;
        }
    }
    const BinNoiseSums known_sums = known ? knownNoise(if_filter) : BinNoiseSums{};
    const double known_bin = known ? known_sums[0].total / known_sums[0].bins() : 0.0;
    const BinNoise known_noise = known ? reference(known_sums, reference_kind) : BinNoise{};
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
    std::printf("# glrt margins: delta_7 %.6f delta_13 %.6f (alpha %g over %d hypotheses)\n",
                levels.margins[0], levels.margins[1], kGlrtAlpha, kTemplates);
    if (known) std::printf("# known noise bin mean %.17g\n", known_bin);
    if (!pins.empty())
        std::printf("# pins Z %.6f delta_7 %.6f delta_13 %.6f (given)\n", z, levels.margins[0],
                    levels.margins[1]);
    // Printed only off the default, so plan 2's outputs reproduce byte for byte.
    if (reference_kind != Reference::Flat)
        std::printf("# reference %s (law n %d)\n", reference_name.c_str(), law_bins);
    if (if_filter) std::printf("# if %s: %zu taps\n", if_spec.c_str(), if_filter->taps().size());
    if (journal != nullptr)
        journal_ok &= std::fprintf(journal, "# Z %.17g Z_c %.17g noise %s known_bin %.17g\n", z,
                                   z_c, noise.c_str(), known_bin) > 0;
    if (journal != nullptr && (reference_kind != Reference::Flat || if_filter))
        journal_ok &=
            std::fprintf(journal, "# reference %s law_n %d if %s\n", reference_name.c_str(),
                         law_bins, if_spec.empty() ? "none" : if_spec.c_str()) > 0;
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
                         "veto(acc class tie) veto_bounded(acc class tie) own_bin "
                         "near(dist bin z d d_own_bin) far(dist bin z d d_own_bin) "
                         "glrt(acc class undecided) sent(z dist bin uncovered "
                         "own_bin(e_w0 e_sent eps) sent_bin(e_w0 e_sent eps)) timing_error\n") > 0;
    // One journal row: every score unrounded, every rule's decision.
    auto journalRow = [&](const char* name, double snr, std::uint64_t seed, long window, bool chirp,
                          const Address& me, const Message& sent, const Verdict& v, double gu,
                          double gs, double timing_error) {
        if (journal == nullptr) return;
        journal_ok &=
            std::fprintf(journal,
                         "%s %.2f %llu %ld %d %06x %d %06x %d %.17g %d %d %.17g %.17g %d %d %.17g "
                         "%.17g %.17g %.17g",
                         name, snr, static_cast<unsigned long long>(seed), window, chirp ? 1 : 0,
                         me.hash, me.deaf, hashOf(sent), static_cast<int>(sent[kMessage - 1]),
                         v.own, v.own_deaf, v.own_top, v.own_weak7, v.winner, v.winner_mine ? 1 : 0,
                         v.winner_deaf, v.searched, v.audited, gu, gs) > 0;
        auto decision = [&](const Decision& d) {
            journal_ok &= std::fprintf(journal, " %d %d %d", d.accept ? 1 : 0, d.deaf,
                                       d.inconclusive ? 1 : 0) > 0;
        };
        for (int r = 0; r < 3; ++r)
            decision(decide(v, r, levels));
        decision(decide(v, 2, levels, true));
        journal_ok &= std::fprintf(journal, " %d", v.own_bin) > 0;
        for (const Comparator* c : {&v.near, &v.far})
            journal_ok &= std::fprintf(journal, " %d %d %.17g %.17g %.17g", c->distance, c->bin,
                                       c->z, c->d, c->d_own_bin) > 0;
        decision(decide(v, kGlrt, levels));
        // The truth last: written after the decision, read by none.
        const Sent& t = v.sent;
        journal_ok &=
            std::fprintf(journal, " %.17g %d %d %d %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n",
                         t.z, t.distance, t.bin, t.uncovered ? 1 : 0, t.own_bin_energies[0],
                         t.own_bin_energies[1], t.epsOwnBin(), t.sent_bin_energies[0],
                         t.sent_bin_energies[1], t.epsSentBin(), timing_error) > 0;
    };

    if (test == "null") {
        const std::array<double, 4> alphas{1e-1, 1e-2, 1e-3, 1e-4};
        std::array<double, 4> z_at{};
        for (std::size_t q = 0; q < alphas.size(); ++q)
            z_at[q] = thresholdAt(alphas[q] / kTemplates);
        std::printf(
            "# per-seed counts only (a seed's windows share its noise estimate): seed windows "
            "own>z(1e-1..1e-4) winner>z(1e-1..1e-4) accept(decode top7 veto glrt)\n");
        std::array<long, 4> own_total{}, winner_total{};
        std::array<long, kRules.size()> accept_total{};
        long windows_total = 0;
        std::atomic<int> next{0};
        auto worker = [&]() {
            for (int f = next++; f < trials; f = next++) {
                const std::uint64_t seed = seed0 + static_cast<std::uint64_t>(f);
                ultra::sim::Random random = ultra::sim::Random(seed).child("address");
                const auto hash = static_cast<std::uint32_t>(random.next() & 0xFFFFFF);
                const NoiseRecord rec = noiseOnly(null_s, seed, if_filter);
                if (rec.noise[0].bins() != lead_bins) std::abort();
                const BinNoise bin = known ? known_noise : reference(rec.noise, reference_kind);
                long windows = 0;
                std::array<long, 4> own{}, winner{};
                std::array<long, kRules.size()> accept{};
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
                    for (std::size_t r = 0; r < kRules.size(); ++r)
                        accept[r] += decide(v, static_cast<int>(r), levels).accept ? 1 : 0;
                }
                const std::lock_guard<std::mutex> guard(lock);
                const Address me{hash, -1};
                for (std::size_t w = 0; w < verdicts.size(); ++w)
                    journalRow("null", 0.0, seed, static_cast<long>(w), true, me, Message{},
                               verdicts[w], -1.0, -1.0, 0.0);
                std::printf("%llu %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld\n",
                            static_cast<unsigned long long>(seed), windows, own[0], own[1], own[2],
                            own[3], winner[0], winner[1], winner[2], winner[3], accept[0],
                            accept[1], accept[2], accept[3]);
                windows_total += windows;
                for (std::size_t q = 0; q < 4; ++q) {
                    own_total[q] += own[q];
                    winner_total[q] += winner[q];
                }
                for (std::size_t r = 0; r < kRules.size(); ++r)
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
            "accepted decode %ld top7 %ld veto %ld glrt %ld\n",
            windows_total, own_total[0], own_total[1], own_total[2], own_total[3], winner_total[0],
            winner_total[1], winner_total[2], winner_total[3], accept_total[0], accept_total[1],
            accept_total[2], accept_total[3]);
        return finish();
    }

    std::printf(
        "# snr rule trials chirp_miss detect accept success deaf_low deaf_high "
        "inconclusive search_loss audit_beat audit_changed p_success own_mean uncovered eps_max\n"
        "# (inconclusive: veto's ties, glrt's undecided after presence; uncovered and eps_max are "
        "the trial's, from the sent word)\n");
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
                const Heard heard = transmit(modulate(encode(sent), 0.0), snr, kind, sync == "real",
                                             seed, if_filter);
                Tally o;
                o.trials = 1;
                Verdict v;
                if (!heard.chirp_found) {
                    o.chirp_miss = 1;
                } else {
                    if (heard.noise[0].bins() != lead_bins) std::abort();
                    const Word sent_word = encode(sent);
                    v = judge(heard.analytic, heard.first, heard.cfo_hz,
                              known ? known_noise : reference(heard.noise, reference_kind), me.hash,
                              &sent_word);
                    o.detect = v.own >= z ? 1 : 0;
                    o.search_loss = v.own > v.winner ? 1 : 0;
                    o.audit_beat = v.audited > v.searched ? 1 : 0;
                    o.audit_changed =
                        decide(v, 2, levels).accept != decide(v, 2, levels, true).accept ? 1 : 0;
                    o.own_sum = v.own;
                    o.uncovered = v.sent.uncovered ? 1 : 0;
                    o.eps_max = std::max(v.sent.epsOwnBin(), v.sent.epsSentBin());
                    for (std::size_t rr = 0; rr < kRules.size(); ++rr) {
                        const Decision d = decide(v, static_cast<int>(rr), levels);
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
                           g_shared, heard.timing_error);
                total.trials += o.trials;
                total.chirp_miss += o.chirp_miss;
                total.detect += o.detect;
                total.search_loss += o.search_loss;
                total.audit_beat += o.audit_beat;
                total.audit_changed += o.audit_changed;
                total.own_sum += o.own_sum;
                total.uncovered += o.uncovered;
                total.eps_max = std::max(total.eps_max, o.eps_max);
                for (std::size_t r = 0; r < kRules.size(); ++r) {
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
        for (std::size_t r = 0; r < kRules.size(); ++r)
            std::printf(
                "%6.2f %-6s %4ld %4ld %4ld %4ld %4ld %3ld %3ld %3ld %4ld %4ld %4ld %.4f %.2f %4ld "
                "%.17g\n",
                snr, kRules[r], total.trials, total.chirp_miss, total.detect, total.accept[r],
                total.success[r], total.deaf_low[r], total.deaf_high[r], total.inconclusive[r],
                total.search_loss, total.audit_beat, total.audit_changed,
                static_cast<double>(total.success[r]) / static_cast<double>(total.trials),
                total.own_sum / static_cast<double>(std::max(1L, total.trials - total.chirp_miss)),
                total.uncovered, total.eps_max);
        std::fflush(stdout);
    }
    return finish();
}
