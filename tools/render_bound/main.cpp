// render_bound: how long after its decision a key-down's frames are ready to play
// (docs/design/engine.md, Turn timing), S4a's registered measurement of T. In S4a a job renders
// whole, so its first safe prefix is the whole job: each is timed from dispatch until Playout
// holds it (render, key-down audio, submit). Jobs are a call's DATA bursts, encoded as its sender
// encodes them from a seed's file. One markdown row per case, then the hot and cold bounds, in
// integer ns, and the R each would give.
//
//   render_bound [--first-seed 75401] [--seeds 200] [--geometry both|wide|narrow]
//                [--keying both|ptt|vox] [--rung N]
//
// Cases (jobs.hpp): wideband OFDM rungs 4-13 at the call's window, 500 Hz rungs 4-13 at two and
// four members, robust rungs 1-3 by the direct path, in both mark orders; each OFDM job from an
// empty cache (a rung move) and with its head and members rendered ahead, the two audios compared
// sample for sample. One thread, Release. Exit 1 if any pair played differently, 2 on bad options
// or a selection with no case.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <optional>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "render_bound/jobs.hpp"

namespace ultra::renderbound {

namespace {

// #274's provisional scaling to the slowest supported station: the largest matched loaded Pi 5 /
// desktop decode mean ratio (2.2088), x1.6 for throttling, x48 samples per ms; plus its pass
// jitter. R = ceil(T_ns x 911808 / (5375 x 10^6)) + kJitter, provisional until the Pi is re-timed.
constexpr std::int64_t kScaleNumerator = 911808;
constexpr std::int64_t kScaleDenominator = 5375LL * 1000000LL;
constexpr long long kJitter = 759;
// What the envelope leaves the longer of render and key-up on that station: 72,000 less the
// common 44,512 (engine.md, Turn timing).
constexpr long long kAllowance = 27488;

struct Options {
    std::uint64_t first_seed = 75401;
    std::size_t seeds = 200;
    bool wide = true;
    bool narrow = true;
    bool ptt = true;
    bool vox = true;
    RungCode rung = kNoRung;  // every rung
};

std::optional<std::uint64_t> countOf(const std::string& text) {
    if (text.empty() || text.size() > 12 ||
        !std::all_of(text.begin(), text.end(), [](char c) { return c >= '0' && c <= '9'; }))
        return std::nullopt;
    return std::stoull(text);
}

std::optional<Options> parse(const std::vector<std::string>& args) {
    Options o;
    if (args.size() % 2 != 0) return std::nullopt;
    for (std::size_t i = 0; i < args.size(); i += 2) {
        const std::string& name = args[i];
        const std::string& value = args[i + 1];
        if (name == "--geometry" && (value == "both" || value == "wide" || value == "narrow")) {
            o.wide = value != "narrow";
            o.narrow = value != "wide";
        } else if (name == "--keying" && (value == "both" || value == "ptt" || value == "vox")) {
            o.ptt = value != "vox";
            o.vox = value != "ptt";
        } else if (const std::optional<std::uint64_t> n = countOf(value);
                   n && name == "--first-seed") {
            o.first_seed = *n;
        } else if (n && name == "--seeds" && *n >= 1 && *n <= 100000) {
            o.seeds = static_cast<std::size_t>(*n);
        } else if (n && name == "--rung" &&
                   rungOfCode(RungCode{
                       static_cast<std::uint8_t>(std::min<std::uint64_t>(*n, 255))}) != nullptr) {
            o.rung = RungCode{static_cast<std::uint8_t>(*n)};
        } else {
            return std::nullopt;
        }
    }
    return o;
}

struct Stats {
    double mean_ms;
    std::int64_t p99_ns;  // nearest rank
    std::int64_t max_ns;
};

Stats statsOf(std::vector<std::int64_t> ns) {
    std::sort(ns.begin(), ns.end());
    double sum = 0.0;
    for (const std::int64_t x : ns)
        sum += static_cast<double>(x);
    const auto rank = (99 * ns.size() + 99) / 100;  // ceil(0.99 n)
    return {sum / static_cast<double>(ns.size()) / 1e6, ns[std::max<std::size_t>(rank, 1) - 1],
            ns.back()};
}

// Exact: T is at most seconds, so T_ns x 911808 stays far inside 64 bits.
long long boundOf(std::int64_t t_ns) {
    return static_cast<long long>((t_ns * kScaleNumerator + kScaleDenominator - 1) /
                                  kScaleDenominator) +
           kJitter;
}

const char* orderName(sync::ChirpOrder order) {
    return order == sync::ChirpOrder::UpDown ? "up-down" : "down-up";
}

const char* nameOf(Geometry geometry) {
    switch (geometry) {
        case Geometry::Wide:
            return "wide";
        case Geometry::Narrow:
            return "500 Hz";
        case Geometry::Robust:
            break;
    }
    return "robust";
}

struct Worst {
    std::int64_t ns = 0;
    std::string where;
};

void printRow(const Case& c, const char* cache, const Stats& s) {
    const long long r = boundOf(s.max_ns);
    std::printf("| %s | %u | %zu | %s | %s | %s | %.2f | %lld | %lld | %lld | %s |\n",
                nameOf(c.geometry), static_cast<unsigned>(c.rung.value), c.members,
                c.vox ? "VOX" : "PTT", orderName(c.order), cache, s.mean_ms,
                static_cast<long long>(s.p99_ns), static_cast<long long>(s.max_ns), r,
                r <= kAllowance ? "yes" : "no");
}

void note(Worst& worst, const Case& c, const char* cache, const Stats& s) {
    if (s.max_ns > worst.ns) {
        worst.ns = s.max_ns;
        worst.where = std::string(nameOf(c.geometry)) + " rung " + std::to_string(c.rung.value) +
                      " x" + std::to_string(c.members) + (c.vox ? " VOX " : " PTT ") +
                      orderName(c.order) + " " + cache;
    }
}

void printBound(const char* label, const Worst& worst) {
    const long long r = boundOf(worst.ns);
    std::printf("%s: T = %lld ns (%s), R = %lld samples, %s the %lld allowed\n", label,
                static_cast<long long>(worst.ns), worst.where.c_str(), r,
                r <= kAllowance ? "within" : "beyond", kAllowance);
}

int run(const Options& o) {
    std::vector<Case> cases;
    for (const Case& c : casesFor(o.wide, o.narrow, o.ptt, o.vox))
        if (o.rung == kNoRung || c.rung == o.rung) cases.push_back(c);
    if (cases.empty()) {
        std::fputs("render_bound: no case in that selection\n", stderr);
        return 2;
    }
    std::printf("seeds %llu-%llu, first prefix = the whole job (S4a)\n\n",
                static_cast<unsigned long long>(o.first_seed),
                static_cast<unsigned long long>(o.first_seed + o.seeds - 1));
    std::printf(
        "| geometry | rung | members | keying | order | cache | mean ms | p99 ns | max ns | R | "
        "fits |\n");
    std::printf("| --- | ---: | ---: | --- | --- | --- | ---: | ---: | ---: | ---: | --- |\n");
    Worst hot;
    Worst cold;
    std::size_t differing = 0;
    for (const Case& c : cases) {
        std::vector<std::int64_t> cold_ns;
        std::vector<std::int64_t> hot_ns;
        for (std::uint64_t seed = o.first_seed; seed < o.first_seed + o.seeds; ++seed) {
            const Timed t = timeCase(c, seed);
            cold_ns.push_back(t.cold_ns);
            hot_ns.push_back(t.hot_ns);
            differing += t.same_audio ? 0 : 1;
        }
        // A robust job has no cache: its direct render is what every key-down pays, hot or not.
        const Stats first = statsOf(cold_ns);
        if (c.geometry == Geometry::Robust) {
            printRow(c, "direct", first);
            note(cold, c, "direct", first);
            note(hot, c, "direct", first);
        } else {
            const Stats ahead = statsOf(hot_ns);
            printRow(c, "cold", first);
            printRow(c, "hot", ahead);
            note(cold, c, "cold", first);
            note(hot, c, "hot", ahead);
        }
        std::fflush(stdout);
    }
    std::printf("\n");
    printBound("hot (rendered ahead, and robust)", hot);
    printBound("cold (a rung move, and robust)", cold);
    std::printf("cold/hot pairs that played differently: %zu\n", differing);
    return differing == 0 ? 0 : 1;
}

}  // namespace

}  // namespace ultra::renderbound

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        const std::optional<ultra::renderbound::Options> options = ultra::renderbound::parse(args);
        if (!options) {
            std::fputs(
                "usage: render_bound [--first-seed S] [--seeds N] [--geometry both|wide|narrow] "
                "[--keying both|ptt|vox] [--rung N]\n",
                stderr);
            return 2;
        }
        return ultra::renderbound::run(*options);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "render_bound: %s\n", error.what());
        return 2;
    } catch (...) {
        std::fputs("render_bound: an unknown exception\n", stderr);
        return 2;
    }
}
