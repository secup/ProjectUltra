#include <algorithm>
#include <stdexcept>

#include "s7_placement/placement.hpp"

namespace ultra::placement {
namespace {

void check(bool result, const char* message) {
    if (!result) throw std::logic_error(message);
}

// The seeds a history is searched over. Each wire version seals the descriptor and DATA under
// its own keys, and the symbols after the pair enter its statistic one sample past D, so which
// seeds put the scan's maximum there moves with the version.
constexpr std::uint64_t kSeedsTried = 64;

// Independent synthetic histories, outside the study: the first seed whose one attempted pair has
// its maximum one sample past D. The supported shoulder holds the peak to the design delay from
// the origin. Two faded taps place the window's last start as a stand-in. The stronger one is
// resolved inside the window, within its main lobe of the first path: at 8 dB its first arrival
// can resolve a sample early. DATA need not decode at this SNR.
void endpoint(double gain, bool faded) {
    const Cell cell{{7}, 8.0, 0.0, {"pin", gain, 0.636}};
    for (std::uint64_t seed = 1; seed <= kSeedsTried; ++seed) {
        const auto rec = record(cell, seed);
        const auto pass = receive(cell, rec, 0);
        check(pass.candidates.size() == 1 && pass.work.structure_reads == 1, "one attempted pair");
        const auto& c = pass.candidates.front();
        const auto f = rec.first + static_cast<SampleTime>(rec.filter_delay);
        if (c.raw_peak != f + kDelay + 1) continue;
        const bool placed = faded ? c.origin == f : c.origin <= f && f - c.origin < kLobe;
        check(c.peak == c.origin + kDelay && c.at_window_end == faded && placed,
              "supported endpoint");
        check(c.statistic >= sync::LtsSearch(kGeometry, kWidth).threshold(), "unsupported peak");
        const auto counts = score(rec, pass);
        check(counts.pair_reads == 1 && counts.exact.front(), "endpoint descriptor");
        return;
    }
    throw std::logic_error("no history with its maximum one sample past D");
}

void delivery() {
    const Cell cell{{4}, 40.0, 4.0, {"single", 1.0, 0.0}};
    const auto rec = record(cell, 1);
    auto pass = receive(cell, rec, kWidth / 2);
    const auto good = score(rec, pass);
    check(pass.events.size() == rec.blocks.size() &&
              std::ranges::all_of(good.exact, [](bool ok) { return ok; }),
          "centred W2 delivery");
    pass.events.push_back(pass.events.back());
    pass.events[1].info.front() ^= 1;
    const auto bad = score(rec, pass);
    check(bad.duplicates == 1 && bad.wrong == 1 && !bad.exact[1] && !bad.exact[2],
          "wrong and duplicate DATA");
    const auto outside = receive(cell, rec, kEnds.back());
    check(outside.work.structure_reads == 0 && outside.events.empty(), "early control");
}

}  // namespace

void selfTest() {
    endpoint(0.0, true);
    endpoint(0.04, true);
    endpoint(0.45, false);
    delivery();
}

}  // namespace ultra::placement
