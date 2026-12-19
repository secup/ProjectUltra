#include <algorithm>
#include <stdexcept>

#include "s7_placement/placement.hpp"

namespace ultra::placement {
namespace {

void check(bool result, const char* message) {
    if (!result) throw std::logic_error(message);
}

// Independent synthetic histories, outside the study. The maximum lies one sample past D.
// The same supported shoulder places a stand-in for two faded taps and a resolved origin for
// the stronger one. DATA need not decode at this SNR.
void endpoint(double gain, std::uint64_t seed, bool faded) {
    const Cell cell{{7}, 8.0, 0.0, {"pin", gain, 0.636}};
    const auto rec = record(cell, seed);
    const auto pass = receive(cell, rec, 0);
    check(pass.candidates.size() == 1 && pass.work.structure_reads == 1, "one attempted pair");
    const auto& c = pass.candidates.front();
    const auto f = rec.first + static_cast<SampleTime>(rec.filter_delay);
    check(c.raw_peak == f + kDelay + 1 && c.peak == f + kDelay && c.origin == f &&
              c.at_window_end == faded,
          "supported endpoint");
    check(c.statistic >= sync::LtsSearch(kGeometry, kWidth).threshold(), "unsupported peak");
    const auto counts = score(rec, pass);
    check(counts.pair_reads == 1 && counts.exact.front(), "endpoint descriptor");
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
    endpoint(0.0, 2, true);
    endpoint(0.04, 2, true);
    endpoint(0.45, 43, false);
    delivery();
}

}  // namespace ultra::placement
