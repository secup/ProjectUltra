// The rung catalog's structure, checked at compile time.

#include <algorithm>
#include <array>

#include "base/band.hpp"
#include "base/rung.hpp"

namespace ultra {

constexpr bool codesAreOneToN() {
    for (std::size_t i = 0; i < kRungs.size(); ++i) {
        if (kRungs[i].code.value != i + 1) return false;
    }
    return true;
}
static_assert(codesAreOneToN(), "codes run 1..N in catalog order, so a code indexes kRungs");
static_assert(kRungs.size() <= kMaxRungCode, "every code fits the air's 5 bits");
static_assert(rungOfCode(kNoRung) == nullptr);
static_assert(rungOfCode(RungCode{kMaxRungCode}) == nullptr);
static_assert(rungOfCode(RungCode{5})->modulation == Modulation::Qpsk);

constexpr bool slowestFirstWithinWaveform() {
    for (std::size_t i = 1; i < kRungs.size(); ++i) {
        const Rung& a = kRungs[i - 1];
        const Rung& b = kRungs[i];
        if (a.waveform == b.waveform && infoBitsPerSymbol(a) >= infoBitsPerSymbol(b)) return false;
    }
    return true;
}
static_assert(slowestFirstWithinWaveform());

static_assert(bitsPerSymbol(Modulation::Spread) == 1);
// Bit zero remains reserved. Removing a modem must not renumber the CONNECT offer.
static_assert(robustWaveformMask() == 0x0A);
// What a Connect offers: DPSK, OFDM and spread wideband, without DPSK at 500 Hz.
static_assert(catalogWaveformMask(Band::Wide) == 0x0E);
static_assert(catalogWaveformMask(Band::Narrow) == 0x0C);

// The robust waveform mask against the catalog, from both sides: every robust rung's waveform has
// its bit, and every bit set is some robust rung's waveform (no OFDM bit, none past the last
// waveform).
constexpr bool everyRobustRungHasItsBit() {
    for (const Rung& rung : kRungs) {
        const unsigned bit = 1U << static_cast<unsigned>(rung.waveform);
        if (rung.waveform != Waveform::Ofdm && (robustWaveformMask() & bit) == 0) return false;
    }
    return true;
}
constexpr bool everyBitIsARobustRungs() {
    for (std::size_t w = 0; w < 8; ++w) {
        if ((robustWaveformMask() & (1U << w)) == 0) continue;
        bool carried = false;
        for (const Rung& rung : kRungs)
            carried = carried || (rung.waveform != Waveform::Ofdm &&
                                  static_cast<std::size_t>(rung.waveform) == w);
        if (!carried) return false;
    }
    return true;
}
static_assert(everyRobustRungHasItsBit());
static_assert(everyBitIsARobustRungs());
static_assert(robustWaveformMask() < (1U << kWaveformMaskBits));
static_assert((robustWaveformMask() & (1U << static_cast<unsigned>(Waveform::Ofdm))) == 0);

// Every catalog rung is OFDM or robust, in one list each, in catalog order; a code the catalog
// does not hold is neither, and only OFDM rungs have an index.
static_assert(kOfdmRungCodes.size() + kRobustRungCodes.size() == kRungs.size());
static_assert(std::ranges::all_of(kOfdmRungCodes,
                                  [](RungCode c) { return isOfdm(c) && !isRobust(c); }));
static_assert(std::ranges::all_of(kRobustRungCodes,
                                  [](RungCode c) { return isRobust(c) && !isOfdm(c); }));
static_assert(std::ranges::is_sorted(kOfdmRungCodes, {}, &RungCode::value));
static_assert(std::ranges::is_sorted(kRobustRungCodes, {}, &RungCode::value));
static_assert(!isOfdm(kNoRung) && !isRobust(kNoRung) && !isOfdm(RungCode{kMaxRungCode}));
static_assert(ofdmRungIndex(kOfdmRungCodes.back()) == kOfdmRungCodes.size() - 1);
static_assert(!ofdmRungIndex(kRobustRungCodes.front()) && !ofdmRungIndex(kNoRung));

// A band's rungs: every one wideband; at 500 Hz the spread rungs and the OFDM ones, so the step
// below rung 4 is rung 2.
static_assert(std::ranges::equal(robustRungsOf(Band::Wide), kRobustRungCodes));
static_assert(std::ranges::equal(robustRungsOf(Band::Narrow),
                                 std::array{RungCode{1}, RungCode{2}}));
static_assert(rungBelow(Band::Wide, RungCode{4}) == RungCode{3});
static_assert(rungBelow(Band::Narrow, RungCode{4}) == RungCode{2});
static_assert(!rungBelow(Band::Wide, RungCode{1}) && !rungBelow(Band::Narrow, RungCode{1}));
static_assert(!carries(Band::Narrow, RungCode{3}) && !carries(Band::Wide, kNoRung));

// 64QAM R3/4 carries 4.5 information bits per symbol; QPSK R1/4 carries 0.5.
static_assert(infoBitsPerSymbol(kRungs.back()) == 4.5);
static_assert(infoBitsPerSymbol(kRungs[3]) == 0.5);

}  // namespace ultra
