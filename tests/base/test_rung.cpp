// The rung catalog's structure, checked at compile time.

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

static_assert(bitsPerSymbol(Modulation::Dbpsk) == 1);

// 64QAM R3/4 carries 4.5 information bits per symbol; QPSK R1/4 carries 0.5.
static_assert(infoBitsPerSymbol(kRungs.back()) == 4.5);
static_assert(infoBitsPerSymbol(kRungs[3]) == 0.5);

}  // namespace ultra
