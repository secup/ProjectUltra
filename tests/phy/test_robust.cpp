#include <cstddef>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/robust.hpp"

namespace ultra::phy {

ULTRA_TEST(robustFramesAreSizedInWholeSymbols) {
    CHECK(robustAirBits(Modulation::Fsk16, 648) == 648);  // 162 symbols
    CHECK(robustAirBits(Modulation::Dbpsk, 648) == 648);  // 81 symbols
    CHECK(robustAirBits(Modulation::Dqpsk, 648) == 656);  // 41 symbols, not 40.5
    CHECK(robustAirBits(Modulation::Dqpsk, 1944) == 1952);
    for (const Modulation m : {Modulation::Fsk16, Modulation::Dbpsk, Modulation::Dqpsk})
        CHECK(robustAirBits(m, 1296) % robustBitsPerSymbol(m) == 0);
}

// DPSK sends its reference symbol before the data.
ULTRA_TEST(robustSymbolsCountTheReference) {
    CHECK(robustSymbols(Modulation::Fsk16, 648) == 162);
    CHECK(robustSymbols(Modulation::Dbpsk, 648) == 82);
    CHECK(robustSymbols(Modulation::Dqpsk, 656) == 42);
}

}  // namespace ultra::phy
