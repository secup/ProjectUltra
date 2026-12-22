#pragma once

#include <cassert>
#include <cstddef>
#include <optional>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

// A data frame's information block on every robust rung: 60 bytes, wire's data frame with its
// header and CRC. One size on all of them, so a frame cut for one rung goes at any other as it is
// (docs/design/link.md).
inline constexpr std::size_t kDataInfoBits = 480;

// The data frame's shape on a robust rung: kDataInfoBits at the rung's code rate
// (docs/design/rx.md, Data shapes).
constexpr RobustShape robustDataShape(const Rung& rung) {
    assert(!isOfdm(rung));
    return {.modulation = rung.modulation,
            .code = {.info_bits = kDataInfoBits,
                     .air_bits = kDataInfoBits * rung.rate.denominator / rung.rate.numerator}};
}

// An OFDM data frame's code on `rung`: `cells` data cells of its modulation (the member's,
// phy::kOfdmMemberCells, unless a study asks for another length), the information its rate
// carries rounded down to whole bytes (wire's blocks are bytes). The one copy of rung -> code: rx,
// the engine and the tools read it here.
constexpr fec::CodeSpec ofdmDataCode(const Rung& rung, std::size_t cells = phy::kOfdmMemberCells) {
    assert(isOfdm(rung));
    const std::size_t air = cells * static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
    return {.info_bits = air * rung.rate.numerator / rung.rate.denominator / 8 * 8,
            .air_bits = air};
}

// A DATA frame's shape on any rung: a robust rung's robustDataShape, an OFDM rung's modulation and
// ofdmDataCode. The one copy of rung -> shape (rate's short-chirp rows, session's naming).
constexpr RobustShape dataShapeOf(const Rung& rung) {
    return isOfdm(rung) ? RobustShape{.modulation = rung.modulation, .code = ofdmDataCode(rung)}
                        : robustDataShape(rung);
}

// The data rung whose shape a frame was read at: the robust rung whose robustDataShape it is, or
// the OFDM rung of its modulation and ofdmDataCode. nullopt for any other shape. The one copy of
// shape -> rung: the engine and the tools read it here (every rung's shape is its own,
// test_data_shape.cpp).
std::optional<RungCode> rungOfShape(Modulation modulation, const fec::CodeSpec& code);

// Whether a frame read at this shape is DATA: it has a data rung (rungOfShape), never by its
// information size alone, which a control frame of a data frame's size would share.
inline bool isDataShape(Modulation modulation, const fec::CodeSpec& code) {
    return rungOfShape(modulation, code).has_value();
}

// Whether `code` is some data rung's code (robustDataShape's or ofdmDataCode), whatever the
// modulation: the question a decoder's acceptance can ask, which sees the code alone.
bool isDataCode(const fec::CodeSpec& code);

// Whether a frame of `code` can decode under `expected`, so is read and has time kept for it: one
// the expectation knows bits of, or a code that decodes with nothing known (a signature's cannot,
// fec/rs16.hpp), DATA's or one of the controls it lists. Outside the short call's windows its
// shapes are never read, so they cost no decode time.
bool decodable(const Expectation& expected, const fec::CodeSpec& code);

// An OFDM data member on a geometry: phy's frame shape for ofdmDataCode's air bits, and the code.
struct OfdmDataShape {
    phy::OfdmShape shape;
    fec::CodeSpec code;
};
// nullopt unless `rung` is an OFDM rung and `geometry` kWideOfdm or kNarrowOfdm (phy::ofdmShape).
std::optional<OfdmDataShape> ofdmDataShape(const phy::OfdmGeometry& geometry, RungCode rung);

}  // namespace ultra::rx
