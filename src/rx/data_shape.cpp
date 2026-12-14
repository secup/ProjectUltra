#include "rx/data_shape.hpp"

#include <optional>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"

namespace ultra::rx {

std::optional<OfdmDataShape> ofdmDataShape(const phy::OfdmGeometry& geometry, RungCode rung) {
    const Rung* entry = rungOfCode(rung);
    if (entry == nullptr || entry->waveform != Waveform::Ofdm) return std::nullopt;
    const fec::CodeSpec code = ofdmDataCode(*entry);
    const std::optional<phy::OfdmShape> shape = phy::ofdmShape(geometry, rung, code.air_bits);
    if (!shape) return std::nullopt;
    return OfdmDataShape{.shape = *shape, .code = code};
}

}  // namespace ultra::rx
