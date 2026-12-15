#include "burst_replay/slot.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <ostream>
#include <stdexcept>

#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/data_shape.hpp"

namespace ultra::replay {
namespace {

void columns(std::ostream& out, const std::optional<rate::PerOfdmRung>& values) {
    for (std::size_t j = 0; j < rate::kOfdmRungs; ++j) {
        out << ',';
        if (values) out << (*values)[j];
    }
}

}  // namespace

Slot observe(const rx::RxEvent& event, bool accepted) {
    const auto rung = rx::rungOfShape(event.modulation, event.code);
    const auto& catalog = phy::kOfdmDataRungs;
    if (!rung || std::ranges::find(catalog, *rung) == catalog.end())
        throw std::logic_error("unexpected OFDM DATA shape");
    return {.info = event.evidence.data_evidence.information,
            .read_rung = rung,
            .accepted = accepted,
            .reread = event.evidence.reread_attempted,
            .rescued = event.evidence.reread_accepted};
}

void Slot::write(std::ostream& out, bool descriptor, std::size_t index,
                 const rate::OfdmReducer& reducer, const rate::OfdmAnchors& anchors) const {
    const auto odds = descriptor ? rate::memberOdds(reducer, anchors, info) : std::nullopt;
    const auto logits = descriptor ? rate::memberLogits(reducer, anchors, info) : std::nullopt;
    if (odds.has_value() != logits.has_value()) throw std::logic_error("inconsistent odds");
    if (read_rung) out << +read_rung->value;
    out << ',' << index << ',' << read_rung.has_value() << ',' << accepted << ','
        << (descriptor && accepted) << ',' << reread << ',' << rescued << ',' << odds.has_value()
        << ',' << info.censored_cells;
    for (const double value : info.per_bit) {
        out << ',';
        if (std::isfinite(value)) out << value;
    }
    columns(out, odds);
    columns(out, logits);
}

}  // namespace ultra::replay
