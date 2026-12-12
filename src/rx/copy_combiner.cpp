#include "rx/copy_combiner.hpp"

#include <algorithm>
#include <cmath>

namespace ultra::rx {

double copyMatchZ(std::span<const float> a, std::span<const float> b) {
    double agreement = 0.0;
    double spread = 0.0;
    for (std::size_t i = 0; i < a.size() && i < b.size(); ++i) {
        const double product = std::tanh(0.5 * a[i]) * std::tanh(0.5 * b[i]);
        agreement += product;
        spread += product * product;
    }
    return spread > 0.0 ? agreement / std::sqrt(spread) : 0.0;
}

std::optional<JoinedCopies> CopyCombiner::join(std::size_t shape, const phy::SoftSymbols& symbols,
                                               std::span<const float> llrs) const {
    JoinedCopies joined{.symbols = symbols, .held_ids = {}};
    for (const Held& held : held_) {
        if (held.shape != shape || copyMatchZ(llrs, held.llrs) < kMatchZ) continue;
        joined.symbols.add(held.symbols);
        joined.held_ids.push_back(held.id);
    }
    if (joined.held_ids.empty()) return std::nullopt;
    return joined;
}

void CopyCombiner::hold(std::size_t shape, SampleTime start, phy::SoftSymbols symbols,
                        std::vector<float> llrs) {
    const auto same_shape = [shape](const Held& held) { return held.shape == shape; };
    if (static_cast<std::size_t>(std::ranges::count_if(held_, same_shape)) >= kHeldCopies)
        held_.erase(std::ranges::find_if(held_, same_shape));
    held_.push_back({.id = next_id_++,
                     .shape = shape,
                     .start = start,
                     .symbols = std::move(symbols),
                     .llrs = std::move(llrs)});
}

void CopyCombiner::forget(std::span<const std::size_t> held_ids) {
    std::erase_if(held_, [held_ids](const Held& held) {
        return std::ranges::find(held_ids, held.id) != held_ids.end();
    });
}

void CopyCombiner::forgetBefore(SampleTime from) {
    std::erase_if(held_, [from](const Held& held) { return held.start < from; });
}

}  // namespace ultra::rx
