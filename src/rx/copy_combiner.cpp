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

std::optional<JoinedCopies> CopyCombiner::join(std::size_t shape, std::size_t epoch,
                                               const phy::SoftSymbols& symbols,
                                               std::span<const float> llrs) const {
    JoinedCopies joined{.symbols = symbols, .held_ids = {}};
    for (const Held& held : held_) {
        if (held.shape != shape || held.epoch != epoch || copyMatchZ(llrs, held.llrs) < kMatchZ)
            continue;
        joined.symbols.add(held.symbols);
        joined.held_ids.push_back(held.id);
    }
    if (joined.held_ids.empty()) return std::nullopt;
    return joined;
}

std::size_t CopyCombiner::hold(std::size_t shape, std::size_t epoch, phy::SoftSymbols symbols,
                               std::vector<float> llrs) {
    held_.push_back({.id = next_id_,
                     .shape = shape,
                     .epoch = epoch,
                     .symbols = std::move(symbols),
                     .llrs = std::move(llrs),
                     .confirmed = false});
    return next_id_++;
}

void CopyCombiner::confirm(std::span<const std::size_t> held_ids) {
    for (const std::size_t id : held_ids) {
        const auto it = std::ranges::find(held_, id, &Held::id);
        if (it == held_.end()) continue;
        it->confirmed = true;
        const auto same = [shape = it->shape, epoch = it->epoch](const Held& held) {
            return held.confirmed && held.shape == shape && held.epoch == epoch;
        };
        if (static_cast<std::size_t>(std::ranges::count_if(held_, same)) > capacityOf(it->epoch))
            held_.erase(std::ranges::find_if(held_, same));
    }
}

void CopyCombiner::forget(std::span<const std::size_t> held_ids) {
    std::erase_if(held_, [held_ids](const Held& held) {
        return std::ranges::find(held_ids, held.id) != held_ids.end();
    });
}

void CopyCombiner::forgetCopiesOf(std::size_t shape, std::size_t epoch,
                                  std::span<const float> codeword) {
    std::erase_if(held_, [&](const Held& held) {
        return held.shape == shape && held.epoch == epoch &&
               copyMatchZ(codeword, held.llrs) >= kMatchZ;
    });
}

void CopyCombiner::setCapacity(std::size_t epoch, std::size_t copies) {
    std::erase_if(capacities_, [epoch](const auto& set) { return set.first == epoch; });
    capacities_.emplace_back(epoch, copies);
}

std::size_t CopyCombiner::capacityOf(std::size_t epoch) const {
    const auto set =
        std::ranges::find(capacities_, epoch, &std::pair<std::size_t, std::size_t>::first);
    return set == capacities_.end() ? kHeldCopies : set->second;
}

void CopyCombiner::forgetEpochsBefore(std::size_t epoch) {
    std::erase_if(held_, [epoch](const Held& held) { return held.epoch < epoch; });
    std::erase_if(capacities_, [epoch](const auto& set) { return set.first < epoch; });
}

}  // namespace ultra::rx
