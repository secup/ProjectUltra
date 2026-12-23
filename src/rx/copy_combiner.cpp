#include "rx/copy_combiner.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>
#include <utility>

#include "base/arq_limits.hpp"
#include "base/bits.hpp"

namespace ultra::rx {

namespace {

constexpr float kCertainLlr = 32.0F;  // tanh(16) is 1 in float: a bit known for sure

// S = sum(t_a t_b) and M = sum((t_a t_b)^2), t = tanh(LLR / 2).
struct Agreement {
    double s = 0.0;
    double m = 0.0;
};

void add(Agreement& sums, double t_a, double t_b) {
    const double product = t_a * t_b;
    sums.s += product;
    sums.m += product * product;
}

Agreement agreementOf(std::span<const float> a, std::span<const float> b) {
    Agreement sums;
    for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i)
        add(sums, std::tanh(0.5 * a[i]), std::tanh(0.5 * b[i]));
    return sums;
}

Agreement agreementOf(const SoftSigns& a, const SoftSigns& b) {
    const std::span<const float> t_a = a.bits();
    const std::span<const float> t_b = b.bits();
    Agreement sums;
    for (std::size_t i = 0; i < std::min(t_a.size(), t_b.size()); ++i)
        add(sums, t_a[i], t_b[i]);
    return sums;
}

bool same(const Agreement& sums, double related) {
    return sums.m > 0.0 && sums.s >= CopyCombiner::kMatchZ * std::sqrt(sums.m) &&
           sums.s >= related * sums.m;
}

bool provenSame(const Agreement& sums, double related) {
    return sums.m >= proofFloor(related) &&
           sums.s >= related * sums.m + CopyCombiner::kMatchZ * std::sqrt(sums.m);
}

}  // namespace

SoftSigns::SoftSigns(std::span<const float> llrs) : bits_(llrs.size()) {
    std::ranges::transform(llrs, bits_.begin(), [](float llr) { return std::tanh(0.5F * llr); });
}

bool sameCodeword(std::span<const float> a, std::span<const float> b, double related) {
    return same(agreementOf(a, b), related);
}

bool sameMember(const SoftSigns& a, const SoftSigns& b) {
    const Agreement sums = agreementOf(a, b);
    return sums.m >= kMemberFloor && same(sums, CopyCombiner::kUnrelated);
}

bool sameCodeword(const SoftSigns& a, const SoftSigns& b, double related) {
    return same(agreementOf(a, b), related);
}

bool provenSameCodeword(std::span<const float> a, std::span<const float> b, double related) {
    return provenSame(agreementOf(a, b), related);
}

bool provenSameCodeword(const SoftSigns& a, const SoftSigns& b, double related) {
    return provenSame(agreementOf(a, b), related);
}

double proofFloor(double related) {
    assert(related < 1.0);
    return std::pow(CopyCombiner::kMatchZ / (1.0 - related), 2);
}

double relatedAgreement(std::size_t systematic_air_bits, std::size_t air_bits) {
    const double systematic =
        static_cast<double>(systematic_air_bits) / static_cast<double>(air_bits);
    return systematic + 0.5 * (1.0 - systematic);
}

std::vector<float> codewordLlrs(const fec::Codec& codec, std::span<const std::uint8_t> info) {
    std::vector<std::uint8_t> air(fec::airBytes(codec.spec()));
    codec.encode(info, air);
    std::vector<float> certain(codec.spec().air_bits);
    for (std::size_t i = 0; i < certain.size(); ++i)
        certain[i] = bitOf(air, i) != 0 ? -kCertainLlr : kCertainLlr;
    return certain;
}

CopyCombiner::CopyCombiner(std::vector<double> related) : related_(std::move(related)) {}

double CopyCombiner::relatedOf(std::size_t shape) const {
    return shape < related_.size() ? related_[shape] : kUnrelated;
}

bool CopyCombiner::holdsCopyOf(std::size_t shape, std::size_t epoch,
                               std::span<const float> llrs) const {
    return std::ranges::any_of(held_, [&](const Held& held) {
        return held.shape == shape && held.epoch == epoch &&
               sameCodeword(llrs, held.llrs, relatedOf(shape));
    });
}

std::optional<JoinedCopies> CopyCombiner::join(std::size_t shape, std::size_t epoch,
                                               const phy::SoftSymbols& symbols,
                                               std::span<const float> llrs) const {
    JoinedCopies joined{.symbols = symbols, .held_ids = {}};
    for (const Held& held : held_) {
        if (held.shape != shape || held.epoch != epoch ||
            !sameCodeword(llrs, held.llrs, relatedOf(shape)))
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
                     .confirmed = false,
                     .bursts_then = burstsOf(shape),
                     .decoded_then = decoded_});
    return next_id_++;
}

std::size_t CopyCombiner::burstsOf(std::size_t shape) const {
    return shape < bursts_.size() ? bursts_[shape] : 0;
}

void CopyCombiner::noteBurst(std::size_t shape) {
    if (shape >= bursts_.size()) bursts_.resize(shape + 1, 0);
    const std::size_t now = ++bursts_[shape];
    std::erase_if(held_, [shape, now](const Held& held) {
        return held.shape == shape && now - held.bursts_then >= static_cast<std::size_t>(kMaxSends);
    });
}

void CopyCombiner::noteDecoded() {
    const std::size_t now = ++decoded_;
    std::erase_if(held_,
                  [now](const Held& held) { return now - held.decoded_then >= kHoldDecodes; });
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

bool CopyCombiner::holds(std::size_t id) const {
    return std::ranges::find(held_, id, &Held::id) != held_.end();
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
               provenSameCodeword(codeword, held.llrs, relatedOf(shape));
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
