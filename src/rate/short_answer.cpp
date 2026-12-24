#include "rate/short_answer.hpp"

#include <cassert>

namespace ultra::rate {

std::size_t shortControlCode(Band band, double bit_information,
                             std::span<const CodeOption> options) {
    assert(!options.empty());
    const auto rate = [](const CodeOption& option) {
        return static_cast<double>(option.info_bits) / static_cast<double>(option.air_bits);
    };
    std::size_t robust = 0;
    std::size_t chosen = options.size();  // none assured yet
    for (std::size_t i = 0; i < options.size(); ++i) {
        if (rate(options[i]) < rate(options[robust])) robust = i;
        const bool assured =
            band == Band::Wide && bit_information >= rate(options[i]) + kShortCodeGap;
        if (assured && (chosen == options.size() || options[i].air_bits < options[chosen].air_bits))
            chosen = i;
    }
    return chosen == options.size() ? robust : chosen;
}

}  // namespace ultra::rate
