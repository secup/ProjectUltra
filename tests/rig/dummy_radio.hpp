#pragma once

// Hamlib's radio of nothing but memory.

#include <algorithm>

#include "rig/radio_models.hpp"

namespace ultra::rig {

// Hamlib has two, 1 and 6, and keys one by CAT: which, differs from one version to the next. 0:
// none.
inline int dummyRadio() {
    const auto& models = radioModels();
    const auto dummy = std::ranges::find_if(models, [](const RadioModel& model) {
        return model.maker == "Hamlib" && model.port == RadioPort::None && model.keys_by_cat;
    });
    return dummy == models.end() ? 0 : dummy->number;
}

// Takes a frequency in every version, which 6 does not in 4.5.5.
inline constexpr int kTunedDummyRadio = 1;

}  // namespace ultra::rig
