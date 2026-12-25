#include "rig/radio_models.hpp"

#include <algorithm>
#include <cctype>
#include <hamlib/rig.h>
#include <string>
#include <tuple>
#include <vector>

namespace ultra::rig {

namespace {

RadioPort portOf(rig_model_t model) {
    switch (static_cast<rig_port_t>(rig_get_caps_int(model, RIG_CAPS_PORT_TYPE))) {
        case RIG_PORT_NONE:
            return RadioPort::None;
        case RIG_PORT_SERIAL:
            return RadioPort::Serial;
        case RIG_PORT_NETWORK:
        case RIG_PORT_UDP_NETWORK:
            return RadioPort::Network;
        default:
            return RadioPort::Other;
    }
}

std::string textOf(rig_model_t model, rig_caps_cptr_e which) {
    const char* text = rig_get_caps_cptr(model, which);
    return text == nullptr ? std::string() : std::string(text);
}

int takeModel(const rig_model_t model, rig_ptr_t into) {
    static_cast<std::vector<RadioModel>*>(into)->push_back(
        {.number = static_cast<int>(model),
         .maker = textOf(model, RIG_CAPS_MFG_NAME_CPTR),
         .name = textOf(model, RIG_CAPS_MODEL_NAME_CPTR),
         .status = textOf(model, RIG_CAPS_STATUS_CPTR),
         .port = portOf(model),
         .keys_by_cat = rig_get_caps_int(model, RIG_CAPS_PTT_TYPE) != RIG_PTT_NONE});
    return 1;  // go on to the next
}

std::string lowered(std::string text) {
    std::ranges::transform(text, text.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

std::vector<RadioModel> loadModels() {
    rig_set_debug(RIG_DEBUG_NONE);  // Hamlib writes to stderr by default
    rig_load_all_backends();
    std::vector<RadioModel> models;
    rig_list_foreach_model(&takeModel, &models);
    std::ranges::sort(models, {}, [](const RadioModel& model) {
        return std::tuple(lowered(model.maker), lowered(model.name), model.number);
    });
    return models;
}

}  // namespace

const std::vector<RadioModel>& radioModels() {
    static const std::vector<RadioModel> models = loadModels();
    return models;
}

const RadioModel* findRadioModel(int number) {
    const auto& models = radioModels();
    const auto it = std::ranges::find(models, number, &RadioModel::number);
    return it == models.end() ? nullptr : &*it;
}

}  // namespace ultra::rig
