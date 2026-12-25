#include "rig/radio_models.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cstdint>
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

// What Hamlib sets `name` to for the model unless told; empty when it has none.
std::string defaultOf(rig_model_t model, const char* name) {
    RIG* rig = rig_init(model);
    if (rig == nullptr) return {};
    std::array<char, 512> value{};
    const int code = rig_get_conf2(rig, rig_token_lookup(rig, name), value.data(),
                                   static_cast<int>(value.size()));
    (void)rig_cleanup(rig);
    return code == RIG_OK ? value.data() : std::string();
}

std::uint16_t tcpPortOf(rig_model_t model) {
    if (portOf(model) != RadioPort::Network) return 0;
    const std::string at = defaultOf(model, "rig_pathname");
    std::uint16_t port = 0;
    const auto colon = at.rfind(':');
    if (colon != std::string::npos)
        (void)std::from_chars(at.data() + colon + 1, at.data() + at.size(), port);
    return port;
}

// Reaching a radio in bounded time takes a connection that is accepted or refused.
std::string whyUnusable(rig_model_t model) {
    if (rig_get_caps_int(model, RIG_CAPS_PORT_TYPE) != RIG_PORT_UDP_NETWORK) return {};
    return "it is reached by UDP, which does not tell whether anything listens";
}

bool keysByCat(rig_model_t model) {
    const auto type = rig_get_caps_int(model, RIG_CAPS_PTT_TYPE);
    return type == RIG_PTT_RIG || type == RIG_PTT_RIG_MICDATA;
}

int takeModel(const rig_model_t model, rig_ptr_t into) {
    static_cast<std::vector<RadioModel>*>(into)->push_back(
        {.number = static_cast<int>(model),
         .maker = textOf(model, RIG_CAPS_MFG_NAME_CPTR),
         .name = textOf(model, RIG_CAPS_MODEL_NAME_CPTR),
         .status = textOf(model, RIG_CAPS_STATUS_CPTR),
         .port = portOf(model),
         .tcp_port = tcpPortOf(model),
         .unusable = whyUnusable(model),
         .chooses_audio = rig_get_caps_int(model, RIG_CAPS_PTT_TYPE) == RIG_PTT_RIG_MICDATA,
         .tells_ptt = rig_get_function_ptr(model, RIG_FUNCTION_GET_PTT) != nullptr,
         .keys_by_cat = keysByCat(model)});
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

bool holdsRts(const RadioModel& model) {
    return model.port == RadioPort::Serial &&
           defaultOf(static_cast<rig_model_t>(model.number), "serial_handshake") == "Hardware";
}

const RadioModel* findRadioModel(int number) {
    const auto& models = radioModels();
    const auto it = std::ranges::find(models, number, &RadioModel::number);
    return it == models.end() ? nullptr : &*it;
}

}  // namespace ultra::rig
