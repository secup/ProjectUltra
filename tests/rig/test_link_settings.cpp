// What Hamlib is told of a serial port's lines, for each way of keying. No port is opened.

#include <algorithm>
#include <hamlib/rig.h>
#include <string>
#include <vector>

#include "check.hpp"
#include "rig/hamlib_link.hpp"
#include "rig/link_settings.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"

namespace ultra::rig {

namespace {

// The value given for `name`, empty when it is left to Hamlib.
std::string valueOf(const std::vector<LinkSetting>& settings, const std::string& name) {
    const auto it = std::ranges::find(settings, name, &LinkSetting::name);
    return it == settings.end() ? std::string() : it->value;
}

struct Lines {
    std::string rts;
    std::string dtr;
    bool operator==(const Lines&) const = default;
};

Lines linesOf(const RadioModel& model, RadioKeying keying, CatLines idle = CatLines::Low) {
    const auto settings = linkSettings({.keying = keying, .cat_lines = idle}, model, "no-port");
    return {.rts = valueOf(settings, "rts_state"), .dtr = valueOf(settings, "dtr_state")};
}

// Hamlib takes every setting it needs for `model`.
bool taken(const RadioModel& model, const std::vector<LinkSetting>& settings) {
    RIG* rig = rig_init(static_cast<rig_model_t>(model.number));
    if (rig == nullptr) return false;
    bool all = true;
    for (const LinkSetting& setting : settings)
        all &= rig_set_conf(rig, rig_token_lookup(rig, setting.name.c_str()),
                            setting.value.c_str()) == RIG_OK ||
               !setting.needed;
    (void)rig_cleanup(rig);
    return all;
}

}  // namespace

ULTRA_TEST(bothLinesOfTheCatPortAreHeldButTheOneThatKeys) {
    int plain = 0;
    int shaking = 0;
    for (const RadioModel& model : radioModels()) {
        if (model.port != RadioPort::Serial) continue;
        const bool shakes = holdsRts(model);
        ++(shakes ? shaking : plain);
        const std::string rts = shakes ? "" : "OFF";
        CHECK((linesOf(model, RadioKeying::Cat) == Lines{.rts = rts, .dtr = "OFF"}));
        CHECK((linesOf(model, RadioKeying::Elsewhere) == Lines{.rts = rts, .dtr = "OFF"}));
        CHECK((linesOf(model, RadioKeying::Rts) == Lines{.rts = "", .dtr = "OFF"}));
        CHECK((linesOf(model, RadioKeying::Dtr) == Lines{.rts = rts, .dtr = ""}));
        CHECK((linesOf(model, RadioKeying::Cat, CatLines::High) ==
               Lines{.rts = shakes ? "" : "ON", .dtr = "ON"}));
        for (const RadioKeying keying : {RadioKeying::Cat, RadioKeying::Rts, RadioKeying::Dtr})
            CHECK(taken(model, linkSettings({.baud = 9600, .keying = keying}, model, "no-port")));
    }
    CHECK(plain > 50 && shaking > 10);
}

// Opening a port again moves its lines, so only one that fails itself is given up.
ULTRA_TEST(aSerialPortStaysOpenThroughSilenceAndGarbledAnswers) {
    for (const int code :
         {0, -RIG_ETIMEOUT, -RIG_EPROTO, -RIG_BUSERROR, -RIG_BUSBUSY, -RIG_EINTERNAL, -RIG_ERJCTED})
        CHECK(!losesConnection(RadioPort::Serial, code));
    CHECK(losesConnection(RadioPort::Serial, -RIG_EIO));
    for (const int code : {-RIG_ETIMEOUT, -RIG_EPROTO, -RIG_EIO})
        CHECK(losesConnection(RadioPort::Network, code));
    CHECK(!losesConnection(RadioPort::Network, -RIG_ERJCTED));
}

ULTRA_TEST(aRadioWithoutASerialPortHasNoLines) {
    const RadioModel* net = findRadioModel(kRigctld);
    CHECK(net != nullptr);
    if (net == nullptr) return;
    CHECK((linesOf(*net, RadioKeying::Cat) == Lines{.rts = "", .dtr = ""}));
    CHECK(!holdsRts(*net));
}

}  // namespace ultra::rig
