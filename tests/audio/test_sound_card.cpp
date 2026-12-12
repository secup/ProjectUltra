// The choice of device by name, without a sound card: a station must never open a device the
// operator did not mean (on a VOX radio, playing to it transmits).

#include <string>
#include <vector>

#include "audio/sound_card.hpp"
#include "check.hpp"

namespace ultra::audio {

ULTRA_TEST(aDeviceNameMustMeanOneDevice) {
    const std::vector<std::string> names{"Speakers (USB Audio CODEC)", "Speakers (Realtek)",
                                         "USB Audio CODEC"};
    std::string error;
    CHECK(pickCardDevice(names, "USB Audio CODEC", error) == 2U);  // exact beats partial
    CHECK(pickCardDevice(names, "Realtek", error) == 1U);
    CHECK(!pickCardDevice(names, "Speakers", error));  // two match: refused
    CHECK(error.find("Speakers (USB Audio CODEC)") != std::string::npos &&
          error.find("Speakers (Realtek)") != std::string::npos);
    error.clear();
    CHECK(!pickCardDevice(names, "Headset", error) && !error.empty());
}

}  // namespace ultra::audio
