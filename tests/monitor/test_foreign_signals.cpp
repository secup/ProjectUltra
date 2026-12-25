// What is no call of this modem gives a listener nothing: noise, and other modes on the frequency.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <variant>
#include <vector>

#include "check.hpp"
#include "monitor/listened_air.hpp"
#include "rx/air.hpp"
#include "rx/channel_signals.hpp"
#include "sim/random.hpp"

namespace ultra::monitor {

namespace {

// Nothing read, no call opened. A chirp the detector takes in another signal may end unread.
void checkNothingRead(const std::string& name, const std::vector<float>& audio) {
    const test_air::Listened listened = test_air::listen(audio);
    const auto unread = std::ranges::count_if(
        listened.heard, [](const Heard& h) { return std::holds_alternative<Unread>(h.what); });
    std::printf("%s: %zu told, %td of them unread\n", name.c_str(), listened.heard.size(), unread);
    CHECK(static_cast<std::ptrdiff_t>(listened.heard.size()) == unread);
    CHECK(listened.calls.empty());
}

}  // namespace

ULTRA_TEST(noiseGivesNothing) {
    const double minutes = ultra::test::kMeasuringBuild ? 10.0 : 0.5;
    sim::Random random(61001);
    std::vector<float> audio(rx::channel_test::samplesOf(60.0 * minutes));
    for (float& sample : audio)
        sample = static_cast<float>(0.05 * random.gaussian());
    const test_air::Listened listened = test_air::listen(audio);
    CHECK(listened.heard.empty());
}

ULTRA_TEST(otherModesGiveNoCall) {
    const double seconds = ultra::test::kMeasuringBuild ? 40.0 : 6.0;
    for (const Band band : kBands)
        for (const auto& mode : rx::channel_test::kModes) {
            const auto sent = rx::channel_test::signalOf(mode.mode, band, seconds, 61002);
            const auto heard =
                rx::test::overTheAir(sent, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 61003});
            checkNothingRead(std::string(mode.name) + (band == Band::Wide ? "" : ", 500 Hz"),
                             heard.audio);
        }
}

}  // namespace ultra::monitor
