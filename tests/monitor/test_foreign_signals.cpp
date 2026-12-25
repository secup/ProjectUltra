// What is no call of this modem opens none: noise gives a listener nothing, and another mode on the
// frequency only that it is there.

#include <cstddef>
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

// Nothing read, no call opened. A chirp the detector takes in another signal may end unread. True
// when the listener was told that something is on the air and cannot be read.
bool toldOnlyAsUnreadable(const std::string& name, const std::vector<float>& audio) {
    const test_air::Listened listened = test_air::listen(audio);
    std::size_t chirps = 0;
    std::size_t signals = 0;
    for (const Heard& heard : listened.heard) {
        chirps += std::holds_alternative<Unread>(heard.what) ? 1 : 0;
        signals += std::holds_alternative<NotReadable>(heard.what) ? 1 : 0;
    }
    std::printf("%s: %zu told, %zu chirps and %zu signals unread\n", name.c_str(),
                listened.heard.size(), chirps, signals);
    CHECK(listened.heard.size() == chirps + signals);
    CHECK(listened.calls.empty());
    return signals != 0;
}

// Long enough to be told, and no flat filling of the whole band, which from its first sample on is
// the band's noise to a sensor that knows no level.
bool lasts(rx::channel_test::Mode mode) {
    using rx::channel_test::Mode;
    return mode != Mode::Ack && mode != Mode::Chirp && mode != Mode::FlatWide;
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
            const bool told = toldOnlyAsUnreadable(
                std::string(mode.name) + (band == Band::Wide ? "" : ", 500 Hz"), heard.audio);
            if (ultra::test::kMeasuringBuild) CHECK(told == lasts(mode.mode));
        }
}

}  // namespace ultra::monitor
