// The choice of device by name, without a sound card: a station must never open a device the
// operator did not mean (on a VOX radio, playing to it transmits).

#include <algorithm>
#include <array>
#include <optional>
#include <span>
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
    // Two devices of one name: refused whichever is listed first, never the first taken.
    const std::vector<std::string> twins{"USB Audio CODEC", "Speakers (USB Audio CODEC)",
                                         "USB Audio CODEC"};
    error.clear();
    CHECK(!pickCardDevice(twins, "USB Audio CODEC", error) && !error.empty());
}

// Codex on fe666cc9: CoreAudio flags a duplex output default as a default input too, so A (duplex,
// the output default) and B (the input default) can both be flagged. The backend's resolution
// decides, in either order; a lone flag is enough; two flags and no resolution pin nothing (the
// backend's own default at open), as does no default at all.
ULTRA_TEST(theDefaultIsTheBackendsNotTheFirstFlagged) {
    CHECK(soleDefault({true, true}, 1U) == 1U);  // A then B, B resolved
    CHECK(soleDefault({true, true}, 0U) == 0U);  // B then A, B resolved
    CHECK(soleDefault({false, true, false}, std::nullopt) == 1U);
    CHECK(!soleDefault({true, true}, std::nullopt));
    CHECK(!soleDefault({false, false}, std::nullopt));
    CHECK(!soleDefault({}, std::nullopt));
    CHECK(soleDefault({false, false}, 1U) == 1U);  // resolved but unflagged: resolution wins
}

namespace {

// Loses its own card while it renders, as a notification on another thread can.
class LosingStation : public CardCallback {
   public:
    bool period(std::span<const float> heard, std::span<float> played) override {
        ++calls;
        (void)heard;
        std::fill(played.begin(), played.end(), 0.75F);
        if (periods != nullptr) periods->lose();
        return true;
    }
    CardPeriods* periods = nullptr;
    int calls = 0;
};

// Counts what the station is given; keys and plays a tone.
class Station : public CardCallback {
   public:
    bool period(std::span<const float> heard, std::span<float> played) override {
        samples += heard.size();
        std::fill(played.begin(), played.end(), 0.5F);
        return true;
    }
    std::size_t samples = 0;
};

}  // namespace

ULTRA_TEST(aShortPeriodEndsReceptionInsteadOfBridgingTheGap) {
    Station station;
    CardPeriods periods(station, 480);
    std::array<float, 480> heard{};
    std::array<float, 480> played{};
    CHECK(periods.run(heard, played) && station.samples == 480 && periods.badPeriods() == 0);
    played.fill(1.0F);
    CHECK(!periods.run(std::span(heard).first(240), std::span(played).first(240)));
    CHECK(played[0] == 0.0F);
    // A good period after it: the station never hears again, and nothing is keyed or played.
    played.fill(1.0F);
    CHECK(!periods.run(heard, played));
    CHECK(station.samples == 480 && periods.badPeriods() == 2);
    CHECK(periods.delivered() == 3);  // every period counts as delivered, good or bad
    CHECK(std::all_of(played.begin(), played.end(), [](float x) { return x == 0.0F; }));
}

ULTRA_TEST(aLostCardNeverReachesTheStationAgain) {
    // Codex on b6cbdfe6: a backend that reroutes keeps calling with full periods after it says
    // the card is lost. From the loss on, the station is never called and nothing is played or
    // keyed, before any control-thread poll.
    Station station;
    CardPeriods periods(station, 480);
    std::array<float, 480> heard{};
    std::array<float, 480> played{};
    CHECK(periods.run(heard, played) && played[0] == 0.5F);
    periods.lose();
    for (int p = 0; p < 3; ++p) {
        played.fill(1.0F);
        CHECK(!periods.run(heard, played));
        CHECK(std::all_of(played.begin(), played.end(), [](float x) { return x == 0.0F; }));
    }
    CHECK(station.samples == 480 && periods.delivered() == 4 && periods.badPeriods() == 0);
}

// Codex on fe666cc9: a loss published while the station renders mutes that very period, and the
// next never reaches the station.
ULTRA_TEST(aLossWhileTheStationRendersMutesThatPeriod) {
    LosingStation station;
    CardPeriods periods(station, 480);
    station.periods = &periods;
    std::array<float, 480> heard{};
    std::array<float, 480> played{};
    CHECK(!periods.run(heard, played));
    CHECK(std::all_of(played.begin(), played.end(), [](float x) { return x == 0.0F; }));
    played.fill(1.0F);
    CHECK(!periods.run(heard, played) && played[0] == 0.0F);
    CHECK(station.calls == 1 && periods.badPeriods() == 0);
}

}  // namespace ultra::audio
