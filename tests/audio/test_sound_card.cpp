// The choice of device by name, without a sound card: a station must never open a device the
// operator did not mean (on a VOX radio, playing to it transmits).

#include <algorithm>
#include <array>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "audio/card_choice.hpp"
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
    error.clear();
    CHECK(!cardDeviceNamed(twins, "USB Audio CODEC", error) && !error.empty());
}

// The card opens by the whole name alone: with the radio's card unplugged, another whose name
// holds it is not taken.
ULTRA_TEST(aMissingCardIsNotReplacedByALikeNamedOne) {
    const std::vector<std::string> names{"Speakers (USB Audio CODEC)", "Speakers (Realtek)"};
    std::string error;
    CHECK(cardDeviceNamed(names, "Speakers (Realtek)", error) == 1U && error.empty());
    CHECK(!cardDeviceNamed(names, "USB Audio CODEC", error));
    CHECK(error.find("USB Audio CODEC") != std::string::npos);
}

// CoreAudio flags a duplex output default as a default input too, so A (duplex, the output default)
// and B (the input default) can both be flagged. The backend's answer decides, in either order;
// with no answer a lone flag is enough; two flags, or none, pin nothing (the backend's own default
// at open).
ULTRA_TEST(theDefaultIsTheBackendsNotTheFirstFlagged) {
    const auto named = [](std::optional<std::size_t> at) {
        return ResolvedDefault{.named = true, .at = at};
    };
    CHECK(soleDefault({true, true}, named(1U)) == 1U);    // A then B, B resolved
    CHECK(soleDefault({true, true}, named(0U)) == 0U);    // B then A, B resolved
    CHECK(soleDefault({false, false}, named(1U)) == 1U);  // resolved but unflagged: resolution wins
    CHECK(soleDefault({true, false}, named(0U)) == 0U);   // the first entry resolved
    // [A flagged, C], B resolved but not listed (it became the default between the list and the
    // question): unresolved, never A's stale flag.
    CHECK(!soleDefault({true, false}, named(std::nullopt)));
    // The backend named none (ALSA, or a direction the operator named): a lone flag decides.
    CHECK(soleDefault({false, true, false}, ResolvedDefault{}) == 1U);
    CHECK(!soleDefault({true, true}, ResolvedDefault{}));
    CHECK(!soleDefault({false, false}, ResolvedDefault{}));
    CHECK(!soleDefault({}, ResolvedDefault{}));
    // CoreAudio's flags do not speak for a direction (a duplex output default arrives flagged as an
    // input), so a lone flag there marks nothing, and the unnamed direction opens by the backend's
    // id or is refused (defaultOpen with no lone flag).
    const ResolvedDefault untrusted{.named = false, .at = std::nullopt, .flags_trusted = false};
    CHECK(!soleDefault({false, true}, untrusted));
    CHECK(soleDefault({false, true},
                      ResolvedDefault{.named = true, .at = 0U, .flags_trusted = false}) ==
          0U);  // a resolved id still wins
}

// A direction the operator did not name opens by an id whenever the backend gave one (listed or
// not), else by a lone flag's; with neither, no id only where nothing moves it afterwards, refused
// where a null id follows the system default (CoreAudio, PulseAudio).
ULTRA_TEST(anUnnamedDirectionOpensByAnIdOrIsRefused) {
    CHECK(defaultOpen(true, false, true) == DefaultOpen::ById);  // B resolved, unlisted
    CHECK(defaultOpen(true, true, true) == DefaultOpen::ById);
    CHECK(defaultOpen(false, true, false) == DefaultOpen::ById);  // ALSA's "default" PCM
    CHECK(defaultOpen(false, true, true) == DefaultOpen::ById);   // Pulse, its flags per direction
    CHECK(defaultOpen(false, false, false) == DefaultOpen::BackendDefault);  // WASAPI, ALSA
    CHECK(defaultOpen(false, false, true) == DefaultOpen::Refused);  // CoreAudio, PulseAudio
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

// Opened for capture alone, a card hands on every sample; a gap or a loss ends it as ever.
ULTRA_TEST(aCardForCaptureAloneHearsUntilItsFirstGap) {
    Station station;
    CardPeriods periods(station, 480);
    const std::array<float, 480> heard{};
    periods.listen(heard);
    periods.listen(heard);
    CHECK(station.samples == 960 && periods.delivered() == 2 && periods.badPeriods() == 0);
    periods.listen(std::span(heard).first(479));
    periods.listen(heard);
    CHECK(station.samples == 960 && periods.badPeriods() == 2);
    LosingStation lost;
    CardPeriods gone(lost, 480);
    lost.periods = &gone;
    gone.listen(heard);
    gone.listen(heard);
    CHECK(lost.calls == 1);
}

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
    // A backend that reroutes keeps calling with full periods after it says the card is lost. From
    // the loss on, the station is never called and nothing is played or keyed, before any
    // control-thread poll.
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

// A loss published while the station renders mutes that very period, and the next never reaches the
// station.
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
