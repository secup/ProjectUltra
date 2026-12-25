// One channel out of a card's interleaved ones, without a sound card.

#include <array>
#include <span>
#include <string>
#include <vector>

#include "audio/input_channel.hpp"
#include "audio/sound_card.hpp"
#include "check.hpp"

namespace ultra::audio {

namespace {

constexpr std::size_t kPeriod = 480;

// `frames` of `channels` samples each: channel c's n-th is c + n / 1024, exact in a float.
std::vector<float> interleaved(std::size_t channels, std::size_t frames) {
    std::vector<float> samples;
    for (std::size_t n = 0; n < frames; ++n)
        for (std::size_t c = 1; c <= channels; ++c)
            samples.push_back(static_cast<float>(c) + static_cast<float>(n) / 1024.0F);
    return samples;
}

class Station : public CardCallback {
   public:
    bool period(std::span<const float> heard, std::span<float>) override {
        last.assign(heard.begin(), heard.end());
        ++calls;
        return true;
    }
    std::vector<float> last;
    int calls = 0;
};

}  // namespace

ULTRA_TEST(oneChannelIsHeardAlone) {
    for (const std::size_t channels : {1U, 2U, 3U, 16U})
        for (std::size_t channel = 1; channel <= channels; ++channel) {
            const std::vector<float> card = interleaved(channels, kPeriod);
            std::array<float, kPeriod> picked{};
            pickChannel(card, channels, channel, picked);
            for (std::size_t n = 0; n < kPeriod; ++n)
                CHECK(picked[n] == static_cast<float>(channel) + static_cast<float>(n) / 1024.0F);
        }
}

ULTRA_TEST(aChannelTheInputLacksIsRefusedWithHowManyItHas) {
    std::string error;
    CHECK(hasInputChannel(1, 1, error) && hasInputChannel(2, 2, error) && error.empty());
    CHECK(!hasInputChannel(3, 2, error));
    CHECK(error == "input channel 3 not available: the device has 2 channels");
    CHECK(!hasInputChannel(2, 1, error));
    CHECK(error == "input channel 2 not available: the device has 1 channel");
    CHECK(!hasInputChannel(1, 0, error));
    CHECK(error.find("unknown number") != std::string::npos);
}

// The station gets the channel's samples of a whole period. A short, a long or an empty one is
// still a bad period, and ends what it hears.
ULTRA_TEST(aPeriodOfAnotherLengthStaysBadWithAChannelChosen) {
    for (const std::size_t frames :
         {kPeriod - 1, kPeriod + 1, kPeriod / 2, 2 * kPeriod, std::size_t{0}}) {
        Station station;
        CardPeriods periods(station, kPeriod);
        InputChannel right(2, 2, kPeriod);
        periods.listen(right.of(interleaved(2, kPeriod)));
        CHECK(station.calls == 1 && station.last.size() == kPeriod);
        CHECK(station.last.front() == 2.0F && periods.badPeriods() == 0);
        periods.listen(right.of(interleaved(2, frames)));
        periods.listen(right.of(interleaved(2, kPeriod)));
        CHECK(station.calls == 1 && periods.badPeriods() == 2);
    }
}

}  // namespace ultra::audio
