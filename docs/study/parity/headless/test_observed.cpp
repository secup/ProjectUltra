#include <array>
#include <cstdio>
#include <span>
#include <stdexcept>

#include "observed_card.hpp"

namespace {

using namespace ultra;

class Fixed final : public sim::CardClient {
   public:
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        constexpr std::array kAudio{0.0F, 0.0F, 0.01F, 0.1F, 1e-12F, 0.0F, 0.0F, 0.1F};
        std::ranges::copy(kAudio, played.begin());
        return true;
    }
};

bool run() {
    Fixed source;
    parity::ObservedCard card(source, {});
    std::array<float, 8> samples{};
    if (!card.period({}, samples)) return false;
    sim::StationAirSpans radio{};
    radio.on_air = {{2, 5}, {7, 8}};
    radio.clipped = {{0, 2}, {5, 7}};
    if (card.check(radio, 8) != 4 || card.check(radio, 6) != 3) return false;
    auto rejects = [&](SampleTime until) {
        try {
            (void)card.check(radio, until);
        } catch (const std::runtime_error&) {
            return true;
        }
        return false;
    };
    if (!rejects(9)) return false;
    radio.on_air = {{2, 5}};
    if (card.check(radio, 7) != 4 || !rejects(8)) return false;
    radio.on_air = {{2, 4}, {7, 8}};
    if (!rejects(8)) return false;
    radio.on_air = {{3, 5}, {7, 8}};
    if (!rejects(8)) return false;
    try {
        parity::ObservedCard invalid(source, {.clock_ppm = 1.0});
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

}  // namespace

int main() {
    if (run()) return 0;
    std::fputs("playout coverage audit failed\n", stderr);
    return 1;
}
