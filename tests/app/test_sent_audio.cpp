// What the station sends, in the waterfall: its frequencies, and that it never touches what is
// shown as received.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "app/input_level.hpp"
#include "app/spectrum.hpp"
#include "check.hpp"
#include "heard_signals.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

constexpr std::size_t kSecond = 48'000;

// Noise, a second that is the station's, and noise again.
template <typename Taker>
void turnAbout(Taker& taker, std::span<const float> own, Sound sound) {
    hear(taker, noiseOf(2.0, 0.01));
    hear(taker, own, sound);
    hear(taker, noiseOf(2.0, 0.01, 2));
}

std::size_t strongest(const SpectrumLevels& levels) {
    return static_cast<std::size_t>(std::ranges::max_element(levels) - levels.begin());
}

float strongestOutside(const SpectrumLevels& levels, std::size_t from, std::size_t to) {
    return std::max(*std::max_element(levels.begin(), levels.begin() + static_cast<int>(from)),
                    *std::max_element(levels.begin() + static_cast<int>(to), levels.end()));
}

// Whether a line sent is level across the band's carriers, 20 dB and more over the rest.
bool fills(const SpectrumLine& line, Band band) {
    if (line.sound != Sound::Sent) return false;
    const AudioSpan span = carriedSpan(band);
    const auto low = static_cast<std::size_t>(span.low_hz / kSpectrumBinHz);
    const auto high = static_cast<std::size_t>(span.high_hz / kSpectrumBinHz) + 1;
    const auto in_band = std::span(line.levels).subspan(low + 3, high - low - 5);
    const float least = std::ranges::min(in_band);
    return least > std::ranges::max(in_band) - 12.0F &&
           least > strongestOutside(line.levels, low - 15, high + 15) + 20.0F;
}

// Takes the station's audio; `on_end`: how many of the last lines filled the band.
void countFilled(StationController& station, Spectrum& spectrum, Band band, std::size_t& on_end) {
    HeardBlock block;
    while (station.takeHeard(block)) {
        const std::uint64_t before = spectrum.count();
        spectrum.take(block);
        if (spectrum.count() != before)
            on_end = fills(spectrum.line(before), band) ? on_end + 1 : 0;
    }
}

}  // namespace

ULTRA_TEST(aSentChirpIsWhereItIs) {
    constexpr double kFrom = 300.0;
    constexpr double kPace = 2400.0;
    std::vector<float> chirp(kSecond);
    addSweep(chirp, kFrom, kFrom + kPace, 0.5);
    Spectrum spectrum(Band::Wide);
    spectrum.sendAt(0.5);
    hear(spectrum, chirp, Sound::Sent);
    CHECK(spectrum.count() == 15);
    for (std::uint64_t n = 1; n < spectrum.count(); ++n) {
        // Line n ends with transform 3n + 2 and averages six, the middle one 2.5 hops before.
        const double middle = (3.0 * static_cast<double>(n) - 0.5) * kSpectrumHop +
                              static_cast<double>(kSpectrumWindow) / 2.0;
        CHECK(spectrum.line(n).sound == Sound::Sent);
        CHECK_NEAR(static_cast<double>(strongest(spectrum.line(n).levels)) * kSpectrumBinHz,
                   kFrom + kPace * middle / kSampleRateHz, 110.0);
    }
}

// Levels are against a carrier at the transmission's peak, whatever that is.
ULTRA_TEST(aSentCarrierAtThePeakIsAtZero) {
    for (const double peak : {0.05, 0.5, 1.0}) {
        std::vector<float> carrier(kSecond);
        addTone(carrier, 1500.0, peak);
        Spectrum spectrum(Band::Wide);
        spectrum.sendAt(peak);
        hear(spectrum, carrier, Sound::Sent);
        CHECK_NEAR(std::ranges::max(spectrum.line(spectrum.count() - 1).levels), 0.0, 0.1);
    }
}

// No line is made of both: the lines sent are the same to the bit whatever was heard around them,
// and a turn has at most one line that is neither.
ULTRA_TEST(noLineMixesWhatIsSentWithWhatIsReceived) {
    std::vector<float> own(kSecond);
    addTone(own, 1500.0, 0.5);
    // Every phase of the turn against the lines.
    for (std::size_t shift = 0; shift < kSpectrumLineSamples; shift += 480) {
        Spectrum loud(Band::Wide);
        Spectrum quiet(Band::Wide);
        const std::size_t before = kSecond + shift;
        hear(loud, std::vector<float>(before, 0.9F));
        hear(quiet, noiseOf(static_cast<double>(before) / kSampleRateHz, 0.001));
        for (Spectrum* const spectrum : {&loud, &quiet})
            hear(*spectrum, own, Sound::Sent);
        hear(loud, noiseOf(1.0, 0.3));
        hear(quiet, noiseOf(1.0, 0.001));
        std::size_t sent = 0;
        std::size_t neither = 0;
        for (std::uint64_t n = 0; n < loud.count(); ++n) {
            CHECK(loud.line(n).sound == quiet.line(n).sound);
            neither += loud.line(n).sound == Sound::NotHeard ? 1 : 0;
            if (loud.line(n).sound != Sound::Sent) continue;
            ++sent;
            CHECK(loud.line(n).levels == quiet.line(n).levels);
        }
        CHECK(sent >= 19 && sent <= 21 && neither <= 2);
    }
}

// The received picture is the same to the bit whether the transmission is shown or not.
ULTRA_TEST(whatIsSentLeavesTheReceivedPictureAlone) {
    std::vector<float> own(kSecond);
    addSweep(own, 300.0, 2700.0, 0.9);
    Spectrum shown(Band::Wide);
    Spectrum left_out(Band::Wide);
    turnAbout(shown, own, Sound::Sent);
    turnAbout(left_out, own, Sound::NotHeard);
    CHECK(shown.count() == left_out.count() && shown.nextLine() == left_out.nextLine());
    std::size_t received = 0;
    for (std::uint64_t n = 0; n < shown.count(); ++n) {
        const bool here = shown.line(n).sound == Sound::Received;
        CHECK(here == (left_out.line(n).sound == Sound::Received));
        if (!here) continue;
        ++received;
        CHECK(shown.line(n).levels == left_out.line(n).levels);
    }
    CHECK(received > 70);
    CHECK(shown.average() == left_out.average());

    InputLevel with;
    InputLevel without;
    turnAbout(with, own, Sound::Sent);
    turnAbout(without, own, Sound::NotHeard);
    CHECK(with.peakDb() == without.peakDb() && !with.clipping() && !with.silent());
}

// A station's own OFDM burst, straight from its card: level across the band and nothing beside it.
ULTRA_TEST(aSentOfdmBurstFillsItsBand) {
    for (const Band band : {Band::Wide, Band::Narrow}) {
        SimulatedStations on(band);
        Spectrum spectrum(band);
        spectrum.sendAt(on.a.settings().tx_level);
        std::string error;
        CHECK(on.a.sendFile("W1AW", "log.txt", incompressible(6'000), error));
        CHECK(on.a.call("W1AW", error));
        std::size_t burst = 0;
        CHECK(on.runUntil(120.0, [&] {
            countFilled(on.a, spectrum, band, burst);
            return burst >= 20;  // a second of it
        }));
    }
}

}  // namespace ultra::app
