#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "phy/robust_family.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

ULTRA_TEST(robustFramesAreSizedInWholeSymbols) {
    CHECK(robustAirBits(Band::Wide, Modulation::Spread, 648) ==
          658);  // 47 blocks before byte alignment
    CHECK(robustAirBits(Band::Wide, Modulation::Dqpsk, 648) == 656);  // 41 symbols, not 40.5
    CHECK(robustAirBits(Band::Wide, Modulation::Dqpsk, 1944) == 1952);
    for (const Modulation m : {Modulation::Spread, Modulation::Dqpsk})
        CHECK(robustAirBits(Band::Wide, m, 1296) % robustBitsPerSymbol(Band::Wide, m) == 0);
}

// DPSK sends its reference symbol before the data.
ULTRA_TEST(robustSymbolsCountTheReference) {
    CHECK(robustSymbols(Band::Wide, Modulation::Spread, 672) == 144);  // 48 blocks of 3072 samples
    CHECK(robustSymbols(Band::Wide, Modulation::Dqpsk, 656) == 42);
}

// The table is kRobustModulations row for row, finds each modulation by it, and holds exactly the
// modulations the catalog's robust rungs run: the table, the row list and the catalog cannot drift.
ULTRA_TEST(theTableIsTheRobustFamilyInRowOrder) {
    const std::span<const RobustModem> modems = robustModems(Band::Wide);
    CHECK(modems.size() == kRobustModulations.size());
    for (std::size_t row = 0; row < modems.size(); ++row) {
        const Modulation m = kRobustModulations[row];
        CHECK(modems[row].modulation == m);
        CHECK(robustModemRow(m) == row);
        CHECK(robustModem(Band::Wide, m).modulation == m);
        CHECK(std::ranges::any_of(
            kRobustRungCodes, [m](RungCode code) { return rungOfCode(code)->modulation == m; }));
    }
    for (const RungCode code : kRobustRungCodes)
        CHECK(robustModemRow(rungOfCode(code)->modulation).has_value());
}

// Each modem appends exactly the samples its frame_samples says, and its band spans its tones' or
// carriers' centres, or the spread modem's 99 % power band (MSK's 1.18 x 2000 chips/s).
ULTRA_TEST(aModemsFrameIsTheLengthItsEntrySays) {
    for (const RobustModem& modem : robustModems(Band::Wide)) {
        const std::size_t air_bits = modem.air_bits(648);
        const std::vector<std::uint8_t> air((air_bits + 7) / 8, 0xA5);
        std::vector<float> audio(5, 0.0F);
        modem.modulate(air, air_bits, 0.1, audio);
        CHECK(audio.size() == 5 + modem.frame_samples(air_bits));
        CHECK(modem.frame_samples(air_bits) % kRobustSymbolSamples == 0);
    }
    CHECK_NEAR(robustModem(Band::Wide, Modulation::Dqpsk).low_hz, 515.625, 1e-9);
    CHECK_NEAR(robustModem(Band::Wide, Modulation::Dqpsk).high_hz, 2484.375, 1e-9);
    CHECK_NEAR(robustModem(Band::Wide, Modulation::Spread).low_hz, 320.0, 1e-9);
    CHECK_NEAR(robustModem(Band::Wide, Modulation::Spread).high_hz, 2680.0, 1e-9);
}

namespace {

constexpr double kTrialAmplitude = 0.002;
constexpr std::size_t kTrialLead = 4800;

// A frame of `modem`'s at 648 air bits or the fewest whole symbols over, between silences, through
// a noisy channel 120 ppm off on the receiving card.
test::Received trialFrame(const RobustModem& modem, std::uint64_t seed) {
    const std::size_t air_bits = modem.air_bits(648);
    std::vector<float> audio(kTrialLead, 0.0F);
    modem.modulate(std::vector<std::uint8_t>((air_bits + 7) / 8, 0x3C), air_bits, kTrialAmplitude,
                   audio);
    audio.resize(audio.size() + 2 * kTrialLead, 0.0F);
    return test::throughChannel(
        audio,
        sim::PathConfig{.gain = 1.0, .level = {}, .fading = std::nullopt, .dial_offset_hz = 3.0},
        kTrialAmplitude, sim::Random(seed), 120.0);
}

// The read a station's chirp leaves: the place and the clocks' ratio, and every span the receiver
// gives (the wide chirp's three lock spreads, its phantom bound, the plausible clock pair).
RobustFrameRead stationRead(const test::Received& received) {
    return {.first = static_cast<double>(kTrialLead) * received.ratio + received.delay,
            .cfo_hz = 3.0,
            .stride = static_cast<double>(kRobustSymbolSamples) * received.ratio,
            .timing_span_samples = 81.0,
            .cfo_span_hz = 4.8,
            .drift_span_ppm = 500.0};
}

}  // namespace

// A read takes nothing past its frame and its tail: the stream cut there reads exactly as the whole
// one, so a receiver that reads once the tail has arrived reads the same however its audio came.
ULTRA_TEST(aReadTakesNothingPastItsTail) {
    for (const RobustModem& modem : robustModems(Band::Wide)) {
        const std::size_t air_bits = modem.air_bits(648);
        const test::Received received = trialFrame(modem, 11);
        const RobustFrameRead read = stationRead(received);
        const std::unique_ptr<RobustReader> reader = modem.make_reader(air_bits);
        const double end = read.first +
                           static_cast<double>(modem.frame_samples(air_bits)) * received.ratio +
                           reader->tailSamples(read);
        const auto cut = static_cast<std::size_t>(std::ceil(end)) + 1;
        CHECK(cut < received.analytic.size());
        std::vector<float> whole(air_bits);
        std::vector<float> heard(air_bits);
        reader->read(read, received.analytic, whole);
        reader->read(read, std::span(received.analytic).first(cut), heard);
        CHECK(whole == heard);
    }
}

// A reread is a function of the frame's read and its two inputs: the same posterior on the same
// soft bits gives the same soft bits, whatever pass came between (rx runs a pinned chain's passes,
// then a free chain's, on one reader).
ULTRA_TEST(aRereadDependsOnItsInputsAlone) {
    for (const RobustModem& modem : robustModems(Band::Wide)) {
        if (!modem.decode.rereads) continue;
        const std::size_t air_bits = modem.air_bits(648);
        const test::Received received = trialFrame(modem, 12);
        const std::unique_ptr<RobustReader> reader = modem.make_reader(air_bits);
        std::vector<float> llrs(air_bits);
        reader->read(stationRead(received), received.analytic, llrs);
        std::vector<float> posterior(air_bits);
        std::vector<float> other(air_bits);
        for (std::size_t a = 0; a < air_bits; ++a) {
            posterior[a] = llrs[a] + (a % 2 == 0 ? 3.0F : -3.0F);
            other[a] = -2.0F * llrs[a];
        }
        std::vector<float> first = llrs;
        CHECK(reader->reread(posterior, first));
        std::vector<float> between = first;
        CHECK(reader->reread(other, between));
        std::vector<float> again = llrs;
        CHECK(reader->reread(posterior, again));
        CHECK(again == first);
    }
}

// A modem rereads exactly when its entry says so: after a read, a pass on a posterior that differs
// from every soft bit moves them when decode.rereads, otherwise the soft bits are untouched.
ULTRA_TEST(aModemRereadsExactlyWhenItsEntrySays) {
    constexpr double kAmplitude = 0.002;
    constexpr std::size_t kLead = 4800;
    for (const RobustModem& modem : robustModems(Band::Wide)) {
        const std::size_t air_bits = modem.air_bits(648);
        std::vector<float> audio(kLead, 0.0F);
        modem.modulate(std::vector<std::uint8_t>((air_bits + 7) / 8, 0x3C), air_bits, kAmplitude,
                       audio);
        audio.resize(audio.size() + kLead, 0.0F);
        const test::Received received =
            test::throughChannel(audio, sim::PathConfig{}, 4.0 * kAmplitude, sim::Random(5));
        const std::unique_ptr<RobustReader> reader = modem.make_reader(air_bits);
        std::vector<float> llrs(air_bits);
        reader->read({.first = static_cast<double>(kLead) + received.delay}, received.analytic,
                     llrs);
        std::vector<float> posterior(air_bits);
        for (std::size_t a = 0; a < air_bits; ++a)
            posterior[a] = llrs[a] + (a % 2 == 0 ? 3.0F : -3.0F);
        std::vector<float> again = llrs;
        CHECK(reader->reread(posterior, again) == modem.decode.rereads);
        CHECK((again != llrs) == modem.decode.rereads);
    }
}

// No other bit shares a one-bit hypothesis. Its own prior must never count as new evidence.
ULTRA_TEST(aOneBitGroupCannotFeedItself) {
    constexpr std::size_t kLabels[] = {0, 1};
    SoftSymbols symbols;
    symbols.reset(kLabels, 1, 2);
    symbols.metric = {1.0, 0.0, 0.0, 2.0};
    SymbolReread reread(2);
    reread.bind(symbols);
    const std::vector<float> posterior{9.0F, -12.0F};
    std::vector<float> soft{1.0F, -2.0F};
    const auto first = soft;
    CHECK(!reread.reread(posterior, soft));
    CHECK(soft == first);
}

// A reread on as many soft bits as reserved never allocates: each reader reserves its frame's
// air bits, rx its joined receptions' at the longest frame whose passes run.
ULTRA_TEST(aRereadOfItsReservedSizeNeverAllocates) {
    constexpr std::size_t kAirBits = 656;
    const RobustModem& modem = robustModem(Band::Wide, Modulation::Dqpsk);
    std::vector<float> audio(4800, 0.0F);
    modem.modulate(std::vector<std::uint8_t>(kAirBits / 8, 0x5A), kAirBits, 0.002, audio);
    audio.resize(audio.size() + 4800, 0.0F);
    const test::Received received =
        test::throughChannel(audio, sim::PathConfig{}, 0.008, sim::Random(6));
    const std::unique_ptr<RobustReader> reader = modem.make_reader(kAirBits);
    std::vector<float> llrs(kAirBits);
    reader->read({.first = 4800.0 + received.delay}, received.analytic, llrs);
    SymbolReread reread(kAirBits);
    const std::size_t reserved = reread.reserved();
    CHECK(reserved >= kAirBits);
    reread.bind(reader->symbols());
    const std::vector<float> posterior(kAirBits, 2.0F);
    CHECK(reread.reread(posterior, llrs));
    CHECK(reread.reread(posterior, llrs));
    CHECK(reread.reserved() == reserved);
}

}  // namespace ultra::phy
