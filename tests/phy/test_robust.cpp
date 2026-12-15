#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

ULTRA_TEST(robustFramesAreSizedInWholeSymbols) {
    CHECK(robustAirBits(Modulation::Fsk16, 648) == 648);  // 162 symbols
    CHECK(robustAirBits(Modulation::Dbpsk, 648) == 648);  // 81 symbols
    CHECK(robustAirBits(Modulation::Dqpsk, 648) == 656);  // 41 symbols, not 40.5
    CHECK(robustAirBits(Modulation::Dqpsk, 1944) == 1952);
    for (const Modulation m : {Modulation::Fsk16, Modulation::Dbpsk, Modulation::Dqpsk})
        CHECK(robustAirBits(m, 1296) % robustBitsPerSymbol(m) == 0);
}

// DPSK sends its reference symbol before the data.
ULTRA_TEST(robustSymbolsCountTheReference) {
    CHECK(robustSymbols(Modulation::Fsk16, 648) == 162);
    CHECK(robustSymbols(Modulation::Dbpsk, 648) == 82);
    CHECK(robustSymbols(Modulation::Dqpsk, 656) == 42);
}

// The table holds each robust modulation once, and finds it by its modulation.
ULTRA_TEST(theTableHoldsEachRobustModulationOnce) {
    CHECK(robustModems().size() == 3);
    for (const Modulation m : {Modulation::Fsk16, Modulation::Dbpsk, Modulation::Dqpsk}) {
        CHECK(std::ranges::count(robustModems(), m, &RobustModem::modulation) == 1);
        CHECK(robustModem(m).modulation == m);
    }
}

// Each modem appends exactly the samples its frame_samples says, and its band spans its tones' or
// carriers' centres.
ULTRA_TEST(aModemsFrameIsTheLengthItsEntrySays) {
    for (const RobustModem& modem : robustModems()) {
        const std::size_t air_bits = modem.air_bits(648);
        const std::vector<std::uint8_t> air((air_bits + 7) / 8, 0xA5);
        std::vector<float> audio(5, 0.0F);
        modem.modulate(air, air_bits, 0.1, audio);
        CHECK(audio.size() == 5 + modem.frame_samples(air_bits));
        CHECK(modem.frame_samples(air_bits) % kRobustSymbolSamples == 0);
    }
    CHECK_NEAR(robustModem(Modulation::Fsk16).low_hz, 468.75, 1e-9);
    CHECK_NEAR(robustModem(Modulation::Fsk16).high_hz, 2578.125, 1e-9);
    for (const Modulation m : {Modulation::Dbpsk, Modulation::Dqpsk}) {
        CHECK_NEAR(robustModem(m).low_hz, 515.625, 1e-9);
        CHECK_NEAR(robustModem(m).high_hz, 2484.375, 1e-9);
    }
}

// A modem rereads exactly when its entry says so: after a read, a pass on a posterior that differs
// from every soft bit moves them when decode.rereads (16-FSK's four bits a symbol, DQPSK's two a
// carrier step), and is refused, its soft bits untouched, when a group holds one bit (DBPSK).
ULTRA_TEST(aModemRereadsExactlyWhenItsEntrySays) {
    constexpr double kAmplitude = 0.002;
    constexpr std::size_t kLead = 4800;
    for (const RobustModem& modem : robustModems()) {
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

// A reread on as many soft bits as reserved never allocates: each reader reserves its frame's
// air bits, rx its joined receptions' at the longest frame whose passes run.
ULTRA_TEST(aRereadOfItsReservedSizeNeverAllocates) {
    constexpr std::size_t kAirBits = 648;
    const RobustModem& modem = robustModem(Modulation::Fsk16);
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
