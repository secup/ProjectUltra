#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/dpsk.hpp"
#include "phy/fsk16.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
constexpr Modulation kRobust[] = {Modulation::Fsk16, Modulation::Dbpsk, Modulation::Dqpsk};

std::size_t chirpSamples() {
    return sync::dualChirp(sync::kWideChirp, kPeak).size();
}

bool acceptsExpected(std::span<const std::uint8_t> info, const void* context) {
    const auto& expected = *static_cast<const std::vector<std::uint8_t>*>(context);
    return std::equal(info.begin(), info.end(), expected.begin(), expected.end());
}

// The frame's soft bits as a receiver that knows where the frame starts reads them.
std::vector<float> demodulate(Modulation modulation, std::vector<float> audio,
                              std::size_t air_bits) {
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    audio.resize(audio.size() + filter.delaySamples(), 0.0F);
    std::vector<dsp::Complex> analytic(audio.size());
    filter.process(audio, analytic);
    const phy::SymbolGrid grid{.first = static_cast<double>(chirpSamples() + filter.delaySamples()),
                               .stride = static_cast<double>(phy::kRobustSymbolSamples),
                               .count = phy::robustSymbols(modulation, air_bits)};
    std::vector<float> llrs(air_bits);
    if (modulation == Modulation::Fsk16) {
        phy::Fsk16Demodulator().demodulate(analytic, grid, 0.0, llrs);
    } else {
        phy::DpskDemodulator(modulation).demodulate(analytic, grid, 0.0, llrs);
    }
    return llrs;
}

double largestEnvelope(std::vector<float> audio) {
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    audio.resize(audio.size() + filter.delaySamples(), 0.0F);
    std::vector<dsp::Complex> analytic(audio.size());
    filter.process(audio, analytic);
    double largest = 0.0;
    for (const dsp::Complex& z : analytic)
        largest = std::max(largest, static_cast<double>(std::abs(z)));
    return largest;
}

}  // namespace

ULTRA_TEST(aFrameIsTheChirpThenItsSymbols) {
    for (const Modulation m : kRobust) {
        const std::size_t air_bits = phy::robustAirBits(m, 648);
        const std::vector<std::uint8_t> air(air_bits / 8, 0x6C);
        const std::vector<float> audio = robustFrame(m, air, air_bits, kPeak);
        // The band-limited payload's faded tail follows the last symbol; its lead-in lies on the
        // chirp's closing silence.
        CHECK(audio.size() == chirpSamples() +
                                  phy::robustSymbols(m, air_bits) * phy::kRobustSymbolSamples +
                                  kPeakControlTailSamples);
    }
}

// A marked burst leads with the chirp the other way round (its sweeps and gaps exactly
// dualChirp's DownUp) and is the UpDown burst from the second sweep's end on: same length, same
// lead-in on the closing gap, same members.
ULTRA_TEST(aMarkedBurstLeadsWithTheReversedChirp) {
    const std::size_t air_bits = phy::robustAirBits(Modulation::Dqpsk, 648);
    const std::vector<std::vector<std::uint8_t>> members(
        3, std::vector<std::uint8_t>(air_bits / 8, 0x3A));
    const std::vector<float> plain = robustBurst(Modulation::Dqpsk, members, air_bits, kPeak);
    const std::vector<float> marked =
        robustBurst(Modulation::Dqpsk, members, air_bits, kPeak, sync::ChirpOrder::DownUp);
    const std::vector<float> chirp =
        sync::dualChirp(sync::kWideChirp, kPeak, sync::ChirpOrder::DownUp);
    CHECK(marked.size() == plain.size());
    const auto sweeps = static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideChirp) +
                                                 sync::sweepSamples(sync::kWideChirp));
    CHECK(std::equal(chirp.begin(), chirp.begin() + static_cast<std::ptrdiff_t>(sweeps),
                     marked.begin()));
    CHECK(std::equal(plain.begin() + static_cast<std::ptrdiff_t>(sweeps), plain.end(),
                     marked.begin() + static_cast<std::ptrdiff_t>(sweeps)));
    CHECK(!std::equal(plain.begin(), plain.begin() + static_cast<std::ptrdiff_t>(sweeps),
                      marked.begin()));
}

ULTRA_TEST(everyModulationLeavesAtThePeak) {
    // The radio's PEP is the analytic envelope's: the chirp's, 16-FSK's and DPSK's largest is the
    // peak, within the analytic filter's ripple.
    std::uint64_t state = 3;
    for (const Modulation m : kRobust) {
        const std::size_t air_bits = phy::robustAirBits(m, 1296);
        std::vector<std::uint8_t> air(air_bits / 8);
        for (auto& b : air)
            b = static_cast<std::uint8_t>(splitmix64Next(state));
        CHECK_NEAR(largestEnvelope(robustFrame(m, air, air_bits, kPeak)), kPeak, 0.01 * kPeak);
    }
}

ULTRA_TEST(aCodedFrameDecodesThroughTheDemodulators) {
    // Codec -> frame -> analytic signal -> phy demodulator -> Codec, noiseless, for the short
    // control frame's 160-bit block on every robust modulation.
    std::uint64_t state = 9;
    for (const Modulation m : kRobust) {
        const fec::CodeSpec spec{160, phy::robustAirBits(m, 648)};
        fec::Codec codec(spec);
        std::vector<std::uint8_t> block(spec.info_bits / 8);
        for (auto& b : block)
            b = static_cast<std::uint8_t>(splitmix64Next(state));
        std::vector<std::uint8_t> air(spec.air_bits / 8);
        codec.encode(block, air);
        const std::vector<float> llrs =
            demodulate(m, robustFrame(m, air, spec.air_bits, kPeak), spec.air_bits);
        std::vector<std::uint8_t> info(block.size());
        const fec::DecodeOutcome out = codec.decode(llrs, {acceptsExpected, &block}, info);
        CHECK(out.stop == fec::DecodeStop::Accepted);
        CHECK(info == block);
    }
}

}  // namespace ultra::tx
