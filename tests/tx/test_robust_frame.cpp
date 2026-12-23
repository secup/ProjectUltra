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
#include "phy/robust.hpp"
#include "phy/robust_family.hpp"
#include "phy/symbol_grid.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;

std::size_t chirpSamples(sync::ChirpLength length = sync::ChirpLength::Full) {
    return sync::dualChirp(sync::chirpOf(Band::Wide, length), kPeak).size();
}

bool acceptsExpected(std::span<const std::uint8_t> info, const void* context) {
    const auto& expected = *static_cast<const std::vector<std::uint8_t>*>(context);
    return std::equal(info.begin(), info.end(), expected.begin(), expected.end());
}

// The frame's soft bits as a receiver that knows where the frame starts reads them.
std::vector<float> demodulate(Modulation modulation, std::vector<float> audio, std::size_t air_bits,
                              sync::ChirpLength length = sync::ChirpLength::Full) {
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    audio.resize(audio.size() + filter.delaySamples(), 0.0F);
    std::vector<dsp::Complex> analytic(audio.size());
    filter.process(audio, analytic);
    const phy::RobustFrameRead read{
        .first = static_cast<double>(chirpSamples(length) + filter.delaySamples())};
    std::vector<float> llrs(air_bits);
    phy::robustModem(Band::Wide, modulation).make_reader(air_bits)->read(read, analytic, llrs);
    return llrs;
}

// One frame behind the wideband chirp of `length`: a burst of one member.
std::vector<float> frameBehind(Modulation modulation, const std::vector<std::uint8_t>& air,
                               std::size_t air_bits, sync::ChirpLength length) {
    const std::vector<std::vector<std::uint8_t>> one{air};
    return robustBurst(modulation, one, air_bits, kPeak,
                       {.band = Band::Wide, .order = sync::ChirpOrder::UpDown, .length = length});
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
    for (const Modulation m : phy::kRobustModulations) {
        const std::size_t air_bits = controlCode(m, wire::kShortContentBytes).air_bits;
        const std::vector<std::uint8_t> air(air_bits / 8, 0x6C);
        const std::vector<float> audio = robustFrame(Band::Wide, m, air, air_bits, kPeak);
        // The band-limited payload's faded tail follows the last symbol; its lead-in lies on the
        // chirp's closing silence.
        CHECK(audio.size() ==
              chirpSamples() +
                  phy::robustSymbols(Band::Wide, m, air_bits) * phy::kRobustSymbolSamples +
                  kPeakControlTailSamples);
    }
}

// A Short-headed frame is the Short dual chirp, untouched by the payload's lead-in (its closing gap
// holds it), then the same payload as the Full-headed frame, sample for sample.
ULTRA_TEST(aShortHeadedFrameIsTheShortChirpThenTheSamePayload) {
    for (const Modulation m : phy::kRobustModulations) {
        const std::size_t air_bits = controlCode(m, wire::kLongContentBytes).air_bits;
        const std::vector<std::uint8_t> air(air_bits / 8, 0xA5);
        const auto full = robustFrame(Band::Wide, m, air, air_bits, kPeak);
        const auto brief = frameBehind(m, air, air_bits, sync::ChirpLength::Short);
        const std::size_t full_chirp = chirpSamples();
        const std::size_t short_chirp = chirpSamples(sync::ChirpLength::Short);
        CHECK(short_chirp < full_chirp && brief.size() + full_chirp == full.size() + short_chirp);
        const std::vector<float> chirp = sync::dualChirp(sync::kWideShortChirp, kPeak);
        const auto sweeps =
            static_cast<std::ptrdiff_t>(sync::sweepSpacingSamples(sync::kWideShortChirp) +
                                        sync::sweepSamples(sync::kWideShortChirp));
        CHECK(std::equal(chirp.begin(), chirp.begin() + sweeps, brief.begin()));
        CHECK(std::equal(brief.begin() + static_cast<std::ptrdiff_t>(short_chirp), brief.end(),
                         full.begin() + static_cast<std::ptrdiff_t>(full_chirp)));
        // The lead-in on the closing gap is the Full frame's too.
        const std::size_t gap =
            static_cast<std::size_t>(sync::sweepSpacingSamples(sync::kWideShortChirp) -
                                     sync::sweepSamples(sync::kWideShortChirp));
        CHECK(std::equal(brief.begin() + static_cast<std::ptrdiff_t>(short_chirp - gap),
                         brief.begin() + static_cast<std::ptrdiff_t>(short_chirp),
                         full.begin() + static_cast<std::ptrdiff_t>(full_chirp - gap)));
    }
}

// A marked burst leads with the chirp the other way round (its sweeps and gaps exactly
// dualChirp's DownUp) and is the UpDown burst from the second sweep's end on: same length, same
// lead-in on the closing gap, same members.
ULTRA_TEST(aMarkedBurstLeadsWithTheReversedChirp) {
    const std::size_t air_bits = phy::robustAirBits(Band::Wide, Modulation::Dqpsk, 648);
    const std::vector<std::vector<std::uint8_t>> members(
        3, std::vector<std::uint8_t>(air_bits / 8, 0x3A));
    const std::vector<float> plain =
        robustBurst(Modulation::Dqpsk, members, air_bits, kPeak, {Band::Wide});
    const std::vector<float> marked = robustBurst(Modulation::Dqpsk, members, air_bits, kPeak,
                                                  {Band::Wide, sync::ChirpOrder::DownUp});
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
    // The radio's PEP is the analytic envelope's: the chirp's and each modem's largest is the
    // peak, within the analytic filter's ripple.
    std::uint64_t state = 3;
    for (const Modulation m : phy::kRobustModulations) {
        const std::size_t air_bits = controlCode(m, wire::kLongContentBytes).air_bits;
        std::vector<std::uint8_t> air(air_bits / 8);
        for (auto& b : air)
            b = static_cast<std::uint8_t>(splitmix64Next(state));
        CHECK_NEAR(largestEnvelope(robustFrame(Band::Wide, m, air, air_bits, kPeak)), kPeak,
                   0.01 * kPeak);
    }
}

ULTRA_TEST(aCodedFrameDecodesThroughTheDemodulators) {
    // Codec -> frame -> analytic signal -> phy demodulator -> Codec, noiseless, for the short
    // control frame's 160-bit block on every robust modulation.
    std::uint64_t state = 9;
    for (const Modulation m : phy::kRobustModulations) {
        const fec::CodeSpec spec = controlCode(m, wire::kShortContentBytes);
        fec::Codec codec(spec);
        std::vector<std::uint8_t> block(spec.info_bits / 8);
        for (auto& b : block)
            b = static_cast<std::uint8_t>(splitmix64Next(state));
        std::vector<std::uint8_t> air(spec.air_bits / 8);
        codec.encode(block, air);
        for (const sync::ChirpLength length : {sync::ChirpLength::Full, sync::ChirpLength::Short}) {
            const std::vector<float> llrs =
                demodulate(m, frameBehind(m, air, spec.air_bits, length), spec.air_bits, length);
            std::vector<std::uint8_t> info(block.size());
            const fec::DecodeOutcome out = codec.decode(llrs, {acceptsExpected, &block}, info);
            CHECK(out.stop == fec::DecodeStop::Accepted);
            CHECK(info == block);
        }
    }
}

}  // namespace ultra::tx
