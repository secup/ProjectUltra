// The robust waveform on the 500 Hz band (docs/design/tx.md): its modem's symbols behind its own
// chirp, at the transmitter's peak, within the band's mask, each member where its receiver looks.

#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/control_tx.hpp"
#include "tx/robust_frame.hpp"
#include "wire/control_frame.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
constexpr std::size_t kMembers = 3;

using Bytes = std::vector<std::uint8_t>;

bool acceptsExpected(std::span<const std::uint8_t> info, const void* context) {
    const auto& expected = *static_cast<const Bytes*>(context);
    return std::ranges::equal(info, expected);
}

// Members of one control code: each a random block and its codeword.
struct Burst {
    fec::Codec codec;
    std::vector<Bytes> blocks;
    std::vector<Bytes> air;

    explicit Burst(std::size_t content_bytes)
        : codec(controlCode(Modulation::Spread, content_bytes)) {
        std::uint64_t state = content_bytes;
        for (std::size_t k = 0; k < kMembers; ++k) {
            Bytes& block = blocks.emplace_back(codec.spec().info_bits / 8);
            for (std::uint8_t& byte : block)
                byte = static_cast<std::uint8_t>(splitmix64Next(state));
            codec.encode(block, air.emplace_back(codec.spec().air_bits / 8));
        }
    }
};

struct Heard {
    std::vector<dsp::Complex> analytic;
    std::size_t delay;
};

Heard heard(std::vector<float> audio) {
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    audio.resize(audio.size() + filter.delaySamples(), 0.0F);
    Heard out{.analytic = std::vector<dsp::Complex>(audio.size()), .delay = filter.delaySamples()};
    filter.process(audio, out.analytic);
    return out;
}

// Every member of a burst at the place its length gives decodes with its band's reader.
void checkMembers(Burst& burst, const std::vector<float>& audio) {
    const fec::CodeSpec& spec = burst.codec.spec();
    const phy::RobustModem& modem = phy::robustModem(Band::Narrow, Modulation::Spread);
    const auto reader = modem.make_reader(spec.air_bits);
    const Heard signal = heard(audio);
    const std::size_t chirp = sync::dualChirp(sync::kNarrowChirp, kPeak).size();
    std::vector<float> llrs(spec.air_bits);
    for (std::size_t k = 0; k < kMembers; ++k) {
        const std::size_t first = chirp + k * modem.frame_samples(spec.air_bits) + signal.delay;
        reader->read({.first = static_cast<double>(first)}, signal.analytic, llrs);
        Bytes info(burst.blocks[k].size());
        const auto outcome = burst.codec.decode(llrs, {acceptsExpected, &burst.blocks[k]}, info);
        CHECK(outcome.stop == fec::DecodeStop::Accepted && info == burst.blocks[k]);
    }
}

}  // namespace

ULTRA_TEST(aNarrowRobustBurstIsItsBandsModemBehindItsChirp) {
    for (const std::size_t content : {wire::kShortContentBytes, wire::kLongContentBytes}) {
        Burst burst(content);
        const std::size_t air_bits = burst.codec.spec().air_bits;
        const std::vector<float> audio =
            robustBurst(Modulation::Spread, burst.air, air_bits, kPeak, {Band::Narrow});
        CHECK(static_cast<SampleTime>(audio.size()) ==
              robustBurstSamples(Band::Narrow, Modulation::Spread, air_bits, kMembers));
        checkMembers(burst, audio);
    }
}

// The payload alone, the chirp's power left out: at the peak, both neighbours under the mask.
ULTRA_TEST(aNarrowRobustPayloadKeepsItsPeakAndItsNeighbours) {
    const Burst burst(wire::kLongContentBytes);
    const std::vector<float> audio = robustBurst(
        Modulation::Spread, burst.air, burst.codec.spec().air_bits, kPeak, {Band::Narrow});
    const std::size_t chirp = sync::dualChirp(sync::kNarrowChirp, kPeak).size();
    const std::span<const float> payload = std::span(audio).subspan(chirp);
    double largest = 0.0;
    for (const dsp::Complex& z : heard({payload.begin(), payload.end()}).analytic)
        largest = std::max(largest, static_cast<double>(std::abs(z)));
    CHECK_NEAR(largest, kPeak, 0.01 * kPeak);
    const double mask_dbc = adjacentChannelDbc(payload, phy::kNarrowOfdm);
    std::printf("narrow robust payload: neighbours %.1f dBc\n", mask_dbc);
    CHECK(keepsMaskMargin(mask_dbc));
}

}  // namespace ultra::tx
