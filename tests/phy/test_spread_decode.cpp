#include <array>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "fec/codec.hpp"
#include "phy/spread.hpp"
#include "sim/random.hpp"
#include "spread_trial.hpp"
#include "wire/info_block.hpp"

namespace ultra::phy {

namespace {

// The robust data frame: wire's 480-bit block in 10.24 s, 2240 air bits (rate 3/14).
constexpr std::size_t kFrameBits = 160 * kSpreadBlockAirBits;
constexpr std::size_t kFrameInfoBits = 480;
constexpr std::uint32_t kKey = 0x2C51A7E3U;  // a call's key: any value

struct Sealed {
    std::vector<std::uint8_t> block;
    std::vector<std::uint8_t> air;
};

// A block of random content sealed under `key` as a station seals one, and its codeword.
Sealed sealed(const fec::Codec& codec, std::uint32_t key, std::uint64_t seed) {
    sim::Random random(seed);
    const fec::CodeSpec& spec = codec.spec();
    std::vector<std::uint8_t> content(wire::contentBytes(spec.info_bits / 8));
    for (std::uint8_t& byte : content)
        byte = static_cast<std::uint8_t>(random.next() >> 56U);
    Sealed frame{.block = std::vector<std::uint8_t>(spec.info_bits / 8),
                 .air = std::vector<std::uint8_t>(spec.air_bits / 8)};
    wire::sealInfoBlock(content, key, frame.block);
    codec.encode(frame.block, frame.air);
    return frame;
}

std::vector<float> modulated(const Sealed& frame, std::size_t air_bits) {
    std::vector<float> audio;
    spreadModulate(kWideSpread, frame.air, air_bits, test::kSpreadAmplitude, audio);
    return audio;
}

}  // namespace

// The cards' clocks at either end of +-250 ppm stretch a 10.24 s frame by 123 samples, five chips:
// the drift search reads the ratio, and the frame decodes in one pass through two equal static
// paths 2 ms apart (ITU Poor's late ray at the edge of the delay span). rx's passes and their CRC
// rule are rx's (tests/rx/test_receiver_table.cpp).
ULTRA_TEST(spreadDriftSearchHoldsAtBothExtremes) {
    fec::Codec codec({.info_bits = kFrameInfoBits, .air_bits = kFrameBits});
    SpreadDemodulator demodulator(kWideSpread, kFrameBits);
    constexpr double kSpanPpm = 250.0;
    // The search's drift step, a delay step (4 samples) over the frame: at -10 dB the noise moves
    // the read by about half of it (a 2-sample timing error at the frame's end costs 0.03 dB).
    const double resolution_ppm =
        1e6 * 4.0 / static_cast<double>(spreadFrameSamples(kWideSpread, kFrameBits));
    for (const double ppm : std::array{kSpanPpm, -kSpanPpm}) {
        const auto seed = static_cast<std::uint64_t>(40.0 + ppm / kSpanPpm);
        const Sealed frame = sealed(codec, kKey, seed);
        const test::SpreadReception reception =
            test::receiveSpread(modulated(frame, kFrameBits),
                                {.snr_db = -10.0, .clock_ppm = ppm, .late_ray_samples = 96}, seed);
        std::vector<float> llrs(kFrameBits);
        const auto read = test::spreadReadOf(reception, kSpanPpm);
        demodulator.demodulate(read, reception.analytic, llrs);
        std::vector<std::uint8_t> info(kFrameInfoBits / 8);
        const fec::DecodeOutcome outcome =
            codec.decode(llrs, {.accepts = &wire::infoBlockAccepts, .context = &kKey}, info);
        CHECK(outcome.stop == fec::DecodeStop::Accepted && info == frame.block);
        const auto found = test::acquiredPaths(kFrameBits, read, reception.analytic);
        CHECK_NEAR(found.drift * 1e6, ppm, resolution_ppm);
    }
}

}  // namespace ultra::phy
