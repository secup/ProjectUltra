#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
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
// A short frame for the acceptance test: a 16-byte block in 560 air bits, 2.56 s.
constexpr std::size_t kShortBits = 40 * kSpreadBlockAirBits;
constexpr std::size_t kShortInfoBits = 128;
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
    spreadModulate(frame.air, air_bits, test::kSpreadAmplitude, audio);
    return audio;
}

struct Tally {
    std::size_t delivered = 0;        // accepted, the block sent
    std::size_t false_delivered = 0;  // accepted, another block
};

void count(const test::SpreadDecode& decoded, const Sealed& frame, Tally& tally) {
    if (!decoded.accepted) return;
    (decoded.info == frame.block ? tally.delivered : tally.false_delivered) += 1;
}

}  // namespace

// The passes stop on wire's CRC under the call's key and on nothing else: strong frames are
// delivered as sent, frames lost in noise and a frame sealed under another call's key never are.
ULTRA_TEST(spreadAcceptsOnTheWireCrcAlone) {
    fec::Codec codec({.info_bits = kShortInfoBits, .air_bits = kShortBits});
    SpreadDemodulator demodulator(kShortBits);
    const test::SpreadReceiver receiver{
        .demodulator = demodulator,
        .codec = codec,
        .check = {.accepts = &wire::infoBlockAccepts, .context = &kKey},
        .passes = 3};
    Tally strong;
    Tally lost;
    for (std::uint64_t seed = 20; seed < 32; ++seed) {
        const bool audible = seed < 24;
        const std::uint32_t key = seed == 23 ? kKey ^ 1U : kKey;
        const Sealed frame = sealed(codec, key, seed);
        const test::SpreadReception reception = test::receiveSpread(
            modulated(frame, kShortBits), {.snr_db = audible ? -6.0 : -40.0}, seed);
        count(test::decodeSpread(receiver, test::spreadReadOf(reception, 0.0), reception.analytic),
              frame, audible && key == kKey ? strong : lost);
    }
    CHECK(strong.delivered == 3);
    CHECK(strong.false_delivered == 0);
    CHECK(lost.delivered + lost.false_delivered == 0);
}

// The cards' clocks at either end of +-250 ppm stretch a 10.24 s frame by 123 samples, five chips:
// the drift search reads the ratio, and the frame decodes through two equal static paths 2 ms
// apart (ITU Poor's late ray at the edge of the delay span).
ULTRA_TEST(spreadDriftSearchHoldsAtBothExtremes) {
    fec::Codec codec({.info_bits = kFrameInfoBits, .air_bits = kFrameBits});
    SpreadDemodulator demodulator(kFrameBits);
    const test::SpreadReceiver receiver{
        .demodulator = demodulator,
        .codec = codec,
        .check = {.accepts = &wire::infoBlockAccepts, .context = &kKey},
        .passes = 3};
    constexpr double kSpanPpm = 250.0;
    // The search's drift step, a delay step (4 samples) over the frame: at -10 dB the noise moves
    // the read by about half of it (a 2-sample timing error at the frame's end costs 0.03 dB).
    const double resolution_ppm = 1e6 * 4.0 / static_cast<double>(spreadFrameSamples(kFrameBits));
    for (const double ppm : std::array{kSpanPpm, -kSpanPpm}) {
        const auto seed = static_cast<std::uint64_t>(40.0 + ppm / kSpanPpm);
        const Sealed frame = sealed(codec, kKey, seed);
        const test::SpreadReception reception =
            test::receiveSpread(modulated(frame, kFrameBits),
                                {.snr_db = -10.0, .clock_ppm = ppm, .late_ray_samples = 96}, seed);
        const test::SpreadDecode decoded = test::decodeSpread(
            receiver, test::spreadReadOf(reception, kSpanPpm), reception.analytic);
        CHECK(decoded.accepted && decoded.info == frame.block);
        CHECK_NEAR(demodulator.acquisition().drift_ppm, ppm, resolution_ppm);
    }
}

}  // namespace ultra::phy
