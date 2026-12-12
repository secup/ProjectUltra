#pragma once

// The receiver's tests send robust frames, as the shipped transmitter builds them (tx), over the
// simulated air: a radio, a path and a receiving radio whose sound card the receiver reads.

#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "fec/codec.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::rx::test {

inline constexpr double kPeak = 0.5;
inline constexpr double kNoiseSigma = 0.01;

// An information block of random bytes, the same for the same seed.
inline std::vector<std::uint8_t> randomInfo(std::size_t bytes, std::uint64_t seed) {
    std::vector<std::uint8_t> info(bytes);
    for (std::uint8_t& b : info)
        b = static_cast<std::uint8_t>(splitmix64Next(seed) >> 56);
    return info;
}

// A transmission: frames, each after `gap_s` of silence, and the sample each frame starts at.
struct Transmission {
    std::vector<float> audio;
    std::vector<std::size_t> frame_starts;
    std::vector<std::vector<std::uint8_t>> infos;
};

// `info` as a frame after gap_s seconds.
inline void appendBlock(Transmission& transmission, Modulation modulation, fec::CodeSpec code,
                        double gap_s, std::vector<std::uint8_t> info) {
    const fec::Codec codec(code);
    transmission.infos.push_back(std::move(info));
    std::vector<std::uint8_t> air(code.air_bits / 8);
    codec.encode(transmission.infos.back(), air);
    transmission.audio.resize(transmission.audio.size() +
                              static_cast<std::size_t>(gap_s * kSampleRateHz));
    transmission.frame_starts.push_back(transmission.audio.size());
    const std::vector<float> frame = tx::robustFrame(modulation, air, code.air_bits, kPeak);
    transmission.audio.insert(transmission.audio.end(), frame.begin(), frame.end());
}

inline void appendFrame(Transmission& transmission, Modulation modulation, fec::CodeSpec code,
                        double gap_s, std::uint64_t seed) {
    appendBlock(transmission, modulation, code, gap_s, randomInfo(code.info_bits / 8, seed));
}

struct Air {
    double snr_db = 10.0;
    std::optional<sim::FadingProfile> fading = std::nullopt;
    double dial_offset_hz = 37.0;
    double rx_gain_db = 0.0;
    std::uint64_t seed = 1;
};

// What the receiving sound card records, and how late a sent sample arrives in it.
struct Heard {
    std::vector<float> audio;
    std::size_t delay;
};

inline Heard overTheAir(std::vector<float> audio, const Air& air) {
    audio.resize(audio.size() + static_cast<std::size_t>(kSampleRateHz), 0.0F);
    sim::TransmitterConfig radio{};
    radio.pep_amplitude = kPeak;
    sim::Transmitter transmitter(radio);
    std::vector<std::complex<double>> sent(audio.size());
    transmitter.process(audio, sent);
    const sim::Random random(air.seed);
    sim::Path path(
        {.gain = sim::pathGainForSnr(air.snr_db, transmitter.outputPepAmplitude(), kNoiseSigma),
         .fading = air.fading,
         .dial_offset_hz = air.dial_offset_hz},
        random.child("path"));
    sim::Receiver receiver(
        {.noise_sigma = kNoiseSigma, .if_filter = std::nullopt, .rx_gain_db = air.rx_gain_db},
        random.child("receiver"));
    Heard heard{.audio = std::vector<float>(audio.size()),
                .delay = transmitter.latencySamples() + receiver.latencySamples()};
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard.audio[n] = receiver.step(path.step(sent[n]), false);
    return heard;
}

// The acceptance of a test: the block is one of `infos` (which must outlive the receiver).
inline rx::Acceptance sentBlocks(const std::vector<std::vector<std::uint8_t>>& infos) {
    return [&infos](std::span<const std::uint8_t> info) {
        return std::any_of(infos.begin(), infos.end(), [&](const std::vector<std::uint8_t>& sent) {
            return std::equal(info.begin(), info.end(), sent.begin(), sent.end());
        });
    };
}

}  // namespace ultra::rx::test
