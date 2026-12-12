#pragma once

// The receiver's tests send robust frames over the simulated air: a radio, a path and a
// receiving radio whose sound card the receiver reads.

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "fec/codec.hpp"
#include "phy/dpsk.hpp"
#include "phy/fsk16.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx::test {

inline constexpr double kPeak = 0.5;
inline constexpr double kNoiseSigma = 0.01;

// A frame as the transmitter builds it: the dual chirp, then the air bits, every sample within
// the peak.
inline std::vector<float> robustFrame(Modulation modulation, std::span<const std::uint8_t> air,
                                      std::size_t air_bits) {
    std::vector<std::uint8_t> bits(air_bits);
    for (std::size_t i = 0; i < air_bits; ++i)
        bits[i] = static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1U);
    std::vector<float> audio = sync::dualChirp(sync::kWideChirp, kPeak);
    const std::size_t chirp = audio.size();
    if (modulation == Modulation::Fsk16) {
        phy::fsk16Modulate(bits, kPeak, audio);
        return audio;
    }
    phy::dpskModulate(modulation, bits, 1.0, audio);
    float largest = 0.0F;
    for (std::size_t n = chirp; n < audio.size(); ++n)
        largest = std::max(largest, std::fabs(audio[n]));
    for (std::size_t n = chirp; n < audio.size(); ++n)
        audio[n] *= static_cast<float>(kPeak / static_cast<double>(largest));
    return audio;
}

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

inline void appendFrame(Transmission& transmission, Modulation modulation, fec::CodeSpec code,
                        double gap_s, std::uint64_t seed) {
    const fec::Codec codec(code);
    transmission.infos.push_back(randomInfo(code.info_bits / 8, seed));
    std::vector<std::uint8_t> air(code.air_bits / 8);
    codec.encode(transmission.infos.back(), air);
    transmission.audio.resize(transmission.audio.size() +
                              static_cast<std::size_t>(gap_s * kSampleRateHz));
    transmission.frame_starts.push_back(transmission.audio.size());
    const std::vector<float> frame = robustFrame(modulation, air, code.air_bits);
    transmission.audio.insert(transmission.audio.end(), frame.begin(), frame.end());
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

// The InfoCheck of a test: the block is one of the transmission's.
inline bool sentBlock(std::span<const std::uint8_t> info, const void* context) {
    const auto& infos = *static_cast<const std::vector<std::vector<std::uint8_t>>*>(context);
    return std::any_of(infos.begin(), infos.end(), [&](const std::vector<std::uint8_t>& sent) {
        return std::equal(info.begin(), info.end(), sent.begin(), sent.end());
    });
}

}  // namespace ultra::rx::test
