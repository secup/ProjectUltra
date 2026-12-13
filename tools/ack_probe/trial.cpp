#include "ack_probe/trial.hpp"

#include <algorithm>
#include <complex>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "rx/ack_receiver.hpp"
#include "sim/noise.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"

namespace ultra::ackprobe {

namespace {

constexpr double kPeak = 0.5;         // the transmitter's PEP amplitude
constexpr double kNoiseSigma = 0.01;  // the receiver's noise; the path's gain sets the SNR
constexpr fec::CodeSpec kAckCode{.info_bits = 56, .air_bits = phy::kAckAirBits};
// The channel's noise for half a second before the window: the receiver hears no edge.
constexpr auto kLead = static_cast<std::size_t>(kSampleRateHz / 2);

struct Heard {
    std::vector<float> audio;
    std::size_t delay = 0;  // a sent sample's lateness in the recording
};

Heard overTheAir(std::vector<float> audio, const Channel& channel, const sim::Random& random) {
    sim::TransmitterConfig radio{};
    radio.pep_amplitude = kPeak;
    sim::Transmitter transmitter(radio);
    std::vector<std::complex<double>> sent(audio.size());
    transmitter.process(audio, sent);
    sim::Path path(
        {.gain = sim::pathGainForSnr(channel.snr_db, transmitter.outputPepAmplitude(), kNoiseSigma),
         .fading = channel.fading,
         .dial_offset_hz = channel.dial_hz},
        random.child("path"));
    sim::Receiver receiver(
        {.noise_sigma = kNoiseSigma, .if_filter = std::nullopt, .rx_gain_db = 0.0},
        random.child("receiver"));
    Heard heard{.audio = std::vector<float>(audio.size()),
                .delay = transmitter.latencySamples() + receiver.latencySamples()};
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard.audio[n] = receiver.step(path.step(sent[n]), false);
    return heard;
}

std::size_t windowSamples(const Channel& channel) {
    return static_cast<std::size_t>(channel.window_s * kSampleRateHz);
}

// Silence to send: the lead, the window, the longest ACK, the receiver's decision and a second.
std::vector<float> silence(const Channel& channel) {
    return std::vector<float>(kLead + windowSamples(channel) + phy::ackSamples(kAckCode.air_bits) +
                                  static_cast<std::size_t>(kSampleRateHz),
                              0.0F);
}

std::vector<rx::AckEvent> listen(const Heard& heard, const Channel& channel,
                                 rx::Acceptance accepts) {
    rx::AckReceiver receiver(kAckCode);
    const SampleTime from = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(heard.delay);
    receiver.expect({.from = from,
                     .to = from + static_cast<SampleTime>(windowSamples(channel)),
                     .cfo_hz = channel.dial_hz + channel.cfo_error_hz,
                     .accepts = std::move(accepts)});
    std::vector<rx::AckEvent> events;
    receiver.push(heard.audio, events);
    return events;
}

}  // namespace

AckTrial ackTrial(const Channel& channel, std::uint64_t seed) {
    sim::Random random(seed);
    const auto offset =
        static_cast<std::size_t>(random.uniform() * static_cast<double>(windowSamples(channel)));
    std::vector<std::uint8_t> info(kAckCode.info_bits / 8);
    std::uint64_t state = seed;
    for (std::uint8_t& byte : info)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    std::vector<std::uint8_t> air(kAckCode.air_bits / 8);
    fec::Codec(kAckCode).encode(info, air);
    std::vector<std::uint8_t> bits;
    bits.reserve(kAckCode.air_bits);
    for (std::size_t i = 0; i < kAckCode.air_bits; ++i)
        bits.push_back(static_cast<std::uint8_t>((air[i / 8] >> (7 - i % 8)) & 1U));
    std::vector<float> audio(kLead + offset, 0.0F);
    phy::ackModulate(bits, kPeak, audio);
    audio.resize(silence(channel).size(), 0.0F);
    const Heard heard = overTheAir(std::move(audio), channel, random);
    const std::vector<rx::AckEvent> events =
        listen(heard, channel, [&info](std::span<const std::uint8_t> block) {
            return std::equal(block.begin(), block.end(), info.begin(), info.end());
        });
    if (events.size() != 1)
        throw std::runtime_error("trial " + std::to_string(seed) + ": " +
                                 std::to_string(events.size()) + " events, not one");
    const rx::AckEvent& event = events.front();
    return {.decoded = event.decoded && event.info == info,
            .start_error = event.start - static_cast<SampleTime>(kLead + offset + heard.delay)};
}

NoiseTrial noiseTrial(const Channel& channel, std::uint64_t seed) {
    const Heard heard = overTheAir(silence(channel), channel, sim::Random(seed));
    NoiseTrial trial;
    const std::vector<rx::AckEvent> events =
        listen(heard, channel, [&trial](std::span<const std::uint8_t> block) {
            trial.offered.emplace_back(block.begin(), block.end());
            return false;
        });
    trial.events = events.size();
    if (!events.empty()) trial.sync = events.front().sync;
    return trial;
}

}  // namespace ultra::ackprobe
