#include "ack_probe/trial.hpp"

#include <algorithm>
#include <complex>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

#include "base/bits.hpp"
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
// The channel's noise for half a second before the window: the receiver hears no edge.
constexpr auto kLead = static_cast<std::size_t>(kSampleRateHz / 2);
// The receiver is fed as a sound card delivers: 10 ms periods.
constexpr auto kPeriod = static_cast<std::size_t>(kSampleRateHz / 100);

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
        {.noise_sigma = kNoiseSigma, .if_filter = channel.if_filter, .rx_gain_db = 0.0},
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

// Silence to send: the lead, the window, the ACK, the receiver's decision and a second.
std::vector<float> silence(const Channel& channel) {
    return std::vector<float>(kLead + windowSamples(channel) +
                                  phy::ackSamples(channel.ack.air_bits, channel.band) +
                                  static_cast<std::size_t>(kSampleRateHz),
                              0.0F);
}

// The window's events, and the samples pushed when they came: a period at a time.
struct Listened {
    std::vector<rx::AckEvent> events;
    SampleTime pushed = 0;
};

Listened listen(const Heard& heard, const Channel& channel, rx::Acceptance accepts) {
    rx::AckReceiver receiver(channel.band);
    const SampleTime from = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(heard.delay);
    receiver.expect({.from = from,
                     .to = from + static_cast<SampleTime>(windowSamples(channel)),
                     .cfo_hz = channel.dial_hz + channel.cfo_error_hz,
                     .accepts = std::move(accepts),
                     .code = channel.ack});
    Listened listened;
    const std::span<const float> audio(heard.audio);
    for (std::size_t at = 0; at < audio.size() && listened.events.empty(); at += kPeriod) {
        const std::size_t take = std::min(kPeriod, audio.size() - at);
        receiver.push(audio.subspan(at, take), listened.events);
        listened.pushed = static_cast<SampleTime>(at) + static_cast<SampleTime>(take);
    }
    return listened;
}

// An ACK of a random block, its start in the window and its audio, all from `seed`.
struct SentAck {
    std::vector<std::uint8_t> info;
    std::size_t offset = 0;
    std::vector<float> audio;
};

SentAck sentAck(const Channel& channel, std::uint64_t seed, sim::Random& random) {
    const auto window = static_cast<double>(windowSamples(channel));
    const double place =
        channel.place_s ? *channel.place_s * kSampleRateHz : random.uniform() * window;
    SentAck sent{.info = std::vector<std::uint8_t>(channel.ack.info_bits / 8),
                 .offset = static_cast<std::size_t>(std::clamp(place, 0.0, window)),
                 .audio = {}};
    std::uint64_t state = seed;
    for (std::uint8_t& byte : sent.info)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    std::vector<std::uint8_t> air(channel.ack.air_bits / 8);
    fec::Codec(channel.ack).encode(sent.info, air);
    std::vector<std::uint8_t> bits;
    bits.reserve(channel.ack.air_bits);
    for (std::size_t i = 0; i < channel.ack.air_bits; ++i)
        bits.push_back(static_cast<std::uint8_t>(bitOf(air, i)));
    sent.audio.assign(kLead + sent.offset, 0.0F);
    phy::ackModulate(bits, kPeak, sent.audio, channel.band);
    sent.audio.resize(silence(channel).size(), 0.0F);
    return sent;
}

std::runtime_error notOneEvent(std::uint64_t seed, std::size_t events) {
    return std::runtime_error("trial " + std::to_string(seed) + ": " + std::to_string(events) +
                              " events, not one");
}

}  // namespace

AckTrial ackTrial(const Channel& channel, std::uint64_t seed) {
    sim::Random random(seed);
    SentAck sent = sentAck(channel, seed, random);
    const Heard heard = overTheAir(std::move(sent.audio), channel, random);
    const std::vector<std::uint8_t>& info = sent.info;
    const Listened listened =
        listen(heard, channel, [&info](std::span<const std::uint8_t> block, const fec::CodeSpec&) {
            return std::equal(block.begin(), block.end(), info.begin(), info.end());
        });
    if (listened.events.size() != 1) throw notOneEvent(seed, listened.events.size());
    const rx::AckEvent& event = listened.events.front();
    const SampleTime truth = static_cast<SampleTime>(kLead) + static_cast<SampleTime>(sent.offset) +
                             static_cast<SampleTime>(heard.delay);
    return {
        .decoded = event.decoded && event.info == info,
        .start_error = event.start - truth,
        .offset = static_cast<SampleTime>(sent.offset),
        .sync = event.sync,
        .attempts = event.attempts,
        .early = event.early,
        .latency = listened.pushed - truth -
                   static_cast<SampleTime>(phy::ackSamples(channel.ack.air_bits, channel.band))};
}

NoiseTrial noiseTrial(const Channel& channel, std::uint64_t seed, bool mismatched) {
    sim::Random random(seed);
    std::vector<float> audio = mismatched ? sentAck(channel, seed, random).audio : silence(channel);
    const Heard heard = overTheAir(std::move(audio), channel, random);
    NoiseTrial trial;
    const Listened listened =
        listen(heard, channel, [&trial](std::span<const std::uint8_t> block, const fec::CodeSpec&) {
            trial.offered.emplace_back(block.begin(), block.end());
            return false;
        });
    trial.events = listened.events.size();
    if (!listened.events.empty()) {
        trial.sync = listened.events.front().sync;
        trial.attempts = listened.events.front().attempts;
    }
    return trial;
}

}  // namespace ultra::ackprobe
