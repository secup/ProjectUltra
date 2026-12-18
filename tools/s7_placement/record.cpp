#include <algorithm>
#include <cmath>
#include <complex>
#include <stdexcept>

#include "base/units.hpp"
#include "rx/analytic_design.hpp"
#include "rx/data_shape.hpp"
#include "s7_placement/placement.hpp"
#include "s7_placement/render.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::placement {

// One synthetic call from station 1 to 2, call sequence 1, window base and epoch zero.
std::uint32_t dataKey() {
    return wire::dataKey(wire::pairKey({1}, {2}), 1);
}

namespace {

tx::OfdmFrameOnAir frame(const phy::OfdmShape& shape, const fec::Codec& codec, const Block& block,
                         RungCode rung) {
    Block air(codec.spec().air_bits / 8);
    codec.encode(block, air);
    return tx::ofdmBurstMember(phy::ofdmTables(shape), rung, air, 1.0);
}

tx::OfdmFrameOnAir descriptor(RungCode rung, std::size_t bits, Block& block) {
    const auto spec = tx::ofdmDescriptorShape(kGeometry);
    const wire::Descriptor body{
        .frames = kMembers,
        .codewords = static_cast<std::uint8_t>(bits / tx::kDescriptorAirBits),
        .rung = rung,
        .full_anchor = false,
        .window_base = 0,
        .move_epoch = 0};
    Block content(wire::kShortContentBytes);
    wire::packControl({0, {1}, {2}, body}, content);
    block.resize(spec.code.info_bits / 8);
    wire::sealInfoBlock(content, wire::pairKey({1}, {2}), block);
    return frame(spec.shape, fec::Codec(spec.code), block, tx::kDescriptorRung);
}

}  // namespace

std::vector<tx::OfdmFrameOnAir> renderFrames(RungCode rung, Recording& rec) {
    const auto shape = rx::ofdmDataShape(kGeometry, rung);
    if (!shape) throw std::invalid_argument("invalid OFDM rung");
    auto data = sim::Random(rec.seed).child("data");
    const fec::Codec codec(shape->code);
    std::vector<tx::OfdmFrameOnAir> frames;
    frames.push_back(descriptor(rung, shape->code.air_bits, rec.blocks.front()));
    Block content(wire::contentBytes(shape->code.info_bits / 8));
    Block payload(wire::dataCapacityBytes(content.size()));
    for (std::size_t i = 0; i < kMembers; ++i) {
        for (auto& byte : payload)
            byte = static_cast<std::uint8_t>(data.next());
        wire::packData({static_cast<std::uint16_t>(i),
                        static_cast<std::uint32_t>(i * payload.size()), false, 0},
                       payload, content);
        Block& block = rec.blocks[i + 1];
        block.resize(shape->code.info_bits / 8);
        wire::sealInfoBlock(content, dataKey(), block);
        frames.push_back(frame(shape->shape, codec, block, rung));
    }
    return frames;
}

tx::OfdmMembers joinFrames(std::span<const tx::OfdmFrameOnAir> frames) {
    // All three heads are LTS pairs. The station's anchor layout would add a chirp here.
    const double level = tx::limitLevel(kGeometry, 1.0);
    auto joined = tx::assembleMembers(frames, level, tx::ofdmBurstTaps(kGeometry));
    tx::holdUncertified(joined, kGeometry, 1.0);
    return joined;
}

namespace {

// Fixed real taps add before the common dial offset. Normalize the tap powers, never the
// received signal. The receiver gain keeps the unit peak or noise deviation 20 dB below clip.
std::size_t channel(const Cell& cell, const sim::Random& random, std::span<const dsp::Complex> sent,
                    std::span<float> heard) {
    const auto& taps = cell.taps;
    const double gain = 1.0 / std::hypot(taps.first, taps.second);
    const double sigma = sim::noiseSigmaForSnr(cell.snr_db, 1.0);
    sim::Path path({.gain = gain, .fading = std::nullopt, .dial_offset_hz = kDialHz},
                   random.child("path"));
    sim::Receiver receiver(
        {.noise_sigma = sigma, .rx_gain_db = -20.0 - dbFromAmplitudeRatio(std::max(1.0, sigma))},
        random.child("noise"));
    for (std::size_t i = 0; i < sent.size(); ++i) {
        auto sample = taps.first * std::complex<double>(sent[i]);
        if (i >= phy::kDesignDelaySamples)
            sample += taps.second * std::complex<double>(sent[i - phy::kDesignDelaySamples]);
        heard[i] = receiver.step(path.step(sample), false);
    }
    return receiver.latencySamples();
}

}  // namespace

Recording record(const Cell& cell, std::uint64_t seed) {
    Recording rec{};
    rec.seed = seed;
    const sim::Random random(seed);
    const auto job = joinFrames(renderFrames(cell.rung, rec));
    dsp::AnalyticFilter tx_filter(rx::kReceiverAnalytic, kSampleRateHz);
    dsp::AnalyticFilter rx_filter(rx::kReceiverAnalytic, kSampleRateHz);
    rec.filter_delay = rx_filter.delaySamples();
    // Even the earliest control window has two pairs of history after both filter transients.
    const auto pad = static_cast<std::size_t>(kWidth - kEnds.back()) +
                     4 * phy::symbolSamples(kGeometry) +
                     2 * (tx_filter.delaySamples() + rec.filter_delay);
    std::vector<float> audio(2 * pad + job.samples.size(), 0.0F);
    std::ranges::copy(job.samples, std::span(audio).subspan(pad).begin());
    std::vector<dsp::Complex> sent(audio.size());
    tx_filter.process(audio, sent);
    const auto latency = channel(cell, random, sent, audio);
    rec.lead = static_cast<SampleTime>(pad);
    rec.audio_crc = wire::crc32c(
        {reinterpret_cast<const std::uint8_t*>(audio.data()), audio.size() * sizeof(float)});
    rec.first = static_cast<SampleTime>(pad) + static_cast<SampleTime>(job.frame_starts.front()) +
                static_cast<SampleTime>(tx_filter.delaySamples()) +
                static_cast<SampleTime>(latency);
    rec.analytic.resize(audio.size());
    rx_filter.process(audio, rec.analytic);
    return rec;
}

}  // namespace ultra::placement
