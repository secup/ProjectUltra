#pragma once

// The receiver's tests send robust frames, as the shipped transmitter builds them (tx), over the
// simulated air: a radio, a path and a receiving radio whose sound card the receiver reads.

#include <algorithm>
#include <array>
#include <cmath>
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
#include "dsp/resampler.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"
#include "sync/chirp.hpp"
#include "sync/clock_tracker.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::rx::test {

inline constexpr double kPeak = 0.5;
inline constexpr double kNoiseSigma = 0.01;

// Independent wire-size pins for the receive fixtures. Spread carries 14 air bits in
// each block, and fec requires a whole number of bytes.
inline constexpr RobustShape kShortControl{.modulation = Modulation::Spread,
                                           .code = {.info_bits = 160, .air_bits = 672}};
inline constexpr RobustShape kLongControl{.modulation = Modulation::Spread,
                                          .code = {.info_bits = 320, .air_bits = 1344}};
inline constexpr std::array kControlShapes{kShortControl, kLongControl};
inline constexpr RobustShape kFullSlot{.modulation = Modulation::Spread,
                                       .code = {.info_bits = 480, .air_bits = 2240}};
inline constexpr RobustShape kHalfSlot{.modulation = Modulation::Spread,
                                       .code = {.info_bits = 480, .air_bits = 1120}};

// A lone frame on the wide chirp with independent, nominal clocks. Before the first clock
// measurement the search covers three lock sigmas and the entire drift range. The samples it
// needs past the last symbol precede decisionLag() (robust_receiver.hpp).
inline std::size_t firstReadTail(const RobustShape& shape) {
    const phy::RobustFrameRead read{
        .timing_span_samples = 3.0 * sync::kWideChirp.lock_spread_samples,
        .cfo_span_hz = sync::phantomBoundHz(sync::kWideChirp),
        .drift_span_ppm = sync::ClockTracker::kMaxPlausibleSlope * 1e6};
    const auto reader =
        phy::robustModem(Band::Wide, shape.modulation).make_reader(shape.code.air_bits);
    return static_cast<std::size_t>(std::ceil(reader->tailSamples(read)));
}

// An information block of random bytes, the same for the same seed.
inline std::vector<std::uint8_t> randomInfo(std::size_t bytes, std::uint64_t seed) {
    std::vector<std::uint8_t> info(bytes);
    for (std::uint8_t& b : info)
        b = static_cast<std::uint8_t>(splitmix64Next(seed) >> 56);
    return info;
}

// A transmission: frames, each after `gap_s` of silence; the sample each frame starts at, its shape
// and its block.
struct Transmission {
    std::vector<float> audio;
    std::vector<std::size_t> frame_starts;
    std::vector<std::vector<std::uint8_t>> infos;
    std::vector<RobustShape> shapes;
};

// `info` as a frame after gap_s seconds.
inline void appendBlock(Transmission& transmission, Modulation modulation, fec::CodeSpec code,
                        double gap_s, std::vector<std::uint8_t> info) {
    const fec::Codec codec(code);
    transmission.infos.push_back(std::move(info));
    transmission.shapes.push_back({.modulation = modulation, .code = code});
    std::vector<std::uint8_t> air(fec::airBytes(code));
    codec.encode(transmission.infos.back(), air);
    transmission.audio.resize(transmission.audio.size() +
                              static_cast<std::size_t>(gap_s * kSampleRateHz));
    transmission.frame_starts.push_back(transmission.audio.size());
    const std::vector<float> frame =
        tx::robustFrame(Band::Wide, modulation, air, code.air_bits, kPeak);
    transmission.audio.insert(transmission.audio.end(), frame.begin(), frame.end());
}

// A burst of `shape` after gap_s seconds, as tx sends it (tx::robustBurst): one dual chirp in
// `order` (its mark), then every block's frame back to back. Every member's start is the burst's
// chirp.
inline void appendMarkedBurst(Transmission& transmission, const rx::RobustShape& shape,
                              double gap_s, std::vector<std::vector<std::uint8_t>> infos,
                              const tx::RobustAnchor& anchor) {
    const Modulation modulation = shape.modulation;
    const fec::CodeSpec code = shape.code;
    const fec::Codec codec(code);
    transmission.audio.resize(transmission.audio.size() +
                              static_cast<std::size_t>(gap_s * kSampleRateHz));
    const std::size_t start = transmission.audio.size();
    std::vector<std::vector<std::uint8_t>> airs;
    for (std::vector<std::uint8_t>& info : infos) {
        airs.emplace_back(fec::airBytes(code));
        codec.encode(info, airs.back());
        transmission.frame_starts.push_back(start);
        transmission.shapes.push_back({.modulation = modulation, .code = code});
        transmission.infos.push_back(std::move(info));
    }
    const std::vector<float> burst =
        tx::robustBurst(modulation, airs, code.air_bits, kPeak, anchor);
    transmission.audio.insert(transmission.audio.end(), burst.begin(), burst.end());
}

inline void appendMarkedBurst(Transmission& transmission, const rx::RobustShape& shape,
                              double gap_s, std::vector<std::vector<std::uint8_t>> infos,
                              sync::ChirpOrder order) {
    appendMarkedBurst(transmission, shape, gap_s, std::move(infos),
                      tx::RobustAnchor{.band = Band::Wide, .order = order});
}

// The samples of one robust frame of `shape` (its symbols).
inline std::size_t memberSamples(const rx::RobustShape& shape) {
    return phy::robustSymbols(Band::Wide, shape.modulation, shape.code.air_bits) *
           phy::kRobustSymbolSamples;
}

// The sent samples of member k's frame of the first burst (its symbols, after the chirp and the
// members before it).
inline std::span<float> burstMember(Transmission& sent, std::size_t k,
                                    const rx::RobustShape& shape) {
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    return std::span(sent.audio)
        .subspan(sent.frame_starts[0] + chirp + k * memberSamples(shape), memberSamples(shape));
}

// The same burst under the plain chirp (UpDown).
inline void appendBurst(Transmission& transmission, Modulation modulation, fec::CodeSpec code,
                        double gap_s, std::vector<std::vector<std::uint8_t>> infos) {
    appendMarkedBurst(transmission, {.modulation = modulation, .code = code}, gap_s,
                      std::move(infos), sync::ChirpOrder::UpDown);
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
    // Sent samples [first, second) never reach the air: the radio unkeyed (a VOX attack) or the
    // path gone (a hard fade), after every filter of the transmitter.
    std::optional<std::pair<std::size_t, std::size_t>> unkeyed = std::nullopt;
};

// The same refused control copies across the join, epoch and withdrawal tests. At -16.5 dB
// the first short copy pairs with either later copy but stays below the release proof floor
// (M = 177, floor 202). At -17.5 dB the long frame needs all three receptions.
inline Transmission controlRetries(const RobustShape& shape, std::size_t copies) {
    Transmission sent;
    for (std::size_t copy = 0; copy < copies; ++copy)
        appendFrame(sent, shape.modulation, shape.code, 1.0, 500);
    return sent;
}

inline constexpr Air kWeakShortAir{.snr_db = -16.5, .seed = 1};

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
    if (air.unkeyed) {
        const std::size_t latency = transmitter.latencySamples();
        std::fill(sent.begin() + static_cast<std::ptrdiff_t>(air.unkeyed->first + latency),
                  sent.begin() + static_cast<std::ptrdiff_t>(air.unkeyed->second + latency), 0.0);
    }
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

// What a receiving card `ppm` fast records.
inline std::vector<float> throughCard(const std::vector<float>& audio, double ppm) {
    dsp::Resampler card({.passband_hz = 3000.0, .error_db = 60.0}, kSampleRateHz,
                        1.0 / (1.0 + ppm * 1e-6));
    std::vector<float> out;
    card.process(audio, out);
    return out;
}

// The acceptance of a test: the block is one of `infos` (which must outlive the receiver).
inline rx::Acceptance sentBlocks(const std::vector<std::vector<std::uint8_t>>& infos) {
    return [&infos](std::span<const std::uint8_t> info, const fec::CodeSpec&) {
        return std::any_of(infos.begin(), infos.end(), [&](const std::vector<std::uint8_t>& sent) {
            return std::equal(info.begin(), info.end(), sent.begin(), sent.end());
        });
    };
}

// How a receiver's decodes match the frames sent. A decode counts for at most one frame, and only
// as that frame: at its chirp (within half a symbol; a frame read further off decodes nothing), as
// its shape, with its exact bytes. A decode joined from several receptions counts apart from the
// frames decoded alone; one that matches no frame not yet counted is unmatched.
struct Score {
    std::size_t decoded = 0;
    std::size_t joined = 0;
    std::size_t unmatched = 0;
};

inline Score score(const Transmission& sent, std::size_t delay, std::span<const RxEvent> events) {
    Score score;
    std::vector<bool> counted(sent.infos.size(), false);
    const auto matches = [&](const RxEvent& event, std::size_t frame) {
        const double start = static_cast<double>(sent.frame_starts[frame] + delay);
        return !counted[frame] &&
               std::abs(static_cast<double>(event.evidence.start) - start) <=
                   0.5 * static_cast<double>(phy::kRobustSymbolSamples) &&
               event.modulation == sent.shapes[frame].modulation &&
               event.code == sent.shapes[frame].code && event.info == sent.infos[frame];
    };
    for (const RxEvent& event : events) {
        if (event.kind != RxEventKind::FrameDecoded) continue;
        std::size_t frame = 0;
        while (frame < sent.infos.size() && !matches(event, frame))
            ++frame;
        if (frame == sent.infos.size()) {
            ++score.unmatched;
            continue;
        }
        counted[frame] = true;
        ++(event.copies > 1 ? score.joined : score.decoded);
    }
    return score;
}

}  // namespace ultra::rx::test
