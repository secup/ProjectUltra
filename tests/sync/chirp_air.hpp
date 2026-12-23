#pragma once

// The detector's tests hear dual chirps and lone sweeps through a simulated path and receiver.

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync::test {

inline constexpr double kAmplitude = 0.5;
inline constexpr double kNoiseSigma = 0.01;
inline constexpr SampleTime kLead = 12345;

struct Air {
    double snr_db = 40.0;
    double cfo_hz = 0.0;
    std::optional<sim::FadingProfile> fading = std::nullopt;
    std::uint64_t seed = 1;
    ChirpOrder order = ChirpOrder::UpDown;
    const ChirpGeometry* geometry = &kWideChirp;
    // The quiet after the chirp: enough for the wideband detector to report it, or as long as a
    // slower one needs (its reportLag() past the chirp's start, plus one).
    SampleTime quiet_samples = static_cast<SampleTime>(2.0 * kSampleRateHz);
};

inline constexpr std::array<ChirpOrder, 2> kOrders{ChirpOrder::UpDown, ChirpOrder::DownUp};

// A dual chirp kLead samples into the stream, through a simulated path and receiver, then
// air.quiet_samples of quiet.
inline std::vector<float> received(const Air& air) {
    std::vector<std::complex<double>> analytic(static_cast<std::size_t>(kLead));
    const bool up_first = air.order == ChirpOrder::UpDown;
    for (const bool up : {up_first, !up_first}) {
        for (const dsp::Complex& sample : chirpSweep(*air.geometry, up))
            analytic.push_back(kAmplitude * std::complex<double>(sample));
        analytic.resize(analytic.size() +
                        static_cast<std::size_t>(samplesFromSeconds(air.geometry->gap_s)));
    }
    analytic.resize(analytic.size() + static_cast<std::size_t>(air.quiet_samples));
    const sim::Random random(air.seed);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(air.snr_db, kAmplitude, kNoiseSigma);
    path_config.fading = air.fading;
    path_config.dial_offset_hz = air.cfo_hz;
    sim::Path path(path_config, random);
    std::vector<float> audio(analytic.size());
    path.process(analytic, audio);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    return audio;
}

inline std::vector<ChirpDetection> detect(const std::vector<float>& audio,
                                          std::optional<SampleTime> max_report_lag = std::nullopt,
                                          const ChirpGeometry& geometry = kWideChirp) {
    ChirpDetector detector(geometry, 1.0, max_report_lag);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    return found;
}

// The report lag a 500 Hz short call sets: its signature's samples and the analytic allowance.
inline constexpr SampleTime kNarrowCallBound = 165'933;

// The report bounds a detector of `geometry` runs under: none, and the short call's where that is
// sooner than every rival allows (docs/design/sync.md).
inline std::vector<std::optional<SampleTime>> reportBounds(const ChirpGeometry& geometry) {
    if (&geometry == &kNarrowChirp) return {std::nullopt, kNarrowCallBound};
    return {std::nullopt};
}

inline double startOf(const ChirpDetection& detection) {
    return static_cast<double>(detection.start) + detection.start_fraction;
}

// One sweep spacing of a stream: a sweep (up or down, at `level` of kAmplitude, starting `shift`
// samples late) or nothing.
struct Slot {
    std::optional<bool> up;
    double level = 1.0;
    SampleTime shift = 0;
};

// Slots back to back from kLead, through a simulated path at `air`'s SNR and CFO, then quiet.
inline std::vector<float> slotsReceived(const std::vector<Slot>& slots, const Air& air) {
    const auto spacing = static_cast<std::size_t>(sweepSpacingSamples(kWideChirp));
    std::vector<std::complex<double>> analytic(static_cast<std::size_t>(kLead) +
                                               (slots.size() + 4) * spacing);
    for (std::size_t n = 0; n < slots.size(); ++n) {
        const std::optional<bool> up = slots[n].up;
        if (!up.has_value()) continue;
        std::size_t at = static_cast<std::size_t>(kLead + slots[n].shift) + n * spacing;
        for (const dsp::Complex& sample : chirpSweep(kWideChirp, up.value()))
            analytic[at++] = kAmplitude * slots[n].level * std::complex<double>(sample);
    }
    const sim::Random random(air.seed);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(air.snr_db, kAmplitude, kNoiseSigma);
    path_config.dial_offset_hz = air.cfo_hz;
    sim::Path path(path_config, random);
    std::vector<float> audio(analytic.size());
    path.process(analytic, audio);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    return audio;
}

}  // namespace ultra::sync::test
