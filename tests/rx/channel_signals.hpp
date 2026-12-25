#pragma once

// What else may be on the frequency: made-up transmissions of other modes and this modem's own, as
// audio at one peak envelope, and the receiver's AGC. No recording is used.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string_view>
#include <vector>

#include "ack_air.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "dsp/band_filter.hpp"
#include "dsp/fir.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/spread.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx::channel_test {

inline constexpr double kTau = 2.0 * std::numbers::pi;

inline std::size_t samplesOf(double seconds) {
    return static_cast<std::size_t>(seconds * kSampleRateHz);
}

// The audio as a transmitter's limiter leaves it: its peaks at PEP, `crest_db` over its mean.
inline std::vector<float> limited(std::vector<float> audio, double crest_db) {
    double power = 0.0;
    for (const float x : audio)
        power += static_cast<double>(x) * x;
    const double limit =
        std::sqrt(2.0 * power / static_cast<double>(audio.size())) * amplitudeRatioFromDb(crest_db);
    for (float& x : audio)
        x = static_cast<float>(std::clamp<double>(x / limit, -1.0, 1.0) * test::kPeak);
    return audio;
}

inline std::vector<float> filtered(const std::vector<float>& audio, double low, double high,
                                   double transition) {
    const auto taps = dsp::designBandFilter(
        {.low_hz = low, .high_hz = high, .transition_hz = transition, .stopband_db = 50.0});
    CHECK(taps.has_value());
    if (!taps) return audio;
    dsp::FftFir fir(std::vector<dsp::Complex>(taps->begin(), taps->end()));
    std::vector<float> out(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        out[n] = fir.step(audio[n]).real();
    return out;
}

inline std::vector<float> flatNoise(double seconds, std::uint64_t seed, double low, double high) {
    sim::Random random(seed);
    std::vector<float> audio(samplesOf(seconds));
    for (float& x : audio)
        x = static_cast<float>(random.gaussian());
    return limited(filtered(audio, low, high, 60.0), 8.0);
}

inline std::vector<float> carrier(double seconds, double hz) {
    std::vector<float> audio(samplesOf(seconds));
    for (std::size_t n = 0; n < audio.size(); ++n)
        audio[n] = static_cast<float>(test::kPeak *
                                      std::sin(kTau * hz * static_cast<double>(n) / kSampleRateHz));
    return audio;
}

// Random Morse at 20 words a minute (a dit of 60 ms), 5 ms edges.
inline std::vector<float> morse(double seconds, std::uint64_t seed, double hz) {
    sim::Random random(seed);
    const std::size_t dit = samplesOf(0.06);
    std::vector<float> key;
    const auto send = [&](bool down, std::size_t dits) {
        key.insert(key.end(), dits * dit, down ? 1.0F : 0.0F);
    };
    while (key.size() < samplesOf(seconds)) {
        const auto letters = 2 + random.next() % 6;
        for (std::uint64_t letter = 0; letter < letters; ++letter) {
            const auto marks = 1 + random.next() % 4;
            for (std::uint64_t mark = 0; mark < marks; ++mark) {
                send(true, random.next() % 2 == 0 ? 1 : 3);
                send(false, 1);
            }
            send(false, 2);
        }
        send(false, 4);
    }
    auto audio = carrier(seconds, hz);
    const double edge = 1.0 / static_cast<double>(samplesOf(0.005));
    double level = 0.0;
    for (std::size_t n = 0; n < audio.size(); ++n) {
        level = std::clamp(level + (key[n] > 0.0F ? edge : -edge), 0.0, 1.0);
        audio[n] *= static_cast<float>(level);
    }
    return audio;
}

// Continuous-phase keying of one of `count` tones, `spacing_hz` apart from `low_hz` up.
struct ToneKeying {
    double low_hz;
    double spacing_hz;
    std::size_t count;
    double baud;
};

inline std::vector<float> tones(double seconds, std::uint64_t seed, const ToneKeying& keying) {
    sim::Random random(seed);
    std::vector<float> audio(samplesOf(seconds));
    double phase = 0.0;
    double hz = keying.low_hz;
    double next = 0.0;
    for (std::size_t n = 0; n < audio.size(); ++n) {
        if (static_cast<double>(n) >= next) {
            hz = keying.low_hz +
                 keying.spacing_hz * static_cast<double>(random.next() % keying.count);
            next += kSampleRateHz / keying.baud;
        }
        phase += kTau * hz / kSampleRateHz;
        audio[n] = static_cast<float>(test::kPeak * std::sin(phase));
    }
    return audio;
}

// BPSK at 31.25 baud, its amplitude through zero at every reversal.
inline std::vector<float> psk31(double seconds, std::uint64_t seed, double hz) {
    sim::Random random(seed);
    auto audio = carrier(seconds, hz);
    const double symbol = kSampleRateHz / 31.25;
    double from = 1.0;
    double to = 1.0;
    std::size_t index = 0;
    for (std::size_t n = 0; n < audio.size(); ++n) {
        const double at = static_cast<double>(n) / symbol;
        if (at >= static_cast<double>(index)) {
            ++index;
            from = to;
            to = random.next() % 2 == 0 ? to : -to;
        }
        const double u = 0.5 - 0.5 * std::cos(std::numbers::pi * (at - std::floor(at)));
        audio[n] *= static_cast<float>(from + (to - from) * u);
    }
    return audio;
}

// A syllable: voiced (harmonics of a gliding pitch under three formants) or hiss.
struct Syllable {
    explicit Syllable(sim::Random& random)
        : length(samplesOf(0.15 + 0.2 * random.uniform())),
          voiced(random.uniform() < 0.67),
          pitch_hz(95.0 + 60.0 * random.uniform()),
          glide_hz(30.0 * (random.uniform() - 0.5)),
          formant_hz{300.0 + 500.0 * random.uniform(), 900.0 + 1200.0 * random.uniform(),
                     2300.0 + 400.0 * random.uniform()},
          loudness(0.4 + 0.6 * random.uniform()) {}

    double voice(double hz, double phase) const {
        double sum = 0.0;
        for (int h = 1; h * hz < 3000.0; ++h) {
            double gain = 0.0;
            for (std::size_t f = 0; f < formant_hz.size(); ++f) {
                const double off = (h * hz - formant_hz[f]) / 90.0;
                gain += std::pow(0.4, static_cast<double>(f)) / (1.0 + off * off);
            }
            sum += gain * std::cos(h * phase);
        }
        return sum;
    }

    std::size_t length;
    bool voiced;
    double pitch_hz;
    double glide_hz;
    std::array<double, 3> formant_hz;
    double loudness;
};

// Speech-like: four syllables a second, two in three voiced, a pause of 0.4 to 1 s every 2 to 4 s,
// through 300-2700 Hz. Limited 12 dB over its mean, pauses included, as a radio with little
// compression sends it.
inline std::vector<float> voice(double seconds, std::uint64_t seed) {
    sim::Random random(seed);
    std::vector<float> audio(samplesOf(seconds));
    double phase = 0.0;
    std::size_t n = 0;
    std::size_t phrase_end = samplesOf(2.0 + 2.0 * random.uniform());
    while (n < audio.size()) {
        if (n > phrase_end) {
            n += samplesOf(0.4 + 0.6 * random.uniform());
            phrase_end = n + samplesOf(2.0 + 2.0 * random.uniform());
            continue;
        }
        const Syllable syllable(random);
        for (std::size_t i = 0; i < syllable.length && n < audio.size(); ++i, ++n) {
            const double u = static_cast<double>(i) / static_cast<double>(syllable.length);
            const double hz = syllable.pitch_hz + syllable.glide_hz * u;
            phase += kTau * hz / kSampleRateHz;
            const double x = syllable.voiced ? syllable.voice(hz, phase) : 0.25 * random.gaussian();
            audio[n] = static_cast<float>(syllable.loudness * std::sin(std::numbers::pi * u) * x);
        }
    }
    return limited(filtered(audio, 300.0, 2700.0, 100.0), 12.0);
}

inline std::vector<float> spreadSignal(double seconds, std::uint64_t seed, Band band) {
    const auto& geometry = phy::spreadOf(band);
    const auto blocks = static_cast<std::size_t>(seconds * kSampleRateHz /
                                                 static_cast<double>(geometry.blockSamples()));
    const std::size_t bits = 8 * phy::kSpreadBlockAirBits * (blocks / 8 + 1);
    std::vector<float> audio;
    phy::spreadModulate(geometry, test::randomInfo(bits / 8, seed), bits, test::kPeak, audio);
    return audio;
}

// A long OFDM burst from the inside: its members alone.
inline std::vector<float> ofdmSignal(double seconds, Band band) {
    const auto burst =
        burst_test::render(phy::ofdmOf(band), sync::ChirpOrder::UpDown, band == Band::Wide ? 6 : 2);
    const auto from = static_cast<std::ptrdiff_t>(burst.boundaries.front());
    const auto to = static_cast<std::ptrdiff_t>(burst.boundaries.back());
    std::vector<float> audio(burst.audio.begin() + from, burst.audio.begin() + to);
    audio.resize(std::min(audio.size(), samplesOf(seconds)));
    return audio;
}

inline std::vector<float> ackSignal(std::uint64_t seed, Band band) {
    auto sent = test::ackAt(0, seed, band);
    const auto from = static_cast<std::ptrdiff_t>(sent.start);
    const auto length = static_cast<std::ptrdiff_t>(phy::ackSamples(test::kAckCode.air_bits, band));
    return {sent.audio.begin() + from, sent.audio.begin() + from + length};
}

enum class Mode : std::uint8_t {
    Carrier,
    Morse,
    Voice,
    Rtty,
    Psk31,
    EightTones,
    Hump500,
    FlatWide,
    Ack,
    Chirp,
    Spread,
    Ofdm
};
struct ModeRow {
    Mode mode;
    std::string_view name;
};
inline constexpr std::array kModes{ModeRow{Mode::Carrier, "carrier"},
                                   ModeRow{Mode::Morse, "CW 20 wpm"},
                                   ModeRow{Mode::Voice, "SSB voice"},
                                   ModeRow{Mode::Rtty, "RTTY 170 Hz"},
                                   ModeRow{Mode::Psk31, "PSK31"},
                                   ModeRow{Mode::EightTones, "8 tones, 50 Hz"},
                                   ModeRow{Mode::Hump500, "500 Hz digital"},
                                   ModeRow{Mode::FlatWide, "2.4 kHz digital"},
                                   ModeRow{Mode::Ack, "tone ACK"},
                                   ModeRow{Mode::Chirp, "our chirp"},
                                   ModeRow{Mode::Spread, "our spread"},
                                   ModeRow{Mode::Ofdm, "our OFDM"}};

// The signal of `mode` a station on `band` may meet, `seconds` long (an ACK or a chirp its own
// length), from its middle where it has one.
inline std::vector<float> signalOf(Mode mode, Band band, double seconds, std::uint64_t seed) {
    const double centre = band == Band::Wide ? 900.0 : 1450.0;
    switch (mode) {
        case Mode::Carrier:
            return carrier(seconds, centre + 7.0);
        case Mode::Morse:
            return morse(seconds, seed, centre + 7.0);
        case Mode::Voice:
            return voice(seconds, seed);
        case Mode::Rtty:
            return tones(seconds, seed,
                         {.low_hz = centre, .spacing_hz = 170.0, .count = 2, .baud = 45.45});
        case Mode::Psk31:
            return psk31(seconds, seed, centre);
        case Mode::EightTones:
            return tones(seconds, seed,
                         {.low_hz = centre, .spacing_hz = 6.25, .count = 8, .baud = 6.25});
        case Mode::Hump500:
            return flatNoise(seconds, seed, 1250.0, 1750.0);
        case Mode::FlatWide:
            return flatNoise(seconds, seed, 300.0, 2700.0);
        case Mode::Ack:
            return ackSignal(seed, band);
        case Mode::Chirp:
            return sync::dualChirp(sync::chirpOf(band), test::kPeak);
        case Mode::Spread:
            return spreadSignal(seconds, seed, band);
        case Mode::Ofdm:
            return ofdmSignal(seconds, band);
    }
    return {};
}

// A receiver's AGC on its audio: the gain falls within milliseconds when the output passes
// `ceiling` and creeps back over `release_s` once it is under.
inline void applyAgc(std::vector<float>& audio, double ceiling, double release_s) {
    const double attack = 1.0 - std::exp(-1.0 / (0.002 * kSampleRateHz));
    const double release = std::exp(1.0 / (release_s * kSampleRateHz));
    double gain = 1.0;
    for (float& x : audio) {
        const double out = std::abs(x) * gain;
        if (out > ceiling)
            gain += attack * (ceiling / std::abs(x) - gain);
        else
            gain = std::min(1.0, gain * release);
        x = static_cast<float>(x * gain);
    }
}

}  // namespace ultra::rx::channel_test
