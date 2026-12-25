#pragma once

// Is the frequency in use? What a station asks before it transmits unasked (docs/design/rx.md, Is
// the frequency in use). One per station, on the control thread. It hears other stations whatever
// they send, from their middle as well as from their start: every test but one compares the band
// with itself within 2.2 s, so neither a level nor a longer past is needed.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "rx/sense_change.hpp"
#include "rx/sense_level.hpp"
#include "rx/sense_lines.hpp"
#include "rx/sense_prefix.hpp"
#include "rx/sense_spectrum.hpp"
#include "rx/sense_sweep.hpp"
#include "rx/sense_voice.hpp"

namespace ultra::rx {

enum class ChannelUse : std::uint8_t {
    Unknown,  // not heard for long enough since the start or since this station transmitted
    Clear,
    Busy
};

// What the sensor heard, the first of these that holds: a line (CW, a carrier, tones, a voice's
// pitch), energy that comes and goes in part of the band (voice), a steady hump narrower than the
// band, this modem's own OFDM, spread signal or chirp, or a rise of the whole band.
enum class ChannelSignal : std::uint8_t { Line, Change, Hump, Ofdm, Spread, Chirp, Rise };

struct HeardSignal {
    ChannelSignal kind;
    // A line's or a hump's audio frequency, and its power over the noise in its bandwidth of a
    // spectrum's 35 Hz; none for the signals that fill the band.
    std::optional<double> frequency_hz;
    std::optional<double> over_noise_db;
};

struct ChannelReading {
    ChannelUse use = ChannelUse::Unknown;
    SampleTime clear_for = 0;           // heard samples since the last sign of a signal
    std::optional<HeardSignal> signal;  // what made it Busy
};

class ChannelSense {
   public:
    // The band this station would send in.
    explicit ChannelSense(Band band);

    // Received audio, in order. `heard`: the radio could hear during all of it
    // (StationCore::hears); audio of a time it could not is only counted.
    void push(std::span<const float> audio, bool heard);

    const ChannelReading& reading() const { return reading_; }

    // Heard samples after which Unknown ends.
    static SampleTime listeningSamples();

    // The `clear_for` a first transmission on `band` waits for: a voice reads clear in its pauses,
    // and a weak one between its louder words.
    static SampleTime clearSamples(Band band);

   private:
    // The variance over its squared mean that a steady signal's power may show: noise's in as many
    // bins, and what is allowed over it. `line`: in one bin, where a line takes its part off.
    struct SteadyLaw {
        double noise;
        double allowed;
        bool line;
    };

    // Bins or groups whose signal has been there, unbroken and steady, for a minute: the
    // receiver's own.
    struct Steady {
        std::size_t blocks = 0;  // in a row with the signal, up to a minute's
        std::size_t absent = 0;  // in a row without it
        double sum = 0.0;        // of its power over the band's median, and of the squares
        double squares = 0.0;
        double over = 0.0;   // the blocks' power over the noise, summed
        bool heard = false;  // in this run, over the threshold that makes the channel Busy
        bool own = false;

        void add(double level);  // one spectrum
        // One block: the power over the noise, and the threshold for Busy; at half of it the
        // signal is still there.
        void follow(double over_noise, double limit, const SteadyLaw& law);
    };

    void hop();
    void followSpectrum(std::span<const float, kSenseBins> power);
    void closeBlock();
    void senseLines();
    // Whether a bin holds a line of the receiver's own, or the skirt of one.
    bool ownLine(std::size_t bin) const;
    void senseChange();
    void senseHumps();
    void note(ChannelSignal kind, double strength, std::optional<std::size_t> bin = std::nullopt,
              double over_noise = 0.0);

    SenseBins sent_;
    SenseSpectrum spectrum_;
    SpectrumBlocks lines_;
    SweepSense sweeps_;
    ChipSense chips_;
    PrefixSense prefix_;
    ChangeSense change_;
    VoiceSense voice_;
    LevelSense level_;
    double block_limit_;
    double window_limit_;
    double hump_limit_;
    std::vector<Steady> steady_bins_;
    std::vector<Steady> steady_groups_;
    std::vector<float> past_;  // the band's bins: the window before the newest block, or scratch
    std::vector<float> groups_;
    std::vector<float> ordered_;
    std::vector<float> hop_;            // the hop being filled
    std::size_t frames_ = 0;            // spectra in the open block
    double strongest_ = 0.0;            // the found signal's strength; above 1
    std::optional<HeardSignal> found_;  // in the block being closed
    ChannelReading reading_;
};

}  // namespace ultra::rx
