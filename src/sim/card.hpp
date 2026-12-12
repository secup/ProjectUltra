#pragma once

// A station's sound card on its own clock. The station's software sees what a real full-duplex
// card shows it: one callback per period, the period's input heard and its output to fill, and
// the PTT line it asserts. The air sees the card's audio on the air's master clock. Between the
// two the card resamples: a card whose clock runs clock_ppm fast takes 1 + clock_ppm * 1e-6 of
// its samples per air sample.
//
// The card buffers its input like a real one: the first periods hear zeros while the air fills
// the buffer, about two periods of latency in all. Its output is buffered too: what the client
// writes at card position p leaves for the radio output_latency_samples later (a real card's output
// buffer and its driver, 5-200 ms), silence with PTT off before the client's first period. PTT
// switches at period boundaries, as a PTT issued from a callback does, and stays with the audio of
// its period through the buffer and the resampler.

#include <cstddef>
#include <deque>
#include <span>
#include <vector>

#include "dsp/resampler.hpp"

namespace ultra::sim {

// The station's side of the card.
class CardClient {
   public:
    virtual ~CardClient() = default;

    // One period on the card's clock: `heard` is what the card recorded, `played` the client
    // fills. Returns whether the client asserts PTT for this period.
    virtual bool period(std::span<const float> heard, std::span<float> played) = 0;
};

// One air sample a card plays: the audio and the PTT line under it.
struct PlayedSample {
    float audio = 0.0f;
    bool ptt = false;
};

struct CardConfig {
    double clock_ppm = 0.0;
    std::size_t period_samples = 480;        // 10 ms: real callbacks run 5-20 ms
    std::size_t output_latency_samples = 0;  // card position -> the radio's input, card clock
};

class VirtualCard {
   public:
    VirtualCard(const CardConfig& config, CardClient& client);

    // The next played.size() air samples the card plays; runs the client's periods as they are
    // needed.
    void play(std::span<PlayedSample> played);

    // The next air samples the card hears.
    void hear(std::span<const float> audio);

    std::size_t periodsRun() const { return periods_; }

    // The input buffer's depth: heard sample j is the air's sample j - inputLatencySamples() on
    // the card's clock.
    std::size_t inputLatencySamples() const { return input_latency_; }

    // The output buffer's depth: the client's sample at card position p reaches the air at
    // p + outputLatencySamples() on the card's clock.
    std::size_t outputLatencySamples() const { return config_.output_latency_samples; }

    double clockPpm() const { return config_.clock_ppm; }

   private:
    void runPeriod();
    void emit(std::span<const float> card_audio);

    CardConfig config_;
    CardClient& client_;
    dsp::Resampler to_air_;
    dsp::Resampler from_air_;
    std::deque<float> heard_;          // card samples recorded, not yet given to the client
    std::deque<PlayedSample> played_;  // air samples played, not yet taken by the air
    std::vector<float> period_in_;
    std::vector<float> period_out_;
    std::vector<float> resampled_;
    std::size_t input_latency_;
    std::size_t periods_ = 0;
    // The PTT of each period whose audio the resampler has not finished, the first being period
    // first_open_period_; and the air samples it has played (the output buffer's silence first).
    std::deque<bool> open_ptt_;
    std::size_t first_open_period_ = 0;
    std::size_t air_played_ = 0;
};

// The resampler both directions of every card use: flat to 60 dB up to 4 kHz, above every band a
// radio's audio carries.
inline constexpr dsp::ResamplerDesign kCardResampler{.passband_hz = 4000.0, .error_db = 60.0};

}  // namespace ultra::sim
