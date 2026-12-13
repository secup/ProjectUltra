#pragma once

// A station's sound card on its own clock. The station's software sees what a real full-duplex
// card shows it: one callback per period, the period's input heard and its output to fill, and
// the PTT line it asserts. The air sees the card's audio on the air's master clock. Between the
// two the card resamples: a card whose clock runs clock_ppm fast takes 1 + clock_ppm * 1e-6 of
// its samples per air sample.
//
// The card runs period n's callback when its clock reaches card position n * period, and buffers
// its input like a real one: the first periods hear zeros while the air fills the buffer, about
// two periods of latency in all. Its output is buffered too: the audio period n's callback writes
// plays from n * period + output_latency_samples (a real card's output buffer and its driver,
// 5-200 ms), silence before. The PTT is not audio: a callback's PTT (a CAT command, an RTS line)
// leaves when the callback runs, so the line switches at n * period whatever the buffer holds,
// ahead of its audio by the buffer, and the radio adds its own command delay (sim/keying.hpp).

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
    std::size_t output_latency_samples = 0;  // the audio's buffer, card clock; not the PTT's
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

    // The output buffer's depth: the client's k-th output sample plays at card position
    // k + outputLatencySamples(); its period's PTT switched outputLatencySamples() before.
    std::size_t outputLatencySamples() const { return config_.output_latency_samples; }

    double clockPpm() const { return config_.clock_ppm; }

   private:
    void runPeriod();
    void resample(std::span<const float> card_audio);
    void stamp();

    CardConfig config_;
    CardClient& client_;
    dsp::Resampler to_air_;
    dsp::Resampler from_air_;
    std::deque<float> heard_;          // card samples recorded, not yet given to the client
    std::deque<float> unkeyed_;        // air samples resampled, their period's PTT not yet issued
    std::deque<PlayedSample> played_;  // air samples played, not yet taken by the air
    std::vector<float> period_in_;
    std::vector<float> period_out_;
    std::vector<float> resampled_;
    std::size_t input_latency_;
    std::size_t periods_ = 0;
    // The PTT each callback issued from first_ptt_period_ on, and the air samples stamped with it.
    std::deque<bool> ptt_;
    std::size_t first_ptt_period_ = 0;
    std::size_t air_stamped_ = 0;
};

// The resampler both directions of every card use: flat to 60 dB up to 4 kHz, above every band a
// radio's audio carries.
inline constexpr dsp::ResamplerDesign kCardResampler{.passband_hz = 4000.0, .error_db = 60.0};

}  // namespace ultra::sim
