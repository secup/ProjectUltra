#pragma once

// The channel server: every station's radio and sound card, and a path for every pair that hears
// each other, stepped together on the air's master sample clock. Deterministic per seed and as
// fast as the machine runs (docs/design/sim.md).
//
// Each sample: every card plays its station's audio and PTT line; keying decides what reaches the
// air and who is deaf; every sender's transmitter makes its analytic signal once; each receiver
// sums the paths that reach it, adds its noise floor, and its card hears the result.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "sim/card.hpp"
#include "sim/keying.hpp"
#include "sim/level_profile.hpp"
#include "sim/path.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"

namespace ultra::sim {

struct StationConfig {
    CardConfig card;
    KeyingConfig keying;
    TransmitterConfig transmitter;
    ReceiverConfig receiver;     // its noise_sigma must be above 0 for any pair into it
    double dial_error_hz = 0.0;  // how far this radio's dial sits above the true frequency
};

// One sender heard by one receiver. Pairs not listed do not hear each other.
struct PairConfig {
    std::size_t from = 0;
    std::size_t to = 0;
    double snr_db = 0.0;  // the sender's output PEP over the receiver's noise in 3 kHz
    std::optional<FadingProfile> fading = std::nullopt;
    // The pair's slow level change, added to snr_db over air time (t = 0 at the Air's first
    // sample, silence included, so paired runs on one profile see the same level at the same air
    // time). None: snr_db throughout.
    LevelProfile level = {};
};

// What the air did to one sender's signal on its way to one receiver: the truth that estimators
// are tested against.
struct LinkTruth {
    double snr_db;          // the sender's output PEP over the receiver's noise in 3 kHz, before
                            // the level profile: at air time t it is snr_db + level.dbAt(t)
    double dial_offset_hz;  // the receiver hears the sender this far up
    // The sender's software's k-th output sample (it plays its card's output buffer later) is
    // heard by the receiver's software at its k' = clock_ratio * k + offset_samples (the first
    // ray), both counted from each software's first period.
    double clock_ratio;
    double offset_samples;
    std::optional<FadingProfile> fading;
    LevelProfile level;
};

// Half-open intervals [begin, end) on the air's master clock. A call ending during
// a key-down sees the span through the last sample the simulator actually ran.
struct AirSpan {
    SampleTime begin;
    SampleTime end;
    bool operator==(const AirSpan&) const = default;
};

struct RadioActivity {
    std::vector<AirSpan> keyed;
    std::vector<AirSpan> on_air;  // audio gate open, including silence during VOX hang
    std::vector<AirSpan> receiver_deaf;
};

class Air {
   public:
    // clients[i] is station i's software; it must outlive the Air.
    Air(std::span<const StationConfig> stations, std::span<const PairConfig> pairs,
        std::span<CardClient* const> clients, std::uint64_t seed);
    ~Air();
    Air(const Air&) = delete;
    Air& operator=(const Air&) = delete;

    // Advances the air by `samples` master-clock samples.
    // Pass one activity log per station to append the radio states. Use the same
    // logs across advances to continue intervals that cross a block boundary.
    void run(SampleTime samples, std::span<RadioActivity> activity = {});

    SampleTime now() const { return now_; }

    // The true path from one station to another, for truth tests; nullptr if they don't hear
    // each other.
    const Path* path(std::size_t from, std::size_t to) const;

    const VirtualCard& card(std::size_t station) const;

    // The truth of a pair that hears each other; the pair must be listed.
    LinkTruth truth(std::size_t from, std::size_t to) const;

   private:
    struct Station;
    struct Link {
        PairConfig pair;
        Path path;
    };

    const Link* link(std::size_t from, std::size_t to) const;

    void runBlock(std::size_t samples, std::span<RadioActivity> activity);

    std::vector<std::unique_ptr<Station>> stations_;
    std::vector<Link> links_;
    std::size_t block_;
    SampleTime now_ = 0;
};

}  // namespace ultra::sim
