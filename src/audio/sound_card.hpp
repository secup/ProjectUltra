#pragma once

// A real sound card: capture and playback at 48 kHz mono float, one callback per period on the
// card's own clock (SPEC: pull callbacks). The callback is the station's: it gets what the card
// recorded, fills what it plays and returns the PTT line. Built on miniaudio (SPEC, standard 17),
// which none of this interface shows.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base/sample_time.hpp"

namespace ultra::audio {

// The station's side of the card, called on the card's audio thread.
class CardCallback {
   public:
    virtual ~CardCallback() = default;
    virtual bool period(std::span<const float> heard, std::span<float> played) = 0;
};

struct CardDevices {
    std::vector<std::string> capture;  // names, the system default first
    std::vector<std::string> playback;
};

// Which of `names` the operator meant by `wanted` (not empty): the exact name, else the one name
// holding it; none, and `error` naming the candidates, when no name or several do.
std::optional<std::size_t> pickCardDevice(std::span<const std::string> names,
                                          const std::string& wanted, std::string& error);

// The devices the system offers; none, and `error`, when it cannot list them.
std::optional<CardDevices> listCardDevices(std::string& error);

struct SoundCardConfig {
    // A device's name, or a part of it no other device's name holds; empty: the system default.
    std::string capture;
    std::string playback;
    std::size_t period_samples = 480;
    std::uint32_t periods = 3;  // the card's buffering, each way
};

class SoundCard {
   public:
    // Opens capture and playback; none, and `error`, when either fails. The callback is called
    // from start() to stop(), every period with exactly period_samples samples each way.
    static std::unique_ptr<SoundCard> open(const SoundCardConfig& config, CardCallback& callback,
                                           std::string& error);
    ~SoundCard();
    SoundCard(const SoundCard&) = delete;
    SoundCard& operator=(const SoundCard&) = delete;

    bool start(std::string& error);
    void stop();

    // The devices opened, by name.
    std::string captureName() const;
    std::string playbackName() const;
    // The buffering each way, in samples: the card's own latency, a lower bound on the station's
    // (the driver and the radio add theirs).
    SampleTime bufferedSamples() const;
    // Periods the backend delivered at another size, zero-filled and never given to the station.
    std::uint64_t badPeriods() const;
    // The PTT line the station last returned (for a keying backend to follow).
    bool ptt() const;

    struct Impl;

   private:
    explicit SoundCard(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

}  // namespace ultra::audio
