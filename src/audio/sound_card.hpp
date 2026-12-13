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

// The card's periods to the station, on the audio thread: a period of any other length than the
// configured one is a gap the station's sample clock cannot see, so from the first, the station
// never hears again and the transmitter is unkeyed - a counted fault, never a bridged gap.
class CardPeriods {
   public:
    CardPeriods(CardCallback& callback, std::size_t period_samples)
        : callback_(callback), period_samples_(period_samples) {}

    // Fills `played` and returns the PTT.
    bool run(std::span<const float> heard, std::span<float> played);

    // Any thread: the malformed periods, counting every one after the first fault.
    std::uint64_t badPeriods() const { return bad_.load(std::memory_order_relaxed); }
    // Any thread: every period the card delivered, good or bad (CardWatchdog's progress).
    std::uint64_t delivered() const { return delivered_.load(std::memory_order_relaxed); }

    // Any thread: the card is gone (its backend said so, SoundCard::loss). From the next period on
    // the station is never called again: every period plays silence with the PTT low, so nothing
    // reaches a device the station did not open, even before the control thread looks.
    void lose() { lost_.store(true, std::memory_order_release); }

   private:
    CardCallback& callback_;
    std::size_t period_samples_;
    bool faulted_ = false;  // the audio thread's
    std::atomic<std::uint64_t> bad_{0};
    std::atomic<std::uint64_t> delivered_{0};
    std::atomic<bool> lost_{false};
};

// Why the card is gone, as its backend said: it stopped the device without our asking (a device
// unplugged or invalidated), or moved it to another device. Either breaks the station's sample
// clock: terminal, like a bad period. (SoundCard opens the devices by id, the system default
// included, and turns automatic routing off where the backend has it, so a reroute is not
// expected; were one reported, the station is cut off from the new device at once.)
enum class CardLoss : std::uint8_t { None, Stopped, Rerouted };

struct CardDevices {
    std::vector<std::string> capture;  // names, the system default first
    std::vector<std::string> playback;
};

// Which of `names` the operator meant by `wanted` (not empty): the one name equal to it, else the
// one name holding it; none, and `error` naming the candidates, when no name or several do (two
// devices may share a name).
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
    // Periods the station never got (CardPeriods): from the first delivered at another size, all.
    std::uint64_t badPeriods() const;
    // Every period delivered, for a CardWatchdog: a card that stops calling counts nothing bad.
    std::uint64_t periodsDelivered() const;
    // Any thread: the backend's own word that the card is gone (the first one said), the moment it
    // says it; None while it has said nothing. A stop() of ours is no loss.
    CardLoss loss() const;
    // The PTT line the station last returned (for a keying backend to follow).
    bool ptt() const;

    struct Impl;

   private:
    explicit SoundCard(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

}  // namespace ultra::audio
