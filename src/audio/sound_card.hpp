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
        : callback_(callback), period_samples_(period_samples), unplayed_(period_samples) {}

    // Fills `played` and returns the PTT.
    bool run(std::span<const float> heard, std::span<float> played);
    // A card opened for capture alone: what the station fills goes nowhere, and it keys nothing.
    void listen(std::span<const float> heard) { (void)run(heard, unplayed_); }

    // Any thread: the malformed periods, counting every one after the first fault.
    std::uint64_t badPeriods() const { return bad_.load(std::memory_order_relaxed); }
    // Any thread: every period the card delivered, good or bad (CardWatchdog's progress).
    std::uint64_t delivered() const { return delivered_.load(std::memory_order_relaxed); }

    // Any thread: the card is gone (its backend said so, SoundCard::loss). A period that sees it,
    // before or after the station renders, is silence with the PTT low, and the station is never
    // called again, even before the control thread looks. The limits: a loss notified after a
    // period's last check leaves that period's audio; what the backend already queued or replays
    // without calling us (a fixed- period adapter), the output latency and a VOX hang are not ours
    // to recall; and a backend may report a reroute after it, or never. A loss ends the run: its
    // sample clock is not reused.
    void lose() { lost_.store(true, std::memory_order_release); }

   private:
    CardCallback& callback_;
    std::size_t period_samples_;
    std::vector<float> unplayed_;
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
    std::vector<std::string> capture;  // names, the system default first when it is known
    std::vector<std::string> playback;
    bool capture_default = false;  // the first capture name is the system default
    bool playback_default = false;
};

// The one of `names` equal to `name`; none, and `error`, when no name or several are (two devices
// may share a name). What SoundCard::open goes by.
std::optional<std::size_t> cardDeviceNamed(std::span<const std::string> names,
                                           const std::string& name, std::string& error);

// Which of `names` the operator meant by `wanted` (not empty), as typed: the one name equal to it,
// else the one name holding it; none, and `error` naming the candidates, when no name or several
// do. A typed name is resolved once, before it is kept: the part that names one device today may
// name another once a card is unplugged.
std::optional<std::size_t> pickCardDevice(std::span<const std::string> names,
                                          const std::string& wanted, std::string& error);

// How a direction the operator did not name opens (SoundCard::open): by an id - the backend's
// default by id (`resolved_id`, listed or not), else the enumerator's lone flag (`lone_flag`) -;
// else with no id, the backend's default at open, where nothing then moves it
// (`null_follows_default` false: WASAPI with its routing off, ALSA); else refused, where a null id
// would follow the system default afterwards (CoreAudio tracks the whole duplex device if either
// id is null; PulseAudio moves an unpinned stream): the operator names the device.
enum class DefaultOpen : std::uint8_t { ById, BackendDefault, Refused };
DefaultOpen defaultOpen(bool resolved_id, bool lone_flag, bool null_follows_default);

// The backend's answer for a direction's default: whether it named one by id (`named`; ALSA names
// none, and a direction the operator named is never asked) and, if so, where it is listed (`at`;
// none when the list, taken before the question, lacks it: a device changed in between), and
// whether the enumerator's flags speak for this direction at all (`flags_trusted`; CoreAudio's do
// not: one record serves both directions of a duplex device, so its output default arrives flagged
// as an input too, miniaudio 34852-34880).
struct ResolvedDefault {
    bool named = false;
    std::optional<std::size_t> at;
    bool flags_trusted = true;
};

// Which listed device is a direction's default: the one the backend named, if listed; else, when
// the backend named none, the one the enumerator flags if it flags one alone and its flags are
// trusted. Nothing when it is unlisted, ambiguous or unknown (never a stale flag against a newer
// answer). It orders the listing; the device opens as defaultOpen says.
std::optional<std::size_t> soleDefault(const std::vector<bool>& flagged,
                                       const ResolvedDefault& resolved);

// The devices the system offers; none, and `error`, when it cannot list them.
std::optional<CardDevices> listCardDevices(std::string& error);

struct SoundCardConfig {
    // A device's whole name; empty: the system default.
    std::string capture;
    std::string playback;
    std::size_t period_samples = 480;
    std::uint32_t periods = 3;  // the card's buffering, each way
    // No playback device is opened: a station that only listens.
    bool capture_only = false;

    friend bool operator==(const SoundCardConfig&, const SoundCardConfig&) = default;
};

class SoundCard {
   public:
    // Opens capture and, unless capture_only, playback; none, and `error`, when either fails. The
    // callback is called from start() to stop(), every period with exactly period_samples samples
    // each way.
    static std::unique_ptr<SoundCard> open(const SoundCardConfig& config, CardCallback& callback,
                                           std::string& error);
    ~SoundCard();
    SoundCard(const SoundCard&) = delete;
    SoundCard& operator=(const SoundCard&) = delete;

    bool start(std::string& error);
    void stop();

    // The devices opened, by name.
    std::string captureName() const;
    std::string playbackName() const;  // empty with capture_only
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
    // The PTT line the station returns, for a keying backend to follow: how often it has risen or
    // fallen, so odd while it is up. A release as short as one period, over before the backend
    // looks again, still shows as two edges.
    std::uint64_t pttEdges() const;

    struct Impl;

   private:
    explicit SoundCard(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

}  // namespace ultra::audio
