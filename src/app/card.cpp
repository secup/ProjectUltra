#include "app/card.hpp"

#include <chrono>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "audio/card_watchdog.hpp"
#include "base/sample_time.hpp"

namespace ultra::app {

namespace {

using Clock = std::chrono::steady_clock;

// How often a frontend looks at least. A slower look sees the count moved, which is no stall.
constexpr SampleTime kPollSamples = samplesFromMs(50);
// A card's first period after start: backends start in tens of milliseconds; a card silent a whole
// second after its start is not working.
constexpr SampleTime kStartAllowance = samplesFromMs(1000);

class WatchedCard final : public Card {
   public:
    WatchedCard(std::unique_ptr<audio::SoundCard> card, std::size_t period_samples)
        : card_(std::move(card)), period_samples_(period_samples) {}

    bool start(std::string& error) override {
        if (!card_->start(error)) return false;
        started_ = Clock::now();
        watchdog_.emplace(kStartAllowance, stallBound());
        return true;
    }

    // The last look at a card that still runs: one we stopped has not stalled.
    void stop() override {
        lookForStall();
        watchdog_.reset();
        card_->stop();
    }

    std::string fault() override {
        lookForStall();
        if (card_->loss() == audio::CardLoss::Stopped)
            return "the sound card is gone (unplugged, or taken by another program)";
        if (card_->loss() == audio::CardLoss::Rerouted)
            return "the sound card was moved to another device";
        if (stalled_) return "the sound card stopped delivering audio";
        if (card_->badPeriods() != 0)
            return "the sound card delivered " + std::to_string(card_->badPeriods()) +
                   " bad periods";
        return {};
    }

    std::uint64_t pttEdges() const override { return card_->pttEdges(); }
    std::uint64_t periods() const override { return card_->periodsDelivered(); }
    SampleTime stallBound() const override {
        return audio::cardStallBound(period_samples_, card_->bufferedSamples(), kPollSamples);
    }
    std::string captureName() const override { return card_->captureName(); }
    std::string playbackName() const override { return card_->playbackName(); }

   private:
    void lookForStall() {
        if (!watchdog_ || stalled_) return;
        const std::chrono::duration<double> elapsed = Clock::now() - started_;
        stalled_ =
            watchdog_->stalled(card_->periodsDelivered(), samplesFromSeconds(elapsed.count()));
    }

    std::unique_ptr<audio::SoundCard> card_;
    std::size_t period_samples_;
    std::optional<audio::CardWatchdog> watchdog_;  // while it runs
    Clock::time_point started_;
    bool stalled_ = false;
};

}  // namespace

bool openedAsNamed(const audio::SoundCardConfig& named, const std::string& capture,
                   const std::string& playback, std::string& error) {
    const auto same = [&error](const std::string& wanted, const std::string& opened) {
        if (!wanted.empty() && wanted == opened) return true;
        error = "the sound device \"" + wanted + "\" was chosen, and \"" + opened + "\" opened";
        return false;
    };
    return same(named.capture, capture) && (named.capture_only || same(named.playback, playback));
}

std::optional<std::string> devicesText(std::string& error) {
    const std::optional<audio::CardDevices> devices = audio::listCardDevices(error);
    if (!devices) return std::nullopt;
    const auto listed = [](std::string heading, const std::vector<std::string>& names) {
        heading += ":\n";
        for (const std::string& name : names)
            heading += "  " + name + "\n";
        return heading;
    };
    const auto cards = [&listed](const char* direction, bool known, const auto& names) {
        return listed(std::string(direction) + (known ? " (the system's default first)" : ""),
                      names);
    };
    return cards("capture", devices->capture_default, devices->capture) +
           cards("playback", devices->playback_default, devices->playback) +
           listed("serial ports", audio::listSerialPorts());
}

Machine thisMachine() {
    return {
        .threading = engine::Threading::Threads,
        .open = [](const audio::SoundCardConfig& config, audio::CardCallback& callback,
                   std::string& error) -> std::unique_ptr<Card> {
            std::unique_ptr<audio::SoundCard> card =
                audio::SoundCard::open(config, callback, error);
            if (!card || !openedAsNamed(config, card->captureName(), card->playbackName(), error))
                return nullptr;
            return std::make_unique<WatchedCard>(std::move(card), config.period_samples);
        },
        .open_ptt = audio::openPtt,
        .seed = [] { return static_cast<std::uint64_t>(Clock::now().time_since_epoch().count()); }};
}

}  // namespace ultra::app
