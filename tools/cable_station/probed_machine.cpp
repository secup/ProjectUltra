#include "cable_station/probed_machine.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

#include "base/sample_time.hpp"

namespace ultra::cable {

namespace {

double milliseconds(std::chrono::steady_clock::duration time) {
    return std::chrono::duration<double, std::milli>(time).count();
}

// One thread writes.
void raise(std::atomic<double>& most, double value) {
    if (value > most.load(std::memory_order_relaxed)) most.store(value, std::memory_order_relaxed);
}

// The computer's card and the probe it calls, which goes after it.
class ProbedCard final : public app::Card {
   public:
    explicit ProbedCard(std::unique_ptr<Probe> probe) : probe_(std::move(probe)) {}
    bool open(const app::Machine& machine, const audio::SoundCardConfig& config,
              std::string& error) {
        card_ = machine.open(config, *probe_, error);
        return card_ != nullptr;
    }

    bool start(std::string& error) override { return card_->start(error); }
    void stop() override { card_->stop(); }
    std::string fault() override { return card_->fault(); }
    std::uint64_t pttEdges() const override { return card_->pttEdges(); }
    std::uint64_t periods() const override { return card_->periods(); }
    SampleTime stallBound() const override { return card_->stallBound(); }
    std::string captureName() const override { return card_->captureName(); }
    std::string playbackName() const override { return card_->playbackName(); }

   private:
    std::unique_ptr<Probe> probe_;
    std::unique_ptr<app::Card> card_;
};

}  // namespace

Probe::Probe(audio::CardCallback& station, CardTiming& timing,
             const std::optional<InputNoise>& noise, std::size_t period_samples)
    : station_(station), timing_(timing) {
    if (noise) {
        sigma_ = noise->sigma;
        random_.emplace(noise->seed);
        noisy_.resize(period_samples);
    }
    timing_.samples = 0;
    timing_.longest_gap_ms = 0.0;
    timing_.longest_station_ms = 0.0;
    timing_.behind_ms = 0.0;
    timing_.loudest = 0.0;
}

bool Probe::period(std::span<const float> heard, std::span<float> played) {
    const Clock::time_point begin = Clock::now();
    if (first_)
        raise(timing_.longest_gap_ms, milliseconds(begin - last_));
    else
        first_ = begin;
    last_ = begin;
    const double heard_ms = 1000.0 * secondsFromSamples(static_cast<SampleTime>(samples_));
    timing_.samples.store(samples_, std::memory_order_relaxed);
    timing_.behind_ms.store(milliseconds(begin - *first_) - heard_ms, std::memory_order_relaxed);
    samples_ += heard.size();
    for (const float sample : heard)
        raise(timing_.loudest, std::abs(static_cast<double>(sample)));
    // The card calls with whole periods only (audio::CardPeriods).
    if (random_ && heard.size() == noisy_.size()) {
        std::ranges::transform(heard, noisy_.begin(), [this](float sample) {
            return sample + static_cast<float>(sigma_ * random_->gaussian());
        });
        heard = noisy_;
    }
    const Clock::time_point handed = Clock::now();
    const bool keyed = station_.period(heard, played);
    raise(timing_.longest_station_ms, milliseconds(Clock::now() - handed));
    return keyed;
}

bool namesCables(const audio::SoundCardConfig& config, std::string& error) {
    const std::optional<audio::CardDevices> devices = audio::listCardDevices(error);
    if (!devices) return false;
    const auto is_cable = [](const std::string& wanted, const std::vector<std::string>& names) {
        return wanted.starts_with("BlackHole ") && std::ranges::count(names, wanted) == 1;
    };
    if (is_cable(config.capture, devices->capture) && is_cable(config.playback, devices->playback))
        return true;
    error = "only a virtual cable's whole name will do, and each only once on this computer";
    return false;
}

app::Machine probedMachine(CardTiming& timing, std::optional<InputNoise> noise) {
    app::Machine machine = app::thisMachine();
    machine.open = [plain = machine, &timing, noise](
                       const audio::SoundCardConfig& config, audio::CardCallback& station,
                       std::string& error) -> std::unique_ptr<app::Card> {
        if (!namesCables(config, error)) return nullptr;
        auto card = std::make_unique<ProbedCard>(
            std::make_unique<Probe>(station, timing, noise, config.period_samples));
        if (!card->open(plain, config, error)) return nullptr;
        return card;
    };
    return machine;
}

}  // namespace ultra::cable
