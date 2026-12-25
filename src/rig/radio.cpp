#include "rig/radio.hpp"

#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "audio/ptt.hpp"
#include "base/sample_time.hpp"
#include "rig/hamlib_link.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_desk.hpp"
#include "rig/radio_models.hpp"

namespace ultra::rig {

namespace {

using Clock = std::chrono::steady_clock;
using Kind = RadioStep::Kind;

// What a new connection may have taken for the command to follow in the same turn, and to fail
// there; past it the command goes in the next, and both keep to audio::kLongestCommand.
constexpr std::chrono::milliseconds kConnectedInTime =
    std::chrono::milliseconds(audio::kLongestCommand / kSamplesPerMs) - kAnswer - kClosing;

RadioAnswer carryOut(HamlibLink& link, const RadioStep& step) {
    RadioAnswer got;
    const auto sent = Clock::now();
    switch (step.kind) {
        case Kind::Connect:
            got.done = link.open(kAnswerConnecting);
            break;
        case Kind::Release:
            got.done = link.key(false);
            break;
        case Kind::ReadPtt:
            got.transmitting = link.transmitting();
            got.done = got.transmitting.has_value();
            break;
        case Kind::ReadFrequency:
            got.frequency_hz = link.frequencyHz();
            got.done = got.frequency_hz.has_value();
            break;
        case Kind::ReadMode:
            got.mode = link.mode();
            got.done = got.mode.has_value();
            break;
        case Kind::SetFrequency:
            got.done = link.setFrequency(step.frequency_hz);
            break;
        case Kind::SetMode:
            got.done = link.setMode(step.mode);
            break;
    }
    got.answered = link.answered();
    got.connected = link.isOpen();
    got.error = link.error();
    got.took = Clock::now() - sent;
    return got;
}

std::string warningOf(const RadioConfig& config) {
    const RadioModel* model = findRadioModel(config.model);
    if (model == nullptr || !holdsRts(*model)) return {};
    return "The " + model->name +
           " uses RTS for its handshake, so RTS stays up: its menu must not key it by RTS.";
}

}  // namespace

class RadioSwitch : public audio::PttSwitch {
   public:
    RadioSwitch(std::shared_ptr<Radio> radio, std::unique_ptr<HamlibLink> link,
                std::unique_ptr<audio::PttSwitch> beside, bool keys)
        : radio_(std::move(radio)),
          link_(std::move(link)),
          beside_(std::move(beside)),
          keys_(keys) {}
    ~RadioSwitch() override { radio_->desk_->closed(); }
    RadioSwitch(const RadioSwitch&) = delete;
    RadioSwitch& operator=(const RadioSwitch&) = delete;

    bool set(bool keyed) override {
        if (!keys_) return !beside_ || beside_->set(keyed);
        const auto sent = Clock::now();
        const bool opened = !link_->isOpen() && link_->open(kAnswerConnecting);
        const bool done =
            link_->isOpen() && Clock::now() - sent < kConnectedInTime && link_->key(keyed);
        radio_->desk_->keyed({.keyed = keyed,
                              .done = done,
                              .connected = link_->isOpen(),
                              .opened = opened,
                              .error = done ? std::string() : link_->error()});
        return done;
    }

    void rest() override {
        if (const auto step = radio_->desk_->next(Clock::now())) {
            const RadioAnswer got = carryOut(*link_, *step);
            radio_->desk_->answer(*step, got, Clock::now());
        }
    }

   private:
    std::shared_ptr<Radio> radio_;
    std::unique_ptr<HamlibLink> link_;
    std::unique_ptr<audio::PttSwitch> beside_;
    bool keys_;
};

Radio::Radio(std::unique_ptr<RadioDesk> desk) : desk_(std::move(desk)) {}
Radio::~Radio() = default;

RadioState Radio::state() const {
    return desk_->state(Clock::now());
}

bool Radio::refresh() {
    return desk_->ask(
        {{.kind = Kind::ReadPtt}, {.kind = Kind::ReadFrequency}, {.kind = Kind::ReadMode}});
}

bool Radio::tune(std::optional<std::int64_t> frequency_hz, const std::string& mode) {
    std::deque<RadioStep> steps;
    if (frequency_hz) steps.push_back({.kind = Kind::SetFrequency, .frequency_hz = *frequency_hz});
    if (!mode.empty()) steps.push_back({.kind = Kind::SetMode, .mode = mode});
    steps.push_back({.kind = Kind::ReadFrequency});
    steps.push_back({.kind = Kind::ReadMode});
    return desk_->ask(std::move(steps));
}

bool Radio::readyToCall() {
    return desk_->holdForCall(Clock::now());
}

std::optional<OpenedRadio> Radio::open(const RadioConfig& config, std::function<RadioUse()> use,
                                       std::unique_ptr<audio::PttSwitch> beside,
                                       std::string& error) {
    std::unique_ptr<HamlibLink> link = HamlibLink::make(config, error);
    if (!link) return std::nullopt;
    const bool keys = config.keying != RadioKeying::Elsewhere;
    if (!link->open(kAnswerAtFirst) || (keys && !link->key(false))) {
        error = link->error();
        return std::nullopt;
    }
    const std::shared_ptr<Radio> radio(
        new Radio(std::make_unique<RadioDesk>(std::move(use), keys, warningOf(config))));
    radio->desk_->keyed({.done = true, .connected = true});
    const auto read = [&](Kind kind) {
        const RadioStep step{.kind = kind};
        if (link->isOpen()) radio->desk_->answer(step, carryOut(*link, step), Clock::now());
    };
    read(Kind::ReadPtt);
    read(Kind::ReadFrequency);
    read(Kind::ReadMode);
    std::this_thread::sleep_for(kSettles);
    read(Kind::ReadPtt);
    return OpenedRadio{
        radio, std::make_unique<RadioSwitch>(radio, std::move(link), std::move(beside), keys)};
}

}  // namespace ultra::rig
