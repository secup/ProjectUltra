#include "rig/radio.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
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

// A keyed radio is not asked whether it transmits with less time for its answer.
constexpr std::chrono::milliseconds kWorthAsking{100};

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
    return "The " + model->name + " uses RTS for its handshake: turn off PTT by RTS in its menu.";
}

// Its reading, while it is keyed, is the radio's and not that of the line that keys it.
bool answersForItself(const RadioConfig& config) {
    const RadioModel* model = findRadioModel(config.model);
    return model != nullptr && model->tells_ptt && config.keying != RadioKeying::Rts &&
           config.keying != RadioKeying::Dtr;
}

}  // namespace

class RadioSwitch : public audio::PttSwitch {
   public:
    RadioSwitch(std::shared_ptr<Radio> radio, std::unique_ptr<audio::PttSwitch> beside, bool keys)
        : radio_(std::move(radio)), beside_(std::move(beside)), keys_(keys) {}
    ~RadioSwitch() override {
        const std::scoped_lock lock(radio_->link_mutex_);
        radio_->link_.reset();
        radio_->desk_->closed();
    }
    RadioSwitch(const RadioSwitch&) = delete;
    RadioSwitch& operator=(const RadioSwitch&) = delete;

    bool set(bool keyed) override {
        radio_->desk_->keying();
        if (!keys_) return !beside_ || beside_->set(keyed);
        const std::scoped_lock lock(radio_->link_mutex_);
        HamlibLink& link = *radio_->link_;
        const auto asked = Clock::now();
        const bool opened = !link.isOpen() && reopen(link, keyed);
        const auto sent = Clock::now();
        const bool done = link.isOpen() && sent - asked < kConnectedInTime && link.key(keyed);
        radio_->key_took_ = Clock::now() - sent;
        if (done) patience_ = kAnswerConnecting;
        radio_->desk_->keyed({.keyed = keyed,
                              .done = done,
                              .connected = link.isOpen(),
                              .opened = opened,
                              .error = done ? std::string() : link.error()});
        return done;
    }

    void rest() override {
        const std::scoped_lock lock(radio_->link_mutex_);
        if (const auto step = radio_->desk_->next(Clock::now())) {
            const RadioAnswer got = carryOut(*radio_->link_, *step);
            radio_->desk_->answer(*step, got, Clock::now());
        }
    }

   private:
    // A release waits longer at each connection that fails, up to what the first one was given: a
    // far end that slow has to get it all the same, and the warning stands meanwhile.
    bool reopen(HamlibLink& link, bool keyed) {
        const bool opened = link.open(keyed ? kAnswerConnecting : patience_);
        if (!opened && !keyed) patience_ = std::min(2 * patience_, kAnswerAtFirst);
        return opened;
    }

    std::shared_ptr<Radio> radio_;
    std::unique_ptr<audio::PttSwitch> beside_;
    bool keys_;
    std::chrono::milliseconds patience_ = kAnswerConnecting;
};

Radio::Radio(std::unique_ptr<RadioDesk> desk, std::unique_ptr<HamlibLink> link, bool tells_keyed)
    : desk_(std::move(desk)), tells_keyed_(tells_keyed), link_(std::move(link)) {}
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

// Its answer takes about what the key command's did. With less than twice that left it is not
// asked: on a network connection an answer given up costs the connection.
std::optional<bool> Radio::transmitsNow(std::chrono::milliseconds within) {
    const auto asked = Clock::now();
    const std::scoped_lock lock(link_mutex_);
    if (!tells_keyed_ || !link_ || !link_->isOpen()) return std::nullopt;
    const auto left = within - link_->recovery() - (Clock::now() - asked);
    const auto answer = std::min(kAnswer, std::chrono::floor<std::chrono::milliseconds>(left));
    if (answer < kWorthAsking || left < 2 * key_took_) return std::nullopt;
    return link_->transmitting(answer);
}

std::optional<OpenedRadio> Radio::open(const RadioConfig& config, std::function<RadioUse()> use,
                                       std::unique_ptr<audio::PttSwitch> beside,
                                       std::string& error) {
    return openAs(config, config.keying != RadioKeying::Elsewhere, std::move(use),
                  std::move(beside), error);
}

std::optional<OpenedRadio> Radio::openToRead(const RadioConfig& config, std::string& error) {
    return openAs(config, false, [] { return RadioUse::Free; }, nullptr, error);
}

// `keys`: the connection is what keys the radio, and releases it now.
std::optional<OpenedRadio> Radio::openAs(const RadioConfig& config, bool keys,
                                         std::function<RadioUse()> use,
                                         std::unique_ptr<audio::PttSwitch> beside,
                                         std::string& error) {
    std::unique_ptr<HamlibLink> link = HamlibLink::make(config, error);
    if (!link) return std::nullopt;
    if (!link->open(kAnswerAtFirst) || (keys && !link->key(false))) {
        error = link->error();
        return std::nullopt;
    }
    const std::shared_ptr<Radio> radio(
        new Radio(std::make_unique<RadioDesk>(std::move(use), keys, warningOf(config)),
                  std::move(link), answersForItself(config)));
    radio->desk_->keyed({.done = true, .connected = true});
    const auto read = [&](Kind kind) {
        const RadioStep step{.kind = kind};
        if (radio->link_->isOpen())
            radio->desk_->answer(step, carryOut(*radio->link_, step), Clock::now());
    };
    read(Kind::ReadPtt);
    read(Kind::ReadFrequency);
    read(Kind::ReadMode);
    std::this_thread::sleep_for(kSettles);
    read(Kind::ReadPtt);
    return OpenedRadio{radio, std::make_unique<RadioSwitch>(radio, std::move(beside), keys)};
}

}  // namespace ultra::rig
