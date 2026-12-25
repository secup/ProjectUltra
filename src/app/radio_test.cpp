#include "app/radio_test.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <span>
#include <thread>

#include "app/frequency.hpp"
#include "app/radio.hpp"
#include "app/words.hpp"
#include "rig/radio_models.hpp"

namespace ultra::app {

namespace {

using Clock = std::chrono::steady_clock;

constexpr auto kLook = std::chrono::milliseconds(5);
constexpr auto kKeyed = std::chrono::milliseconds(400);
// Twice what a radio may take to answer that it receives, and read its frequency and mode.
constexpr auto kAnswers = std::chrono::seconds(4);

// In the sound card's place: it plays nothing, and its periods are this computer's clock.
class NoCard final : public Card {
   public:
    explicit NoCard(const std::atomic<std::uint64_t>& edges) : edges_(edges) {}
    bool start(std::string& /*error*/) override { return true; }
    void stop() override {}
    std::string fault() override { return {}; }
    std::uint64_t pttEdges() const override { return edges_; }
    std::uint64_t periods() const override {
        return static_cast<std::uint64_t>((Clock::now() - began_) / std::chrono::milliseconds(10));
    }
    SampleTime stallBound() const override { return kLongestTest; }
    std::string captureName() const override { return {}; }
    std::string playbackName() const override { return {}; }

   private:
    const std::atomic<std::uint64_t>& edges_;
    Clock::time_point began_ = Clock::now();
};

class NoStation final : public audio::CardCallback {
    bool period(std::span<const float> /*heard*/, std::span<float> /*played*/) override {
        return false;
    }
};

template <typename Done>
bool waitUntil(Clock::time_point until, Done done) {
    while (!done()) {
        if (Clock::now() >= until) return false;
        std::this_thread::sleep_for(kLook);
    }
    return true;
}

// Reads the radio once more. False when it does not get to it.
bool lookAt(rig::Radio& radio) {
    const auto until = Clock::now() + kAnswers;
    return waitUntil(until, [&radio] { return radio.refresh(); }) &&
           waitUntil(until, [&radio] { return !radio.state().busy; });
}

std::string whatItSays(const rig::RadioState& radio, bool tells_ptt) {
    if (!radio.alarm.empty()) return radio.alarm;
    if (!radio.error.empty()) return sentence(radio.error);
    std::string text = tells_ptt ? "It says that it receives" : "It is";
    if (radio.frequency_hz) text += " on " + frequencyText(*radio.frequency_hz) + " MHz";
    if (!radio.mode.empty()) text += ", " + modeText(radio.mode);
    return text + ".";
}

std::string howItWent(const StationPlan& plan, const Radio& radio) {
    std::string text = "The radio was keyed and released.";
    if (plan.ptt.kind != audio::PttKind::Cat)
        text = "The line was raised and dropped. Only the radio shows whether it transmitted.";
    if (const std::optional<double> slowest = radio.slowestCommandMs())
        text += " The slower command took " + numberText(*slowest, 0) + " ms.";
    return text;
}

RadioTestResult run(Machine machine, StationPlan plan, const std::atomic<bool>& cancelled) {
    std::atomic<std::uint64_t> edges{0};  // odd: the radio is to be keyed
    machine.open = [&edges](const audio::SoundCardConfig&, audio::CardCallback&, std::string&) {
        return std::unique_ptr<Card>(std::make_unique<NoCard>(edges));
    };
    plan.longest_key_down = kLongestTest;
    NoStation nobody;
    std::string error;
    const std::unique_ptr<Radio> radio = Radio::open(machine, plan, nobody, error);
    if (!radio->connect(machine, plan, [] { return rig::RadioUse::Free; }, error))
        return {.text = sentence(error)};
    if (cancelled) return {.text = "The test was stopped before the radio was keyed."};
    edges = 1;
    const auto until = Clock::now() + std::chrono::milliseconds(kLongestTest / kSamplesPerMs);
    const auto over = [&] { return cancelled || !radio->fault().empty(); };
    const bool keyed = waitUntil(until, [&] { return radio->keyed() || over(); }) && radio->keyed();
    if (keyed) (void)waitUntil(std::min(until, Clock::now() + kKeyed), over);
    edges = 2;
    (void)waitUntil(Clock::now() + kAnswers, [&] { return !radio->keyed() || over(); });
    const std::string fault = radio->fault();
    RadioTestResult result;
    result.good = keyed && fault.empty();
    if (result.good)
        result.text = howItWent(plan, *radio);
    else
        result.text =
            sentence(fault.empty() ? "the radio took too long to answer, and was released" : fault);
    if (rig::Radio* const cat = radio->cat(); cat != nullptr && plan.radio) {
        // Twice: one answer that it transmits may still be of the moment before.
        if (lookAt(*cat) && !cat->state().alarm.empty()) (void)lookAt(*cat);
        const rig::RadioState says = cat->state();
        const rig::RadioModel* const model = rig::findRadioModel(plan.radio->model);
        if (says.frequency_hz || !says.alarm.empty() || !says.error.empty())
            result.text += " " + whatItSays(says, model != nullptr && model->tells_ptt);
        result.alarm = says.alarm;
    }
    radio->stop();
    result.may_transmit = radio->mayTransmit() || !result.alarm.empty();
    result.good = result.good && !result.may_transmit;
    return result;
}

}  // namespace

RadioTest::RadioTest(const Machine& machine, const StationPlan& plan)
    : running_(std::async(std::launch::async, [this, machine = machine, plan = plan] {
          return run(machine, plan, cancelled_);
      })) {}

RadioTest::~RadioTest() {
    cancel();
}

std::optional<RadioTestResult> RadioTest::result() {
    if (running_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return std::nullopt;
    return running_.get();
}

}  // namespace ultra::app
