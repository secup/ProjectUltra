#include "app/radio_test.hpp"

#include <algorithm>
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
// Between two askings of whether it transmits: its relays may not have followed yet.
constexpr auto kAskAgain = std::chrono::milliseconds(50);
// Twice what a radio may take to answer that it receives, and read its frequency and mode.
constexpr auto kAnswers = std::chrono::seconds(4);

// In the sound card's place: it plays nothing, and its periods are this computer's clock.
class NoCard final : public Card {
   public:
    NoCard(const std::atomic<std::uint64_t>& edges, SampleTime longest)
        : edges_(edges), longest_(longest) {}
    bool start(std::string& /*error*/) override { return true; }
    void stop() override {}
    std::string fault() override { return {}; }
    std::uint64_t pttEdges() const override { return edges_; }
    std::uint64_t periods() const override {
        return static_cast<std::uint64_t>((Clock::now() - began_) / std::chrono::milliseconds(10));
    }
    SampleTime stallBound() const override { return longest_; }
    std::string captureName() const override { return {}; }
    std::string playbackName() const override { return {}; }

   private:
    const std::atomic<std::uint64_t>& edges_;
    SampleTime longest_;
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

// Reads the radio, after its release, until it is sure whether it receives: one that sticks says so
// no sooner than its second reading.
rig::RadioState settled(rig::Radio& radio, bool tells_ptt) {
    const auto until = Clock::now() + kAnswers;
    while (lookAt(radio) && tells_ptt) {
        const rig::RadioState now = radio.state();
        if (now.receives || !now.alarm.empty() || !now.error.empty() || Clock::now() >= until)
            break;
        std::this_thread::sleep_for(rig::kSettles);
    }
    return radio.state();
}

std::string whatItSays(const rig::RadioState& radio, bool tells_ptt) {
    if (!radio.alarm.empty()) return radio.alarm;
    if (!radio.error.empty()) return sentence(radio.error);
    std::string text = "It is";
    if (tells_ptt)
        text = radio.receives ? "It says that it receives"
                              : "It did not say for sure that it receives: watch it. It is";
    if (radio.frequency_hz) text += " on " + frequencyText(*radio.frequency_hz) + " MHz";
    if (!radio.mode.empty()) text += ", " + modeText(radio.mode);
    return text + ".";
}

// Holds a radio just keyed for its moment, and asks it meanwhile whether it transmits; its answers
// may take longer, and never past `until` with the release after them. No is taken for its word
// once it said so twice.
template <typename Over>
std::optional<bool> holdAndAsk(rig::Radio* cat, Clock::time_point until, Over over) {
    const auto enough = std::min(until, Clock::now() + kKeyed);
    std::optional<bool> says;
    for (int asked = 1; cat != nullptr && says != true; ++asked) {
        const std::optional<bool> told =
            cat->transmitsNow(std::chrono::floor<std::chrono::milliseconds>(until - Clock::now()));
        if (!told) break;
        says = told;
        const auto last = asked < 2 ? until : enough;
        if (waitUntil(std::min(last, Clock::now() + kAskAgain), over) || Clock::now() >= last)
            break;
    }
    (void)waitUntil(enough, over);
    return says;
}

std::string howItWent(const RadioPlan& plan, const Radio& radio, std::optional<bool> says) {
    const bool by_cat = plan.ptt.kind == audio::PttKind::Cat;
    std::string text =
        by_cat ? "The radio was keyed and released." : "The line was raised and dropped.";
    if (says == true)
        text += " The radio says it transmitted.";
    else if (says == false)
        text = std::string(by_cat ? "The radio took the command but"
                                  : "The line was raised, but the radio") +
               " says it did not transmit. The usual reasons: its USB SEND or PTT menu, its mode, "
               "or transmit inhibit.";
    else if (radio.tellsWhenKeyed())
        text += " It did not say in time whether it transmitted: watch the radio.";
    else
        text += " Only the radio shows whether it transmitted: watch the radio.";
    if (const std::optional<double> slowest = radio.slowestCommandMs())
        text += " The slower command took " + numberText(*slowest, 0) + " ms.";
    return text;
}

RadioTestResult run(Machine machine, RadioPlan plan, const std::atomic<bool>& cancelled) {
    std::atomic<std::uint64_t> edges{0};  // odd: the radio is to be keyed
    const SampleTime longest = machine.longest_radio_test;
    machine.open = [&edges, longest](const audio::SoundCardConfig&, audio::CardCallback&,
                                     std::string&) {
        return std::unique_ptr<Card>(std::make_unique<NoCard>(edges, longest));
    };
    plan.longest_key_down = longest;
    NoStation nobody;
    std::string error;
    const std::unique_ptr<Radio> radio = Radio::open(machine, {}, nobody, error);
    if (!radio->connect(machine, plan, [] { return rig::RadioUse::Free; }, {}, error))
        return {.text = sentence(error)};
    if (cancelled) return {.text = "The test was stopped before the radio was keyed."};
    edges = 1;
    const auto until = Clock::now() + std::chrono::milliseconds(longest / kSamplesPerMs);
    const auto over = [&] { return cancelled || !radio->fault().empty(); };
    const bool keyed = waitUntil(until, [&] { return radio->keyed() || over(); }) && radio->keyed();
    const std::optional<bool> says =
        keyed ? holdAndAsk(radio->tellsWhenKeyed() ? radio->cat() : nullptr, until, over)
              : std::nullopt;
    edges = 2;
    (void)waitUntil(Clock::now() + kAnswers, [&] { return !radio->keyed() || over(); });
    const std::string fault = radio->fault();
    RadioTestResult result;
    if (keyed && fault.empty()) {
        result.verdict = !radio->tellsWhenKeyed() || says == true ? RadioTestVerdict::Passed
                                                                  : RadioTestVerdict::Unsure;
        result.text = howItWent(plan, *radio, says);
    } else {
        result.text =
            sentence(fault.empty() ? "the radio took too long to answer, and was released" : fault);
    }
    if (rig::Radio* const cat = radio->cat(); cat != nullptr && plan.radio) {
        const rig::RadioModel* const model = rig::findRadioModel(plan.radio->model);
        const bool tells_ptt = model != nullptr && model->tells_ptt;
        const rig::RadioState now = settled(*cat, tells_ptt);
        if (now.frequency_hz || !now.alarm.empty() || !now.error.empty())
            result.text += " " + whatItSays(now, tells_ptt);
        if (tells_ptt && !now.receives && result.verdict == RadioTestVerdict::Passed)
            result.verdict = RadioTestVerdict::Unsure;
        result.alarm = now.alarm;
    }
    radio->stop();
    result.may_transmit = radio->mayTransmit() || !result.alarm.empty();
    if (result.may_transmit) result.verdict = RadioTestVerdict::Failed;
    return result;
}

}  // namespace

RadioTest::RadioTest(const Machine& machine, const RadioPlan& plan)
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
