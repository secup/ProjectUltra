#pragma once

// The operator's test of what keys the radio: up for a moment with no sound, and down again
// (docs/design/app.md, Keying). It takes the station's own path, so its line lets the radio go
// whatever fails, and there is no station and no sound card.

#include <atomic>
#include <cstdint>
#include <future>
#include <optional>
#include <string>

#include "app/card.hpp"
#include "app/operator_settings.hpp"
#include "base/sample_time.hpp"

namespace ultra::app {

// The longest the test asks for the radio to be keyed. The line cuts it there by itself.
inline constexpr SampleTime kLongestTest = samplesFromMs(900);

enum class RadioTestVerdict : std::uint8_t {
    Failed,
    Unsure,  // keyed and released, and the radio says that it did not transmit, or says nothing
    Passed,  // keyed and released, and nothing speaks against its having transmitted
};

struct RadioTestResult {
    std::string text;  // what happened and what the radio says of itself, in sentences
    RadioTestVerdict verdict = RadioTestVerdict::Failed;
    bool may_transmit = false;  // no release got through, or the radio says so
    std::string alarm{};        // in the radio's own words (rig::RadioState::alarm)
};

class RadioTest {
   public:
    // Begins at once, on a thread of its own: reaching a radio on CAT may take seconds. The plan's
    // keying is not VOX, which nothing but sound can key.
    RadioTest(const Machine& machine, const StationPlan& plan);
    ~RadioTest();  // cancel(), and waits for the release
    RadioTest(const RadioTest&) = delete;
    RadioTest& operator=(const RadioTest&) = delete;

    // The radio is not keyed any more, or let go: now, or once it has answered whether it
    // transmits.
    void cancel() { cancelled_ = true; }
    // What came of it, once; none while it runs.
    std::optional<RadioTestResult> result();

   private:
    std::atomic<bool> cancelled_{false};
    std::future<RadioTestResult> running_;  // destroyed first, and waits
};

}  // namespace ultra::app
