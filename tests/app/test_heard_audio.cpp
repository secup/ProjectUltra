// The station's audio on its way to a frontend: what the queue drops, what the level says, and
// that the station does not notice.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "app/input_level.hpp"
#include "check.hpp"
#include "heard_signals.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

struct Outcome {
    SampleTime ended = 0;
    std::vector<std::uint8_t> received;
    std::optional<double> snr_db;
    std::size_t taken = 0;
    bool transmitted = false;
};

// Takes all the audio there is: it must come in one piece.
void takeAll(StationController& station, Outcome& outcome) {
    HeardBlock block;
    while (station.takeHeard(block)) {
        CHECK(block.after == (outcome.taken == 0 ? After::NewInput : After::TheLastBlock));
        ++outcome.taken;
        outcome.transmitted = outcome.transmitted || block.sound == Sound::Sent;
    }
}

// What a call left at the called station, whose audio somebody takes or not.
Outcome callOutcome(bool look) {
    SimulatedStations on;
    std::string error;
    Outcome outcome;
    CHECK(on.a.sendText("W1AW", "good morning", error) && on.a.call("W1AW", error));
    CHECK(on.runUntil(300.0, [&] {
        if (look) takeAll(on.b, outcome);
        return on.a.log().entry(0).progress == Progress::Delivered;
    }));
    outcome.ended = on.air.now();
    outcome.snr_db = on.b.snapshot().call.snr_db;
    if (!on.b.log().entries().empty()) outcome.received = on.b.log().entry(0).bytes;
    return outcome;
}

}  // namespace

ULTRA_TEST(aFullQueueDropsAudioAndSaysSo) {
    HeardQueue queue(3);
    HeardTap tap(queue, 0);
    const std::vector<float> silence(700);
    for (int k = 0; k < 5; ++k)
        tap.period(std::vector<float>(480, static_cast<float>(k)), silence, false);
    HeardBlock block;
    for (int k = 0; k < 3; ++k)
        CHECK(queue.tryPop(block) && block.samples.front() == static_cast<float>(k) &&
              block.after == (k == 0 ? After::NewInput : After::TheLastBlock));
    CHECK(!queue.tryPop(block));
    tap.period(std::vector<float>(700, 9.0F), silence,
               false);  // a longer period goes in two blocks
    CHECK(queue.tryPop(block) && block.after == After::Loss && block.count == 480);
    CHECK(queue.tryPop(block) && block.after == After::TheLastBlock && block.count == 220);
}

// A card opened while the queue is full of the last one's audio: the first block that finds room
// tells of it.
ULTRA_TEST(aNewInputIsToldOfThoughItsFirstAudioIsLost) {
    HeardQueue queue(1);
    const std::vector<float> period(480);
    HeardTap(queue, 0).period(period, period, false);
    HeardTap second(queue, 0);
    second.period(period, period, false);
    HeardBlock block;
    CHECK(queue.tryPop(block) && !queue.tryPop(block));
    second.period(period, period, false);
    CHECK(queue.tryPop(block) && block.after == After::NewInput);
}

// What the station plays is shown as its own; the pauses in it, and the time until the radio hears
// again, as nobody's.
ULTRA_TEST(theAudioIsTheStationsOwnUntilTheRadioHearsAgain) {
    HeardQueue queue(10);
    HeardTap tap(queue, 960);
    const std::vector<float> heard(480, 0.1F);
    const std::vector<float> sound(480, -0.5F);
    const std::vector<float> silence(480);
    tap.period(heard, silence, false);
    tap.period(heard, silence, true);  // keyed, and waiting for the relay
    tap.period(heard, sound, true);
    tap.period(heard, sound, false);  // a VOX key-down's last period
    for (int k = 0; k < 2; ++k)
        tap.period(heard, silence, false);
    HeardBlock block;
    for (const Sound expected : {Sound::Received, Sound::NotHeard, Sound::Sent, Sound::Sent,
                                 Sound::NotHeard, Sound::Received}) {
        CHECK(queue.tryPop(block) && block.sound == expected);
        if (expected != Sound::NotHeard)
            CHECK(std::ranges::equal(block.audio(), expected == Sound::Sent ? sound : heard));
    }
}

// The same call twice, once with nobody taking the audio.
ULTRA_TEST(aStationNobodyLooksAtDoesTheSame) {
    const Outcome seen = callOutcome(true);
    const Outcome unseen = callOutcome(false);
    CHECK(seen.taken != 0 && seen.transmitted);
    CHECK(unseen.taken == 0 && !seen.received.empty());
    CHECK(seen.ended == unseen.ended && seen.received == unseen.received &&
          seen.snr_db == unseen.snr_db);
}

ULTRA_TEST(theLevelReportsClippingAndSilence) {
    InputLevel level;
    CHECK(!level.peakDb() && !level.clipping() && !level.silent());
    std::vector<float> audio(48'000);
    addTone(audio, 1000.0, 0.5);
    hear(level, audio);
    CHECK(level.peakDb().has_value());
    CHECK_NEAR(level.peakDb().value_or(0.0), -6.02, 0.05);
    CHECK(!level.clipping() && !level.silent());

    std::ranges::fill(audio, 0.0F);
    addTone(audio, 1000.0, 1.5);
    for (float& sample : audio)
        sample = std::clamp(sample, -1.0F, 32767.0F / 32768.0F);
    hear(level, audio, Sound::Sent);  // not the radio's doing
    hear(level, audio, Sound::NotHeard);
    CHECK(!level.clipping());
    CHECK_NEAR(level.peakDb().value_or(0.0), -6.02, 0.05);
    CHECK_NEAR(level.sentPeakDb().value_or(-99.0), 0.0, 0.01);
    hear(level, audio);
    CHECK(level.clipping());

    std::ranges::fill(audio, 0.0F);
    addTone(audio, 1000.0, 0.001);
    hear(level, audio);
    CHECK(level.clipping());  // long enough to be read
    hear(level, audio);
    CHECK(!level.clipping() && !level.silent());

    std::ranges::fill(audio, 0.0F);
    hear(level, audio);
    CHECK(level.silent());
}

}  // namespace ultra::app
