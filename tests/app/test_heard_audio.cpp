// The station's audio on its way to a frontend: what the queue drops, what the level says, and
// that the station does not notice.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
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
    const auto hears = [](std::size_t) { return true; };
    HeardQueue queue(3);
    HeardTap tap(queue, 700);
    const std::vector<float> silence(700);
    tap.listen(700, hears);
    for (int k = 0; k < 5; ++k)
        tap.period(std::vector<float>(480, static_cast<float>(k)), std::span(silence).first(480));
    HeardBlock block;
    for (int k = 0; k < 3; ++k)
        CHECK(queue.tryPop(block) && block.samples.front() == static_cast<float>(k) &&
              block.after == (k == 0 ? After::NewInput : After::TheLastBlock));
    CHECK(!queue.tryPop(block));
    tap.period(std::vector<float>(700, 9.0F), silence);  // a longer period goes in two blocks
    CHECK(queue.tryPop(block) && block.after == After::Loss && block.count == 480);
    CHECK(queue.tryPop(block) && block.after == After::TheLastBlock && block.count == 220);
}

// A card opened while the queue is full of the last one's audio: the first block that finds room
// tells of it.
ULTRA_TEST(aNewInputIsToldOfThoughItsFirstAudioIsLost) {
    HeardQueue queue(1);
    const std::vector<float> period(480);
    HeardTap(queue, 480).period(period, period);
    HeardTap second(queue, 480);
    second.period(period, period);
    HeardBlock block;
    CHECK(queue.tryPop(block) && !queue.tryPop(block));
    second.period(period, period);
    CHECK(queue.tryPop(block) && block.after == After::NewInput);
}

ULTRA_TEST(aBlockEndsWhereTheRadioStopsOrStartsHearing) {
    HeardQueue queue(10);
    HeardTap tap(queue, 480);
    std::vector<float> period(480);
    for (std::size_t i = 0; i < period.size(); ++i)
        period[i] = static_cast<float>(i);
    tap.listen(480, [](std::size_t i) { return i < 100 || i >= 350; });
    tap.period(period, std::vector<float>(480));
    HeardBlock block;
    std::size_t first = 0;
    for (const std::size_t end : {100U, 350U, 480U}) {
        CHECK(queue.tryPop(block) && block.count == end - first);
        CHECK(block.sound == (end == 350 ? Sound::NotHeard : Sound::Received));
        CHECK(block.samples.front() == static_cast<float>(first));
        first = end;
    }
    CHECK(!queue.tryPop(block));
}

// What the station plays is shown as its own; the pauses in it, and the time until the radio hears
// again, as nobody's.
ULTRA_TEST(theAudioIsTheStationsOwnUntilTheRadioHearsAgain) {
    HeardQueue queue(10);
    HeardTap tap(queue, 480);
    const std::vector<float> heard(480, 0.1F);
    const std::vector<float> sound(480, -0.5F);
    const std::vector<float> silence(480);
    const auto period = [&](bool hears, const std::vector<float>& played) {
        tap.listen(480, [hears](std::size_t) { return hears; });
        tap.period(heard, played);
    };
    period(true, silence);
    period(false, silence);  // keyed, and waiting for the relay
    period(true, sound);     // its first, while the card still delivers what came before
    period(false, sound);
    period(false, silence);
    period(true, silence);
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
