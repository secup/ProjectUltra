// A station that listens before it transmits (docs/design/engine.md, Listening first), over an air
// with another station's Morse on it.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/frequency_watch.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/channel_sense.hpp"
#include "session/call_control.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;
using Kind = StationEventKind;
constexpr SampleTime kSecond = samplesFromMs(1'000);
constexpr SampleTime kLongest = 20 * kSecond;

StationSettings listening(StationSettings settings) {
    settings.listen_first = true;
    return settings;
}

StationSettings onBand(Band band, StationSettings settings) {
    settings.band = band;
    if (band == Band::Narrow) settings.data_rung = RungCode{5};  // 500 Hz has no rung 3
    return settings;
}

// Two stations, and Morse dots that both hear while `morse`.
struct Shared {
    Station a;
    Station b;
    Air air{0, 11, 22, kQuiet};
    bool morse = false;

    Shared(const StationSettings& of_a, const StationSettings& of_b) : a(of_a), b(of_b) {}

    void step() {
        a.capture(b, air.at, air.noise_a, air.level);
        b.capture(a, air.at, air.noise_b, air.level);
        for (std::size_t i = 0; morse && i < kPeriod; ++i) {
            const SampleTime t = air.at + static_cast<SampleTime>(i);
            constexpr SampleTime kDot = samplesFromMs(60);
            if (t / kDot % 2 != 0) continue;
            const double turns = static_cast<double>(t % kSecond) * 1'000.0 / kSampleRateHz;
            const double tone = 0.02 * std::sin(2.0 * std::numbers::pi * turns);
            a.heard[i] += static_cast<float>(tone);
            b.heard[i] += static_cast<float>(tone);
        }
        playCaptured(a, b, air);
    }

    void run(SampleTime samples) {
        for (const SampleTime end = air.at + samples; air.at < end;)
            step();
    }

    template <typename Done>
    bool until(SampleTime samples, Done done) {
        for (const SampleTime end = air.at + samples; air.at < end && !done();)
            step();
        return done();
    }
};

std::vector<SampleTime> starts(const Station& station) {
    std::vector<SampleTime> at;
    for (const auto& span : transmissions(station))
        at.push_back(span.first);
    return at;
}

session::CallFailure failureOf(const Station& station) {
    const auto failed = std::ranges::find(station.dials, Kind::CallFailed, &StationEvent::kind);
    return failed == station.dials.end() ? session::CallFailure::None : failed->call_failure;
}

FrequencyStatus frequencyOf(const Station& station) {
    return station.core.status().frequency.value_or(FrequencyStatus{});
}

}  // namespace

ULTRA_TEST(aCallWaitsUntilTheFrequencyIsClear) {
    const auto of_b = listening(settingsFor("W1AW", 2));
    Shared s(listening(settingsFor("K1ABC", 1)), of_b);
    s.morse = true;
    CHECK(s.a.core.call(of_b.callsign));
    s.run(10 * kSecond);
    CHECK(starts(s.a).empty() && s.a.core.status().call == session::CallState::Calling);
    CHECK(frequencyOf(s.a).reading.use == rx::ChannelUse::Busy);
    CHECK(frequencyOf(s.a).waiting_since.value_or(kLongest) < kSecond);
    CHECK(!frequencyOf(s.b).waiting_since);
    s.run(50 * kSecond);  // no bound was set
    CHECK(starts(s.a).empty() && !s.a.saw(Kind::CallFailed));
    const SampleTime over = s.air.at;
    s.morse = false;
    CHECK(s.until(30 * kSecond, [&] { return s.a.saw(Kind::Connected); }));
    CHECK(!frequencyOf(s.a).waiting_since);
    CHECK(starts(s.a).at(0) >= over + rx::ChannelSense::clearSamples(Band::Wide));
}

namespace {

// When A keys in a call B never answers, up to its callsign at the end.
std::vector<SampleTime> unansweredStarts(Band band, bool listens) {
    auto of_a = onBand(band, settingsFor("K1ABC", 1));
    of_a.short_attempts = 1;
    of_a.listen_first = listens;
    const auto of_b = onBand(band, settingsFor("W1AW", 2));
    Shared s(of_a, of_b);
    s.b.deaf_to_peer = true;
    s.run(rx::ChannelSense::clearSamples(band) + 2 * kSecond);
    CHECK(s.a.core.call(of_b.callsign));
    CHECK(s.until(400 * kSecond, [&] { return s.a.saw(Kind::CallFailed); }));
    CHECK(failureOf(s.a) == session::CallFailure::None);
    s.run(30 * kSecond);
    return starts(s.a);
}

}  // namespace

// A station that has been listening finds a free frequency free: it keys the whole series of an
// unanswered call, and its callsign at the end, when one that does not listen would.
ULTRA_TEST(aFreeFrequencyDelaysNothing) {
    for (const Band band : kBands) {
        const std::vector<SampleTime> keyed = unansweredStarts(band, false);
        CHECK(keyed.size() >= 3 && keyed == unansweredStarts(band, true));
    }
}

// No clear frequency in the longest wait: the call fails, says why, and keyed nothing. Digital
// silence is no clear frequency either, and is told apart, bound or no bound.
ULTRA_TEST(aCallThatNeverFindsItClearFails) {
    for (const bool silent : {false, true}) {
        const auto of_b = settingsFor("W1AW", 2);
        auto of_a = listening(settingsFor("K1ABC", 1));
        if (!silent) of_a.longest_wait = kLongest;
        const SampleTime ends = silent ? FrequencyWatch::kNoAudio : kLongest;
        Shared s(of_a, of_b);
        s.morse = !silent;
        if (silent) s.air.level = 0.0;
        CHECK(s.a.core.call(of_b.callsign));
        CHECK(!s.until(ends - kSecond, [&] { return s.a.saw(Kind::CallFailed); }));
        CHECK(s.until(2 * kSecond, [&] { return s.a.saw(Kind::CallFailed); }));
        CHECK(failureOf(s.a) ==
              (silent ? session::CallFailure::NoAudio : session::CallFailure::FrequencyBusy));
        s.run(10 * kSecond);
        CHECK(starts(s.a).empty() && !s.a.core.status().ident_owed);
    }
}

// A call taken back and another placed at once: the second has its whole wait before it.
ULTRA_TEST(aCallPlacedAnewWaitsItsOwnTime) {
    for (const bool silent : {false, true}) {
        const auto of_b = settingsFor("W1AW", 2);
        auto of_a = listening(settingsFor("K1ABC", 1));
        if (!silent) of_a.longest_wait = kLongest;
        const SampleTime ends = silent ? FrequencyWatch::kNoAudio : kLongest;
        Shared s(of_a, of_b);
        s.morse = !silent;
        if (silent) s.air.level = 0.0;
        CHECK(s.a.core.call(of_b.callsign, 11));
        s.run(ends - kSecond);
        const SampleTime again = s.air.at;
        CHECK(s.a.core.hangUp() && s.a.core.call(of_b.callsign, 12));
        s.run(kSecond);
        CHECK(frequencyOf(s.a).waiting_since.value_or(0) >= again);
        s.run(ends - 2 * kSecond);
        CHECK(!s.a.saw(Kind::CallFailed) && starts(s.a).empty());
        CHECK(s.until(2 * kSecond, [&] { return s.a.saw(Kind::CallFailed); }));
        CHECK(starts(s.a).empty());
    }
}

// The radio is tuned and the call follows at once: what was heard before does not let it key.
ULTRA_TEST(aCallBehindATuneListensAnew) {
    for (const bool told : {false, true}) {
        const auto of_b = listening(settingsFor("W1AW", 2));
        Shared s(listening(settingsFor("K1ABC", 1)), of_b);
        s.run(10 * kSecond);
        CHECK(frequencyOf(s.a).reading.use == rx::ChannelUse::Clear);
        const SampleTime tuned = s.air.at;
        if (told) CHECK(s.a.core.frequencyChanged());
        CHECK(s.a.core.call(of_b.callsign));
        s.step();
        CHECK((frequencyOf(s.a).reading.use == rx::ChannelUse::Unknown) == told);
        CHECK(s.until(30 * kSecond, [&] { return s.a.saw(Kind::Connected); }));
        const SampleTime waited = starts(s.a).at(0) - tuned;
        CHECK(told ? waited >= rx::ChannelSense::clearSamples(Band::Wide) : waited < kSecond);
    }
}

// Tuned to one in use: it waits for that one's end.
ULTRA_TEST(aTuneToAFrequencyInUseHoldsTheCall) {
    const auto of_b = listening(settingsFor("W1AW", 2));
    Shared s(listening(settingsFor("K1ABC", 1)), of_b);
    s.run(10 * kSecond);
    s.morse = true;
    CHECK(s.a.core.frequencyChanged() && s.a.core.call(of_b.callsign));
    s.run(20 * kSecond);
    CHECK(starts(s.a).empty() && frequencyOf(s.a).reading.use == rx::ChannelUse::Busy);
}

// The operator's word is for the call being placed, not for the next.
ULTRA_TEST(callAnywayIsForThisCall) {
    const auto of_b = settingsFor("W1AW", 2);
    Shared s(listening(settingsFor("K1ABC", 1)), of_b);
    s.morse = true;
    s.b.deaf_to_peer = true;
    CHECK(s.a.core.callAnyway());  // no call to be for
    s.run(kSecond);
    CHECK(s.a.core.call(of_b.callsign));
    s.run(4 * kSecond);
    CHECK(starts(s.a).empty() && s.a.core.callAnyway());
    s.run(kSecond);
    CHECK(starts(s.a).size() == 1);
    CHECK(s.until(200 * kSecond, [&] { return s.a.saw(Kind::CallFailed); }));
    CHECK(failureOf(s.a) == session::CallFailure::None && starts(s.a).size() >= 2);
    const std::size_t keyed = starts(s.a).size();
    CHECK(s.a.core.call(of_b.callsign, 2));
    s.run(10 * kSecond);
    CHECK(starts(s.a).size() == keyed);
}

ULTRA_TEST(aHangUpTakesAWaitingCallBack) {
    for (const bool stop : {false, true}) {
        const auto of_b = settingsFor("W1AW", 2);
        Shared s(listening(settingsFor("K1ABC", 1)), of_b);
        s.morse = true;
        CHECK(s.a.core.call(of_b.callsign));
        s.run(5 * kSecond);
        CHECK(stop ? s.a.core.abort() : s.a.core.hangUp());
        s.morse = false;
        s.run(20 * kSecond);
        CHECK(starts(s.a).empty() && s.a.core.status().call == session::CallState::Idle);
        CHECK(!frequencyOf(s.a).waiting_since && !s.a.core.status().ident_owed);
    }
}

namespace {

// When both key in a call with a file, others on the frequency from B's first frame on.
std::vector<SampleTime> callStarts(Band band, bool listens) {
    auto of_a = onBand(band, settingsFor("K1ABC", 1));
    auto of_b = onBand(band, settingsFor("W1AW", 2));
    of_a.listen_first = of_b.listen_first = listens;
    Shared s(of_a, of_b);
    s.run(rx::ChannelSense::clearSamples(band) + 2 * kSecond);
    CHECK(s.a.core.sendFile(fileOf(200, 5)) && s.a.core.call(of_b.callsign));
    CHECK(s.until(30 * kSecond, [&] { return s.b.sent > 0; }));
    s.morse = true;
    CHECK(s.until(120 * kSecond, [&] { return s.b.saw(Kind::Disconnected); }));
    CHECK(s.a.saw(Kind::FileSent));
    s.run(10 * kSecond);
    std::vector<SampleTime> keyed = starts(s.a);
    for (const SampleTime at : starts(s.b))
        keyed.push_back(at);
    return keyed;
}

}  // namespace

// Inside a call nothing waits, whatever else is on the frequency: the other end is waiting.
ULTRA_TEST(aCallThatIsUpNeverWaits) {
    for (const Band band : kBands)
        CHECK(callStarts(band, false) == callStarts(band, true));
}

namespace {

// A's call is given up as its first frame leaves the air, and Morse begins. A owes its callsign,
// waits for the callee's, which may have heard it, and then for the frequency.
struct Owed : Shared {
    explicit Owed(const StationSettings& of_b) : Shared(ofA(), of_b) {
        run(5 * kSecond);
        b.deaf_to_peer = true;
        CHECK(a.core.call(of_b.callsign));
        CHECK(until(10 * kSecond, [&] { return a.sent == 1; }));
        CHECK(a.core.hangUp());
        b.deaf_to_peer = false;
        morse = true;
        CHECK(until(60 * kSecond, [&] { return frequencyOf(a).waiting_since.has_value(); }));
        run(kSecond);
        CHECK(a.sent == 1 && a.core.status().ident_owed);
    }
    static StationSettings ofA() {
        auto settings = listening(settingsFor("K1ABC", 1));
        settings.short_attempts = 1;
        return settings;
    }
};

}  // namespace

// It waits a minute for a clear frequency, then stays owed until it is asked for.
ULTRA_TEST(aLoneIdentWaitsAndThenStaysOwed) {
    Owed s(settingsFor("W1AW", 2));
    s.run(55 * kSecond);
    CHECK(s.a.sent == 1 && frequencyOf(s.a).waiting_since);
    s.run(5 * kSecond);
    CHECK(s.a.sent == 1 && !frequencyOf(s.a).waiting_since && s.a.core.status().ident_owed);
    s.morse = false;
    s.run(20 * kSecond);
    CHECK(s.a.sent == 1 && s.a.core.sendOwedIdent());
    s.run(20 * kSecond);
    CHECK(s.a.sent == 2 && !s.a.core.status().ident_owed);
}

ULTRA_TEST(aLoneIdentGoesOnceTheFrequencyIsClear) {
    Owed s(settingsFor("W1AW", 2));
    s.morse = false;
    s.run(20 * kSecond);
    CHECK(s.a.sent == 2 && !s.a.core.status().ident_owed);
}

// A waiting Ident is in no answer's way.
ULTRA_TEST(aStationWaitingToIdentifyAnswersACall) {
    auto of_b = settingsFor("W1AW", 2);
    of_b.short_attempts = 1;
    Owed s(of_b);
    CHECK(s.b.core.call(callsignOf("K1ABC")));
    CHECK(s.until(30 * kSecond, [&] { return !s.b.connected.empty(); }));
    CHECK(s.a.saw(Kind::Connected) && s.b.connected.at(0).short_call);
}

}  // namespace ultra::engine
