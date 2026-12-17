// The long call's first data rung (docs/design/session.md, The connect pick): the answerer names
// the caller's forced rung, else its own, else rate's pick on the Connect's chirp channel SNR, in
// its ConnectAck, and both stations' setups start the call there. Without a reading the pick
// leaves the most robust rung offered; a caller whose answer names none keeps its own; a rung
// whose waveform the caller does not receive is never named, on any path, and a Connect offering
// no rung is not answered; a repeated answer repeats the call's rung.

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <variant>

#include "base/rung.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr double kNoReading = -std::numeric_limits<double>::infinity();
constexpr double kClean = 30.0;  // dB: the pick reaches OFDM there

// A full rate that grows with the rung, as the engine's does over the catalog.
double fullRateOf(RungCode rung, SampleTime /*caller_deaf_after*/) {
    return static_cast<double>(rung.value);
}

CallSettings configured(const char* callsign, std::uint64_t seed, RungCode rung) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.data_rung = rung;
    settings.full_rate = fullRateOf;
    return settings;
}

// The caller calling the answerer, each at its own configured rung. Built in place: a station is
// never moved.
struct Pair {
    Station a;
    Station b;
    explicit Pair(RungCode caller = kNoRung, RungCode answerer = kNoRung)
        : a{CallControl(configured("VE2ABC", 1, caller)), wire::hashCallsign(callsignOf("VE2ABC"))},
          b{CallControl(configured("W1AW", 2, answerer)), wire::hashCallsign(callsignOf("W1AW"))} {
        b.control.takeCalls(true);
        a.control.call(callsignOf("W1AW"));
    }
};

// rate's pick at `snr_db` over the rungs whose waveform `mask` holds.
RungCode expectedPick(double snr_db, std::uint8_t mask) {
    const rate::LadderRate full_rate = rate::ladderOf([mask](RungCode rung) {
        return maskHolds(mask, rung) ? fullRateOf(rung, kDeafAfter) : 0.0;
    });
    return rate::connectPick(snr_db, full_rate).value_or(kFirstDataRung);
}

RungCode namedRung(const OnAir& ack) {
    const auto* body = std::get_if<wire::ConnectAck>(&ack.frame.body);
    return body != nullptr ? body->rung : kNoRung;
}

RungCode firstRungOf(Station& station) {
    const std::optional<DataSetup> setup = station.control.takeSetup();
    return setup ? setup->first_rung : kNoRung;
}

// The caller's first Connect as the answerer hears it: at `snr_db`, its mask as `mask` says.
Heard connectHeard(const OnAir& connect, double snr_db, std::uint8_t mask) {
    Heard heard = heardOf(connect);
    heard.channel_snr_db = snr_db;
    std::get<wire::Connect>(heard.frame.body).waveform_mask = mask;
    return heard;
}

// The answer to the caller's first Connect, heard at `snr_db`.
OnAir answerAt(Pair& pair, double snr_db, std::uint8_t mask = catalogWaveformMask(),
               OnAir* connect = nullptr) {
    const OnAir sent = pair.a.transmit(0, pair.b.hash).value_or(OnAir{});
    pair.b.control.heard(connectHeard(sent, snr_db, mask));
    if (connect != nullptr) *connect = sent;
    return pair.b.transmit(sent.end, pair.a.hash).value_or(OnAir{});
}

// The answer named `rung` and both setups start there.
void checkBothStartAt(Pair& pair, const OnAir& ack, RungCode rung) {
    CHECK(ack.decoded && namedRung(ack) == rung);
    pair.a.control.heard(heardOf(ack));
    CHECK(firstRungOf(pair.a) == rung && firstRungOf(pair.b) == rung);
}

}  // namespace

ULTRA_TEST(theAnswerNamesTheConnectPickAndBothStartThere) {
    for (const double snr_db : {-10.0, 5.0, kClean}) {
        Pair pair;
        checkBothStartAt(pair, answerAt(pair, snr_db), expectedPick(snr_db, catalogWaveformMask()));
    }
    CHECK(isOfdm(expectedPick(kClean, catalogWaveformMask())));  // the reading moved it
}

ULTRA_TEST(withoutAReadingTheAnswerNamesTheFirstDataRung) {
    Pair pair;
    checkBothStartAt(pair, answerAt(pair, kNoReading), kFirstDataRung);
}

// The operator's rung: the caller's goes in its Connect and wins; the answerer's, when the caller
// leaves it the pick. Both whatever the reading.
ULTRA_TEST(aForcedRungIsNamedWhateverTheReading) {
    constexpr RungCode kCallers{3};
    constexpr RungCode kAnswerers{2};
    Pair both(kCallers, kAnswerers);
    checkBothStartAt(both, answerAt(both, kClean), kCallers);
    Pair answerer_only(kNoRung, kAnswerers);
    checkBothStartAt(answerer_only, answerAt(answerer_only, kClean), kAnswerers);
}

ULTRA_TEST(anAnswerNamingNoRungLeavesTheCallersOwn) {
    constexpr RungCode kCallers{2};
    Pair pair(kCallers);
    Heard heard = heardOf(answerAt(pair, kClean));
    std::get<wire::ConnectAck>(heard.frame.body).rung = kNoRung;
    pair.a.control.heard(heard);
    CHECK(pair.a.control.state() == CallState::Connected);
    CHECK(firstRungOf(pair.a) == kCallers);
}

// A caller that receives only the robust waveforms is answered on a robust rung, where the same
// reading picks OFDM for one that receives every waveform; a forced rung it does not receive is
// not obeyed either.
ULTRA_TEST(aRungTheCallerDoesNotReceiveIsNeverNamed) {
    Pair pair;
    const OnAir ack = answerAt(pair, kClean, robustWaveformMask());
    CHECK(isRobust(namedRung(ack)) && namedRung(ack) == expectedPick(kClean, robustWaveformMask()));
    Pair forced(kOfdmRungCodes.front());
    const OnAir refused = answerAt(forced, kClean, robustWaveformMask());
    CHECK(namedRung(refused) == expectedPick(kClean, robustWaveformMask()));
}

// The answerer's own fixed rung and the no-reading fallback are held to the offer too: the most
// robust rung the caller receives.
ULTRA_TEST(everyPathNamesARungTheCallerReceives) {
    Pair fixed_ofdm(kNoRung, kOfdmRungCodes.front());
    CHECK(namedRung(answerAt(fixed_ofdm, kClean, robustWaveformMask())) ==
          mostRobustHeld(robustWaveformMask()));
    constexpr std::array kDqpsk{RungCode{3}};
    Pair dqpsk_only;
    CHECK(namedRung(answerAt(dqpsk_only, kNoReading, waveformMaskOf(kDqpsk))) == RungCode{3});
}

ULTRA_TEST(aConnectOfferingNoRungIsNotAnswered) {
    Pair pair;
    const OnAir connect = pair.a.transmit(0, pair.b.hash).value_or(OnAir{});
    pair.b.control.heard(connectHeard(connect, kClean, 0));
    CHECK(!pair.b.transmit(connect.end, pair.a.hash).has_value());
    CHECK(pair.b.control.state() == CallState::Idle && !pair.b.control.takeSetup());
}

// The caller missed the answer and calls again, heard this time with no reading: the answer is
// the call's, the same frame, so its copies still combine.
ULTRA_TEST(aRepeatedAnswerRepeatsTheCallsRung) {
    Pair pair;
    OnAir connect;
    const OnAir lost = answerAt(pair, kClean, catalogWaveformMask(), &connect);
    const OnAir retry = nextFrame(pair.a, lost.end, pair.b.hash).value_or(OnAir{});
    CHECK(retry.decoded && retry.air == connect.air);
    pair.b.control.heard(connectHeard(retry, kNoReading, catalogWaveformMask()));
    const OnAir ack = pair.b.transmit(retry.end, pair.a.hash).value_or(OnAir{});
    CHECK(ack.air == lost.air && namedRung(ack) == expectedPick(kClean, catalogWaveformMask()));
}

}  // namespace ultra::session
