// The first data rung on long and short calls (docs/design/session.md, The connect pick).
// Both stations start at the caller's forced rung, else the answerer's, else rate's pick
// on the request's chirp SNR. Every choice must be in the caller's offer.

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <variant>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/callsign_item.hpp"
#include "link/turns.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr double kWeak = -10.0;  // dB: the pick stays robust
constexpr double kClean = 30.0;  // dB: the pick reaches OFDM there

// A full rate that grows with the rung, as the engine's does over the catalog.
double fullRateOf(RungCode rung, SampleTime /*caller_deaf_after*/) {
    return static_cast<double>(rung.value);
}

CallSettings configured(const char* callsign, std::uint64_t seed, RungCode rung,
                        int short_attempts) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.data_rung = rung;
    settings.short_attempts = short_attempts;
    settings.full_rate = fullRateOf;
    return settings;
}

// The caller calling the answerer, each at its own configured rung. Built in place: a station is
// never moved.
struct Pair {
    Station a;
    Station b;
    explicit Pair(RungCode caller = kNoRung, RungCode answerer = kNoRung, int short_attempts = 0)
        : Pair(caller, configured("W1AW", 2, answerer, short_attempts), 0) {}

    Pair(RungCode caller, const CallSettings& answerer, std::size_t bytes)
        : a{CallControl(configured("VE2ABC", 1, caller, answerer.short_attempts)),
            wire::hashCallsign(callsignOf("VE2ABC"))},
          b{CallControl(answerer), wire::hashCallsign(callsignOf("W1AW"))} {
        b.control.takeCalls(true);
        CHECK(a.control.call(callsignOf("W1AW"), bytes));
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
    if (const auto* brief = std::get_if<wire::ShortConnectAck>(&ack.frame.body)) return brief->rung;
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
OnAir answerAt(Pair& pair, double snr_db, std::uint8_t mask = catalogWaveformMask(Band::Wide),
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

// Inspect frame 3 as transmitted before simulating a caller with a narrower offer.
OnAir shortAnswerAt(Pair& pair, RungCode caller, double snr_db,
                    std::uint8_t mask = catalogWaveformMask(Band::Wide)) {
    const OnAir sent = sendShortRequest(pair.a, pair.b).request;
    Heard heard = heardOf(sent);
    auto* request = std::get_if<wire::ShortConnect>(&heard.frame.body);
    if (!request) return {};
    CHECK(request->forced_rung == caller &&
          request->waveform_mask == catalogWaveformMask(Band::Wide));
    request->waveform_mask = mask;
    heard.channel_snr_db = snr_db;
    pair.b.control.heard(heard);
    const OnAir ack = pair.b.transmit(sent.end, pair.a.hash).value_or(OnAir{});
    CHECK(std::holds_alternative<wire::ShortConnectAck>(ack.frame.body));
    return ack;
}

// The same two stations on the same reading must start at the same rung, whichever
// handshake succeeds.
void checkPicks(RungCode caller, RungCode answerer, double snr_db, RungCode expected) {
    Pair full(caller, answerer);
    checkBothStartAt(full, answerAt(full, snr_db), expected);
    Pair brief(caller, answerer, 1);
    checkBothStartAt(brief, shortAnswerAt(brief, caller, snr_db), expected);
}

void checkReferencePick(int attempts, std::uint8_t mask) {
    auto settings = configured("W1AW", 2, kNoRung, attempts);
    const auto reference = expectedPick(kClean, mask);
    settings.delivery_cost = [=](RungCode rung, std::size_t bytes, link::PeerTiming,
                                 double) -> link::DeliveryCost {
        CHECK(maskHolds(mask, rung));
        CHECK(bytes == (attempts == 0 ? 1024 : 1024 + link::kCallsignItemBytes));
        if (isRobust(rung)) return {4, 1, rung == reference ? 10.0 : 1.0};
        return {1, 5, 10.0};
    };
    Pair pair(kNoRung, settings, 1024);
    auto ack =
        attempts == 0 ? answerAt(pair, kClean, mask) : shortAnswerAt(pair, kNoRung, kClean, mask);
    checkBothStartAt(pair, ack, reference);
}

}  // namespace

// Give a two-burst rung the lowest price, a one-burst rung the next. Only the latter can
// displace the goodput reference. The caller and answerer announce distinct deaf-afters.
ULTRA_TEST(bothCallsPriceThePromisedBytesOnTheCallersClock) {
    constexpr RungCode kSingle{5};
    constexpr RungCode kSeveral{4};
    for (const int attempts : {0, 1}) {
        auto settings = configured("W1AW", 2, kNoRung, attempts);
        settings.deaf_after = kDeafAfter + 1;
        const auto reference = expectedPick(kClean, catalogWaveformMask(Band::Wide));
        CHECK(reference != kSingle && reference != kSeveral);
        bool priced_reference = false;
        settings.delivery_cost = [&](RungCode rung, std::size_t bytes, link::PeerTiming timing,
                                     double loss) -> link::DeliveryCost {
            CHECK(bytes == (attempts == 0 ? 108 : 108 + link::kCallsignItemBytes));
            CHECK(timing.my_deaf_after == kDeafAfter);
            CHECK(timing.peer_deaf_after == announcedDeafAfter(kDeafAfter + 1));
            CHECK(loss == 1.0 - rate::connectOdds(kClean, rung).value_or(-1.0));
            if (rung == reference) priced_reference = true;
            if (rung == kSeveral) return {2, 1, 1.0};
            if (rung == kSingle) return {1, 5, 2.0};
            return {1, 5, 3.0};
        };
        Pair pair(kNoRung, settings, 108);
        auto ack = attempts == 0 ? answerAt(pair, kClean) : shortAnswerAt(pair, kNoRung, kClean);
        checkBothStartAt(pair, ack, kSingle);
        CHECK(priced_reference);
    }
}

ULTRA_TEST(sizingPreservesTheReferenceOnTiesOrWithoutASingleBurst) {
    for (const int attempts : {0, 1})
        for (const auto mask : {catalogWaveformMask(Band::Wide), robustWaveformMask()})
            checkReferencePick(attempts, mask);
}

ULTRA_TEST(anUnknownOrSaturatedCountOrAFixedRungNeverRunsTheSizeComparison) {
    auto settings = configured("W1AW", 2, kNoRung, 0);
    settings.delivery_cost = [](RungCode, std::size_t, link::PeerTiming, double) {
        CHECK(false);
        return link::DeliveryCost{};
    };
    const auto reference = expectedPick(kClean, catalogWaveformMask(Band::Wide));
    Pair unknown(kNoRung, settings, 0);
    checkBothStartAt(unknown, answerAt(unknown, kClean), reference);
    Pair saturated(kNoRung, settings, std::numeric_limits<std::uint16_t>::max());
    checkBothStartAt(saturated, answerAt(saturated, kClean), reference);
    Pair missing(kNoRung, settings, 72);
    checkBothStartAt(missing, answerAt(missing, kNoReading), kFirstDataRung);
    Pair forced(RungCode{2}, settings, 72);
    checkBothStartAt(forced, answerAt(forced, kClean), RungCode{2});
    settings.data_rung = RungCode{3};
    Pair fixed(kNoRung, settings, 72);
    checkBothStartAt(fixed, answerAt(fixed, kClean), RungCode{3});
    settings.data_rung = kNoRung;
    settings.short_attempts = 1;
    Pair just_saturated(kNoRung, settings,
                        std::numeric_limits<std::uint16_t>::max() - link::kCallsignItemBytes);
    checkBothStartAt(just_saturated, shortAnswerAt(just_saturated, kNoRung, kClean), reference);
}

ULTRA_TEST(aCheapButUnlikelyRungCannotWinOnAWeakReading) {
    const auto reference = expectedPick(kWeak, catalogWaveformMask(Band::Wide));
    const auto unlikely = kOfdmRungCodes.back();
    CHECK(reference != unlikely && rate::connectOdds(kWeak, unlikely).value_or(1.0) < 0.5);
    auto settings = configured("W1AW", 2, kNoRung, 1);
    settings.delivery_cost = [=](RungCode rung, std::size_t, link::PeerTiming,
                                 double) -> link::DeliveryCost {
        if (rung == unlikely) return {1, 5, 1.0};
        return {3, 1, 10.0};
    };
    Pair pair(kNoRung, settings, 108);
    checkBothStartAt(pair, shortAnswerAt(pair, kNoRung, kWeak), reference);
}

ULTRA_TEST(aShortCallPicksItsFirstRungAsTheLongCallDoes) {
    for (const double snr_db : {kWeak, 5.0, kClean}) {
        checkPicks(kNoRung, kNoRung, snr_db, expectedPick(snr_db, catalogWaveformMask(Band::Wide)));
    }
    CHECK(isRobust(expectedPick(kWeak, catalogWaveformMask(Band::Wide))));
    CHECK(isOfdm(expectedPick(kClean, catalogWaveformMask(Band::Wide))));  // the reading moved it
}

ULTRA_TEST(withoutAReadingTheAnswerNamesTheFirstDataRung) {
    Pair pair;
    checkBothStartAt(pair, answerAt(pair, kNoReading), kFirstDataRung);
}

// The caller's choice wins. The answerer's choice applies when the caller leaves the pick open.
ULTRA_TEST(aForcedRungIsNamedWhateverTheReading) {
    constexpr RungCode kRobust = kRobustRungCodes.front();
    constexpr RungCode kFast = kOfdmRungCodes.front();
    for (const double snr_db : {kWeak, kClean}) {
        checkPicks(kRobust, kFast, snr_db, kRobust);
        checkPicks(kFast, kRobust, snr_db, kFast);
        checkPicks(kRobust, kNoRung, snr_db, kRobust);
        checkPicks(kFast, kNoRung, snr_db, kFast);
        checkPicks(kNoRung, kFast, snr_db, kFast);
        checkPicks(kNoRung, kRobust, snr_db, kRobust);
    }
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

ULTRA_TEST(aShortAnswerHonoursTheOfferEvenWithAForcedRung) {
    constexpr RungCode kFast = kOfdmRungCodes.front();
    Pair pair(kFast, kNoRung, 1);
    const auto ack = shortAnswerAt(pair, kFast, kClean, robustWaveformMask());
    checkBothStartAt(pair, ack, expectedPick(kClean, robustWaveformMask()));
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

// At 500 Hz a caller offers no DQPSK, and an answerer names none even to a caller that does: not
// its forced rung, not a pick. An offer of DQPSK alone is no offer.
ULTRA_TEST(aNarrowCallNamesNoRungItsBandLacks) {
    constexpr RungCode kDqpsk{3};
    CallSettings answerer = configured("W1AW", 2, kNoRung, 0);
    CallSettings caller = configured("VE2ABC", 1, kNoRung, 0);
    answerer.band = caller.band = Band::Narrow;
    Station a{CallControl(caller), wire::hashCallsign(callsignOf("VE2ABC"))};
    CHECK(a.control.call(callsignOf("W1AW"), 0));
    const OnAir connect = a.transmit(0, wire::hashCallsign(callsignOf("W1AW"))).value_or(OnAir{});
    const auto* offer = std::get_if<wire::Connect>(&connect.frame.body);
    CHECK(offer != nullptr && !maskHolds(offer->waveform_mask, kDqpsk));
    if (offer == nullptr) return;
    CHECK(maskHolds(offer->waveform_mask, RungCode{1}) &&
          maskHolds(offer->waveform_mask, kOfdmRungCodes.front()));

    const auto answer_to = [&](std::uint8_t mask) {
        Station b{CallControl(answerer), wire::hashCallsign(callsignOf("W1AW"))};
        b.control.takeCalls(true);
        Heard heard = connectHeard(connect, kNoReading, mask);
        std::get<wire::Connect>(heard.frame.body).forced_rung = kDqpsk;
        b.control.heard(heard);
        return b.transmit(connect.end, a.hash);
    };
    const auto answered = answer_to(catalogWaveformMask(Band::Wide));
    CHECK(answered && namedRung(*answered) == RungCode{1});
    CHECK(!answer_to(waveformMaskOf(std::array{kDqpsk})));
}

ULTRA_TEST(aConnectOfferingNoRungIsNotAnswered) {
    Pair pair;
    const OnAir connect = pair.a.transmit(0, pair.b.hash).value_or(OnAir{});
    pair.b.control.heard(connectHeard(connect, kClean, 0));
    CHECK(!pair.b.transmit(connect.end, pair.a.hash).has_value());
    CHECK(pair.b.control.state() == CallState::Idle && !pair.b.control.takeSetup());
}

// A frame 3 with an empty offer leaves B waiting for a usable request: it still listens when A
// falls back on its selected rung, and its answer there identifies it.
ULTRA_TEST(aShortConnectOfferingNoRungPreservesIdentificationAndFallback) {
    constexpr RungCode kCaller = kOfdmRungCodes.front();
    Pair pair(kCaller, kFirstDataRung, 1);
    const OnAir sent = sendShortRequest(pair.a, pair.b).request;
    Heard empty = heardOf(sent);
    auto* request = std::get_if<wire::ShortConnect>(&empty.frame.body);
    CHECK(request && request->forced_rung == kCaller);
    if (!request) return;
    request->waveform_mask = 0;
    pair.b.control.heard(empty);
    CHECK(!pair.b.control.nextJob() && !pair.b.control.takeSetup());
    CHECK(pair.b.control.acceptanceCode() == kFrame3 && pair.b.control.peer() == wire::kNoStation);
    pair.b.control.advance(sent.end);
    const auto fallback = nextFrame(pair.a, sent.end, pair.b.hash);
    CHECK(fallback && fallback->decoded);
    if (!fallback) return;
    pair.b.control.advance(fallback->start);
    CHECK(pair.b.control.acceptanceCode() == kFrame3 && !pair.b.control.nextJob());
    CHECK(eventsOf(pair.b.control).empty());
    const auto* connect = std::get_if<wire::Connect>(&fallback->frame.body);
    CHECK(connect && connect->forced_rung == kCaller && fallback->frame.seq != sent.frame.seq);
    pair.b.control.heard(heardOf(*fallback));
    const OnAir ack = pair.b.transmit(fallback->end, pair.a.hash).value_or(OnAir{});
    checkBothStartAt(pair, ack, kCaller);
    CHECK(pair.a.control.peerIdentified() && pair.b.control.peerIdentified());
}

// The caller missed the answer and calls again, heard this time with no reading: the answer is
// the call's, the same frame, so its copies still combine.
ULTRA_TEST(aRepeatedAnswerRepeatsTheCallsRung) {
    Pair pair;
    OnAir connect;
    const OnAir lost = answerAt(pair, kClean, catalogWaveformMask(Band::Wide), &connect);
    const OnAir retry = nextFrame(pair.a, lost.end, pair.b.hash).value_or(OnAir{});
    CHECK(retry.decoded && retry.air == connect.air);
    pair.b.control.heard(connectHeard(retry, kNoReading, catalogWaveformMask(Band::Wide)));
    const OnAir ack = pair.b.transmit(retry.end, pair.a.hash).value_or(OnAir{});
    CHECK(ack.air == lost.air &&
          namedRung(ack) == expectedPick(kClean, catalogWaveformMask(Band::Wide)));
}

}  // namespace ultra::session
