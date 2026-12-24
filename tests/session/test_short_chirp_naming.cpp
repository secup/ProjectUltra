// The short call's chirp requests (wire.md, Chirp length requests): the station that will receive
// frame 3, frame 4 or the first DATA burst names its chirp from its reading of the peer, at what
// rate measured for that frame's shape; the sender keys it so, and every fallback goes Full.

#include <cstdint>
#include <optional>
#include <variant>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr double kStrongDb = 20.0;
// Below every point rate measured the short chirp at (rate::kShortChirpExtraMiss).
constexpr double kWeakDb = -9.0;

// A frame's airtime from its first sample to its end: what its chirp sets.
SampleTime frameSamples(const OnAir& air) {
    return air.first_end - air.start;
}

// The wideband chirps' difference: Full's 57,600 samples, Short's 18,144 (sync.md, Short chirps).
constexpr SampleTime kChirpSaved = 57'600 - 18'144;

// A short call whose signatures are read at `snr_db`, through frame 4.
ShortExchange shortCallAt(Station& a, Station& b, double snr_db) {
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    ShortExchange x = sendShortRequest(a, b, snr_db);
    Heard request = heardOf(x.request);
    request.channel_snr_db = snr_db;  // frame 3's chirp, read as the signatures were
    request.prior_bound_hz = kHeldPriorBoundHz;
    b.control.heard(request);
    x.accept = b.transmit(x.request.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(x.accept));
    return x;
}

// A short station whose first DATA burst on `rung` costs a 10 s turn when lost (the engine's
// first_burst_retry).
Station dataStation(const char* callsign, std::uint64_t seed, RungCode rung, bool priced = true) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = rung;
    if (priced)
        settings.first_burst_retry = [](Band, RungCode, SampleTime) { return SampleTime{480'000}; };
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

// Both ends' first DATA anchor after a short call at `snr_db`: the answerer's ShortConnectAck
// names it, and both setups carry it.
sync::ChirpLength firstChirpOf(Station& a, Station& b, double snr_db) {
    const ShortExchange x = shortCallAt(a, b, snr_db);
    const auto* ack = std::get_if<wire::ShortConnectAck>(&x.accept.frame.body);
    const auto at_a = a.control.takeSetup();
    const auto at_b = b.control.takeSetup();
    CHECK(ack && at_a && at_b && at_a->first_chirp == at_b->first_chirp);
    if (!ack || !at_a) return sync::ChirpLength::Full;
    CHECK(ack->data_short == (at_a->first_chirp == sync::ChirpLength::Short));
    return at_a->first_chirp;
}

}  // namespace

// The first DATA burst's anchor: Short on a strong frame 3 at every DATA rung, Full on a weak one
// (OFDM below 3 dB) or with no cost given. DQPSK's row pays at a 10 s retry from about -0.6 dB
// (rate's kDqpskDataExtraMiss): Full at -2.
ULTRA_TEST(theFirstDataAnchorIsNamedOnFrame3sReading) {
    const auto first = [](RungCode rung, double snr_db, bool priced = true) {
        Station a = dataStation("VE2ABC", 1, rung, priced);
        Station b = dataStation("W1AW", 2, rung, priced);
        return firstChirpOf(a, b, snr_db);
    };
    CHECK(first(RungCode{1}, kStrongDb) == sync::ChirpLength::Short);
    CHECK(first(RungCode{2}, kStrongDb) == sync::ChirpLength::Short);
    CHECK(first(RungCode{1}, kWeakDb) == sync::ChirpLength::Full);
    CHECK(first(RungCode{1}, kNoReading) == sync::ChirpLength::Full);
    CHECK(first(RungCode{3}, kStrongDb) == sync::ChirpLength::Short);
    CHECK(first(RungCode{3}, -2.0) == sync::ChirpLength::Full);
    CHECK(first(RungCode{5}, kStrongDb) == sync::ChirpLength::Short);
    CHECK(first(RungCode{5}, 2.0) == sync::ChirpLength::Full);
    CHECK(first(RungCode{1}, kStrongDb, false) == sync::ChirpLength::Full);
}

// A full Connect names no first anchor: its setup's is Full even on a strong path.
ULTRA_TEST(aFullConnectsFirstAnchorIsFull) {
    Station a = dataStation("VE2ABC", 1, RungCode{1});
    Station b = dataStation("W1AW", 2, RungCode{1});
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir request = sendShortRequest(a, b, kStrongDb).request;
    Heard frame3 = heardOf(request);
    frame3.channel_snr_db = kStrongDb;
    frame3.prior_bound_hz = kHeldPriorBoundHz;
    b.control.heard(frame3);
    const OnAir lost = b.transmit(request.end, a.hash).value_or(OnAir{});  // never heard by A
    const auto* ack = std::get_if<wire::ShortConnectAck>(&lost.frame.body);
    CHECK(ack && ack->data_short);
    const std::optional<OnAir> next = nextFrame(a, lost.end, b.hash);
    CHECK(next && std::holds_alternative<wire::Connect>(next->frame.body));
    if (!next) return;
    b.control.heard(heardOf(*next));
    const OnAir connect_ack = b.transmit(next->end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(connect_ack));
    std::optional<DataSetup> at_a;
    std::optional<DataSetup> at_b;
    while (const auto setup = a.control.takeSetup())
        at_a = setup;
    while (const auto setup = b.control.takeSetup())
        at_b = setup;
    CHECK(at_a && at_a->first_chirp == sync::ChirpLength::Full);
    CHECK(at_b && at_b->first_chirp == sync::ChirpLength::Full);
}

// Frames 3 and 4 go Short where the station that will receive them reads its peer well, and Full on
// a weak reading or none; the signatures before them are always Full.
ULTRA_TEST(frames3And4AreNamedOnTheReading) {
    for (const double snr_db : {kStrongDb, kWeakDb, kNoReading}) {
        const auto chirp = snr_db == kStrongDb ? sync::ChirpLength::Short : sync::ChirpLength::Full;
        const bool named = chirp == sync::ChirpLength::Short;
        Station a = shortStation("VE2ABC", 1);
        Station b = shortStation("W1AW", 2);
        const ShortExchange x = shortCallAt(a, b, snr_db);
        const auto answer = signatureOf(x.answer, wire::SignatureKind::Answer, b.hash, kFrame4);
        CHECK(answer && answer->signature.reply_short == named);
        CHECK(x.call.chirp == sync::ChirpLength::Full && x.answer.chirp == sync::ChirpLength::Full);
        CHECK(x.request.decoded && x.request.chirp == chirp);
        const auto* request = std::get_if<wire::ShortConnect>(&x.request.frame.body);
        CHECK(request && request->reply_short == named);
        CHECK(x.accept.decoded && x.accept.chirp == chirp);
        CHECK(a.control.state() == CallState::Connected);
        CHECK(a.control.acceptanceChirp() == sync::ChirpLength::Full);
        CHECK(b.control.acceptanceChirp() == sync::ChirpLength::Full);
    }
}

namespace {

// A short call whose answer and frame 3 carry the peer's Short requests as given (a peer whose
// rate has their row), each frame heard as sent.
ShortExchange askedCall(Station& a, Station& b, bool frame3_short, bool frame4_short) {
    ShortExchange x;
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    x.call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignature(b.control, x.call, wire::SignatureKind::Call, b.hash, kFrame3));
    x.answer = b.transmit(x.call.end, wire::kNoStation).value_or(OnAir{});
    a.control.advance(x.answer.start);
    auto answer = signatureOf(x.answer, wire::SignatureKind::Answer, b.hash, kFrame4);
    CHECK(answer.has_value());
    if (!answer) return x;
    answer->signature.reply_short = frame3_short;
    a.control.heardSignature(*answer);
    x.request = a.transmit(x.answer.end, b.hash).value_or(OnAir{});
    Heard request = heardOf(x.request);
    if (auto* body = std::get_if<wire::ShortConnect>(&request.frame.body))
        body->reply_short = frame4_short;
    b.control.heard(request);
    x.accept = b.transmit(x.request.end, a.hash).value_or(OnAir{});
    return x;
}

}  // namespace

// The peer's requests are kept on wideband: frames 3 and 4 go behind the Short chirp, the two
// chirps' difference shorter than at Full, and still decode and connect.
ULTRA_TEST(aPeersShortRequestsAreKeptOnWideband) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    const ShortExchange asked = askedCall(a, b, true, true);
    CHECK(asked.request.decoded && asked.request.chirp == sync::ChirpLength::Short);
    CHECK(asked.accept.decoded && asked.accept.chirp == sync::ChirpLength::Short);
    a.control.heard(heardOf(asked.accept));
    CHECK(a.control.state() == CallState::Connected && b.control.state() == CallState::Connected);
    Station full_a = shortStation("VE2ABC", 1);
    Station full_b = shortStation("W1AW", 2);
    const ShortExchange full = askedCall(full_a, full_b, false, false);
    CHECK(full.request.chirp == sync::ChirpLength::Full && full.accept.decoded);
    CHECK(frameSamples(asked.request) == frameSamples(full.request) - kChirpSaved);
    CHECK(frameSamples(asked.accept) == frameSamples(full.accept) - kChirpSaved);
}

// Frame 3 sent Short on request; frame 4 lost: the full Connect that follows goes Full.
ULTRA_TEST(theFullConnectAfterAShortAttemptGoesFull) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    const ShortExchange x = askedCall(a, b, true, false);  // frame 4 never heard by A
    CHECK(x.request.chirp == sync::ChirpLength::Short);
    CHECK(x.accept.decoded && x.accept.chirp == sync::ChirpLength::Full);
    const std::optional<OnAir> next = nextFrame(a, x.accept.end, b.hash);
    CHECK(next && std::holds_alternative<wire::Connect>(next->frame.body));
    CHECK(next && next->chirp == sync::ChirpLength::Full);
    CHECK(a.control.acceptanceChirp() == sync::ChirpLength::Full);
    if (!next) return;
    b.control.heard(heardOf(*next));
    const OnAir ack = b.transmit(next->end, a.hash).value_or(OnAir{});
    CHECK(ack.decoded && ack.chirp == sync::ChirpLength::Full);
}

// At 500 Hz a strong peer is named Short at the code measured there, Bits336, and Full at the
// other or read below its table (rate::kNarrowShortChirpLosses).
ULTRA_TEST(aStrongPeerIsNamedShortAt500HzAtTheMeasuredCode) {
    struct Case {
        wire::ControlCode code;
        double snr_db;
        sync::ChirpLength named;
    };
    for (const Case& c : {Case{wire::ControlCode::Bits336, kStrongDb, sync::ChirpLength::Short},
                          Case{wire::ControlCode::Bits336, -9.0, sync::ChirpLength::Full},
                          Case{wire::ControlCode::Bits224, kStrongDb, sync::ChirpLength::Full}}) {
        CallSettings settings = settingsFor("W1AW", 2);
        settings.short_attempts = 1;
        settings.band = Band::Narrow;
        Station b{CallControl(settings), wire::hashCallsign(settings.me)};
        b.control.takeCalls(Answering::Automatic);
        CallSettings caller = settingsFor("VE2ABC", 1);
        caller.short_attempts = 1;
        caller.band = Band::Narrow;
        Station a{CallControl(caller), wire::hashCallsign(caller.me)};
        a.control.call(callsignOf("W1AW"));
        const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
        CHECK(hearSignatureAt(
            b.control, signatureOf(call, wire::SignatureKind::Call, b.hash, c.code), c.snr_db));
        CHECK(b.control.acceptanceCode() == c.code);
        CHECK(b.control.acceptanceChirp() == c.named);
    }
}

// A peer's requests for the Short chirp are kept at 500 Hz too: frames 3 and 4 and the first DATA
// anchor alike, at the codes it named.
ULTRA_TEST(aPeersShortRequestsAreKeptAt500Hz) {
    const auto narrow = [](const char* callsign, std::uint64_t seed) {
        CallSettings settings = settingsFor(callsign, seed);
        settings.short_attempts = 1;
        settings.band = Band::Narrow;
        settings.data_rung = RungCode{1};
        return Station{CallControl(settings), wire::hashCallsign(settings.me)};
    };
    Station a = narrow("VE2ABC", 1);
    Station b = narrow("W1AW", 2);
    b.control.takeCalls(Answering::Automatic);
    a.control.call(callsignOf("W1AW"));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignature(b.control, call, wire::SignatureKind::Call, b.hash, kFrame3));
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    a.control.advance(answer.start);
    auto heard = signatureOf(answer, wire::SignatureKind::Answer, b.hash, kFrame4);
    CHECK(heard.has_value());
    if (!heard) return;
    heard->signature.reply_short = true;  // the answer asks frame 3 Short
    a.control.heardSignature(*heard);
    OnAir request = a.transmit(answer.end, b.hash).value_or(OnAir{});
    CHECK(request.decoded && request.chirp == sync::ChirpLength::Short);
    auto* body = std::get_if<wire::ShortConnect>(&request.frame.body);
    CHECK(body != nullptr);
    if (body == nullptr) return;
    body->reply_short = true;  // frame 3 asks frame 4 Short
    b.control.heard(heardOf(request));
    OnAir accept = b.transmit(request.end, a.hash).value_or(OnAir{});
    CHECK(accept.decoded && accept.chirp == sync::ChirpLength::Short);
    auto* ack = std::get_if<wire::ShortConnectAck>(&accept.frame.body);
    CHECK(ack != nullptr);
    if (ack == nullptr) return;
    ack->data_short = true;  // frame 4 asks the first DATA anchor Short
    a.control.heard(heardOf(accept));
    CHECK(a.control.state() == CallState::Connected);
    const auto setup = a.control.takeSetup();
    CHECK(setup && setup->first_chirp == sync::ChirpLength::Short);
}

}  // namespace ultra::session
