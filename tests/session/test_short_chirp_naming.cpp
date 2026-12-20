// The short call's chirp requests (wire.md, Chirp length requests): the station that will receive
// frame 3 or 4 names its chirp from its reading of the peer's signature, the sender keys it so,
// and every fallback goes Full.

#include <optional>
#include <variant>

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
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    ShortExchange x = sendShortRequest(a, b, snr_db);
    b.control.heard(heardOf(x.request));
    x.accept = b.transmit(x.request.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(x.accept));
    return x;
}

}  // namespace

// A strong peer: each station names the next frame Short, and its sender keys it so; the frames
// are the two chirps' difference shorter and still decode. The call ends awaiting no Short chirp.
ULTRA_TEST(aStrongSignatureNamesTheNextFramesChirpShort) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    const ShortExchange x = shortCallAt(a, b, kStrongDb);
    const auto answer = signatureOf(x.answer, wire::SignatureKind::Answer, b.hash, kFrame4);
    CHECK(answer && answer->signature.reply_short);
    CHECK(x.request.decoded && x.request.chirp == sync::ChirpLength::Short);
    const auto* request = std::get_if<wire::ShortConnect>(&x.request.frame.body);
    CHECK(request && request->reply_short);
    CHECK(x.accept.decoded && x.accept.chirp == sync::ChirpLength::Short);
    CHECK(std::holds_alternative<wire::ShortConnectAck>(x.accept.frame.body));
    // Each frame is the same frame at a weak peer's Full chirp, less the chirps' difference.
    Station weak_a = shortStation("VE2ABC", 1);
    Station weak_b = shortStation("W1AW", 2);
    const ShortExchange weak = shortCallAt(weak_a, weak_b, kWeakDb);
    CHECK(weak.request.chirp == sync::ChirpLength::Full && weak.accept.decoded);
    CHECK(frameSamples(x.request) == frameSamples(weak.request) - kChirpSaved);
    CHECK(frameSamples(x.accept) == frameSamples(weak.accept) - kChirpSaved);
    CHECK(a.control.state() == CallState::Connected && b.control.state() == CallState::Connected);
    CHECK(a.control.acceptanceChirp() == sync::ChirpLength::Full);
    CHECK(b.control.acceptanceChirp() == sync::ChirpLength::Full);
}

// A weak peer, or one without a reading: every frame stays at the Full chirp, and none is named.
ULTRA_TEST(aWeakOrUnreadSignatureKeepsTheFullChirp) {
    for (const double snr_db : {kWeakDb, kNoReading}) {
        Station a = shortStation("VE2ABC", 1);
        Station b = shortStation("W1AW", 2);
        const ShortExchange x = shortCallAt(a, b, snr_db);
        const auto answer = signatureOf(x.answer, wire::SignatureKind::Answer, b.hash, kFrame4);
        CHECK(answer && !answer->signature.reply_short);
        CHECK(x.request.chirp == sync::ChirpLength::Full);
        const auto* request = std::get_if<wire::ShortConnect>(&x.request.frame.body);
        CHECK(request && !request->reply_short);
        CHECK(x.accept.decoded && x.accept.chirp == sync::ChirpLength::Full);
        CHECK(a.control.state() == CallState::Connected);
    }
}

// Each station awaits its named frame at the chirp it named, and only while it awaits it.
ULTRA_TEST(theAwaitedFramesChirpIsTheOneNamed) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    CHECK(b.control.acceptanceChirp() == sync::ChirpLength::Full);
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(call.chirp == sync::ChirpLength::Full);  // nobody named the call's
    CHECK(hearSignatureAt(b.control, signatureOf(call, wire::SignatureKind::Call, b.hash, kFrame3),
                          kStrongDb));
    CHECK(b.control.acceptanceCode() == kFrame3);
    CHECK(b.control.acceptanceChirp() == sync::ChirpLength::Short);
    const OnAir answer = b.transmit(call.end, wire::kNoStation).value_or(OnAir{});
    CHECK(answer.chirp == sync::ChirpLength::Full);  // nor the answer's
    a.control.advance(answer.start);
    CHECK(hearSignatureAt(
        a.control, signatureOf(answer, wire::SignatureKind::Answer, b.hash, kFrame4), kWeakDb));
    CHECK(a.control.acceptanceChirp() == sync::ChirpLength::Full);
    // Frame 3 is never answered: the callee stops awaiting it, at its Short chirp too.
    b.control.advance(answer.end + 400 * kReplySlack);
    CHECK(b.control.state() == CallState::Idle);
    CHECK(b.control.acceptanceChirp() == sync::ChirpLength::Full);
}

// A lost frame 4 sends the caller to the full Connect, whose frames go Full whatever was named.
ULTRA_TEST(theFullConnectAfterAShortAttemptGoesFull) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir request = sendShortRequest(a, b, kStrongDb).request;
    CHECK(request.chirp == sync::ChirpLength::Short);
    CHECK(a.control.acceptanceChirp() == sync::ChirpLength::Short);
    b.control.heard(heardOf(request));
    const OnAir lost = b.transmit(request.end, a.hash).value_or(OnAir{});  // never heard by A
    CHECK(lost.chirp == sync::ChirpLength::Short);
    const std::optional<OnAir> next = nextFrame(a, lost.end, b.hash);
    CHECK(next && std::holds_alternative<wire::Connect>(next->frame.body));
    CHECK(next && next->chirp == sync::ChirpLength::Full);
    CHECK(a.control.acceptanceChirp() == sync::ChirpLength::Full);
    if (!next) return;
    b.control.heard(heardOf(*next));
    const OnAir ack = b.transmit(next->end, a.hash).value_or(OnAir{});
    CHECK(ack.decoded && ack.chirp == sync::ChirpLength::Full);
}

// The 500 Hz band has no short chirp: a strong peer is still named Full.
ULTRA_TEST(aBandWithoutAShortChirpNamesFull) {
    CallSettings settings = settingsFor("W1AW", 2);
    settings.short_attempts = 1;
    settings.band = Band::Narrow;
    Station b{CallControl(settings), wire::hashCallsign(settings.me)};
    b.control.takeCalls(true);
    CallSettings caller = settingsFor("VE2ABC", 1);
    caller.short_attempts = 1;
    caller.band = Band::Narrow;
    Station a{CallControl(caller), wire::hashCallsign(caller.me)};
    a.control.call(callsignOf("W1AW"));
    const OnAir call = a.transmit(0, b.hash).value_or(OnAir{});
    CHECK(hearSignatureAt(b.control, signatureOf(call, wire::SignatureKind::Call, b.hash, kFrame3),
                          kStrongDb));
    CHECK(b.control.acceptanceCode() == kFrame3);
    CHECK(b.control.acceptanceChirp() == sync::ChirpLength::Full);
}

}  // namespace ultra::session
