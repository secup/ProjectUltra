// The measurement override of frames 3 and 4's chirp (CallSettings::named_chirp): set, both
// stations name the given chirp whatever rate would pick, still Full on a band without the short
// chirp, and the first DATA anchor stays rate's.

#include <cstdint>
#include <optional>
#include <variant>

#include "base/band.hpp"
#include "base/rung.hpp"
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

Station overridden(const char* callsign, std::uint64_t seed, sync::ChirpLength named,
                   Band band = Band::Wide) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.band = band;
    settings.data_rung = RungCode{1};
    settings.named_chirp = named;
    return Station{CallControl(settings), wire::hashCallsign(settings.me)};
}

// A short call through frame 4, its frames read at `snr_db`: frame 3 carries the reading too.
ShortExchange callAt(Station& a, Station& b, double snr_db) {
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    ShortExchange x = sendShortRequest(a, b, snr_db);
    Heard request = heardOf(x.request);
    request.channel_snr_db = snr_db;
    b.control.heard(request);
    x.accept = b.transmit(x.request.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(x.accept));
    return x;
}

// Frames 3 and 4 as named and sent, the answer's and frame 3's request bits with them.
void checkFrames(const ShortExchange& x, const Station& b, sync::ChirpLength chirp) {
    const bool is_short = chirp == sync::ChirpLength::Short;
    const auto answer = signatureOf(x.answer, wire::SignatureKind::Answer, b.hash, kFrame4);
    CHECK(answer && answer->signature.reply_short == is_short);
    CHECK(x.request.decoded && x.request.chirp == chirp);
    const auto* request = std::get_if<wire::ShortConnect>(&x.request.frame.body);
    CHECK(request && request->reply_short == is_short);
    CHECK(x.accept.decoded && x.accept.chirp == chirp);
}

}  // namespace

// Short: frames 3 and 4 go Short at any reading, none included, where rate names them Full (it
// has no row for their shape); the call still connects, and the first DATA anchor, unpriced here,
// stays rate's Full.
ULTRA_TEST(aShortOverrideNamesFrames3And4ShortAtAnyReading) {
    for (const double snr_db : {kStrongDb, -9.0, kNoReading}) {
        Station a = overridden("VE2ABC", 1, sync::ChirpLength::Short);
        Station b = overridden("W1AW", 2, sync::ChirpLength::Short);
        const ShortExchange x = callAt(a, b, snr_db);
        checkFrames(x, b, sync::ChirpLength::Short);
        CHECK(a.control.state() == CallState::Connected);
        const auto setup = a.control.takeSetup();
        CHECK(setup && setup->first_chirp == sync::ChirpLength::Full);
    }
}

// Full: frames 3 and 4 go Full, and so does a strong call.
ULTRA_TEST(aFullOverrideNamesFrames3And4Full) {
    Station a = overridden("VE2ABC", 1, sync::ChirpLength::Full);
    Station b = overridden("W1AW", 2, sync::ChirpLength::Full);
    const ShortExchange x = callAt(a, b, kStrongDb);
    checkFrames(x, b, sync::ChirpLength::Full);
    CHECK(a.control.state() == CallState::Connected);
}

// The override names the band's own chirps: a 500 Hz call's frames 3 and 4 go Short too.
ULTRA_TEST(aShortOverrideNamesA500HzCallsFramesShort) {
    Station a = overridden("VE2ABC", 1, sync::ChirpLength::Short, Band::Narrow);
    Station b = overridden("W1AW", 2, sync::ChirpLength::Short, Band::Narrow);
    const ShortExchange x = callAt(a, b, kNoReading);
    checkFrames(x, b, sync::ChirpLength::Short);
    CHECK(a.control.state() == CallState::Connected);
}

}  // namespace ultra::session
