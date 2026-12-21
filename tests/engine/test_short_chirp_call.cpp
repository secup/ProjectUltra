// A short call over the air at the chirps its receivers named (session.md, A short call): the first
// DATA burst Short from a strong peer on a measured rung, found by the answerer's Short detector at
// the prior the engine gives it, Full from a weak one; frames 3 and 4 Full until rate measures
// their shapes. The signatures, which nobody names, stay Full.

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_types.hpp"
#include "sync/chirp.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

// A weak path: kNoisy (-12 dB) less 4 dB of noise, -8 dB, where the short call still connects
// and below every reading rate measured the short chirp at (rate::kShortChirpExtraMiss, -6 dB).
double weakLevel() {
    return kNoisy * std::pow(10.0, -4.0 / 20.0);
}

// The chirps of the frames a station decoded: its signature's, then the short-call frame's.
struct HeardChirps {
    std::vector<sync::ChirpLength> signatures;
    std::vector<sync::ChirpLength> frames;
};

HeardChirps chirpsOf(const Station& station) {
    HeardChirps chirps;
    for (const StationEvent& heard : station.frames_heard) {
        if (heard.frame_kind != rx::RxEventKind::FrameDecoded || rx::isDataCode(heard.code))
            continue;
        (heard.signature ? chirps.signatures : chirps.frames)
            .push_back(heard.evidence.chirp_length);
    }
    return chirps;
}

// A short call at noise `level`, until both ends are connected.
void connectShort(Station& a, Station& b, const StationSettings& callee, double level) {
    Air air{0, 11, 22};
    CHECK(a.core.call(callee.callsign));
    while ((a.connected.empty() || b.connected.empty()) && air.at < kLinkLost)
        step(a, b, air, level);
    CHECK(a.connected.size() == 1 && a.connected.front().short_call);
    CHECK(b.connected.size() == 1 && b.connected.front().short_call);
}

// A short call at `level` whose frames 3 and 4 both ends heard behind `named`; `forced` sets both
// stations' measurement override (StationSettings::named_chirp).
void checkCall(double level, sync::ChirpLength named,
               std::optional<sync::ChirpLength> forced = std::nullopt) {
    auto caller = settingsFor("VE2ABC", 1);
    auto callee = settingsFor("W1AW", 2);
    caller.short_attempts = 1;
    callee.short_attempts = 1;
    caller.named_chirp = forced;
    callee.named_chirp = forced;
    Station a{caller};
    Station b{callee};
    connectShort(a, b, callee, level);
    const HeardChirps at_a = chirpsOf(a);  // the answer signature, then frame 4
    const HeardChirps at_b = chirpsOf(b);  // the call signature, then frame 3
    using sync::ChirpLength;
    CHECK((at_a.signatures == std::vector{ChirpLength::Full}));
    CHECK((at_b.signatures == std::vector{ChirpLength::Full}));
    CHECK((at_a.frames == std::vector{named}));
    CHECK((at_b.frames == std::vector{named}));
}

// The chirp behind each DATA burst a station decoded from, in order (its members share its
// chirp's start).
std::vector<sync::ChirpLength> dataChirpsOf(const Station& station) {
    std::vector<sync::ChirpLength> chirps;
    SampleTime burst = -1;
    for (const StationEvent& heard : station.frames_heard) {
        if (heard.frame_kind != rx::RxEventKind::FrameDecoded || !rx::isDataCode(heard.code) ||
            heard.evidence.start == burst)
            continue;
        burst = heard.evidence.start;
        chirps.push_back(heard.evidence.chirp_length);
    }
    return chirps;
}

// A short call that carries a file at `level` from `rung`: the chirps of the DATA the answerer
// decoded.
std::vector<sync::ChirpLength> firstBurstsAt(double level, RungCode rung) {
    auto caller = settingsFor("VE2ABC", 1);
    auto callee = settingsFor("W1AW", 2);
    caller.data_rung = rung;
    callee.data_rung = rung;
    caller.short_attempts = 1;
    callee.short_attempts = 1;
    Station a{caller};
    Station b{callee};
    CHECK(a.core.sendFile(fileOf(400, 7)));
    Air air{0, 11, 22, level};
    CHECK(a.core.call(callee.callsign));
    CHECK(runUntil(a, b, air, 300, [&] { return b.saw(StationEventKind::FileReceived); }) >= 0);
    return dataChirpsOf(b);
}

}  // namespace

// The first DATA burst goes behind the chirp the answerer named on frame 3's reading and the prior
// frame 3 gives it (each later burst's is its ACK's: test_short_chirp_bursts): Short at DQPSK on
// a quiet path, whose row holds at that prior; Full on a weak path.
ULTRA_TEST(theFirstDataBurstFollowsTheName) {
    using sync::ChirpLength;
    const std::vector<ChirpLength> strong = firstBurstsAt(kQuiet, RungCode{3});
    CHECK(strong.size() >= 2);
    CHECK(!strong.empty() && strong.front() == ChirpLength::Short);
    const std::vector<ChirpLength> weak = firstBurstsAt(weakLevel(), session::kFirstDataRung);
    CHECK(!weak.empty());
    for (const ChirpLength chirp : weak)
        CHECK(chirp == ChirpLength::Full);
}

// Frames 3 and 4 have no measured row yet (rate::kShortChirpLosses): Full on a quiet path too.
ULTRA_TEST(frames3And4GoFullAtEveryLevelUntilMeasured) {
    checkCall(kQuiet, sync::ChirpLength::Full);
    checkCall(weakLevel(), sync::ChirpLength::Full);
}

// The measurement override carries through the engine: forced Short, frames 3 and 4 go Short and
// each receiver finds them with its Short detector at the prior it built from the signature it
// heard (namedChirpPrior); forced Full, they go Full.
ULTRA_TEST(theNamedChirpOverrideReachesFrames3And4OverTheAir) {
    checkCall(kQuiet, sync::ChirpLength::Short, sync::ChirpLength::Short);
    checkCall(kQuiet, sync::ChirpLength::Full, sync::ChirpLength::Full);
}

}  // namespace ultra::engine
