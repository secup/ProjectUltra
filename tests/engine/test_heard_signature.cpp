// FrameHeard carries a decoded short-call signature's fields (engine.md, Events): a study scores a
// wanted signature by them, not by its code alone.

#include <algorithm>
#include <cstdint>
#include <optional>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

StationSettings shortStation(const char* name, std::uint64_t seed) {
    StationSettings settings = settingsFor(name, seed);
    settings.short_attempts = 1;
    return settings;
}

}  // namespace

// A short call: B hears A's call signature naming B, A hears B's answer naming its sender B with
// the code it names (the same as FrameHeard's `named`). A frame that is no signature has none.
ULTRA_TEST(aHeardSignatureCarriesItsFields) {
    Station a{shortStation("VE2ABC", 1)};
    Station b{shortStation("W1AW", 2)};
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    while (!a.saw(StationEventKind::Connected) && air.at < SampleTime{60} * 48000)
        step(a, b, air, air.level);
    CHECK(a.saw(StationEventKind::Connected));
    const wire::StationHash b_hash = wire::hashCallsign(callsignOf("W1AW"));
    const auto call = std::ranges::find_if(b.frames_heard, [](const StationEvent& e) {
        return e.signature && e.signature->kind == wire::SignatureKind::Call;
    });
    CHECK(call != b.frames_heard.end());
    if (call != b.frames_heard.end()) {
        CHECK(call->frame_kind == rx::RxEventKind::FrameDecoded);
        const std::optional<wire::Signature> heard = call->signature;
        if (heard) CHECK(heard->station == b_hash && !heard->reply_code);
    }
    const auto answer = std::ranges::find_if(a.frames_heard, [](const StationEvent& e) {
        return e.signature && e.signature->kind == wire::SignatureKind::Answer;
    });
    CHECK(answer != a.frames_heard.end());
    if (answer != a.frames_heard.end()) {
        const std::optional<wire::Signature> heard = answer->signature;
        CHECK(heard && heard->station == b_hash);
        CHECK(heard && heard->reply_code.has_value() && heard->reply_code == answer->named);
    }
    for (const Station* s : {&a, &b})
        for (const StationEvent& e : s->frames_heard)
            if (e.frame_kind != rx::RxEventKind::FrameDecoded) CHECK(!e.signature);
}

}  // namespace ultra::engine
