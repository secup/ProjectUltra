// A short call that fails on the way, as a whole call (session.md, A short call): the full Connect
// that follows reaches the callee while it still listens, before it identifies.

#include <algorithm>
#include <cstdint>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using session::ControlJob;

StationSettings shortSettings(const char* callsign, std::uint64_t seed, bool vox) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    if (vox) {
        settings.keying.method = audio::KeyingMethod::Vox;
        settings.keying.vox_attack = samplesFromMs(100);
        settings.keying.vox_hang = samplesFromMs(500);
    }
    return settings;
}

const StationEvent* sentControl(const Station& station, ControlJob kind) {
    const auto at = std::ranges::find_if(
        station.controls_sent, [kind](const StationEvent& sent) { return sent.control == kind; });
    return at == station.controls_sent.end() ? nullptr : &*at;
}

// Cuts the path to `deaf` until `sender`'s `lost` has gone, then clears it: the call goes on by the
// full Connect, which starts within `limit` of the loss, and the callee never names itself alone.
void connectFollows(ControlJob lost, bool vox, SampleTime limit) {
    Station a{shortSettings("VE2ABC", 1, false)};
    Station b{shortSettings("W1AW", 2, vox)};
    const bool answer_lost = lost == ControlJob::AnswerSignature;
    Station& sender = answer_lost ? b : a;
    Station& deaf = answer_lost ? a : b;
    const std::vector<std::uint8_t> file = fileOf(40, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22};
    const auto until = [&](double seconds, auto done) {
        const SampleTime limit_at = air.at + static_cast<SampleTime>(seconds * kSampleRateHz);
        while (!done() && air.at < limit_at)
            step(a, b, air, air.level);
        CHECK(done());
    };
    if (!answer_lost)
        until(60, [&] { return sentControl(b, ControlJob::AnswerSignature) != nullptr; });
    deaf.deaf_to_peer = true;
    until(60, [&] { return sentControl(sender, lost) != nullptr; });
    const SampleTime lost_at = sentControl(sender, lost)->at;
    until(1, [&] { return !sender.core.transmitting(); });
    deaf.deaf_to_peer = false;
    until(300, [&] { return a.saw(StationEventKind::FileSent); });
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file);
    const StationEvent* connect = sentControl(a, ControlJob::Connect);
    CHECK(connect != nullptr && connect->at - lost_at < limit);
    CHECK(sentControl(b, ControlJob::ConnectAck) != nullptr);
    CHECK(sentControl(b, ControlJob::Ident) == nullptr);
}

}  // namespace

ULTRA_TEST(anUnheardAnswerIsFollowedByAFullConnectTheCalleeTakes) {
    for (const bool vox : {false, true})
        connectFollows(ControlJob::AnswerSignature, vox, samplesFromMs(14'000));
}

ULTRA_TEST(aLostFrameThreeIsFollowedByAFullConnectTheCalleeTakes) {
    for (const bool vox : {false, true})
        connectFollows(ControlJob::ShortConnect, vox, samplesFromMs(16'000));
}

}  // namespace ultra::engine
