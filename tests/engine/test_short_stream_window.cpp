// A short stream's burst that loses its header (link.md, The tail): both ends wait no longer than
// the announced bytes need, so the resend comes soon and is answered.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

constexpr RungCode kFirst = kOfdmRungCodes.front();

// The callee hears the call set up, then loses the start of the first DATA burst for `cut_for`
// after its key-down, or all of it. Returns the gap between the two bursts' ends.
SampleTime resendAfter(SampleTime cut_for, std::size_t bytes) {
    Station a{ofdmSettingsFor("VE2ABC", 1, kFirst)};
    Station b{ofdmSettingsFor("W1AW", 2, kFirst)};
    a.noise_floor = kNoClimbNoise;
    const std::vector<std::uint8_t> file = fileOf(bytes, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22};
    const auto until = [&](double seconds, auto done) {
        const SampleTime limit = air.at + static_cast<SampleTime>(seconds * kSampleRateHz);
        while (!done() && air.at < limit)
            step(a, b, air, air.level);
        CHECK(done());
    };
    until(60, [&] { return a.saw(StationEventKind::Connected); });
    until(10, [&] { return a.core.transmitting(); });
    b.deaf_to_peer = true;
    const SampleTime cut_from = air.at;
    until(30, [&] { return !a.core.transmitting() || air.at - cut_from >= cut_for; });
    b.deaf_to_peer = false;
    until(120, [&] { return a.saw(StationEventKind::FileSent); });
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file);
    std::vector<SampleTime> bursts;
    for (std::size_t i = 0; i < a.data_frames_sent.size(); ++i)
        if (a.data_frames_sent[i] > 0) bursts.push_back(a.sent_at[i]);
    CHECK(!bursts.empty());
    return bursts.size() < 2 ? 0 : bursts[1] - bursts[0];
}

// A one-frame file at about -1.5 dB, where one burst's two copies fail even joined and two bursts'
// four do not. The call is set up on a quiet channel. The second burst delivers, and it comes
// before the longest robust burst the first one's chirp could have headed would end.
void checkTheResendDelivers(std::uint64_t seed) {
    constexpr double kLevel = 0.235;
    Station a{ofdmSettingsFor("VE2ABC", seed, kFirst)};
    Station b{ofdmSettingsFor("W1AW", seed + 100, kFirst)};
    a.noise_floor = kNoClimbNoise;
    const std::vector<std::uint8_t> file = fileOf(40, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, seed + 11, seed + 22};
    const auto until = [&](StationEventKind kind, double level) {
        const SampleTime limit = air.at + samplesFromMs(120'000);
        while (!a.saw(kind) && air.at < limit)
            step(a, b, air, level);
        CHECK(a.saw(kind));
    };
    until(StationEventKind::Connected, air.level);
    until(StationEventKind::FileSent, kLevel);
    std::vector<SampleTime> ends;
    for (std::size_t i = 0; i < a.data_frames_sent.size(); ++i) {
        if (a.data_frames_sent[i] == 0) continue;
        CHECK(a.data_frames_sent[i] == kWideOfdmLastFrameFloor);
        ends.push_back(a.sent_at[i]);
    }
    CHECK(ends.size() == 2);
    if (ends.size() < 2) return;
    CHECK(ends[1] - ends[0] < fullBurstSamples(Band::Wide, kRobustRungCodes.back()));
    // Not before the second burst: a lost answer to the first would look the same from A.
    const SampleTime again =
        ends[1] - dataBurstSamples(Band::Wide, kFirst, kWideOfdmLastFrameFloor);
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    CHECK(b.timeOf(StationEventKind::FileReceived) > again);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file);
}

}  // namespace

ULTRA_TEST(aShortStreamsLostBurstIsSentAgainSoon) {
    // Two members of the stream's own, not the thirteen of a full window.
    const SampleTime full = fullBurstSamples(Band::Wide, kFirst);
    const SampleTime gap = resendAfter(samplesFromMs(60'000), 40);
    CHECK(gap > 0 && gap < full / 2);
    const SampleTime several = resendAfter(samplesFromMs(60'000), 150);
    CHECK(several > gap && several < full);
}

// The resend comes before the longest robust burst the lost one's chirp could have headed would
// end: the copies that failed are there to join all the same.
ULTRA_TEST(aLostBurstsCopiesJoinTheResendThatComesSoon) {
    for (const std::uint64_t seed : {1U, 2U, 3U})
        checkTheResendDelivers(seed);
}

}  // namespace ultra::engine
