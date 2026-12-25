// Calls the listener does not hear from their first frame, or not whole: what a remembered
// callsign, the answer alone, a later turn and the items behind a hole still give.

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <optional>
#include <set>
#include <utility>
#include <variant>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "monitor/listened_air.hpp"
#include "sim/path.hpp"
#include "wire/control_frame.hpp"

namespace ultra::monitor {

namespace {

using namespace test_air;

// The audio with [from, to) silent, as a receiver tuned elsewhere or muted gives it.
Air muted(Air air, SampleTime from, SampleTime to) {
    const auto size = static_cast<SampleTime>(air.heard.size());
    std::fill(air.heard.begin() + std::min(from, size), air.heard.begin() + std::min(to, size),
              0.0F);
    return air;
}

template <typename Body>
std::optional<SampleTime> firstOf(const Listened& listened) {
    for (const Heard& heard : listened.heard)
        if (const auto* control = std::get_if<ControlHeard>(&heard.what))
            if (std::holds_alternative<Body>(control->frame.body)) return heard.at;
    return std::nullopt;
}

// When each burst whose DATA was read began.
std::vector<SampleTime> burstTimes(const Listened& listened) {
    std::set<SampleTime> times;
    for (const Heard& heard : listened.heard)
        if (std::holds_alternative<DataHeard>(heard.what)) times.insert(heard.at);
    return {times.begin(), times.end()};
}

bool anyLate(const Listened& listened) {
    return std::ranges::any_of(listened.heard, [](const Heard& heard) {
        const auto* data = std::get_if<DataHeard>(&heard.what);
        return data != nullptr && !data->rung;
    });
}

}  // namespace

// The dial reaches the frequency in the middle of a call. With its callee remembered every frame
// left is read as it comes; a stranger's call opens at its Disconnect, and then gives the same.
ULTRA_TEST(aCallJoinedLateOpens) {
    const Air whole = play({.dials = {{.from = 0, .to = 1, .bytes = 15'000}},
                            .snr_db = 15.0,
                            .listener_snr_db = 15.0,
                            .fading = sim::kItuGood,
                            .seed = 21});
    const std::vector<SampleTime> bursts = burstTimes(listen(whole.heard));
    CHECK(bursts.size() >= 3);
    if (bursts.size() < 3) return;
    const Air late = muted(whole, 0, bursts[1] + 1);
    const std::set<Frame> readable = readWithKeys(late, Band::Wide);
    CHECK(readable.size() >= 4);
    const Listened known = listen(late.heard, 480, std::array{callsignOf(1)});
    CHECK(lostOf(readable, known) == 0 && known.frames.size() == readable.size());
    CHECK(known.calls.size() == 1 && known.calls.front().callee_sign == callsignOf(1));
    CHECK(known.calls.size() == 1 && known.calls.front().streams.size() == 1 &&
          known.calls.front().streams.front().holes > 0);
    CHECK(known.items.empty());
    const Listened stranger = listen(late.heard);
    CHECK(lostOf(readable, stranger) == 0 && stranger.frames.size() == readable.size());
    CHECK(anyLate(stranger));
    CHECK(stranger.calls.size() == 1 && stranger.calls.front().end == CallEnd::Disconnected);
}

// A call is given up by what the receiver has decided: a burst that begins just inside the time a
// station would wait is still being read when that time is over.
ULTRA_TEST(aBurstBegunInTimeKeepsItsCall) {
    const Air whole = play({.dials = {{.from = 0, .to = 1, .bytes = 8000}}, .seed = 27});
    const std::vector<SampleTime> bursts = burstTimes(listen(whole.heard));
    CHECK(bursts.size() >= 2);
    if (bursts.size() < 2) return;
    const auto cut = whole.heard.begin() + (bursts[1] - samplesFromMs(20));
    const Listened before = listen({whole.heard.begin(), cut});
    CHECK(before.calls.size() == 1);
    const SampleTime begins =
        before.calls.front().last + engine::kLinkLostSamples - samplesFromMs(100);
    std::vector<float> audio(whole.heard.begin(), cut);
    audio.resize(audio.size() + static_cast<std::size_t>(begins - bursts[1]));
    audio.insert(audio.end(), cut, whole.heard.end());
    const Listened listened = listen(audio);
    CHECK(listened.calls.size() == 1);
    CHECK(listened.calls.front().end == CallEnd::Disconnected);
    CHECK(listened.frames.size() == listen(whole.heard).frames.size());
}

// A listener that hears nothing for longer than a station would wait gives the call up, and finds
// it again: one call, which ends by its Disconnect, and no other left open.
ULTRA_TEST(aCallHeardAgainAfterALongSilenceIsOne) {
    const Air whole = play({.dials = {{.from = 0, .to = 1, .bytes = 8000}}, .seed = 27});
    const std::vector<SampleTime> bursts = burstTimes(listen(whole.heard));
    CHECK(bursts.size() >= 2);
    if (bursts.size() < 2) return;
    std::vector<float> audio = whole.heard;
    audio.insert(audio.begin() + (bursts[1] - samplesFromMs(20)),
                 static_cast<std::size_t>(engine::kLinkLostSamples + samplesFromMs(15'000)), 0.0F);
    const Listened listened = listen(audio);
    CHECK(listened.calls.size() == 1);
    CHECK(listened.calls.front().end == CallEnd::Disconnected);
    CHECK(listened.frames.size() == listen(whole.heard).frames.size());
    CHECK(std::ranges::any_of(listened.heard, [](const Heard& heard) {
        const auto* ended = std::get_if<CallEnded>(&heard.what);
        return ended != nullptr && ended->how == CallEnd::Lost;
    }));
}

// The request of a short call is lost and its answer heard: the callee's key is found from it, and
// with it the DATA that waited, without the Disconnect.
ULTRA_TEST(aCallOpensFromItsAnswerAlone) {
    const Air whole = play({.dials = {{.from = 0, .to = 1, .bytes = 6000}},
                            .snr_db = 15.0,
                            .listener_snr_db = 15.0,
                            .fading = sim::kItuGood,
                            .seed = 21});
    const Listened all = listen(whole.heard);
    const std::optional<SampleTime> answer = firstOf<wire::ShortConnectAck>(all);
    const std::optional<SampleTime> closing = firstOf<wire::Disconnect>(all);
    CHECK(answer && closing);
    if (!answer || !closing) return;
    const Air rest =
        muted(muted(whole, 0, *answer), *closing, std::numeric_limits<SampleTime>::max());
    const std::set<Frame> readable = readWithKeys(rest, Band::Wide);
    const Listened listened = listen(rest.heard);
    CHECK(!readable.empty() && lostOf(readable, listened) == 0);
    CHECK(anyLate(listened) && listened.frames.size() == readable.size());
    CHECK(listened.calls.size() == 1);
}

// A call kept open: each turn is a stream of its own under keys of its own, and both ends' items
// are read.
ULTRA_TEST(bothTurnsOfACallAreRead) {
    const Air air = play({.dials = {{.from = 0, .to = 1, .bytes = 400, .answer_bytes = 700}},
                          .seed = 23,
                          .max_s = 400.0});
    const std::set<Frame> readable = readWithKeys(air, Band::Wide);
    const Listened listened = listen(air.heard);
    const SentCall& call = air.calls.front();
    CHECK(call.delivered());
    CHECK(!readable.empty() && lostOf(readable, listened) == 0);
    CHECK(listened.items.size() == 2 && listened.items.front() == call.files.front() &&
          listened.items.back() == call.answer);
    CHECK(listened.calls.size() == 1 && listened.calls.front().streams.size() == 2);
    if (listened.calls.size() != 1 || listened.calls.front().streams.size() != 2) return;
    CHECK(listened.calls.front().streams.back().from == call.id.callee);
    CHECK(listened.calls.front().streams.back().turn > 0);
    CHECK(listened.calls.front().end == CallEnd::Disconnected);

    // The first turn missed whole, the callee remembered: the second opens by its Grant.
    const std::optional<SampleTime> grant = firstOf<wire::TurnOver>(listened);
    CHECK(grant.has_value());
    const Listened late =
        listen(muted(air, 0, grant.value_or(0)).heard, 480, std::array{callsignOf(1)});
    CHECK(late.items.size() == 1 && late.items.front() == call.answer);
}

// Frames in the first of three items are missed: the other two are read, the first is told as held
// in part.
ULTRA_TEST(itemsBehindAMissedBurstAreRead) {
    const Air whole =
        play({.dials = {{.from = 0, .to = 1, .bytes = 2500, .items = 3}}, .seed = 24});
    const std::vector<SampleTime> bursts = burstTimes(listen(whole.heard));
    CHECK(bursts.size() >= 2 && whole.calls.front().delivered());
    if (bursts.size() < 2) return;
    // The second burst's first members, behind its chirp and descriptor.
    const Listened listened = listen(
        muted(whole, bursts[1] + samplesFromMs(2500), bursts[1] + samplesFromMs(3500)).heard);
    const auto& files = whole.calls.front().files;
    CHECK(std::ranges::find(listened.items, files[1]) != listened.items.end());
    CHECK(std::ranges::find(listened.items, files[2]) != listened.items.end());
    CHECK(std::ranges::find(listened.items, files[0]) == listened.items.end());
    CHECK(listened.calls.size() == 1 && !listened.calls.front().streams.front().whole());
}

// A first burst's callee sends no frame of its own, only tone ACKs, so nothing says where to look
// for them. Once it has sent one, here a call of its own, they are read.
ULTRA_TEST(theAcksOfAFirstBurstNeedTheAnswerersFrame) {
    const Scene scene{.dials = {{.from = 0, .to = 1, .at_s = 1.0, .bytes = 300},
                                {.from = 1, .to = 0, .at_s = 45.0, .bytes = 300}},
                      .seed = 25};
    const Listened listened = listen(play(scene).heard, 480, std::array{callsignOf(0)});
    CHECK(listened.calls.size() == 2 && listened.items.size() == 2);
    if (listened.calls.size() != 2) return;
    CHECK(listened.calls[0].acks == 0);
    CHECK(listened.calls[1].callee == wire::hashCallsign(callsignOf(0)));
    CHECK(listened.calls[1].acks == 1);
}

}  // namespace ultra::monitor
