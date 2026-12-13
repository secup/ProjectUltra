#include "frame_probe/self_test.hpp"

#include <cstddef>
#include <iostream>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "frame_probe/match.hpp"

namespace ultra::probe {

namespace {

int failures = 0;

void check(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    std::cout << "FAILED: " << what << "\n";
}

// A chirp found at `seconds` into the recording: decoded as `frame`'s block, or failed.
rx::RxEvent eventAt(double seconds, const std::vector<PlannedFrame>& plan,
                    std::optional<std::size_t> frame) {
    rx::RxEvent event{};
    event.kind = frame ? rx::RxEventKind::FrameDecoded : rx::RxEventKind::FrameFailed;
    if (frame) event.info = plan[*frame].info;
    event.evidence.start = samplesFromSeconds(seconds);
    return event;
}

std::size_t at(double seconds) {
    return static_cast<std::size_t>(samplesFromSeconds(seconds));
}

// Two chirps near one frame's start and none near the other's: one placed, one second, one miss.
// A chirp near no frame is counted, never dropped.
void oneToOne() {
    const std::vector<PlannedFrame> plan = probePlan(1);
    const PlayedTimes played{
        .frame_starts = {at(1.0), at(6.0)}, .copies = 1, .clock_ratio = 1.0, .offset_samples = 0.0};
    const std::vector<rx::RxEvent> events{eventAt(1.1, plan, std::nullopt), eventAt(1.0, plan, 0),
                                          eventAt(3.5, plan, std::nullopt)};
    const Matches m = matchEvents(events, played, 0.0);
    check(m.frame_of_event[1] == std::optional<std::size_t>{0}, "the nearer chirp takes the frame");
    check(!m.frame_of_event[0], "the farther chirp at the same frame is not placed");
    check(!m.frame_of_event[2], "a chirp near no frame is not placed");
    check(m.second == 1, "the farther chirp counts as a second at its frame");
    check(m.outside == 1, "the chirp near no frame is counted");
    check(m.missed == 1, "the frame no chirp reached is a miss");
}

// Identical copies of one frame, the second decoded alone: its offsets to the two copies tie, and
// the recording is not placed. Both copies decoded break the tie on the true offset; a known
// offset is never ambiguous.
void tiedCopies() {
    const std::vector<PlannedFrame> plan = probePlan(1);
    PlayedTimes played{.frame_starts = {at(1.0), at(4.0)},
                       .copies = 2,
                       .clock_ratio = std::nullopt,
                       .offset_samples = std::nullopt};
    const Alignment tie = alignmentOf(played, plan, {eventAt(4.0, plan, 0)});
    check(!tie.offset && tie.ambiguous, "one decoded copy of two leaves the place ambiguous");
    const Alignment both =
        alignmentOf(played, plan, {eventAt(1.0, plan, 0), eventAt(4.0, plan, 0)});
    check(both.offset && !both.ambiguous && *both.offset == 0.0,
          "two decoded copies agree on the true offset");
    const Alignment none = alignmentOf(played, plan, {eventAt(4.0, plan, std::nullopt)});
    check(!none.offset && !none.ambiguous, "no decoded frame places nothing, and is no tie");
    played.offset_samples = 0.0;
    const Alignment known = alignmentOf(played, plan, {eventAt(4.0, plan, 0)});
    check(known.offset && !known.ambiguous, "a known offset is taken as it is");
}

}  // namespace

int selfTest() {
    oneToOne();
    tiedCopies();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures == 0 ? 0 : 1;
}

}  // namespace ultra::probe
