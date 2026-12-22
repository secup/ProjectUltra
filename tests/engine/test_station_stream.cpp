// A station whose machine renders slower than it declares (engine.md, Streaming a burst): a burst
// that falls behind stops whole, never on a missing sample, and the station schedules its next
// burst at the render it measured on its last one. A steady slowdown costs one stopped burst; a
// one-off stall costs one burst's lead and is forgotten; a stall the protocol's answer envelope
// cannot schedule is reported (RenderLate) and forgotten too. The stopped burst's announced span
// is still the sender's turn: an operator's hang-up inside it waits for the peer's ACK.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kRung{5};
constexpr double kSeconds = 300.0;
// Three windows at kRung: three whole bursts on time.
constexpr std::size_t kFileBytes = 9000;

// A, sending at kRung: its machine renders each frame in `frame` samples (Inline's model; its
// declared frame_render_bound unchanged), one frame possibly stalled.
StationSettings sender(SampleTime frame, std::optional<RenderStall> stall = std::nullopt) {
    StationSettings settings = ofdmSettingsFor("VE2ABC", 41, kRung);
    settings.render_costs = {.frame = frame, .stall = stall};
    return settings;
}

// The DATA members B decoded in each burst it heard a descriptor for, in order.
std::vector<std::size_t> membersPerBurst(const Station& b) {
    std::vector<std::size_t> out;
    for (const StationEvent& heard : b.frames_heard) {
        if (heard.frame_kind == rx::RxEventKind::DescriptorDecoded) out.push_back(0);
        const bool member = heard.frame_kind == rx::RxEventKind::FrameDecoded &&
                            heard.modulation == rungOfCode(kRung)->modulation;
        if (member && !out.empty()) ++out.back();
    }
    return out;
}

// The members each of those descriptors announced: W, or a tail's (link.md, The tail). A burst
// B decoded whole decoded every one.
std::vector<std::size_t> announcedPerBurst(const Station& b) {
    std::vector<std::size_t> out;
    for (const StationEvent& heard : b.frames_heard)
        if (heard.frame_kind == rx::RxEventKind::DescriptorDecoded)
            out.push_back(heard.data_frames);
    return out;
}

// One transfer of the file from A, as in run(); what it left.
struct Transfer {
    bool delivered = false;
    int key_downs = 0;
    std::vector<std::size_t> members;
    std::vector<std::size_t> announced;  // per burst B heard a descriptor for
    // Each value streamedFrameBound took, in order, from the declared one.
    std::vector<SampleTime> bounds;
    std::uint64_t underruns = 0;
    std::ptrdiff_t render_late = 0;
    std::vector<sync::ChirpLength> chirps;  // A's bursts', in order
};

Transfer transfer(StationSettings settings) {
    settings.trace_capacity = 4096;
    Station a(settings);
    a.noise_floor = kNoClimbNoise;
    Station b(ofdmSettingsFor("W1AW", 43, kRung));
    const std::vector<std::uint8_t> file = fileOf(kFileBytes, 42);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Transfer out;
    out.bounds.push_back(a.core.streamedFrameBound());
    Air air{0, 11, 22, kQuiet};
    CHECK(runUntil(a, b, air, kSeconds, [&] {
              if (a.core.streamedFrameBound() != out.bounds.back())
                  out.bounds.push_back(a.core.streamedFrameBound());
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    std::vector<std::uint8_t> received;
    out.delivered = b.core.takeFile(received) && received == file;
    out.key_downs = a.sent;
    out.members = membersPerBurst(b);
    out.announced = announcedPerBurst(b);
    out.underruns = a.core.underruns() + b.core.underruns();
    out.render_late = a.count(StationEventKind::RenderLate);
    out.chirps = takeDataChirps(a);
    return out;
}

}  // namespace

// Twice its declared bound: the schedule learns it from the first burst and every burst still
// goes whole. Three times: the first burst stops after its head (B hears none of it), and every
// later one goes whole at the learned bound, behind the Full anchor whatever its ACK named: the
// Short one leaves such a render no time (rendersInTime). Both deliver, no sample ever missing.
ULTRA_TEST(aSteadilySlowStationLearnsItsRenderAndDelivers) {
    const SampleTime declared = sender(0).frame_render_bound;
    // Every burst B heard decoded every member its descriptor announced: W, the last a tail's.
    const Transfer on_time = transfer(sender(0));
    CHECK(on_time.announced.size() == kFileBytes / 3000);
    CHECK(on_time.delivered && on_time.members == on_time.announced && on_time.underruns == 0);
    CHECK(on_time.bounds == std::vector<SampleTime>{declared});
    CHECK(std::ranges::count(on_time.chirps, sync::ChirpLength::Short) >= 1);
    for (const SampleTime slowdown : {SampleTime{2}, SampleTime{3}}) {
        const Transfer slow = transfer(sender(slowdown * declared));
        CHECK(slow.delivered && slow.underruns == 0 && slow.render_late == 0);
        CHECK(slow.members == on_time.announced && slow.announced == on_time.announced);
        CHECK((slow.bounds == std::vector<SampleTime>{declared, slowdown * declared}));
        // One stopped burst more at three times; none at two.
        CHECK(slow.key_downs == on_time.key_downs + (slowdown == 3 ? 1 : 0));
        if (slowdown == 3) CHECK(std::ranges::count(slow.chirps, sync::ChirpLength::Short) == 0);
    }
}

// The head of A's first burst stalls at three times the bound: that burst stops, the next is
// scheduled at the stall, and the one after is back at the declared lead.
ULTRA_TEST(aOneBurstStallCostsOneBurstsLead) {
    const SampleTime declared = sender(0).frame_render_bound;
    const Transfer stalled =
        transfer(sender(0, RenderStall{.burst = 0, .frame = 0, .cost = 3 * declared}));
    CHECK(stalled.delivered && stalled.underruns == 0 && stalled.render_late == 0);
    CHECK((stalled.bounds == std::vector<SampleTime>{declared, 3 * declared, declared}));
}

// A member deep in A's first burst stalls for ten seconds: the burst stops part-way (B decodes
// some of its members, not all). No burst can be scheduled at that render within the answer
// envelope: the next is reported (RenderLate, one underrun), starts at the latest legal time and
// stops before its first core, and the one after is back at the declared bound. The file arrives.
ULTRA_TEST(aStallPastTheAnswerEnvelopeIsReportedAndForgotten) {
    const SampleTime declared = sender(0).frame_render_bound;
    const SampleTime stall = 480'000;
    const Transfer stalled =
        transfer(sender(0, RenderStall{.burst = 0, .frame = 5, .cost = stall}));
    const std::size_t window = dataWindow(Band::Wide, kRung);
    CHECK(stalled.delivered);
    CHECK(!stalled.members.empty() && stalled.members.front() > 0 &&
          stalled.members.front() < window);
    CHECK(stalled.render_late == 1 && stalled.underruns == 1);
    CHECK((stalled.bounds == std::vector<SampleTime>{declared, stall, declared}));
}

// An operator hangs up while A's stopped burst's announced span is still running: the Disconnect
// waits for B's ACK of that burst, so nothing of A's keys between the stop and B's answer.
ULTRA_TEST(aHangUpInsideAStoppedBurstWaitsForTheAck) {
    Station a(sender(0, RenderStall{.burst = 0, .frame = 5, .cost = 480'000}));
    a.noise_floor = kNoClimbNoise;
    Station b(ofdmSettingsFor("W1AW", 44, kRung));
    CHECK(a.core.sendFile(fileOf(kFileBytes, 45)));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 46, 47};
    // Until A's first data key-down (stopped part-way) has left the air and B has decoded its
    // descriptor: A's last FrameSent is then that burst's, its frames' end after the descriptor.
    const auto descriptor_start = [&]() -> std::optional<SampleTime> {
        for (const StationEvent& e : b.frames_heard)
            if (e.frame_kind == rx::RxEventKind::DescriptorDecoded) return e.evidence.start;
        return std::nullopt;
    };
    while (!(descriptor_start() && !a.sent_at.empty() && a.sent_at.back() > *descriptor_start()) &&
           air.at < SampleTime{120} * 48'000)
        step(a, b, air, air.level);
    CHECK(descriptor_start().has_value());
    const std::vector<std::size_t> members = membersPerBurst(b);
    CHECK(members.size() == 1 && members.front() < dataWindow(Band::Wide, kRung));
    const SampleTime stopped = a.sent_at.back();
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, kSeconds, [&] {
              return a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    // A's stopped burst, B's answer after it, then A's Disconnect: A keyed nothing in between,
    // though its audio ended long before the span it announced.
    const std::vector<std::pair<SampleTime, SampleTime>> mine = transmissions(a);
    const std::vector<std::pair<SampleTime, SampleTime>> theirs = transmissions(b);
    // The stopped burst: the last of A's transmissions to start before its FrameSent.
    std::size_t burst = 0;
    while (burst + 1 < mine.size() && mine[burst + 1].first < stopped)
        ++burst;
    CHECK(burst + 1 < mine.size());
    if (burst + 1 >= mine.size()) return;
    SampleTime ack_end = -1;
    for (const auto& span : theirs)
        if (ack_end < 0 && span.first > mine[burst].second) ack_end = span.second;
    CHECK(ack_end > 0 && mine[burst + 1].first > ack_end);
    CHECK(a.core.underruns() == 0);
}

// The operator leaves before the burst reports. A late member misses its render deadline, so
// the last audio sample and the end the descriptor promises are different. B's ACK owns the
// turn after that promised end even though session has already dropped A's data sender.
ULTRA_TEST(aHangUpBeforeTheStopReportWaitsForTheAnnouncedTurn) {
    Station a(sender(0, RenderStall{.burst = 0, .frame = 11, .cost = 960'000}));
    Station b(ofdmSettingsFor("W1AW", 44, kRung));
    Air air{0, 46, 47};
    CHECK(a.core.sendFile(fileOf(kFileBytes, 45)));
    CHECK(a.core.call(callsignOf("W1AW")));
    const SampleTime start = firstBurstStart(a, b, air);
    CHECK(start > 0 && a.sent == 1 && a.core.transmitting());
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 60.0,
                   [&] { return b.saw(StationEventKind::Disconnected) && a.sent == 3; }) > 0.0);
    const auto mine = transmissions(a);
    const auto theirs = transmissions(b);
    CHECK(mine.size() == 3 && theirs.size() >= 2);
    if (mine.size() != 3 || theirs.size() < 2) return;
    // The stop cuts off whole members, well beyond a silent ramp at either edge.
    CHECK(mine[1].second + static_cast<SampleTime>(kPeriod) <
          start + fullBurstSamples(Band::Wide, kRung));
    CHECK(theirs[1].first > mine[1].second);
    CHECK(mine[2].first > theirs[1].second);
}

}  // namespace ultra::engine
