// M5 S3 end to end: an OFDM sender that hears no ACK for two windows steps down one OFDM rung on
// its own, re-cuts its unacknowledged bytes at the new rung's capacity in a new epoch, and its
// descriptor announces the epoch; the receiver adopts it from the descriptor, and the file is
// delivered exactly once although B already holds the first burst's bytes under the old seqs. Two
// windows more unheard take the sender across to rung 3, where a DATA frame announces the epoch.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

// 8PSK then QPSK: B's decoded members tell the rungs apart by their modulation.
constexpr RungCode kFirst{8};
constexpr RungCode kStepped{7};

std::size_t capacityOf(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, rung)));
}

// B enters the third burst expecting 8PSK. The descriptor changes it to QPSK.
// A reducer still given the old rung loses every reading even when the file arrives.
void checkFirstSteppedWindow(const Station& b) {
    int burst = 0;
    std::size_t members = 0;
    for (const StationEvent& event : b.frames_heard) {
        if (event.frame_kind == rx::RxEventKind::DescriptorDecoded ||
            event.frame_kind == rx::RxEventKind::DescriptorLost) {
            ++burst;
            if (burst == 3) CHECK(event.frame_kind == rx::RxEventKind::DescriptorDecoded);
        }
        if (burst != 3 || event.frame_kind != rx::RxEventKind::FrameDecoded) continue;
        ++members;
        CHECK(event.modulation == rungOfCode(kStepped)->modulation);
        const auto& data = event.evidence.data_evidence;
        CHECK(data.carriers == phy::kWideOfdm.carriers);
        for (const double value : data.information.per_bit)
            CHECK(std::isfinite(value) && value >= 0.0 && value <= 1.0);
    }
    CHECK(members == dataWindow(Band::Wide, kStepped));
}

}  // namespace

ULTRA_TEST(anOfdmSenderUnheardTwiceStepsDownAndTheReceiverAdopts) {
    CHECK(capacityOf(kFirst) != capacityOf(kStepped));  // the step re-cuts
    Station a(ofdmSettingsFor("VE2ABC", 1, kFirst));
    a.noise_floor = kNoClimbNoise;
    Station b(ofdmSettingsFor("W1AW", 2, kFirst));
    // Two windows of 13 frames at the first rung and some.
    const std::vector<std::uint8_t> file = fileOf(capacityOf(kFirst) * 30, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22, kQuiet};
    const SampleTime start = firstBurstStart(a, b, air);
    CHECK(start > 0);
    // A hears none of B's answers to its first two bursts: it keys its Connect, those two, and
    // the third, stepped down, before it hears again.
    a.deaf_to_peer = true;
    const double cut = runUntil(a, b, air, 120.0, [&] { return a.sent >= 4; });
    CHECK(cut > 0.0);
    a.deaf_to_peer = false;
    const double took = runUntil(a, b, air, 400.0, [&] {
        const bool a_done =
            a.saw(StationEventKind::FileSent) || a.saw(StationEventKind::TransferFailed);
        return a_done && b.saw(StationEventKind::Disconnected);
    });
    std::printf(
        "re-cut at rung %u: %zu bytes, %d key-downs, %td ACKs heard, %.1f s after the cut\n",
        static_cast<unsigned>(kStepped.value), file.size(), a.sent,
        a.count(StationEventKind::AckHeard), took);
    CHECK(took > 0.0);
    CHECK(a.saw(StationEventKind::FileSent) && !a.saw(StationEventKind::TransferFailed));
    CHECK(b.saw(StationEventKind::FileReceived));
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    checkFirstSteppedWindow(b);
}

namespace {

// Four ACKs lost: 8PSK twice, QPSK twice, then rung 3, not the OFDM rung below. B adopts the robust
// re-cut and answers it, and delivers the file once: one of two frames, which it has held since the
// first burst, or a long one, whose four bursts were each the opening's two slots.
void crossAfterFourLostAnswers(std::size_t frames) {
    Station a(ofdmSettingsFor("VE2ABC", 1, kFirst));
    Station b(ofdmSettingsFor("W1AW", 2, kFirst));
    const std::vector<std::uint8_t> file = fileOf(capacityOf(kFirst) * frames, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22, kQuiet};
    CHECK(firstBurstStart(a, b, air) > 0);
    a.deaf_to_peer = true;
    CHECK(runUntil(a, b, air, 240.0, [&] { return a.sent >= 6; }) > 0.0);
    a.deaf_to_peer = false;
    CHECK(b.saw(StationEventKind::FileReceived) == (frames == 2));
    CHECK(!a.saw(StationEventKind::FileSent));
    std::vector<std::uint32_t> bursts;
    for (const std::uint32_t slots : a.data_frames_sent)
        if (slots > 0) bursts.push_back(slots);
    CHECK(bursts.size() == 5);
    if (frames > 2)
        CHECK(std::ranges::count(bursts, link::kOpeningSlots) == 4 &&
              bursts.back() == dataWindow(Band::Wide, RungCode{3}));
    const double took = runUntil(a, b, air, 400.0, [&] {
        const bool a_done =
            a.saw(StationEventKind::FileSent) || a.saw(StationEventKind::TransferFailed);
        return a_done && b.saw(StationEventKind::Disconnected);
    });
    CHECK(took > 0.0);
    std::vector<RungCode> rungs;
    for (const RungCode rung : a.rungs_sent)
        if (rung != kNoRung) rungs.push_back(rung);
    const std::vector<RungCode> walk{kFirst, kFirst, kStepped, kStepped, RungCode{3}};
    CHECK(rungs.size() >= walk.size() && std::equal(walk.begin(), walk.end(), rungs.begin()));
    CHECK(a.saw(StationEventKind::FileSent) && !a.saw(StationEventKind::TransferFailed));
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file && !b.core.takeFile(received));
}

}  // namespace

ULTRA_TEST(anOfdmSenderUnheardFourTimesCrossesAndTheReceiverAdopts) {
    crossAfterFourLostAnswers(2);
}

ULTRA_TEST(aShortOpeningUnheardFourTimesCrossesAndDeliversOnce) {
    crossAfterFourLostAnswers(20);
}

}  // namespace ultra::engine
