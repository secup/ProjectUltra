// Two inline StationCores over the simulated air, both on wideband QPSK R1/2 (rung 5).
// B reads A's descriptor and members and answers each burst from its announced end.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "link/turns.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rx/rx_event.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kOfdmRung{5};

// The in-band (3 kHz) SNR B hears A's longest key-down at: its power through the path over the
// air's noise in 3 kHz (the noise is white over 24 kHz, level its RMS).
double heardSnrDb(const Station& a, double level) {
    std::pair<SampleTime, SampleTime> longest{0, -1};
    for (const auto& span : transmissions(a))
        if (span.second - span.first > longest.second - longest.first) longest = span;
    double power = 0.0;
    for (SampleTime t = longest.first; t <= longest.second; ++t)
        power += static_cast<double>(a.airAt(t)) * a.airAt(t);
    power *= kPathGain * kPathGain / static_cast<double>(longest.second - longest.first + 1);
    return dbFromPowerRatio(power / (level * level * kSnrNoiseBandwidthHz / (kSampleRateHz / 2.0)));
}

// Every value of a member's information: in [0, 1] (`finite`) or unavailable.
bool everyPerBit(const phy::MemberInformation& information, bool finite) {
    return std::all_of(information.per_bit.begin(), information.per_bit.end(), [&](double v) {
        return finite ? std::isfinite(v) && v >= 0.0 && v <= 1.0 : std::isnan(v);
    });
}

}  // namespace

// The level puts A's data bursts about 20 dB over the noise in 3 kHz (printed, checked 18-23 dB).
ULTRA_TEST(aFileCrossesInOfdmBursts) {
    constexpr double kLevel = 0.014;
    Station a(ofdmSettingsFor("VE2ABC", 1, kOfdmRung));
    a.noise_floor = kNoClimbNoise;
    Station b(ofdmSettingsFor("W1AW", 2, kOfdmRung));
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kOfdmRung)));
    // 20 frames exactly (the stream's header rides in the first): 13 + 7, two bursts.
    const std::vector<std::uint8_t> file = fileOf(payload * 20 - link::kFileHeaderBytes, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    const double took = run(a, b, 300.0, kLevel);
    const double snr = heardSnrDb(a, kLevel);
    std::printf("OFDM rung 5: %zu bytes in %.1f s, %td ACKs heard, B heard the data at %.1f dB\n",
                file.size(), took, a.count(StationEventKind::AckHeard), snr);
    CHECK(snr > 18.0 && snr < 23.0);
    CHECK(a.saw(StationEventKind::Connected) && b.saw(StationEventKind::Connected));
    CHECK(b.saw(StationEventKind::FileReceived));
    CHECK(a.saw(StationEventKind::FileSent) && !a.saw(StationEventKind::TransferFailed));
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    // One full window and one tail carry the 20 frames on a clean channel.
    CHECK(a.count(StationEventKind::AckHeard) == 2 && a.answered == 2);
    CHECK(b.saw(StationEventKind::Disconnected) && !b.saw(StationEventKind::TransferFailed));
    CHECK(took > 0.0);
    // The station's reducer reached rx: each decoded DATA member carries its information for all
    // ten OFDM targets, each descriptor none (it is no DATA member).
    int members = 0;
    int descriptors = 0;
    for (const StationEvent& event : b.frames_heard) {
        const phy::OfdmDataEvidence& data = event.evidence.data_evidence;
        if (event.frame_kind == rx::RxEventKind::FrameDecoded && data.carriers > 0) {
            ++members;
            CHECK(everyPerBit(data.information, true));
        }
        if (event.frame_kind == rx::RxEventKind::DescriptorDecoded) {
            ++descriptors;
            CHECK(everyPerBit(data.information, false));
        }
    }
    std::printf("B decoded %d DATA members and %d descriptors\n", members, descriptors);
    CHECK(members >= 20 && descriptors >= 1);
}

// The caller's own reading of the ConnectAck sizes its first burst (link.md, The opening): two
// slots on a clean path, its window where it reads its peer near the first rung. The next fills the
// window.
ULTRA_TEST(theSetupsReadingSizesTheFirstBurst) {
    const auto window = static_cast<std::uint32_t>(dataWindow(Band::Wide, kOfdmRung));
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kOfdmRung)));
    for (const bool near_first : {false, true}) {
        Station a(ofdmSettingsFor("VE2ABC", 1, kOfdmRung));
        if (near_first) a.noise_floor = kNoClimbNoise;
        Station b(ofdmSettingsFor("W1AW", 2, kOfdmRung));
        const auto file = fileOf(payload * 2 * window, 5);
        CHECK(a.core.sendFile(file));
        CHECK(a.core.call(callsignOf("W1AW")));
        CHECK(run(a, b, 300.0, 0.014) > 0.0);
        std::vector<std::uint32_t> bursts;
        for (const std::uint32_t frames : a.data_frames_sent)
            if (frames > 0) bursts.push_back(frames);
        CHECK(bursts.size() == 3 && bursts[0] == (near_first ? window : link::kOpeningSlots) &&
              bursts[1] == window);
        std::vector<std::uint8_t> received;
        CHECK(b.core.takeFile(received) && received == file);
    }
}

// One byte beyond a full window leaves a single frame for the tail. Both descriptors
// must report the actual slot counts, including the copies of that last frame.
ULTRA_TEST(aFullOfdmWindowAndItsShortTailAnnounceTheirActualLengths) {
    Station a(ofdmSettingsFor("VE2ABC", 1, kOfdmRung));
    a.noise_floor = kNoClimbNoise;
    Station b(ofdmSettingsFor("W1AW", 2, kOfdmRung));
    const auto window = dataWindow(Band::Wide, kOfdmRung);
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kOfdmRung)));
    const auto file = fileOf(payload * window + 1 - link::kFileHeaderBytes, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 300.0, 0.014) > 0.0);
    CHECK(b.saw(StationEventKind::FileReceived) && a.saw(StationEventKind::FileSent));
    CHECK(a.count(StationEventKind::AckHeard) == 2 && a.answered == 2);
    CHECK(a.failed_why.empty() && b.failed_why.empty());
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    std::vector<std::uint32_t> bursts;
    for (const std::uint32_t frames : a.data_frames_sent)
        if (frames > 0) bursts.push_back(frames);
    // The last frame alone, behind the Short chirp the first answer named.
    CHECK(bursts.size() == 2 && bursts.front() == window && bursts.back() == 1);
    std::vector<std::uint32_t> announced;
    for (const StationEvent& event : b.frames_heard)
        if (event.frame_kind == rx::RxEventKind::DescriptorDecoded) {
            CHECK(event.data_rung == kOfdmRung);
            announced.push_back(event.data_frames);
        }
    CHECK(announced == bursts);
}

// A short call answered on an OFDM rung (session.md, A short call): frame 3 offers every rung's
// waveform, so the answer names the answerer's OFDM rung, and the caller's setup builds its OFDM
// sender there. The file crosses in OFDM members.
ULTRA_TEST(aShortCallAnsweredOnOfdmCarriesTheFileInOfdm) {
    StationSettings caller = ofdmSettingsFor("VE2ABC", 1, kOfdmRung);
    StationSettings answerer = ofdmSettingsFor("W1AW", 2, kOfdmRung);
    caller.short_attempts = 1;
    answerer.short_attempts = 1;
    Station a(caller);
    Station b(answerer);
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, kOfdmRung)));
    const std::vector<std::uint8_t> file = fileOf(payload * 4, 5);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 300.0, 0.014) > 0.0);
    CHECK(a.connected.size() == 1 && b.connected.size() == 1);
    if (a.connected.empty() || b.connected.empty()) return;
    CHECK(a.connected[0].short_call && b.connected[0].short_call);
    CHECK(a.connected[0].data_rung == kOfdmRung && b.connected[0].data_rung == kOfdmRung);
    CHECK(b.saw(StationEventKind::FileReceived) && a.saw(StationEventKind::FileSent));
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    const auto ofdm_member = [](const StationEvent& event) {
        return event.frame_kind == rx::RxEventKind::FrameDecoded &&
               event.evidence.data_evidence.carriers > 0;
    };
    CHECK(std::ranges::count_if(b.frames_heard, ofdm_member) >= 4);
}

}  // namespace ultra::engine
