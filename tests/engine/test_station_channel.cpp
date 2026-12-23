// OFDM channel history belongs to a call. A rate change within it keeps the history,
// but another call from the same station starts with no evidence from the first.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/band_receiver.hpp"
#include "rx/data_shape.hpp"
#include "rx/prior_pool.hpp"
#include "session/call_control.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"

namespace ultra::engine {

namespace {

constexpr SampleTime kSecond = samplesFromMs(1000);
constexpr RungCode kFirst{5};  // wideband QPSK
constexpr wire::StationHash kCaller{0x1234};
constexpr wire::StationHash kAnswerer{0x5678};
constexpr std::uint16_t kSeq = 11;

session::DataSetup setup(session::CallRole role, RungCode rung, std::uint16_t seq) {
    session::DataSetup call{};
    call.role = role;
    call.peer = role == session::CallRole::Caller ? kAnswerer : kCaller;
    call.seq = seq;
    call.first_rung = rung;
    return call;
}

// One frame's file: a tail burst at the floor (link.md, The tail), the descriptor and two members.
constexpr std::size_t kSlots = kWideOfdmLastFrameFloor;

std::vector<float> trainingBurst() {
    DataSender sender(setup(session::CallRole::Caller, kFirst, kSeq), kCaller,
                      link_fixture::encodedFile(station_pair::fileOf(100, 7)));
    const auto job = sender.nextJob(0);
    CHECK(job && job->frames.size() == kSlots);
    if (!job) return {};
    const auto burst = tx::renderJob(*job, 0.5, 0);
    // Quiet on either side for acquisition and the last frame's decision.
    std::vector<float> samples(kSecond);
    samples.insert(samples.end(), burst.begin(), burst.end());
    samples.resize(samples.size() + kSecond);
    return samples;
}

ReceiverRequest listen(RungCode rung, std::uint16_t seq, SampleTime at) {
    const DataReceiver data(setup(session::CallRole::Answerer, rung, seq), kAnswerer);
    ReceiverRequest request{};
    request.kind = ReceiverRequest::Kind::Expectation;
    request.expectation = data.expectation();
    const auto& burst = request.expectation.ofdm_burst;
    CHECK(burst && burst->settled_rung == rung);
    request.from = at;
    return request;
}

}  // namespace

ULTRA_TEST(aRateChangeKeepsChannelEvidenceButARedialDropsIt) {
    const std::array listening{
        rx::BandListening{.band = Band::Wide, .shapes = stationShapes(Band::Wide)}};
    rx::BandReceiver receiver(
        listening, session::ControlCheck(session::Acceptance::FirstContact, kAnswerer, kCaller,
                                         std::nullopt, session::CallKeys{}));
    rx::AckReceiver acks{Band::Wide};
    ReceiverRequest call{};
    call.acceptance = {session::Acceptance::FromPeer, kCaller, 0, kSeq};
    CHECK(applyRequest(receiver, acks, call, {.me = kAnswerer}, 0));
    CHECK(applyRequest(receiver, acks, listen(kFirst, kSeq, 0), {.me = kAnswerer}, 0));
    const auto audio = trainingBurst();
    std::vector<rx::RxEvent> events;
    receiver.push(audio, events);
    const auto end = static_cast<SampleTime>(audio.size());
    CHECK(end < samplesFromSeconds(rx::kPriorMemoryS));
    CHECK(receiver.channelEvidenceFrames() == 1 + kSlots);
    CHECK(std::ranges::count(events, rx::RxEventKind::DescriptorDecoded, &rx::RxEvent::kind) == 1);

    // Only the rung changes. The next Connect changes only the call sequence.
    constexpr RungCode kNext{8};
    CHECK(applyRequest(receiver, acks, listen(kNext, kSeq, end), {.me = kAnswerer}, end));
    CHECK(receiver.channelEvidenceFrames() == 1 + kSlots);
    ReceiverRequest redial{};
    redial.acceptance = {session::Acceptance::FromPeer, kCaller, end, kSeq + 1};
    CHECK(!sameAcceptance(call.acceptance, redial.acceptance));
    CHECK(applyRequest(receiver, acks, redial, {.me = kAnswerer}, end));
    CHECK(receiver.channelEvidenceFrames() == 0);
    CHECK(applyRequest(receiver, acks, listen(kNext, kSeq + 1, end), {.me = kAnswerer}, end));
    CHECK(receiver.channelEvidenceFrames() == 0);
}

namespace {

using station_pair::Air;
using station_pair::Station;

// B closes in its first ACK turn. It misses A's confirming Disconnect, so the
// next Connect from A has to end the closing before B can take the new call.
void closeWithoutConfirmation(Station& a, Station& b, Air& air) {
    // More than one window at rung 5, so the transfer still needs B's answer.
    CHECK(a.core.sendFile(station_pair::fileOf(6000, 2)));
    CHECK(a.core.call(station_pair::callsignOf("W1AW")));
    const SampleTime start = firstBurstStart(a, b, air);
    CHECK(start > 0);
    CHECK(b.core.hangUp());
    while (!a.saw(StationEventKind::TransferFailed) && air.at < start + 60 * kSecond)
        step(a, b, air, air.level);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::PeerClosed});
    b.deaf_to_peer = true;
    const int sent = a.sent;
    while ((a.sent == sent || a.core.transmitting()) && air.at < start + 90 * kSecond)
        step(a, b, air, air.level);
    CHECK(a.sent > sent && a.saw(StationEventKind::Disconnected));
    CHECK(b.count(StationEventKind::Disconnected) == 1);
    b.deaf_to_peer = false;
}

const StationEvent* descriptorAfter(const Station& station, SampleTime start) {
    for (const StationEvent& event : station.frames_heard)
        if (event.evidence.start >= start && event.frame_kind == rx::RxEventKind::DescriptorDecoded)
            return &event;
    return nullptr;
}

// The places of an anchored burst at kFirst, from its anchor's start (the evidence's start).
sync::OfdmBurstPlaces placesOfFirst() {
    const std::size_t window = dataWindow(Band::Wide, kFirst);
    const std::optional<phy::OfdmShape> shape =
        phy::ofdmShape(phy::kWideOfdm, kFirst, rx::ofdmDataCode(*rungOfCode(kFirst)).air_bits);
    CHECK(shape.has_value());
    if (!shape) return {};
    return tx::ofdmBurstLayout(*shape, window, true).places;
}

}  // namespace

ULTRA_TEST(aRedialWhileClosingReadsTheNewDescriptorLikeAFreshStation) {
    const StationSettings settings = station_pair::ofdmSettingsFor("W1AW", 28, kFirst);
    Station a(station_pair::ofdmSettingsFor("VE2ABC", 27, kFirst));
    Station b(settings);
    Air air{0, 87, 88, 0.014};  // about 20 dB over the noise in 3 kHz
    closeWithoutConfirmation(a, b, air);
    const StationEvent* first = descriptorAfter(b, 0);
    CHECK(first != nullptr);
    if (!first) return;
    // The redial's descriptor must arrive while B still holds the old call's frames, or a fresh
    // reading would be trivial: B keeps each frame rx::kPriorMemoryS from its own start, and the
    // newest it decoded is the old burst's last member.
    const sync::OfdmBurstPlaces places = placesOfFirst();
    const SampleTime trained =
        first->evidence.start + static_cast<SampleTime>(places.memberStart(places.members - 1));

    // The reference station hears silence until the redial, then exactly B's
    // capture. Run its clock to the same sample without transmitting on the air.
    Station fresh(settings);
    const SampleTime redial = air.at;
    for (SampleTime t = 0; t < redial; t += static_cast<SampleTime>(station_pair::kPeriod))
        (void)fresh.core.period(fresh.heard, fresh.played);
    CHECK(fresh.core.now() == redial);
    CHECK(a.core.sendFile(station_pair::fileOf(100, 7)));
    CHECK(a.core.call(station_pair::callsignOf("W1AW")));
    const SampleTime expiry = trained + samplesFromSeconds(rx::kPriorMemoryS);
    // History is queried at the descriptor's start, while B holds its newest frame. The burst
    // containing it may finish after expiry, so allow its report to arrive and check the air time
    // below.
    while (!descriptorAfter(b, redial) && air.at < expiry + kMaxBurstSamples) {
        step(a, b, air, air.level);
        (void)fresh.core.period(b.heard, fresh.played);
        fresh.poll();
    }
    CHECK(b.count(StationEventKind::Connected) == 2);
    CHECK(fresh.count(StationEventKind::Connected) == 1);
    const StationEvent* next = descriptorAfter(b, redial);
    const StationEvent* cold = descriptorAfter(fresh, redial);
    CHECK(next && cold);
    if (!next || !cold) return;
    // History is asked for at the descriptor's start, the anchor's length after the evidence's.
    CHECK(next->evidence.start + static_cast<SampleTime>(places.anchor_samples) < expiry);
    CHECK(next->evidence.start == cold->evidence.start);
    CHECK(std::isfinite(next->evidence.bit_information));
    CHECK(next->evidence.bit_information == cold->evidence.bit_information);
}

}  // namespace ultra::engine
