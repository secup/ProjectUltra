// Control frames under the OFDM anchor. The OFDM burst's anchor is the wide chirp every robust
// control frame opens with (sync::ofdmChirp(kWideOfdm) is kWideChirp), and a first burst and a
// control frame are both UpDown: a receiver expecting a burst must still hear a Connect, a
// Disconnect or any control frame (the CRC decides, never the chirp). Each case would otherwise
// read the frame as a burst of failed members.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr SampleTime kSecond = samplesFromMs(1000);
constexpr double kLevel = 0.014;  // A's bursts about 20 dB over the noise in 3 kHz (station_ofdm)

// How late after a frame's last sample on the air `station` can have its event (codex-cli,
// measured on 52609e15): the card's input latency, the receiver's step and analytic delay and the
// sample a fractional start may need, one capture period, and control's decode bound. These
// frames' reads, on clocks close to the station's, end within the bound on the analytic delay.
SampleTime decidedWithin(const StationSettings& settings) {
    return settings.keying.input_latency + kReceiverStep + kAnalyticDelayBound + 1 +
           static_cast<SampleTime>(kPeriod) + settings.decode_bound;
}

// B's call ended on A's Disconnect, A's last key-down (the Disconnect, then A's Ident): not before
// the Disconnect frame's last sample reached B's card (input_latency after it left the air: an
// answerer closing at its own last ACK would pass the upper bound alone), by that sample + 1 +
// decidedWithin, with a decoded frame from that key-down behind it, and B keyed nothing after it
// began (a burst's phantom ACK would) but its own Ident once the key-down was over.
void checkHeardTheDisconnect(const Station& a, const Station& b, const StationSettings& heard_by) {
    const auto mine = transmissions(a);
    CHECK(!mine.empty() && b.saw(StationEventKind::Disconnected));
    if (mine.empty()) return;
    const auto& disconnect = mine.back();
    const SampleTime frame_last =
        disconnect.second - session::CallControl::longFrameSamples(Band::Wide);
    const SampleTime closed = b.timeOf(StationEventKind::Disconnected);
    CHECK(closed >= frame_last + heard_by.keying.input_latency);
    CHECK(closed <= frame_last + 1 + decidedWithin(heard_by));
    // The Disconnect itself decoded: a frame whose span in B's stream, less input_latency, lies
    // inside A's key-down (the chirp's reading may round a sample before its first audible one).
    const bool heard =
        std::any_of(b.frames_heard.begin(), b.frames_heard.end(), [&](const StationEvent& frame) {
            const SampleTime from = frame.evidence.start - heard_by.keying.input_latency;
            const SampleTime to = frame.evidence.end - heard_by.keying.input_latency;
            return frame.frame_kind == rx::RxEventKind::FrameDecoded && to > disconnect.first &&
                   to <= disconnect.second && from >= disconnect.first - 1 && frame.at <= closed;
        });
    CHECK(heard);
    int after = 0;
    for (const auto& span : transmissions(b)) {
        if (span.first < disconnect.first) continue;
        ++after;
        // One long control frame, its first to last audible sample (its ControlSent comes with its
        // report, which a run stopped once the air settled may not have taken).
        const SampleTime frame = session::CallControl::longFrameSamples(Band::Wide);
        CHECK(span.first > disconnect.second && span.second - span.first < frame &&
              span.second - span.first >= frame - 4);
    }
    CHECK(after == 1);
}

}  // namespace

// The transfer's end: A's Disconnect follows B's last ACK, with B expecting a burst.
ULTRA_TEST(anOfdmReceiverHearsTheDisconnectAfterTheLastBurst) {
    Station a(ofdmSettingsFor("VE2ABC", 1));
    const StationSettings b_settings = ofdmSettingsFor("W1AW", 2);
    Station b(b_settings);
    CHECK(a.core.sendFile(fileOf(6000, 5)));
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(run(a, b, 300.0, kLevel) > 0.0);
    CHECK(b.saw(StationEventKind::FileReceived) && a.saw(StationEventKind::FileSent));
    checkHeardTheDisconnect(a, b, b_settings);
}

// A hangs up after its first burst is answered: its Disconnect arrives while B expects the next
// burst.
ULTRA_TEST(anOfdmReceiverHearsADisconnectMidTransfer) {
    Station a(ofdmSettingsFor("VE2ABC", 3));
    const StationSettings b_settings = ofdmSettingsFor("W1AW", 4);
    Station b(b_settings);
    Air air{0, 91, 92, kLevel};
    CHECK(a.core.sendFile(fileOf(20000, 6)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.answered == 0 && air.at < 120 * kSecond)
        step(a, b, air, kLevel);
    CHECK(a.answered == 1);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 120.0, [&] {
              return a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    CHECK(!b.saw(StationEventKind::FileReceived));
    checkHeardTheDisconnect(a, b, b_settings);
}

// The answerer's first ConnectAck is lost: its data expectation is already set (from the reply's
// commit), so A's Connect retry arrives under it. B answers the retry with a second ConnectAck
// (no ACK: no burst was read), and the call and the file go through.
ULTRA_TEST(anOfdmAnswererHearsTheConnectRetryAfterItsLostConnectAck) {
    Station a(ofdmSettingsFor("VE2ABC", 5));
    const StationSettings b_settings = ofdmSettingsFor("W1AW", 6);
    Station b(b_settings);
    Air air{0, 93, 94, kLevel};
    const std::vector<std::uint8_t> file = fileOf(3000, 7);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    a.deaf_to_peer = true;  // A hears none of B's first ConnectAck
    while ((b.sent == 0 || air.at < b.sent_at.front() + kSecond) && air.at < 60 * kSecond)
        step(a, b, air, kLevel);
    CHECK(b.sent == 1 && !a.saw(StationEventKind::Connected));
    a.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 300.0, [&] {
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    // B's first two key-downs are both ConnectAcks: the same length.
    const auto theirs = transmissions(b);
    CHECK(theirs.size() >= 2);
    if (theirs.size() >= 2) {
        const SampleTime first = theirs[0].second - theirs[0].first;
        const SampleTime second = theirs[1].second - theirs[1].first;
        CHECK(second >= first - static_cast<SampleTime>(kPeriod) &&
              second <= first + static_cast<SampleTime>(kPeriod));
    }
    CHECK(b.count(StationEventKind::Connected) == 1);
}

namespace {

// Steps until A hears the burst at `start` answered, B deaf for member 0's span (a period inside
// each edge).
void answerWithMemberZeroErased(Station& a, Station& b, Air& air, SampleTime start,
                                const tx::OfdmBurstLayout& layout) {
    const auto at = [&](std::size_t k) {
        return start + static_cast<SampleTime>(layout.lead + layout.places.memberStart(k));
    };
    const SampleTime from = at(0) + static_cast<SampleTime>(kPeriod);
    const SampleTime to = at(1) - static_cast<SampleTime>(kPeriod);
    const int answered = a.answered;
    while (a.answered == answered && air.at < start + 40 * kSecond) {
        const SampleTime heard = air.at - b.keying.input_latency;
        b.deaf_to_peer = heard >= from && heard + static_cast<SampleTime>(kPeriod) <= to;
        step(a, b, air, kLevel);
    }
    b.deaf_to_peer = false;
    CHECK(a.answered == answered + 1);
}

// B's verdicts on the burst A keyed at `start` (air), by place: W distinct places, the first failed
// and every other decoded. A clean burst, or a loss in another slot, fails it.
void checkOnlyMemberZeroLost(const Station& b, SampleTime start, SampleTime end, std::size_t w) {
    std::vector<StationEvent> burst;
    for (const StationEvent& frame : b.frames_heard) {
        const SampleTime chirp = frame.evidence.start - b.keying.input_latency;
        const bool member = frame.frame_kind == rx::RxEventKind::FrameDecoded ||
                            frame.frame_kind == rx::RxEventKind::FrameFailed;
        if (member && chirp >= start - 1 && chirp < end) burst.push_back(frame);
    }
    std::sort(burst.begin(), burst.end(), [](const StationEvent& x, const StationEvent& y) {
        return x.evidence.end < y.evidence.end;
    });
    CHECK(burst.size() == w);
    for (std::size_t k = 0; k < burst.size(); ++k) {
        if (k > 0) CHECK(burst[k].evidence.end > burst[k - 1].evidence.end);
        CHECK((burst[k].frame_kind == rx::RxEventKind::FrameDecoded) == (k > 0));
    }
}

}  // namespace

// codex-cli: the first burst's member 0 erased: B answers at the burst's layout end as for a whole
// burst (within its answerLateness), and A resends seq 0 in the next burst.
ULTRA_TEST(anOfdmBurstWithItsFirstMemberErasedIsAnsweredOnTime) {
    Station a(ofdmSettingsFor("VE2ABC", 7));
    a.noise_floor = kNoClimbNoise;
    const StationSettings b_settings = ofdmSettingsFor("W1AW", 8);
    Station b(b_settings);
    Air air{0, 95, 96, kLevel};
    const RungCode rung{5};
    const std::optional<rx::OfdmDataShape> data = rx::ofdmDataShape(phy::kWideOfdm, rung);
    CHECK(data.has_value());
    if (!data) return;
    const tx::OfdmBurstLayout layout =
        tx::ofdmBurstLayout(data->shape, dataWindow(Band::Wide, rung), true);
    const std::vector<std::uint8_t> file = fileOf(6000, 9);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    const SampleTime start = firstBurstStart(a, b, air);
    CHECK(start > 0);
    answerWithMemberZeroErased(a, b, air, start, layout);
    checkOnlyMemberZeroLost(b, start, start + static_cast<SampleTime>(layout.total),
                            dataWindow(Band::Wide, rung));
    const auto theirs = transmissions(b);
    CHECK(theirs.size() >= 2);
    if (theirs.size() >= 2) {
        const SampleTime end = start + static_cast<SampleTime>(layout.total);
        CHECK(theirs[1].first > end &&
              theirs[1].first <=
                  end + answerLateness(b_settings, static_cast<SampleTime>(kPeriod)));
    }
    CHECK(runUntil(a, b, air, 300.0, [&] {
              return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
          }) > 0.0);
    std::vector<std::uint8_t> received;
    CHECK(b.core.takeFile(received) && received == file);
    // The file fills more than one window and less than two (20 frames of 314 bytes at rung 5):
    // the hole at seq 0 goes first in the second burst and the rest with it, so the loss costs a
    // slot, not a turn: two bursts, as a clean run.
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, rung)));
    const std::size_t frames = (file.size() + link::kFileHeaderBytes + payload - 1) / payload;
    CHECK(frames > dataWindow(Band::Wide, rung) && frames < 2 * dataWindow(Band::Wide, rung));
    CHECK(a.answered == 2);
}

}  // namespace ultra::engine
