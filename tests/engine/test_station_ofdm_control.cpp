// M5 slice 1: control frames under the OFDM anchor (Codex on f40ed977, P1). The OFDM burst's
// anchor is the wide chirp every robust control frame opens with (sync::ofdmChirp(kWideOfdm) is
// kWideChirp), and a first burst and a control frame are both UpDown: a receiver expecting a
// burst must still hear a Connect, a Disconnect or any control frame (the CRC decides, never the
// chirp). Each case would otherwise read the frame as a burst of failed members.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "rx/data_shape.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr SampleTime kSecond = 48000;
constexpr double kLevel = 0.014;  // A's bursts about 20 dB over the noise in 3 kHz (station_ofdm)

// How late after a frame's last sample on the air `station` can have its event (codex-cli,
// measured on 52609e15): the card's input latency, the receiver's step and analytic delay and the
// sample a fractional start may need, one capture period, and control's decode bound
// (answerLateness's receiving half).
SampleTime decidedWithin(const StationSettings& settings) {
    return settings.keying.input_latency + kReceiverStep + kAnalyticDelayBound + 1 +
           static_cast<SampleTime>(kPeriod) + settings.decode_bound;
}

// B's call ended on A's Disconnect, A's last key-down: by its last sample + 1 + decidedWithin,
// and B keyed nothing after it began (a burst's phantom ACK would).
void checkHeardTheDisconnect(const Station& a, const Station& b, const StationSettings& heard_by) {
    const auto mine = transmissions(a);
    CHECK(!mine.empty() && b.saw(StationEventKind::Disconnected));
    if (mine.empty()) return;
    const auto& disconnect = mine.back();
    CHECK(b.timeOf(StationEventKind::Disconnected) <=
          disconnect.second + 1 + decidedWithin(heard_by));
    for (const auto& span : transmissions(b))
        CHECK(span.first < disconnect.first);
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

// After A connects: its first burst's first audible sample, the layout's sample 0 (its precursor).
SampleTime firstBurstStart(Station& a, Station& b, Air& air) {
    while (!a.saw(StationEventKind::Connected) && air.at < 60 * kSecond)
        step(a, b, air, kLevel);
    const SampleTime connected = air.at;
    SampleTime start = -1;
    while (start < 0 && air.at < connected + 10 * kSecond) {
        step(a, b, air, kLevel);
        for (SampleTime t = connected; t < static_cast<SampleTime>(a.air.size()) && start < 0; ++t)
            if (a.airAt(t) != 0.0F) start = t;
    }
    return start;
}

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

}  // namespace

// codex-cli: the first burst's member 0 erased: B answers at the burst's layout end as for a whole
// burst (within its answerLateness), and A resends seq 0 in the next burst.
ULTRA_TEST(anOfdmBurstWithItsFirstMemberErasedIsAnsweredOnTime) {
    Station a(ofdmSettingsFor("VE2ABC", 7));
    const StationSettings b_settings = ofdmSettingsFor("W1AW", 8);
    Station b(b_settings);
    Air air{0, 95, 96, kLevel};
    const RungCode rung{5};
    const std::optional<rx::OfdmDataShape> data = rx::ofdmDataShape(kDataOfdmGeometry, rung);
    CHECK(data.has_value());
    if (!data) return;
    const tx::OfdmBurstLayout layout = tx::ofdmBurstLayout(data->shape, dataWindow(rung));
    const std::vector<std::uint8_t> file = fileOf(6000, 9);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    const SampleTime start = firstBurstStart(a, b, air);
    CHECK(start > 0);
    answerWithMemberZeroErased(a, b, air, start, layout);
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
}

}  // namespace ultra::engine
