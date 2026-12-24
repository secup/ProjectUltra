// Two callers under one offer (session.md, A first burst): both heard the answer and sent, the
// second stronger and just behind the first's header. The call is the first's; nothing of the
// second's burst enters it, though the receiver, still under the offer, opened it.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_sender.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/callsign_item.hpp"
#include "link/file_stream.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_types.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

constexpr RungCode kRung{4};

StationSettings autoSettings(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.short_attempts = 1;
    settings.data_rung = kNoRung;
    return settings;
}

// The first burst `caller` sends W1AW: one member, behind the Short chirp.
std::vector<float> firstBurstOf(const char* caller) {
    const auto callee = callsignOf("W1AW");
    session::DataSetup setup{};
    setup.role = session::DataRole::Sender;
    setup.peer = wire::hashCallsign(callee);
    setup.keys = {wire::callsignKey(callsignOf(caller)), wire::callsignKey(callee)};
    setup.seq = 999;
    setup.first_rung = kRung;
    setup.first_chirp = sync::ChirpLength::Short;
    setup.deaf_after = 4800;
    setup.peer_deaf_after = 4800;
    setup.callsign_item = true;
    setup.by_burst = true;
    const auto stream = link::encodeFile(fileOf(20, 9)).value_or(link::FileStream{});
    setup.payload_bytes = static_cast<std::uint16_t>(stream.bytes.size());
    const link::CallsignItem name = link::encodeCallsignItem(callsignOf(caller));
    DataSender sender(setup, wire::hashCallsign(callsignOf(caller)), stream, 0.0, name);
    const auto job = sender.nextJob(0);
    CHECK(job.has_value());
    return job ? tx::renderJob(*job, 0.5, 0) : std::vector<float>{};
}

// A's first burst from its first audible sample to its header's last.
SampleTime headerSamples() {
    const auto data = rx::ofdmDataShape(phy::kWideOfdm, kRung);
    if (!data) return 0;
    const auto layout = tx::ofdmBurstLayout(data->shape, 1, true, true, sync::ChirpLength::Short);
    return static_cast<SampleTime>(layout.total - phy::frameSamples(data->shape)) -
           static_cast<SampleTime>(layout.lead);
}

}  // namespace

ULTRA_TEST(aSecondCallersFirstBurstStaysOutOfTheCall) {
    Station a{autoSettings("VE2ABC", 1)};
    Station b{autoSettings("W1AW", 2)};
    const auto file = fileOf(60, 7);
    const std::vector<float> second = firstBurstOf("K1ABC");
    CHECK(a.core.sendFile(file));
    Air air{0, 11, 22, kQuiet};
    CHECK(a.core.call(callsignOf("W1AW")));
    CHECK(runUntil(a, b, air, 60, [&] { return !b.controls_sent.empty(); }) >= 0);
    // A's burst is the next it keys.
    const auto quiet_from = static_cast<std::ptrdiff_t>(a.air.size());
    SampleTime start = -1;
    const SampleTime until = air.at + samplesFromMs(3'500);
    while (air.at < until) {
        a.capture(b, air.at, air.noise_a, air.level);
        b.capture(a, air.at, air.noise_b, air.level);
        if (start < 0) {
            const auto first = std::find_if(a.air.begin() + quiet_from, a.air.end(),
                                            [](float x) { return x != 0.0F; });
            if (first != a.air.end()) start = first - a.air.begin();
        }
        for (std::size_t i = 0; start >= 0 && i < kPeriod; ++i) {
            const SampleTime at = air.at + static_cast<SampleTime>(i) - b.keying.input_latency -
                                  (start + headerSamples());
            if (at >= 0 && at < static_cast<SampleTime>(second.size()))
                b.heard[i] += second[static_cast<std::size_t>(at)];
        }
        playCaptured(a, b, air);
    }
    // Both headers were read under the offer, the first's own first.
    std::vector<StationEvent> heads;
    std::ranges::copy_if(b.frames_heard, std::back_inserter(heads), [](const StationEvent& e) {
        return e.frame_kind == rx::RxEventKind::DescriptorDecoded;
    });
    CHECK(heads.size() == 2 && heads[0].evidence.start < heads[1].evidence.start);
    CHECK(b.connected.size() == 1 &&
          b.connected.front().peer == wire::hashCallsign(callsignOf("VE2ABC")));
    CHECK(!b.saw(StationEventKind::FileReceived));
    // The first's member was lost under the second: its repeat brings the file, whole.
    CHECK(runUntil(a, b, air, 90, [&] { return a.saw(StationEventKind::FileSent); }) >= 0);
    std::vector<std::uint8_t> got;
    CHECK(b.core.takeFile(got) && got == file && !b.core.takeFile(got));
    CHECK(b.failed_why.empty() && b.connected.size() == 1);
}

}  // namespace ultra::engine
