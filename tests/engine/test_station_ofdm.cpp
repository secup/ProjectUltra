// M5 slice 1 end to end: two StationCores, Inline, over the simulated air of the M3 transfer tests,
// both given one OFDM data rung (wideband QPSK R1/2, rung 5). A calls B with a file queued; the
// file goes in OFDM bursts (the anchor chirp, then the members, no descriptor), B answers each
// from the burst's end, and the call ends.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kOfdmRung{5};

StationSettings ofdmSettings(const char* callsign, std::uint64_t seed) {
    StationSettings settings = settingsFor(callsign, seed);
    settings.data_rung = kOfdmRung;
    return settings;
}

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
    return 10.0 * std::log10(power / (level * level * 3000.0 / 24000.0));
}

}  // namespace

// The level puts A's data bursts about 20 dB over the noise in 3 kHz (printed, checked 18-23 dB).
ULTRA_TEST(aFileCrossesInOfdmBursts) {
    constexpr double kLevel = 0.014;
    Station a(ofdmSettings("VE2ABC", 1));
    Station b(ofdmSettings("W1AW", 2));
    const std::size_t payload =
        wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(kOfdmRung)));
    const std::vector<std::uint8_t> file = fileOf(payload * 20, 5);  // 20 frames: 2 bursts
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
    // Two bursts of at most 13 members carry 20 frames: every ACK answered, one per burst.
    const std::ptrdiff_t acks = a.count(StationEventKind::AckHeard);
    CHECK(acks >= 2 && acks == a.answered);
    CHECK(b.saw(StationEventKind::Disconnected) && !b.saw(StationEventKind::TransferFailed));
    CHECK(took > 0.0);
}

}  // namespace ultra::engine
