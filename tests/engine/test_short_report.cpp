// The short-call sync report and the station's later decoded frame are separate events.
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/resampler.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "rx/air.hpp"
#include "rx/rx_event.hpp"
#include "sim/card.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_air.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using sync::ChirpOrder;
constexpr auto kCall = wire::SignatureKind::Call;

struct Capture {
    std::vector<float> audio;
    SampleTime start = 0;
    SampleTime end = 0;
};

// A one-member burst renders the signature itself and lets both sweep orders
// exercise sync. The card clock stretches the lead, sweeps, payload and tail alike.
Capture captureCall(const StationSettings& settings, ChirpOrder order, int ppm, SampleTime lead) {
    const auto call =
        tx::signatureTxFrame({kCall, wire::hashCallsign(settings.callsign), 0, std::nullopt});
    CHECK(call.has_value());
    if (!call) return {};
    tx::TxJob job{};
    job.shape = tx::TxShape::RobustBurst;
    job.order = order;
    job.frames.push_back(*call);
    const auto audio = tx::renderJob(job, settings.peak, 0);
    CHECK(static_cast<SampleTime>(audio.size()) == tx::signatureSamples(Band::Wide, kCall));
    std::vector<float> played(static_cast<std::size_t>(lead));
    played.insert(played.end(), audio.begin(), audio.end());
    const double ratio = 1.0 + fractionFromPpm(static_cast<double>(ppm));
    Capture heard;
    heard.start = static_cast<SampleTime>(std::floor(static_cast<double>(lead) * ratio));
    // Round the end down: a fractional last sample earns no extra reporting time.
    heard.end = static_cast<SampleTime>(std::floor(static_cast<double>(played.size()) * ratio));
    played.resize(played.size() + audio.size());  // let even the default detector report
    dsp::Resampler card(sim::kCardResampler, kSampleRateHz, 1.0 / ratio);
    card.process(played, heard.audio);
    return heard;
}

// StationCore exposes FrameHeard after decoding, not the raw sync report. Feed its
// configured detector alongside the actual station on identical complete callbacks.
// Neither may borrow samples from the next callback or a recording's finish().
void checkReport(const StationSettings& settings, const Capture& heard, ChirpOrder order,
                 SampleTime period) {
    sync::ChirpDetector detector(sync::kWideChirp, 1.0,
                                 shortCallReportLag(settings, settings.band));
    std::vector<sync::ChirpDetection> found;
    StationCore station(settings);
    std::vector<float> played(static_cast<std::size_t>(period));
    std::array<StationEvent, 8> events{};
    SampleTime reported = -1;
    SampleTime decoded = -1;
    const auto code = tx::signatureCode(kCall);
    for (SampleTime n = period; n <= static_cast<SampleTime>(heard.audio.size()); n += period) {
        const auto chunk =
            std::span(heard.audio).subspan(static_cast<std::size_t>(n - period), played.size());
        detector.push(chunk, found);
        if (reported < 0 && !found.empty()) reported = n;
        station.period(chunk, played);
        for (const auto& event : std::span(events).first(station.poll(events))) {
            if (event.kind != StationEventKind::FrameHeard) continue;
            CHECK(event.frame_kind == rx::RxEventKind::FrameDecoded);
            CHECK(event.evidence.chirp_order == order);
            CHECK(event.code == code);
            decoded = n;
        }
        if (reported >= 0 && decoded >= 0) break;
    }
    CHECK(found.size() == 1);
    if (found.empty()) return;
    CHECK(found.front().order == order);
    CHECK(std::abs(found.front().start - heard.start) <= sync::kChirpMargin);
    CHECK(reported - heard.end <= kAnalyticDelayBound);
    // Also catch a station built without the bound. Its decoded frame can additionally
    // need the first read's tail, one receiver step and rounding to a card boundary.
    const auto tail = static_cast<SampleTime>(rx::test::firstReadTail({Modulation::Spread, code}));
    CHECK(decoded >= reported);
    CHECK(decoded - heard.end <= tail + kAnalyticDelayBound + kReceiverStep + period);
}

}  // namespace

ULTRA_TEST(shortCallChirpsReachTheStationWithinTheAnalyticAllowance) {
    auto settings = station_pair::settingsFor("W1AW", 14);
    settings.decode_bound = 0;  // no simulated CPU hold after the input is available
    CHECK(!shortCallReportLag(settings, settings.band));
    settings.short_attempts = 1;
    CHECK(shortCallReportLag(settings, settings.band).has_value());
    for (const auto lead : {sync::test::kLead, kReceiverStep + 1})
        for (const auto order : sync::test::kOrders)
            for (const int ppm : {-100, 0, 100}) {
                const Capture heard = captureCall(settings, order, ppm, lead);
                checkReport(settings, heard, order, static_cast<SampleTime>(station_pair::kPeriod));
                checkReport(settings, heard, order, kReceiverStep);
            }
}

}  // namespace ultra::engine
