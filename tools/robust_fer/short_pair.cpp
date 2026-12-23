#include "robust_fer/short_pair.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "robust_fer/control.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/traffic.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "rx/short_read.hpp"
#include "session/control_check.hpp"
#include "sim/random.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {
namespace {

using Role = wire::SignatureKind;

struct Sent {
    engine::AcceptanceRequest request;
    fec::CodeSpec code;
    std::vector<std::uint8_t> info;
    std::vector<float> audio;
};

std::vector<float> render(std::optional<tx::TxFrame> frame,
                          sync::ChirpLength chirp = sync::ChirpLength::Full) {
    if (!frame) throw std::runtime_error("invalid short call frame");
    tx::TxJob job;
    job.chirp = chirp;
    job.frames.push_back(std::move(*frame));
    return tx::renderJob(job, sweep::kPeak, 0);
}

Sent signature(Role role, wire::ControlCode code, const sim::Random& trial,
               const TrialStations& stations) {
    const auto callee = wire::hashCallsign(stations.callee);
    const auto callee_key = wire::callsignKey(stations.callee);
    const auto deaf = static_cast<std::uint8_t>(trial.child("signature class").next() >> 60U);
    const bool answer = role == Role::Answer;
    const wire::Signature word{role, callee, deaf, answer ? std::optional(code) : std::nullopt};
    const auto info = wire::packSignature(word);
    const auto own = answer ? wire::callsignKey(stations.caller) : callee_key;
    return {.request = {.kind = answer ? session::Acceptance::FromPeer
                                       : session::Acceptance::FirstContact,
                        .peer = answer ? callee : wire::kNoStation,
                        .signature_calls = !answer,
                        .answer_from = answer ? callee : wire::kNoStation,
                        .keys = {own, callee_key}},
            .code = tx::signatureCode(role),
            .info = {info.begin(), info.end()},
            .audio = render(tx::signatureTxFrame(word))};
}

// Frame 3 is heard at first contact, before the caller has been identified.
// The receiver knows only the code the answer signature selected, never the seq.
Sent third(wire::ControlCode code, const sim::Random& trial, const TrialStations& stations,
           sync::ChirpLength chirp = sync::ChirpLength::Full) {
    const auto spec = tx::shortCallCode(code);
    const auto callee_key = wire::callsignKey(stations.callee);
    if (!spec) throw std::invalid_argument("unassigned frame 3 code");
    auto fields = trial.child("short connect fields");
    const auto seq = static_cast<std::uint16_t>(fields.next() >> 48U);
    const wire::ShortConnect body{
        .waveform_mask = robustWaveformMask(),
        .forced_rung = kNoRung,
        .forced_codewords = 0,
        .deaf_after_ms = static_cast<std::uint16_t>(10 * (fields.next() >> 56U)),
        .answer_code =
            (fields.next() >> 63U) != 0 ? wire::ControlCode::Bits224 : wire::ControlCode::Bits336};
    const wire::ControlFrame frame{seq, wire::hashCallsign(stations.caller),
                                   wire::hashCallsign(stations.callee), body};
    return {.request = {.kind = session::Acceptance::FirstContact,
                        .short_code = code,
                        .keys = {callee_key, callee_key}},
            .code = *spec,
            .info = controlBlock(frame, callee_key),
            .audio =
                render(tx::controlTxFrame(frame, tx::kControlModulation, code, callee_key), chirp)};
}

Reception listen(const Sent& sent, const TrialStations& stations, const FrameSetup& channel,
                 std::uint64_t seed) {
    const auto config = stationConfigs(channel)[1];
    const bool at_caller = sent.request.answer_from != wire::kNoStation;
    auto settings = sweep::stationSettings(at_caller ? kSender : kReceiver, config, seed);
    settings.callsign = at_caller ? stations.caller : stations.callee;
    settings.short_attempts = 1;
    const engine::ReadingStation station{wire::hashCallsign(settings.callsign),
                                         engine::readBudget(settings)};
    const auto expected = engine::callExpectation(sent.request, station);
    const auto shapes = engine::stationShapes(Band::Wide);
    rx::RobustReceiver receiver(Band::Wide, shapes, expected.accepts,
                                engine::shortCallReportLag(settings, settings.band),
                                sync::chirpOf(Band::Wide, sync::ChirpLength::Short));
    engine::applyAcceptance(receiver, sent.request, station);
    return throughAir(channel, seed, sent.audio, receiver);
}

bool decoded(const Reception& heard, const Sent& sent, const FrameSetup& channel,
             sync::ChirpLength chirp = sync::ChirpLength::Full) {
    const auto period = static_cast<SampleTime>(stationConfigs(channel)[1].card.period_samples);
    return shortDecoded(heard, sent.code, sent.info, period, chirp);
}

bool readOne(const Sent& sent, const TrialStations& stations, const FrameSetup& channel,
             std::uint64_t seed) {
    return decoded(listen(sent, stations, channel, seed), sent, channel);
}

}  // namespace

bool shortDecoded(const Reception& heard, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent, SampleTime period, sync::ChirpLength chirp) {
    const auto end =
        static_cast<SampleTime>(std::floor(heard.chirp_start)) +
        tx::robustFrameSamples(Band::Wide, tx::kControlModulation, code.air_bits, chirp);
    const auto due = end + engine::kReceiverStep + engine::kAnalyticDelayBound + period;
    for (std::size_t i = 0; i < heard.live.size(); ++i) {
        const auto& event = heard.events.at(i);
        if (event.kind != rx::RxEventKind::FrameDecoded) continue;
        const double error = static_cast<double>(event.evidence.start) - heard.chirp_start;
        return std::abs(error) <= kFoundToleranceSamples && heard.live[i].at <= due &&
               event.modulation == tx::kControlModulation && event.code == code &&
               std::ranges::equal(event.info, sent);
    }
    return false;
}

ShortResult ShortRunner::run(std::uint64_t seed) const {
    const sim::Random trial(seed);
    const auto stations = drawStations(seed);
    FrameSetup channel{};
    channel.fading = point_.fading;
    channel.snr_db = point_.snr_db;
    // Recreate both cards and the path from the same seed at the same sample.
    // A longer frame consumes more of that draw but cannot shift the next trial.
    const auto air = trial.child("air").next();
    ShortResult result{
        .signature = std::nullopt,
        .frame3 = readOne(third(point_.code, trial, stations), stations, channel, air)};
    if (point_.role)
        result.signature =
            readOne(signature(*point_.role, point_.code, trial, stations), stations, channel, air);
    return result;
}

ChirpResult ChirpRunner::run(std::uint64_t seed) const {
    const sim::Random trial(seed);
    const auto stations = drawStations(seed);
    FrameSetup channel{};
    channel.fading = point_.fading;
    channel.snr_db = point_.snr_db;
    channel.dial_hz = point_.dial_hz;
    channel.clock_ppm = point_.clock_ppm;
    const Sent call = signature(Role::Call, point_.code, trial, stations);
    const Reception before = listen(call, stations, channel, trial.child("air before").next());
    ChirpResult result;
    std::optional<sync::CfoPrior> prior;
    if (decoded(before, call, channel)) {
        const auto event =
            std::ranges::find(before.events, rx::RxEventKind::FrameDecoded, &rx::RxEvent::kind);
        const rx::FrameEvidence& heard = event->evidence;
        result.reading_db = heard.channel_snr_db;
        prior = engine::namedChirpPrior({.band = heard.band,
                                         .start = heard.start,
                                         .cfo_hz = heard.cfo_hz,
                                         .span_hz = heard.cfo_span_hz},
                                        heard.start + samplesFromSeconds(kShortPriorAgeS));
        result.named = prior->bound_hz < rx::kWideShortPriorLimitHz;
    }
    const auto air = trial.child("air").next();
    result.full = readOne(third(point_.code, trial, stations), stations, channel, air);
    if (!result.named) return result;
    constexpr auto kShort = sync::ChirpLength::Short;
    Sent brief = third(point_.code, trial, stations, kShort);
    brief.request.short_chirp = prior;
    result.brief = decoded(listen(brief, stations, channel, air), brief, channel, kShort);
    return result;
}

}  // namespace ultra::robustfer
