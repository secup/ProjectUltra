#include "robust_fer/short_pair.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "phy/robust.hpp"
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

std::vector<float> render(Band band, std::optional<tx::TxFrame> frame,
                          sync::ChirpLength chirp = sync::ChirpLength::Full) {
    if (!frame) throw std::runtime_error("invalid short call frame");
    tx::TxJob job;
    job.band = band;
    job.chirp = chirp;
    job.frames.push_back(std::move(*frame));
    return tx::renderJob(job, sweep::kPeak, 0);
}

Sent signature(Band band, Role role, wire::ControlCode code, const sim::Random& trial,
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
            .audio = render(band, tx::signatureTxFrame(word))};
}

// Frame 3 is heard at first contact, before the caller has been identified.
// The receiver knows only the code the answer signature selected, never the seq.
Sent third(Band band, wire::ControlCode code, const sim::Random& trial,
           const TrialStations& stations, sync::ChirpLength chirp = sync::ChirpLength::Full) {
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
            .audio = render(
                band, tx::controlTxFrame(frame, tx::kControlModulation, code, callee_key), chirp)};
}

Reception listen(const Sent& sent, const TrialStations& stations, const FrameSetup& channel,
                 std::uint64_t seed) {
    const auto config = stationConfigs(channel)[1];
    const bool at_caller = sent.request.answer_from != wire::kNoStation;
    auto settings = sweep::stationSettings(at_caller ? kSender : kReceiver, config, seed);
    settings.callsign = at_caller ? stations.caller : stations.callee;
    settings.short_attempts = 1;
    settings.band = channel.band;
    const engine::ReadingStation station{wire::hashCallsign(settings.callsign),
                                         engine::readBudget(settings)};
    const auto expected = engine::callExpectation(sent.request, station);
    const auto shapes = engine::stationShapes(channel.band);
    rx::RobustReceiver receiver(channel.band, shapes, expected.accepts,
                                engine::shortCallReportLag(settings, settings.band),
                                sync::chirpOf(channel.band, sync::ChirpLength::Short));
    engine::applyAcceptance(receiver, sent.request, station);
    return throughAir(channel, seed, sent.audio, receiver);
}

bool decoded(const Reception& heard, const Sent& sent, const FrameSetup& channel,
             sync::ChirpLength chirp = sync::ChirpLength::Full) {
    const auto period = static_cast<SampleTime>(stationConfigs(channel)[1].card.period_samples);
    return shortDecoded(heard, sent.code, sent.info,
                        shortFrameDue(channel.band, heard.chirp_start, sent.code, period, chirp));
}

bool readOne(const Sent& sent, const TrialStations& stations, const FrameSetup& channel,
             std::uint64_t seed) {
    return decoded(listen(sent, stations, channel, seed), sent, channel);
}

// How far past a control frame's last symbol its reader looks, over the widest span rx gives it at
// first contact: 500 Hz's longer chips reach further.
SampleTime readTail(Band band, std::size_t air_bits) {
    const sync::ChirpGeometry& chirp = sync::chirpOf(band);
    const phy::RobustFrameRead widest{.timing_span_samples = 3.0 * chirp.lock_spread_samples,
                                      .cfo_span_hz = sync::phantomBoundHz(chirp)};
    const auto reader = phy::robustModem(band, tx::kControlModulation).make_reader(air_bits);
    return static_cast<SampleTime>(std::ceil(reader->tailSamples(widest)));
}

}  // namespace

SampleTime shortFrameDue(Band band, double chirp_start, const fec::CodeSpec& code,
                         SampleTime period, sync::ChirpLength chirp) {
    return static_cast<SampleTime>(std::floor(chirp_start)) +
           tx::robustFrameSamples(band, tx::kControlModulation, code.air_bits, chirp) +
           readTail(band, code.air_bits) + engine::kReceiverStep + engine::kAnalyticDelayBound +
           period;
}

bool shortDecoded(const Reception& heard, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent, SampleTime due) {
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
    ShortResult result{.signature = std::nullopt,
                       .frame3 = readOne(third(channel.band, point_.code, trial, stations),
                                         stations, channel, air)};
    if (point_.role)
        result.signature =
            readOne(signature(channel.band, *point_.role, point_.code, trial, stations), stations,
                    channel, air);
    return result;
}

ChirpResult ChirpRunner::run(std::uint64_t seed) const {
    const sim::Random trial(seed);
    const auto stations = drawStations(seed);
    const FrameSetup& channel = point_.channel;
    const Sent call = signature(channel.band, Role::Call, point_.code, trial, stations);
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
        // At 500 Hz a prior past the short chirp's own bound is read at the chirp's estimate.
        result.named =
            std::isfinite(prior->bound_hz) &&
            (channel.band == Band::Narrow || prior->bound_hz < rx::kWideShortPriorLimitHz);
    }
    const auto air = trial.child("air").next();
    result.full =
        readOne(third(channel.band, point_.code, trial, stations), stations, channel, air);
    if (!result.named) return result;
    constexpr auto kShort = sync::ChirpLength::Short;
    Sent brief = third(channel.band, point_.code, trial, stations, kShort);
    brief.request.short_chirp = prior;
    result.brief = decoded(listen(brief, stations, channel, air), brief, channel, kShort);
    return result;
}

}  // namespace ultra::robustfer
