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

std::vector<float> render(std::optional<tx::TxFrame> frame, sync::ChirpLength chirp) {
    if (!frame) throw std::runtime_error("invalid short call frame");
    tx::TxJob job;
    job.frames.push_back(std::move(*frame));
    job.chirp = chirp;
    return tx::renderJob(job, sweep::kPeak, 0);
}

// The call's seq, which frames 3 and 4 both carry.
std::uint16_t callSeq(const sim::Random& trial) {
    return static_cast<std::uint16_t>(trial.child("short connect fields").next() >> 48U);
}

}  // namespace

ShortFrame shortSignature(Role role, wire::ControlCode code, const sim::Random& trial,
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
            .audio = render(tx::signatureTxFrame(word), sync::ChirpLength::Full),
            .to_caller = answer};
}

// Frame 3 is heard at first contact, before the caller has been identified.
// The receiver knows only the code the answer signature selected, never the seq.
ShortFrame shortConnect(wire::ControlCode code, const sim::Random& trial,
                        const TrialStations& stations, sync::ChirpLength chirp) {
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
    return {
        .request = {.kind = session::Acceptance::FirstContact,
                    .short_code = code,
                    .keys = {callee_key, callee_key}},
        .code = *spec,
        .info = controlBlock(frame, callee_key),
        .audio = render(tx::controlTxFrame(frame, tx::kControlModulation, code, callee_key), chirp),
        .chirp = chirp};
}

// Frame 4 is heard by a caller that knows the call: its seq, its peer and both keys, so it pins
// the frame's known bits (engine's expectShortReply).
ShortFrame shortConnectAck(wire::ControlCode code, const sim::Random& trial,
                           const TrialStations& stations, sync::ChirpLength chirp) {
    const auto spec = tx::shortCallCode(code);
    if (!spec) throw std::invalid_argument("unassigned frame 4 code");
    const auto callee = wire::hashCallsign(stations.callee);
    const auto callee_key = wire::callsignKey(stations.callee);
    const auto seq = callSeq(trial);
    auto fields = trial.child("short connect ack fields");
    const wire::ShortConnectAck body{
        .rung = RungCode{static_cast<std::uint8_t>(1 + (fields.next() >> 63U))},
        .codewords = 1,
        .selection_snr_db = static_cast<float>(fields.next() >> 59U) - 10.0F,
        .channel = wire::ChannelVerdict::Unmeasured,
        .deaf_after_ms = static_cast<std::uint16_t>(10 * (fields.next() >> 56U))};
    const wire::ControlFrame frame{seq, callee, wire::hashCallsign(stations.caller), body};
    return {
        .request = {.kind = session::Acceptance::FromPeer,
                    .peer = callee,
                    .call_seq = seq,
                    .short_code = code,
                    .keys = {wire::callsignKey(stations.caller), callee_key}},
        .code = *spec,
        .info = controlBlock(frame, callee_key),
        .audio = render(tx::controlTxFrame(frame, tx::kControlModulation, code, callee_key), chirp),
        .to_caller = true,
        .chirp = chirp};
}

SampleTime shortPeriod(const FrameSetup& channel) {
    return static_cast<SampleTime>(stationConfigs(channel)[1].card.period_samples);
}

engine::StationSettings shortStation(const ShortFrame& sent, const TrialStations& stations,
                                     const FrameSetup& channel, std::uint64_t seed) {
    const auto config = stationConfigs(channel)[1];
    auto settings = sweep::stationSettings(sent.to_caller ? kSender : kReceiver, config, seed);
    settings.callsign = sent.to_caller ? stations.caller : stations.callee;
    settings.short_attempts = 1;
    return settings;
}

rx::RobustReceiver shortReceiver(const ShortFrame& sent, const engine::StationSettings& settings) {
    const engine::ReadingStation station{wire::hashCallsign(settings.callsign),
                                         engine::readBudget(settings)};
    const auto expected = engine::callExpectation(sent.request, station);
    rx::RobustReceiver receiver(sync::kWideChirp, engine::stationShapes(), expected.accepts,
                                engine::shortCallReportLag(settings),
                                sync::chirpOf(Band::Wide, sync::ChirpLength::Short));
    engine::applyAcceptance(receiver, sent.request, station);
    return receiver;
}

Reception readShort(const ShortFrame& sent, const TrialStations& stations,
                    const FrameSetup& channel, std::uint64_t seed,
                    const std::function<void(const sim::LinkTruth&)>& on_link) {
    rx::RobustReceiver receiver = shortReceiver(sent, shortStation(sent, stations, channel, seed));
    return throughAir(channel, seed, sent.audio, receiver, on_link);
}

const rx::RxEvent* shortAccepted(const Reception& heard, const fec::CodeSpec& code,
                                 std::span<const std::uint8_t> sent, SampleTime period,
                                 sync::ChirpLength chirp) {
    const auto end =
        static_cast<SampleTime>(std::floor(heard.chirp_start)) +
        tx::robustFrameSamples(Band::Wide, tx::kControlModulation, code.air_bits, chirp);
    const auto due = end + engine::kReceiverStep + engine::kAnalyticDelayBound + period;
    for (std::size_t i = 0; i < heard.live.size(); ++i) {
        const auto& event = heard.events.at(i);
        if (event.kind != rx::RxEventKind::FrameDecoded) continue;
        const double error = static_cast<double>(event.evidence.start) - heard.chirp_start;
        const bool ok = std::abs(error) <= kFoundToleranceSamples && heard.live[i].at <= due &&
                        isShortFrame(event, code, sent);
        return ok ? &event : nullptr;
    }
    return nullptr;
}

bool isShortFrame(const rx::RxEvent& event, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent) {
    return event.kind == rx::RxEventKind::FrameDecoded &&
           event.modulation == tx::kControlModulation && event.code == code &&
           std::ranges::equal(event.info, sent);
}

bool shortDecoded(const Reception& heard, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent, SampleTime period, sync::ChirpLength chirp) {
    return shortAccepted(heard, code, sent, period, chirp) != nullptr;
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
    const auto decoded = [&](const ShortFrame& sent) {
        const Reception heard = readShort(sent, stations, channel, air);
        return shortDecoded(heard, sent.code, sent.info, shortPeriod(channel));
    };
    ShortResult result{.signature = std::nullopt,
                       .frame3 = decoded(shortConnect(point_.code, trial, stations))};
    if (point_.role)
        result.signature = decoded(shortSignature(*point_.role, point_.code, trial, stations));
    return result;
}

}  // namespace ultra::robustfer
