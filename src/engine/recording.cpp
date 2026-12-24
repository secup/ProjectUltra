#include "engine/recording.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <utility>
#include <variant>

#include "audio/wav_file.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_settings.hpp"
#include "fec/codec.hpp"
#include "rx/band_receiver.hpp"
#include "rx/robust_receiver.hpp"
#include "session/control_check.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

std::optional<wire::ControlFrame> standaloneIdent(const IdentRecording& ident) {
    const auto station = wire::makeCallsign(ident.station);
    if (!station) return std::nullopt;
    const auto peer = ident.peer ? wire::makeCallsign(*ident.peer) : std::nullopt;
    if (ident.peer && !peer) return std::nullopt;
    const wire::StationHash from = wire::hashCallsign(*station);
    const wire::StationHash to = peer ? wire::hashCallsign(*peer) : wire::kEveryStation;
    if (from == to) return std::nullopt;
    // Outside a call there is no Connect sequence to echo.
    return wire::ControlFrame{
        .seq = 0, .from = from, .to = to, .body = wire::Ident{*station, peer}};
}

struct Stations {
    wire::Callsign caller;
    wire::Callsign callee;
    wire::StationHash from = wire::hashCallsign(caller);
    wire::StationHash to = wire::hashCallsign(callee);
    std::uint32_t callee_key = wire::callsignKey(callee);
    std::uint32_t outgoing_key = wire::callPairKey(from, to, callee_key);
    std::uint32_t incoming_key = wire::callPairKey(to, from, callee_key);

    bool matches(const wire::ControlFrame& frame) const {
        const bool outgoing = frame.from == from && frame.to == to;
        const bool incoming = frame.from == to && frame.to == from;
        if (const auto* call = std::get_if<wire::Connect>(&frame.body))
            return outgoing && call->caller == caller;
        if (const auto* answer = std::get_if<wire::ConnectAck>(&frame.body))
            return incoming && answer->answerer == callee;
        if (std::holds_alternative<wire::ShortConnect>(frame.body)) return outgoing;
        if (std::holds_alternative<wire::ShortConnectAck>(frame.body) ||
            std::holds_alternative<wire::ConnectNak>(frame.body))
            return incoming;
        return outgoing || incoming;
    }
};

std::optional<Stations> stationsOf(RecordingCall call) {
    const auto caller = wire::makeCallsign(call.caller);
    const auto callee = wire::makeCallsign(call.callee);
    if (!caller || !callee) return std::nullopt;
    const Stations stations{*caller, *callee};
    if (stations.from == stations.to) return std::nullopt;
    return stations;
}

// The recording may start after the choice of code. Use the receiver's actual code at
// each read. ControlCheck checks that the frame kind can travel at that code.
struct RecordedControls {
    std::optional<Stations> stations;

    bool operator()(std::span<const std::uint8_t> info, const fec::CodeSpec& code) const {
        if (info.size() != wire::kLongBlockBytes && info.size() != wire::kShortBlockBytes)
            return false;
        const auto key = wire::keyOfBlock(info);
        if (key != wire::publicKey() &&
            (!stations || (key != stations->outgoing_key && key != stations->incoming_key)))
            return false;
        const auto frame = wire::openControl(info);
        if (!frame) return false;
        const bool ident = std::holds_alternative<wire::Ident>(frame->body);
        if (!ident && (!stations || !stations->matches(*frame))) return false;
        std::optional<wire::ControlCode> choice;
        for (const auto& entry : tx::kShortCallCodes)
            if (entry.spec == code) choice = entry.choice;
        const auto callee = ident ? 0U : stations->callee_key;
        const session::ControlCheck check(session::Acceptance::FromPeer, frame->to, frame->from,
                                          choice, {callee, callee});
        return check(info, code);
    }

    std::optional<wire::Callsign> sender(const std::optional<wire::ControlFrame>& frame) const {
        if (!stations || !frame || std::holds_alternative<wire::Ident>(frame->body))
            return std::nullopt;
        return frame->from == stations->from ? stations->caller : stations->callee;
    }
};

// Give the detector one step of quiet before sample zero: its fractional estimate of a chirp
// right at the edge can round down to the preceding sample. Return times on the file's clock.
constexpr SampleTime kLead = rx::RobustReceiver::kStepSamples;

std::vector<RecordedFrame> onFileClock(std::vector<rx::RxEvent>& events, SampleTime end,
                                       const RecordedControls& controls) {
    std::vector<RecordedFrame> frames;
    frames.reserve(events.size());
    for (auto& event : events) {
        auto& evidence = event.evidence;
        if (evidence.start >= end || evidence.end <= kLead) continue;
        evidence.start = std::max(evidence.start, kLead) - kLead;
        evidence.end -= kLead;
        if (event.burst_end) *event.burst_end -= kLead;
        const auto control = decodedControl(event);
        frames.push_back(
            {.event = std::move(event), .control = control, .sender = controls.sender(control)});
    }
    // The bands decide independently, and a failed frame can take longer than a decoded one.
    std::ranges::stable_sort(frames, {},
                             [](const RecordedFrame& f) { return f.event.evidence.start; });
    return frames;
}

std::vector<RecordedFrame> hearRecording(std::span<const float> samples,
                                         const RecordedControls& controls) {
    std::vector<rx::BandListening> bands;
    bands.reserve(kBands.size());
    for (const Band band : kBands)
        bands.push_back({.band = band, .shapes = stationShapes(band)});
    rx::BandReceiver receiver(bands, controls);
    std::vector<rx::RxEvent> events;
    const std::array<float, kLead> silence{};
    const SampleTime end = kLead + static_cast<SampleTime>(samples.size());
    receiver.push(silence, events);
    while (!samples.empty()) {
        const auto count = std::min(samples.size(), silence.size());
        receiver.push(samples.first(count), events);
        samples = samples.subspan(count);
    }
    // decidedThrough is exclusive. A last chirp can still be waiting for a longer shape.
    while (receiver.decidedThrough() < end)
        receiver.push(silence, events);
    return onFileClock(events, end, controls);
}

}  // namespace

bool writeIdent(const std::filesystem::path& path, const IdentRecording& ident, std::string& error,
                ExistingRecording existing) {
    error.clear();
    const auto frame = standaloneIdent(ident);
    if (!frame || indexOf(ident.band) >= kBands.size()) {
        error = "expected a valid band, station callsign and optional distinct peer";
        return false;
    }
    auto encoded =
        tx::controlTxFrame(*frame, tx::kControlModulation, std::nullopt, wire::publicKey());
    if (!encoded) {
        error = "could not encode Ident";
        return false;
    }
    tx::TxJob job{};
    job.band = ident.band;
    job.frames.push_back(std::move(*encoded));
    const audio::WavAudio wav{.sample_rate_hz = kSampleRateHz,
                              .samples = tx::renderJob(job, StationSettings{}.peak, 0)};
    if (existing == ExistingRecording::Refuse) return audio::createWav(path, wav, error);
    if (audio::writeWav(path, wav)) return true;
    error = "could not write WAV";
    return false;
}

std::optional<std::vector<RecordedFrame>> readRecording(const std::filesystem::path& path,
                                                        std::size_t channel, std::string& error,
                                                        std::optional<RecordingCall> call) {
    error.clear();
    RecordedControls controls{};
    if (call) {
        controls.stations = stationsOf(*call);
        if (!controls.stations) {
            error = "expected valid caller and callee callsigns with distinct addresses";
            return std::nullopt;
        }
    }
    const auto wav = audio::readWav(path, channel, error);
    if (!wav) return std::nullopt;
    if (wav->sample_rate_hz != kSampleRateHz) {
        error = "expected a 48 kHz WAV";
        return std::nullopt;
    }
    if (!std::ranges::all_of(wav->samples, [](float sample) { return std::isfinite(sample); })) {
        error = "non-finite WAV sample";
        return std::nullopt;
    }
    return hearRecording(wav->samples, controls);
}

}  // namespace ultra::engine
