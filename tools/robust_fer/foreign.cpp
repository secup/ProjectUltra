#include "robust_fer/foreign.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "link/turn_timing.hpp"
#include "robust_fer/frame.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "session/call_settings.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "sim/random.hpp"
#include "sweep_common/stations.hpp"
#include "tx/signature_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::robustfer {
namespace {

using Event = engine::StationEvent;
using Kind = engine::StationEventKind;
using Job = session::ControlJob;

// A PTT source as in the single-frame sweeps. The start is set only once the listener
// is ready. The independent card plays silence until then.
class Source : public sim::CardClient {
   public:
    explicit Source(std::span<const float> audio) : audio_(audio) {}

    void schedule(SampleTime start) { start_ = start; }

    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        const SampleTime first = next_;
        const auto length = static_cast<SampleTime>(audio_.size());
        for (float& sample : played) {
            const SampleTime k = next_++ - start_;
            sample =
                start_ >= 0 && k >= 0 && k < length ? audio_[static_cast<std::size_t>(k)] : 0.0F;
        }
        return start_ >= 0 && first < start_ + length + sweep::kPttTail;
    }

   private:
    std::span<const float> audio_;
    SampleTime next_ = 0;
    SampleTime start_ = -1;
};

// Like the minute noise control, drop the card's input prefill before starting
// the receiver clock. No period after that is skipped or resampled by the tool.
class NoiseStation final : public sweep::Station {
   public:
    using sweep::Station::Station;
    bool priming = true;

    bool period(std::span<const float> heard, std::span<float> played) override {
        if (!priming) return sweep::Station::period(heard, played);
        std::ranges::fill(played, 0.0F);
        return false;
    }
};

// The station announces whole 10 ms ticks rounded up, then a signature class.
// Schedule the interfering chirp at the middle of session's actual reply window.
SampleTime windowCentre(const engine::StationSettings& settings, SampleTime end,
                        SampleTime period) {
    constexpr SampleTime kTick = 480;
    const SampleTime bound = audio::deafAfterBound(settings.keying, period);
    const auto ticks = static_cast<std::uint8_t>((bound + kTick - 1) / kTick);
    const auto ms = wire::deafAfterClassMs(wire::deafAfterClass(ticks));
    const auto window = link::replyWindow(end, sweep::samplesOf(static_cast<double>(ms) / 1000.0));
    return std::midpoint(window.earliest, window.latest);
}

// Wait for the listener's real transmission. Its own call never contributes a reply.
SampleTime callEnd(sim::Air& air, sweep::Station& listener, const wire::Callsign& peer,
                   SampleTime period) {
    if (!listener.core.call(peer)) throw std::runtime_error("listener refused the call");
    std::array<Event, 16> events{};
    while (air.now() < engine::kMaxBurstSamples) {
        air.run(period);
        // Consume the key-down itself, even if ControlSent filled the previous poll.
        while (const auto n = listener.core.poll(events))
            for (const auto& event : std::span(events).first(n))
                if (event.kind == Kind::FrameSent) return event.at;
    }
    throw std::runtime_error("listener never keyed the call signature");
}

struct Arrival {
    SampleTime start;
    SampleTime period;
    SampleTime hold;
};

bool timely(const Event& event, const Arrival& signal, wire::SignatureKind role) {
    const auto end = signal.start + tx::signatureSamples(Band::Wide, role);
    const auto due = end + engine::kReceiverStep + engine::kAnalyticDelayBound + signal.period;
    const auto error = static_cast<double>(event.evidence.start - signal.start);
    // Inline releases a frame at push end plus the station's CPU hold.
    return std::abs(error) <= kFoundToleranceSamples && event.at - signal.hold <= due;
}

void observe(StationReply& out, const Event& event, bool window,
             const std::optional<Arrival>& signal = std::nullopt) {
    if (event.kind == Kind::DecodeWork) {
        out.work += event.work;
    }
    if (event.kind == Kind::FrameHeard) {
        if (event.frame_kind != rx::RxEventKind::FrameDecoded) return;
        ++out.decoded;
        const auto role = window ? wire::SignatureKind::Answer : wire::SignatureKind::Call;
        if (event.code != tx::signatureCode(role)) return;
        if (out.decoded == 1 && signal && timely(event, *signal, role)) out.first = event.signature;
    }
    const auto reply = window ? Job::ShortConnect : Job::AnswerSignature;
    if (event.kind == Kind::ControlSent && event.control == reply && out.first) out.replied = true;
    if (event.kind == Kind::FrameSent) ++out.keyed;
}

// No caller follows an idle station's answer with frame 3. Allow that frame's whole
// turn, the first burst an answer naming a cap waits for, the caller's full Connect behind both
// (at the longest frame's length) and then the closing Ident, as in CallControl::calleeIdentOver.
// The maximum announced deaf time bounds every turn. Poll once more for the
// playout report.
SampleTime identLimit(SampleTime answer_end, SampleTime period) {
    constexpr auto kDeaf = session::kMaxDeafAfter;
    const auto longest = session::CallControl::longFrameSamples(Band::Wide);
    const auto third = link::replyWindow(answer_end, kDeaf);
    const auto burst = engine::missedTurnSamples(Band::Wide, kOfdmRungCodes.front(), kDeaf, kDeaf) +
                       session::kMaxAnswerLateness;
    const auto connect = link::afterLatestAnswer(link::replyWindow(longest, kDeaf), longest, kDeaf);
    const auto closing =
        link::replyWindow(link::afterLatestAnswer(third, longest, kDeaf) + burst + connect, 0);
    return link::afterLatestAnswer(closing, longest, kDeaf) + period;
}

StationReply listenThrough(sim::Air& air, sweep::Station& station, const Arrival& signal,
                           bool window, SampleTime until) {
    StationReply out;
    std::array<Event, 16> events{};
    std::optional<SampleTime> closing;
    bool ident = false;
    while (air.now() < until || closing) {
        if (closing && air.now() >= *closing)
            throw std::runtime_error("missing closing Ident after signature answer");
        air.run(signal.period);
        while (const auto n = station.core.poll(events)) {
            for (const auto& event : std::span(events).first(n)) {
                // A caller's full redial ends its trial: deaf from its start, and no reply.
                if (window && event.kind == Kind::ControlSent && event.control == Job::Connect)
                    return out;
                observe(out, event, window, signal);
                if (window) continue;
                if (!closing && event.kind == Kind::ControlSent &&
                    event.control == Job::AnswerSignature)
                    closing = identLimit(event.at, signal.period);
                if (event.kind == Kind::ControlSent) ident = event.control == Job::Ident;
                if (event.kind == Kind::FrameSent && ident) closing.reset();
            }
        }
    }
    return out;
}

}  // namespace

void checkStationReports() {
    constexpr auto kRole = wire::SignatureKind::Call;
    constexpr Arrival kSignal{10'000, 480, 720};
    Event event{};
    event.kind = Kind::DecodeWork;
    event.work.reads = 2;
    event.work.rereads = 1;
    event.work.chirps = 1;
    event.work.candidates = 3;
    StationReply out;
    observe(out, event, false);
    if (out.decoded || out.work != event.work)
        throw std::runtime_error("lost work on push without verdict");

    event.kind = Kind::FrameHeard;
    event.frame_kind = rx::RxEventKind::FrameDecoded;
    event.code = tx::signatureCode(kRole);
    event.signature = wire::Signature{kRole, {0xABCDEF}, 3, std::nullopt};
    event.evidence.start = kSignal.start;
    event.at = kSignal.start + tx::signatureSamples(Band::Wide, kRole) + engine::kReceiverStep +
               engine::kAnalyticDelayBound + kSignal.period + kSignal.hold;
    observe(out, event, false, kSignal);
    if (!out.first || out.work != event.work)
        throw std::runtime_error("lost timely signature or charged work twice");
    // A control and its FrameSent are one key-down. A second, unlabelled one counts too.
    Event sent{};
    sent.kind = Kind::ControlSent;
    sent.control = Job::AnswerSignature;
    observe(out, sent, false);
    sent.kind = Kind::FrameSent;
    observe(out, sent, false);
    observe(out, sent, false);
    if (out.keyed != 2 || !out.replied) throw std::runtime_error("wrong key-down count");
    StationReply late;
    ++event.at;
    observe(late, event, false, kSignal);
    if (late.first || late.decoded != 1) throw std::runtime_error("accepted late signature");
    --event.at;
    observe(late, event, false, kSignal);
    if (late.first) throw std::runtime_error("replaced the first acceptance");
    StationReply shifted;
    event.evidence.start += 1 + static_cast<SampleTime>(kFoundToleranceSamples);
    observe(shifted, event, false, kSignal);
    if (shifted.first) throw std::runtime_error("credited a different chirp");
}

StationReply listenTo(const Listening& listener, std::span<const Transmission> signals,
                      std::uint64_t seed) {
    if (signals.empty() || signals.size() > 2)
        throw std::invalid_argument("expected one or two signals");
    const auto config = sweep::stationConfig({}, 0.0);
    const auto period = static_cast<SampleTime>(config.card.period_samples);
    const sim::Random stream(seed);
    auto settings =
        sweep::stationSettings(listener.callsign, config, stream.child("listener").next());
    settings.short_attempts = 1;
    sweep::Station station(settings);
    std::vector<Source> sources;
    sources.reserve(signals.size());
    std::vector<sim::StationConfig> radios(signals.size() + 1, config);
    std::vector<sim::CardClient*> clients{&station};
    std::vector<sim::PairConfig> paths;
    for (const auto& signal : signals) {
        if (signal.audio.empty()) throw std::invalid_argument("empty transmission");
        clients.push_back(&sources.emplace_back(signal.audio));
        paths.push_back(
            {.from = sources.size(), .to = 0, .snr_db = signal.snr_db, .fading = listener.fading});
    }
    sim::Air air(radios, paths, clients, stream.child("air").next());
    const bool window = listener.peer.has_value();
    const SampleTime at =
        window ? windowCentre(settings, callEnd(air, station, *listener.peer, period), period)
               : session::kMaxAnswerLateness / 2;
    // Equal clocks and cards: all paths have the same delay. Place the signal on
    // the caller's air clock, accounting for transmitter and receiver filter delay.
    const auto offset = static_cast<SampleTime>(std::llround(air.truth(1, 0).offset_samples));
    const SampleTime start = at + settings.keying.input_latency - offset;
    if (start < air.now() + settings.keying.command_latency + settings.keying.tx_delay + period)
        throw std::runtime_error("not enough time to key the test signal");
    for (auto& source : sources)
        source.schedule(start);
    // Even the longest single DATA read and the latest possible signature reply
    // (including the maximum deaf class) fit inside one maximum burst from onset.
    const SampleTime until = at + engine::kMaxBurstSamples;
    const Arrival arrival{start + offset, period, settings.decode_bound};
    return listenThrough(air, station, arrival, window, until);
}

StationReply listenToNoise(std::uint64_t seed, std::uint32_t seconds) {
    if (seconds == 0 || seconds > 3600) throw std::invalid_argument("invalid noise duration");
    const auto config = sweep::stationConfig({}, 0.0);
    const auto period = static_cast<SampleTime>(config.card.period_samples);
    const sim::Random stream(seed);
    auto settings = sweep::stationSettings(kReceiver, config, stream.child("listener").next());
    settings.short_attempts = 1;
    NoiseStation station(settings);
    const std::array<sim::CardClient*, 1> clients{&station};
    sim::Air air(std::span(&config, 1), {}, clients, stream.child("air").next());
    const auto latency = static_cast<SampleTime>(air.card(0).inputLatencySamples());
    air.run(((latency + period - 1) / period) * period);
    station.priming = false;
    const auto duration = sweep::samplesOf(static_cast<double>(seconds));
    const auto release = duration + settings.decode_bound;
    StationReply out;
    std::array<Event, 16> events{};
    // Inline holds each push until its end plus decode_bound. Drain that hold,
    // charging only reports originating in the requested live input interval.
    const auto stop = ((release + period - 1) / period) * period;
    for (SampleTime elapsed = 0; elapsed < stop; elapsed += period) {
        air.run(period);
        while (const auto n = station.core.poll(events))
            for (const auto& event : std::span(events).first(n))
                if (event.at <= release) observe(out, event, false);
    }
    if (duration % period != 0 || station.core.now() != stop || station.core.droppedSamples() != 0)
        throw std::runtime_error("incomplete noise exposure");
    out.noise_s = seconds;
    return out;
}

}  // namespace ultra::robustfer
