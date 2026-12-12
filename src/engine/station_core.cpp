#include "engine/station_core.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "audio/playout.hpp"
#include "rx/robust_receiver.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kQueuedKeyDowns = 4;
constexpr SampleTime kReceiverStep = 1024;
constexpr SampleTime kVoxLeadInMargin = 480;  // 10 ms beyond the attack
// A bound on the receiver's analytic filter delay, until rx publishes its own.
constexpr SampleTime kAnalyticDelayBound = 2048;

// Every frame a station may hear from a robust chirp: the long and short control frames on 16-FSK
// and DBPSK. The acceptance picks what counts in each call state.
std::vector<rx::RobustShape> controlShapes() {
    std::vector<rx::RobustShape> shapes;
    for (const Modulation m : {Modulation::Fsk16, Modulation::Dbpsk})
        for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes})
            shapes.push_back(rx::RobustShape{m, tx::controlCode(m, bytes)});
    return shapes;
}

rx::Acceptance acceptanceFor(session::Acceptance kind, wire::StationHash me,
                             wire::StationHash peer) {
    switch (kind) {
        case session::Acceptance::FirstContact:
            return [me](std::span<const std::uint8_t> info) {
                return wire::firstContactAccepts(info, &me);
            };
        case session::Acceptance::FromPeer: {
            const std::uint32_t key = wire::pairKey(peer, me);
            return [key](std::span<const std::uint8_t> info) {
                return wire::infoBlockAccepts(info, &key);
            };
        }
        case session::Acceptance::None:
            break;
    }
    return [](std::span<const std::uint8_t> /*info*/) { return false; };
}

StationEventKind stationEventOf(session::CallEventKind kind) {
    switch (kind) {
        case session::CallEventKind::Calling:
            return StationEventKind::Calling;
        case session::CallEventKind::Connected:
            return StationEventKind::Connected;
        case session::CallEventKind::CallFailed:
            return StationEventKind::CallFailed;
        case session::CallEventKind::Disconnected:
            break;
    }
    return StationEventKind::Disconnected;
}

// A receiver event control may see once the decode bound has passed, with the receiver's progress
// at the moment it was emitted.
struct HeldEvent {
    SampleTime release;
    rx::RxEvent event;
};

}  // namespace

struct StationCore::Impl {
    explicit Impl(const StationSettings& s);

    void receive(SampleTime now, std::span<const float> heard);
    void control(SampleTime end);
    void deliver(const rx::RxEvent& event, SampleTime at);
    void submitJobs(SampleTime end);
    bool keysNow(SampleTime not_before, SampleTime end) const;
    SampleTime airOf(SampleTime stream) const { return stream - settings.keying.input_latency; }
    void followAcceptance(SampleTime from);
    void startSession(SampleTime period);

    StationSettings settings;
    wire::StationHash me;
    audio::Playout playout;
    std::vector<rx::RobustShape> shapes;
    rx::RobustReceiver receiver;
    std::unique_ptr<session::CallControl> calls;  // built at the first period, which sets its size
    session::Acceptance acceptance = session::Acceptance::None;
    wire::StationHash acceptance_peer = wire::kNoStation;
    std::vector<float> masked;
    std::vector<rx::RxEvent> fresh;
    std::deque<HeldEvent> held;
    std::deque<std::pair<SampleTime, SampleTime>> progress;  // (release, decided through)
    // Operator commands in the order given: a callsign to call, or none to hang up.
    std::deque<std::optional<wire::Callsign>> commands;
    std::deque<StationEvent> events;
    SampleTime now = 0;
    SampleTime period_size = 0;  // the first period's; every period has it
};

StationCore::Impl::Impl(const StationSettings& s)
    : settings(s),
      me(wire::hashCallsign(s.callsign)),
      playout(s.keying, kQueuedKeyDowns),
      shapes(controlShapes()),
      receiver(sync::kWideChirp, shapes, acceptanceFor(session::Acceptance::None, me, me)) {}

SampleTime answerLateness(const StationSettings& settings, SampleTime period) {
    const audio::KeyingTiming& k = settings.keying;
    const bool vox = k.method == audio::KeyingMethod::Vox;
    // Until the chirp: the PTT command and the T/R switch, or the lead-in the VOX swallows.
    const SampleTime key_up =
        vox ? k.vox_attack + kVoxLeadInMargin : k.command_latency + k.tx_delay;
    return k.input_latency + kReceiverStep + kAnalyticDelayBound + settings.decode_bound +
           2 * period + key_up + k.output_latency;
}

void StationCore::Impl::startSession(SampleTime period) {
    session::CallSettings call{};
    call.me = settings.callsign;
    call.seed = settings.seed;
    call.deaf_after = audio::deafAfterBound(settings.keying, period);
    // The caller cannot know its peer's timing: both keep to the protocol's envelope.
    call.reply_slack = session::kMaxAnswerLateness;
    assert(answerLateness(settings, period) <= session::kMaxAnswerLateness);
    calls = std::make_unique<session::CallControl>(call);
    calls->takeCalls(settings.take_calls);
    followAcceptance(0);
}

void StationCore::Impl::receive(SampleTime at, std::span<const float> heard) {
    // A half-duplex radio hears nothing from its key until it hears again. Capture sample j left
    // the air at airOf(j); rx keeps stream positions, session and Playout read air times.
    masked.assign(heard.begin(), heard.end());
    for (std::size_t i = 0; i < masked.size(); ++i)
        if (playout.deaf(airOf(at + static_cast<SampleTime>(i)))) masked[i] = 0.0F;
    fresh.clear();
    receiver.push(masked, fresh);
    const SampleTime release = at + static_cast<SampleTime>(heard.size()) + settings.decode_bound;
    for (rx::RxEvent& event : fresh)
        held.push_back(HeldEvent{release, std::move(event)});
    progress.emplace_back(release, airOf(receiver.decidedThrough()));
}

void StationCore::Impl::deliver(const rx::RxEvent& event, SampleTime at) {
    StationEvent heard_event{};
    heard_event.kind = StationEventKind::FrameHeard;
    heard_event.at = at;
    heard_event.frame_kind = event.kind;
    heard_event.modulation = event.modulation;
    heard_event.evidence = event.evidence;
    events.push_back(heard_event);
    if (event.kind != rx::RxEventKind::FrameDecoded) return;
    // The block passed the acceptance: open and parse it.
    std::vector<std::uint8_t> content(wire::contentBytes(event.info.size()));
    wire::openInfoBlock(event.info, content);
    const std::optional<wire::ControlFrame> frame = wire::parseControl(content);
    if (!frame) return;
    calls->heard(session::Heard{*frame, event.modulation, airOf(event.evidence.start)});
}

void StationCore::Impl::control(SampleTime end) {
    while (!held.empty() && held.front().release <= end) {
        deliver(held.front().event, held.front().release);
        held.pop_front();
    }
    audio::KeyDownReport report{};
    while (playout.takeReport(report)) {
        calls->sent(session::Sent{report.frame_end, report.hears_again});
        StationEvent sent_event{};
        sent_event.kind = StationEventKind::FrameSent;
        sent_event.at = report.frame_end;
        events.push_back(sent_event);
    }
    for (const std::optional<wire::Callsign>& command : commands) {
        if (command) calls->call(*command);
        if (!command) calls->hangUp();
    }
    commands.clear();
    // Decisions control may act on are those of the events it has seen.
    while (!progress.empty() && progress.front().first <= end) {
        calls->advance(progress.front().second);
        progress.pop_front();
    }
    // Effective for the stream from the next unconsumed sample: every chirp starting there is
    // judged by the new acceptance, every earlier one by the acceptance it was found under.
    followAcceptance(end);
    submitJobs(end);
    while (const std::optional<session::CallEvent> call_event = calls->takeEvent()) {
        StationEvent event{};
        event.kind = stationEventOf(call_event->kind);
        event.at = end;
        event.peer = call_event->peer;
        events.push_back(event);
    }
}

void StationCore::Impl::followAcceptance(SampleTime from) {
    const session::Acceptance kind = calls->acceptance();
    const wire::StationHash peer = calls->peer();
    if (kind == acceptance && peer == acceptance_peer) return;
    acceptance = kind;
    acceptance_peer = peer;
    receiver.setAcceptance(acceptanceFor(kind, me, peer), from);
}

// Whether Playout, which keys in the last period that still lets the frames start on time, keys a
// job due at `not_before` in this period (its period() runs right after control, to `end`). Until
// then the job stays in session, where a hang-up or an answer still revokes it: the cutoff is the
// key edge, not an earlier hand-off.
bool StationCore::Impl::keysNow(SampleTime not_before, SampleTime end) const {
    const audio::KeyingTiming& k = settings.keying;
    const bool vox = k.method == audio::KeyingMethod::Vox;
    const SampleTime lead_in = vox ? k.vox_attack + kVoxLeadInMargin : 0;
    const SampleTime key_lead =
        vox ? 0 : std::max<SampleTime>(0, k.command_latency + k.tx_delay - k.output_latency);
    const SampleTime wanted = not_before - k.output_latency - lead_in;
    return end + key_lead > wanted;
}

void StationCore::Impl::submitJobs(SampleTime end) {
    const bool vox = settings.keying.method == audio::KeyingMethod::Vox;
    const auto lead_in =
        vox ? static_cast<std::size_t>(settings.keying.vox_attack + kVoxLeadInMargin) : 0U;
    // A job Playout could not key this period stays in session, where a hang-up still revokes it.
    while (playout.readyToKey(end - period_size)) {
        const std::optional<SampleTime> due = calls->nextJobAt();
        if (!due || !keysNow(*due, end)) return;
        std::optional<tx::TxJob> job = calls->takeJob();
        if (!job) return;
        audio::KeyDown key_down{};
        key_down.not_before = job->not_before;
        key_down.lead_in = lead_in;
        key_down.audio = tx::renderJob(*job, settings.peak, lead_in);
        const bool queued = playout.submit(std::move(key_down));
        assert(queued);
        (void)queued;
    }
}

StationCore::StationCore(const StationSettings& settings)
    : impl_(std::make_unique<Impl>(settings)) {
    // The threaded mode comes with the real-card engine; every caller so far runs Inline.
    assert(settings.threading == Threading::Inline);
}

StationCore::~StationCore() = default;

bool StationCore::period(std::span<const float> heard, std::span<float> played) {
    Impl& s = *impl_;
    if (!s.calls) {
        s.period_size = static_cast<SampleTime>(heard.size());
        s.startSession(s.period_size);
    }
    // The announced deaf-after holds for this period size only.
    assert(static_cast<SampleTime>(heard.size()) == s.period_size && played.size() == heard.size());
    const SampleTime start = s.now;
    const SampleTime end = start + static_cast<SampleTime>(heard.size());
    s.receive(start, heard);
    s.control(end);
    const bool ptt = s.playout.period(start, played);
    s.now = end;
    return ptt;
}

void StationCore::start() {}
void StationCore::stop() {}

bool StationCore::call(const wire::Callsign& to) {
    impl_->commands.emplace_back(to);
    return true;
}

bool StationCore::hangUp() {
    impl_->commands.emplace_back(std::nullopt);
    return true;
}

std::size_t StationCore::poll(std::span<StationEvent> events) {
    std::size_t n = 0;
    while (n < events.size() && !impl_->events.empty()) {
        events[n++] = impl_->events.front();
        impl_->events.pop_front();
    }
    return n;
}

SampleTime StationCore::now() const {
    return impl_->now;
}

}  // namespace ultra::engine
