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
    void submitJobs();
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
    std::deque<wire::Callsign> commands_call;
    bool command_hang_up = false;
    std::deque<StationEvent> events;
    SampleTime now = 0;
};

StationCore::Impl::Impl(const StationSettings& s)
    : settings(s),
      me(wire::hashCallsign(s.callsign)),
      playout(s.keying, kQueuedKeyDowns),
      shapes(controlShapes()),
      receiver(sync::kWideChirp, shapes, acceptanceFor(session::Acceptance::None, me, me)) {}

void StationCore::Impl::startSession(SampleTime period) {
    session::CallSettings call{};
    call.me = settings.callsign;
    call.seed = settings.seed;
    call.deaf_after = audio::deafAfterBound(settings.keying, period);
    // The peer's decision on its reply's chirp: its decode bound and key-up, one receiver step
    // and the analytic filter's delay. The key-up is bounded by this station's own timing.
    const SampleTime key_up = std::max(settings.keying.command_latency + settings.keying.tx_delay,
                                       settings.keying.vox_attack + kVoxLeadInMargin);
    call.reply_slack =
        settings.decode_bound + key_up + kReceiverStep + kAnalyticDelayBound + period;
    calls = std::make_unique<session::CallControl>(call);
    calls->takeCalls(settings.take_calls);
    followAcceptance(0);
}

void StationCore::Impl::receive(SampleTime at, std::span<const float> heard) {
    // A half-duplex radio hears nothing from its key until it hears again.
    masked.assign(heard.begin(), heard.end());
    for (std::size_t i = 0; i < masked.size(); ++i)
        if (playout.deaf(at + static_cast<SampleTime>(i))) masked[i] = 0.0F;
    fresh.clear();
    receiver.push(masked, fresh);
    const SampleTime release = at + static_cast<SampleTime>(heard.size()) + settings.decode_bound;
    for (rx::RxEvent& event : fresh)
        held.push_back(HeldEvent{release, std::move(event)});
    progress.emplace_back(release, receiver.decidedThrough());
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
    calls->heard(session::Heard{*frame, event.modulation, event.evidence.start});
}

void StationCore::Impl::control(SampleTime end) {
    while (!held.empty() && held.front().release <= end) {
        deliver(held.front().event, held.front().release);
        held.pop_front();
    }
    audio::KeyDownReport report{};
    while (playout.takeReport(report))
        calls->sent(session::Sent{report.frame_end, report.hears_again});
    for (const wire::Callsign& to : commands_call)
        calls->call(to);
    commands_call.clear();
    if (command_hang_up) calls->hangUp();
    command_hang_up = false;
    // Decisions control may act on are those of the events it has seen.
    while (!progress.empty() && progress.front().first <= end) {
        calls->advance(progress.front().second);
        progress.pop_front();
    }
    followAcceptance(end);
    submitJobs();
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

void StationCore::Impl::submitJobs() {
    const bool vox = settings.keying.method == audio::KeyingMethod::Vox;
    const auto lead_in =
        vox ? static_cast<std::size_t>(settings.keying.vox_attack + kVoxLeadInMargin) : 0U;
    while (!playout.busy()) {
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
    if (!s.calls) s.startSession(static_cast<SampleTime>(heard.size()));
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
    impl_->commands_call.push_back(to);
    return true;
}

bool StationCore::hangUp() {
    impl_->command_hang_up = true;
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
