#include "engine/station_core.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "link/file_stream.hpp"
#include "rx/data_shape.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

// Every frame a station may hear from a robust chirp: the long and short control frames on 16-FSK
// and DBPSK. The acceptance picks what counts in each call state.
std::vector<rx::RobustShape> controlShapes() {
    std::vector<rx::RobustShape> shapes;
    for (const Modulation m : {Modulation::Fsk16, Modulation::Dbpsk})
        for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes})
            shapes.push_back(rx::RobustShape{m, tx::controlCode(m, bytes)});
    return shapes;
}

// Those, then a call's data frame on every robust rung (a burst expectation's member is one of
// the receiver's shapes).
std::vector<rx::RobustShape> stationShapes() {
    std::vector<rx::RobustShape> shapes = controlShapes();
    for (const RungCode rung : robustDataRungs())
        shapes.push_back(rx::robustDataShape(*rungOfCode(rung)));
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

namespace {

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

}  // namespace

StationCore::Impl::Impl(const StationSettings& s)
    : settings(s),
      me(wire::hashCallsign(s.callsign)),
      playout(s.keying, kQueuedKeyDowns),
      shapes(stationShapes()),
      receiver(sync::kWideChirp, shapes, acceptanceFor(session::Acceptance::None, me, me)),
      acks(tx::kAckCode),
      render_cache(s.peak) {
    assert(validStationSettings(s));
    if (s.trace_capacity > 0)
        traces = std::make_unique<audio::SpscQueue<CallTrace>>(s.trace_capacity);
}

bool sameAcceptance(const AcceptanceRequest& a, const AcceptanceRequest& b) {
    if (a.kind != b.kind || a.peer != b.peer) return false;
    return a.kind != session::Acceptance::FromPeer || a.call_seq == b.call_seq;
}

void StationCore::Impl::startSession(SampleTime period) {
    // Checked before any timing arithmetic reads the settings.
    assert(validStationSettings(settings, period));
    period_size = period;
    session::CallSettings call{};
    call.me = settings.callsign;
    call.seed = settings.seed;
    call.deaf_after = audio::deafAfterBound(settings.keying, period);
    // The caller cannot know its peer's timing: both keep to the protocol's envelope.
    call.reply_slack = session::kMaxAnswerLateness;
    call.data_rung = settings.data_rung;
    calls = std::make_unique<session::CallControl>(call);
    calls->takeCalls(settings.take_calls);
    followAcceptance(0);
}

void StationCore::Impl::emit(const StationEvent& event) {
    // A frontend that never polls loses the newest.
    (void)events_out.pushSome(std::span<const StationEvent>(&event, 1));
}

void StationCore::Impl::deliver(const rx::RxEvent& event, SampleTime at) {
    StationEvent heard_event{};
    heard_event.kind = StationEventKind::FrameHeard;
    heard_event.at = at;
    heard_event.frame_kind = event.kind;
    heard_event.modulation = event.modulation;
    heard_event.evidence = event.evidence;
    emit(heard_event);
    if (data_rx && DataReceiver::isData(event)) {
        deliverData(event, at);
        return;
    }
    if (event.kind != rx::RxEventKind::FrameDecoded) return;
    // The block passed the acceptance: open and parse it.
    std::vector<std::uint8_t> content(wire::contentBytes(event.info.size()));
    wire::openInfoBlock(event.info, content);
    const std::optional<wire::ControlFrame> frame = wire::parseControl(content);
    if (!frame) return;
    noteControlCfo(airOf(event.evidence.start), event.evidence.cfo_hz);
    if (closingHeard(*frame, airOf(event.evidence.start), event.modulation)) return;
    calls->heard(session::Heard{*frame, event.modulation, airOf(event.evidence.start)});
    // A control session accepted from the peer (a Connect's retry the answer did not reach) is
    // the call's evidence too (Codex on 90b2681a); a renewed exchange drops the data first. A
    // frame that ended the call under a live transfer ends the transfer too.
    peerEndedTransfer(at);
    dropStaleData();
    if (data_generation) noteEvidence(calls->lastPeerStart());
}

// The operator's commands, in their order.
void StationCore::Impl::takeCommands() {
    Command command;
    while (commands.tryPop(command)) {
        switch (command.kind) {
            case Command::Kind::Call:
                calls->call(command.to);
                break;
            case Command::Kind::HangUp:
                hangUpCall(true);
                break;
            case Command::Kind::TakeCalls:
            case Command::Kind::RefuseCalls:
                calls->takeCalls(command.kind == Command::Kind::TakeCalls);
                break;
            case Command::Kind::SendFile:
                file_to_send = std::move(command.file);
                break;
        }
    }
}

// One control step: key-down reports, commands, the receiver's results in their order (an event
// before the progress that covers it), then the acceptance from `from` and the jobs due to key by
// `take_until`.
void StationCore::Impl::controlStep(std::span<RxItem> batch, SampleTime from,
                                    SampleTime take_until) {
    step_from = from;
    takeReports(from);
    takeCommands();
    // A hang-up or call just carried out ends the exchange: nothing after it reaches its data.
    dropStaleData();
    for (const RxItem& item : batch) {
        dropStaleData();  // a frame heard just before may have ended or renewed the exchange
        if (item.event) deliver(*item.event, item.at);
        if (item.ack) deliverAck(*item.ack, item.ack_turn, item.at);
        if (!item.event && !item.ack) {
            calls->advance(item.decided_through);
            checkLinkLost(item.decided_through);
        }
    }
    dropStaleData();
    installSetups(from);
    followAcceptance(from);
    submitJobs(take_until);
    installSetups(from);  // the answerer's, published as its ConnectAck was taken
    flushFiles(from);
    while (const std::optional<session::CallEvent> call_event = calls->takeEvent()) {
        StationEvent event{};
        event.kind = stationEventOf(call_event->kind);
        event.at = from;
        event.peer = call_event->peer;
        emit(event);
    }
}

// Inline sets it on the receiver for the stream from `from`, the next unconsumed sample; Threads
// hands it to the receiver thread, which applies it from its next push. Every chirp starting from
// there is judged by the new acceptance, every earlier one by the acceptance it was found under.
void StationCore::Impl::followAcceptance(SampleTime from) {
    if (data_rx) return;  // the call's data expectation holds its control frames' acceptance too
    const AcceptanceRequest acceptance{.kind = calls->acceptance(),
                                       .peer = calls->peer(),
                                       .from = from,
                                       .call_seq = calls->callSeq()};
    if (sameAcceptance(acceptance, applied) && !reapply_acceptance) return;
    ReceiverRequest next{};
    next.kind = ReceiverRequest::Kind::Acceptance;
    next.acceptance = acceptance;
    request(std::move(next));
    applied = acceptance;
    reapply_acceptance = false;
}

// Whether Playout, which keys in the last period that still lets the frames start on time, keys a
// job due at `not_before` by the period ending at `end`. Until then the job stays in session,
// where a hang-up or an answer still revokes it.
bool StationCore::Impl::keysNow(SampleTime not_before, SampleTime end) const {
    const audio::KeyingTiming& k = settings.keying;
    const bool vox = k.method == audio::KeyingMethod::Vox;
    const SampleTime lead_in = vox ? k.vox_attack + kVoxLeadInMargin : 0;
    const SampleTime key_lead =
        vox ? 0 : std::max<SampleTime>(0, k.command_latency + k.tx_delay - k.output_latency);
    const SampleTime wanted = not_before - k.output_latency - lead_in;
    return end + key_lead > wanted;
}

// A key-down for frames due at `not_before`, keyed in the period ending at `take_until`. The
// decision is that period's callback start, take_until - period (RxItem's `at` is an end
// coordinate). Inline models the render as it models decoding (engine.md, Turn timing): the frames
// wait for the decision plus render_bound, rounded up to the callback that copies them, and a VOX
// lead-in grows to fill the wait. Threaded, the render is real.
audio::KeyDown StationCore::Impl::keyDownAt(SampleTime not_before, SampleTime take_until) const {
    audio::KeyDown key_down{};
    key_down.not_before = not_before;
    const SampleTime decision = take_until - period_size;
    if (settings.threading == Threading::Inline) {
        const SampleTime periods = (settings.render_bound + period_size - 1) / period_size;
        key_down.frames_ready = decision + periods * period_size;
    }
    if (settings.keying.method == audio::KeyingMethod::Vox) {
        const auto lead_in =
            static_cast<std::size_t>(settings.keying.vox_attack + kVoxLeadInMargin);
        key_down.lead_in = audio::voxLeadFor(settings.keying, not_before, lead_in,
                                             key_down.frames_ready, decision);
    }
    return key_down;
}

void StationCore::Impl::submitJobs(SampleTime take_until) {
    // A job Playout could not key this period stays in session, where a hang-up still revokes it.
    while (playout.readyToKey(take_until - period_size)) {
        const std::optional<SampleTime> due = calls->nextJobAt();
        if (!due || !keysNow(*due, take_until)) break;
        std::optional<tx::TxJob> job = calls->takeJob();
        if (!job) break;
        audio::KeyDown key_down = keyDownAt(job->not_before, take_until);
        key_down.audio = std::make_unique<audio::KeyDownAudio>(
            tx::renderJob(*job, settings.peak, key_down.lead_in));
        const bool queued = playout.submit(std::move(key_down));
        assert(queued);
        (void)queued;
        keyed.push_back(KeyedJob{KeyedJob::Kind::Control, 0});
    }
    submitData(take_until - period_size, take_until);
}

void StationCore::Impl::receiveInline(SampleTime at, std::span<const float> heard) {
    // A half-duplex radio hears nothing from its key until it hears again. Capture sample j left
    // the air at airOf(j); rx keeps stream positions, session and Playout read air times.
    masked.assign(heard.begin(), heard.end());
    for (std::size_t i = 0; i < masked.size(); ++i)
        if (playout.deaf(airOf(at + static_cast<SampleTime>(i)))) masked[i] = 0.0F;
    fresh.clear();
    receiver.push(masked, fresh);
    fresh_acks.clear();
    acks.push(masked, fresh_acks);
    // Control sees them the decode bound after the period, as a threaded receiver's would come.
    const SampleTime release = at + static_cast<SampleTime>(heard.size()) + settings.decode_bound;
    for (rx::RxEvent& event : fresh)
        held.push_back(RxItem{std::move(event), std::nullopt, 0, release});
    rx_consumed = at + static_cast<SampleTime>(heard.size());
    for (rx::AckEvent& event : fresh_acks) {
        held.push_back(RxItem{std::nullopt, std::move(event), 0, release});
        held.back().ack_turn = rx_ack_turn;
    }
    held.push_back(RxItem{std::nullopt, std::nullopt, airOf(receiver.decidedThrough()), release});
}

bool StationCore::Impl::periodInline(std::span<const float> heard, std::span<float> played) {
    if (!calls) startSession(static_cast<SampleTime>(heard.size()));
    const SampleTime start = card_now.load(std::memory_order_relaxed);
    const SampleTime end = start + static_cast<SampleTime>(heard.size());
    receiveInline(start, heard);
    const std::uint64_t sent_commands = commands_sent.load(std::memory_order_acquire);
    items.clear();
    while (!held.empty() && held.front().at <= end) {
        items.push_back(std::move(held.front()));
        held.pop_front();
    }
    controlStep(items, end, end);
    jobs_left.store(jobsLeft(), std::memory_order_release);
    commands_done.store(sent_commands, std::memory_order_release);
    const bool ptt = playout.period(start, played);
    card_now.store(end, std::memory_order_release);
    return ptt;
}

StationCore::StationCore(const StationSettings& settings)
    : impl_(std::make_unique<Impl>(settings)) {}

StationCore::~StationCore() {
    stop();
}

bool StationCore::period(std::span<const float> heard, std::span<float> played) {
    Impl& s = *impl_;
    // The announced deaf-after holds for one period size only.
    assert(played.size() == heard.size());
    if (s.settings.threading == Threading::Threads) return s.periodThreads(heard, played);
    assert(s.period_size == 0 || static_cast<SampleTime>(heard.size()) == s.period_size);
    return s.periodInline(heard, played);
}

bool StationCore::Impl::command(const Command& given) {
    const bool queued = commands.pushSome(std::span<const Command>(&given, 1)) == 1;
    if (queued) commands_sent.fetch_add(1, std::memory_order_release);
    wakeControl();
    return queued;
}

bool StationCore::call(const wire::Callsign& to) {
    return impl_->command(Command{Command::Kind::Call, to, {}});
}

bool StationCore::hangUp() {
    return impl_->command(Command{Command::Kind::HangUp, {}, {}});
}

bool StationCore::takeCalls(bool on) {
    return impl_->command(
        Command{on ? Command::Kind::TakeCalls : Command::Kind::RefuseCalls, {}, {}});
}

bool StationCore::sendFile(std::vector<std::uint8_t> file) {
    if (file.size() > link::kMaxFileBytes) return false;
    return impl_->command(Command{Command::Kind::SendFile, {}, std::move(file)});
}

bool StationCore::takeFile(std::vector<std::uint8_t>& file) {
    return impl_->files_out.tryPop(file);
}

bool StationCore::transmitting() const {
    return impl_->playout.busy();
}

bool StationCore::settled() const {
    const Impl& s = *impl_;
    // In this order: a job leaves session for Playout before control publishes jobs_left.
    if (s.commands_done.load(std::memory_order_acquire) !=
        s.commands_sent.load(std::memory_order_acquire))
        return false;
    if (s.jobs_left.load(std::memory_order_acquire) || s.playout.busy() || s.playout.lineUp())
        return false;
    // A sample handed to the card at position p is on the air by p + output latency; the card
    // reaching the release that much later has played every sample before it.
    const SampleTime released = s.playout.lastReleased();
    return released < 0 || s.card_now.load(std::memory_order_acquire) >=
                               released + s.settings.keying.output_latency;
}

std::size_t StationCore::poll(std::span<StationEvent> events) {
    return impl_->events_out.popSome(events);
}

SampleTime StationCore::now() const {
    return impl_->card_now.load(std::memory_order_acquire);
}

bool StationCore::caughtUp() const {
    return impl_->settings.threading == Threading::Inline || impl_->caughtUp();
}

std::uint64_t StationCore::droppedSamples() const {
    return impl_->dropped.load(std::memory_order_relaxed);
}

}  // namespace ultra::engine
