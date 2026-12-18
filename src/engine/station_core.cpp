#include "engine/station_core.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "link/file_stream.hpp"
#include "link/turns.hpp"
#include "rx/data_shape.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/signature.hpp"

namespace ultra::engine {

// Both control lengths use the session's opening modulation.
std::vector<rx::RobustShape> controlShapes() {
    std::vector<rx::RobustShape> shapes;
    for (const std::size_t bytes : {wire::kShortContentBytes, wire::kLongContentBytes})
        shapes.push_back({tx::kControlModulation, tx::controlCode(tx::kControlModulation, bytes)});
    return shapes;
}

// The short call's frames: its two signatures, each one spread frame at its RS16 code, then
// frames 3 and 4 at every code a signature may name.
std::vector<rx::RobustShape> shortCallShapes() {
    std::vector<rx::RobustShape> shapes{
        {tx::kControlModulation, tx::signatureCode(wire::SignatureKind::Call)},
        {tx::kControlModulation, tx::signatureCode(wire::SignatureKind::Answer)}};
    for (const tx::ShortCallCode& code : tx::kShortCallCodes)
        shapes.push_back({tx::kControlModulation, code.spec});
    return shapes;
}

// Those, then a call's data frame on every robust rung (a burst expectation's member is one of
// the receiver's shapes).
std::vector<rx::RobustShape> stationShapes() {
    std::vector<rx::RobustShape> shapes = controlShapes();
    std::ranges::copy(shortCallShapes(), std::back_inserter(shapes));
    for (const RungCode rung : kRobustRungCodes)
        shapes.push_back(rx::robustDataShape(*rungOfCode(rung)));
    return shapes;
}

namespace {

wire::StationHash answerFrom(const session::CallControl& calls) {
    const auto window = calls.answerWindow();
    return window ? window->callee : wire::kNoStation;
}

StationEventKind stationEventOf(session::CallEventKind kind) {
    return static_cast<StationEventKind>(static_cast<std::uint8_t>(kind));
}

}  // namespace

StationCore::Impl::Impl(const StationSettings& s)
    : settings(s),
      me(wire::hashCallsign(s.callsign)),
      playout(s.keying, kQueuedKeyDowns),
      shapes(stationShapes()),
      receiver(sync::chirpOf(s.band), shapes,
               session::ControlCheck(session::Acceptance::None, me, me, std::nullopt,
                                     session::CallKeys{}),
               shortCallReportLag(s)),
      render_cache(s.peak),
      duty_meter(s.duty_window) {
    assert(validStationSettings(s));
    if (s.trace_capacity > 0)
        traces = std::make_unique<audio::SpscQueue<CallTrace>>(s.trace_capacity);
}

bool sameAcceptance(const AcceptanceRequest& a, const AcceptanceRequest& b) {
    if (a.kind != b.kind || a.peer != b.peer || a.short_code != b.short_code ||
        a.signature_calls != b.signature_calls || a.answer_from != b.answer_from ||
        a.keys != b.keys)
        return false;
    return a.kind != session::Acceptance::FromPeer || a.call_seq == b.call_seq;
}

void StationCore::Impl::startSession(SampleTime period) {
    // Checked before any timing arithmetic reads the settings.
    assert(validStationSettings(settings, period));
    period_size = period;
    session::CallSettings call{};
    call.me = settings.callsign;
    call.seed = settings.seed;
    call.band = settings.band;
    call.deaf_after = audio::deafAfterBound(settings.keying, period);
    // The caller cannot know its peer's timing: both keep to the protocol's envelope.
    call.reply_slack = session::kMaxAnswerLateness;
    call.data_rung = settings.data_rung;
    call.short_attempts = settings.short_attempts;
    // The callee acks: the caller sends the bursts at its own deaf-after, this station answers.
    call.full_rate = [band = settings.band, acker = call.deaf_after,
                      cap = settings.ofdm_window_cap](RungCode rung, SampleTime caller_deaf_after) {
        return fullRate(band, rung, caller_deaf_after, acker, cap);
    };
    call.delivery_cost = [band = settings.band, cap = settings.ofdm_window_cap](
                             RungCode rung, std::size_t bytes, link::PeerTiming timing,
                             double loss) {
        const auto full =
            turnSamples(band, rung, timing.my_deaf_after, timing.peer_deaf_after, cap);
        return link::deliveryCost(bytes, senderRungs(band, rung, cap), callWindow(band, rung, cap),
                                  timing, {.full_turn = full, .member_loss = loss});
    };
    calls = std::make_unique<session::CallControl>(call);
    calls->takeCalls(settings.take_calls);
    followAcceptance(0);
}

void StationCore::Impl::emit(StationEvent event) {
    // A frontend that never polls loses the newest. Moved in: a DecodeWork's readings are not
    // copied again.
    (void)events_out.tryPush(std::move(event));
}

// The operator's commands, in their order.
void StationCore::Impl::takeCommands() {
    Command command;
    while (commands.tryPop(command)) {
        switch (command.kind) {
            case Command::Kind::Call: {
                const auto count = pending_file ? pending_file->bytes.size() : std::size_t{0};
                if (calls->call(command.to, count))
                    file_to_send = std::exchange(pending_file, std::nullopt);
                break;
            }
            case Command::Kind::HangUp:
                hangUpCall(true);
                break;
            case Command::Kind::TakeCalls:
            case Command::Kind::RefuseCalls:
                calls->takeCalls(command.kind == Command::Kind::TakeCalls);
                break;
            case Command::Kind::SendFile:
                pending_file = std::move(command.file);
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
    for (RxItem& item : batch) {
        dropStaleData();  // a frame heard just before may have ended or renewed the exchange
        if (item.event) deliver(*item.event, item.at);
        if (item.ack) deliverAck(*item.ack, item.ack_turn, item.at);
        if (!item.event && !item.ack) {
            calls->advance(item.decided_through);
            checkLinkLost(item.decided_through);
            if (item.work != rx::DecodeWork{}) {
                StationEvent event{};
                event.kind = StationEventKind::DecodeWork;
                event.at = item.at;
                event.work = std::move(item.work);
                emit(std::move(event));
            }
        }
    }
    dropStaleData();
    installSetups(from);
    followAcceptance(from);
    // The streamed burst first: its next cores (or its stop) before the card needs them.
    if (burst_pump) {
        burst_pump->pump(take_until - period_size);
        if (burst_pump->done()) {
            measured_render.store(burst_pump->slowestRender(), std::memory_order_relaxed);
            burst_pump.reset();
        }
    }
    submitJobs(take_until);
    installSetups(from);  // the answerer's, published as its ConnectAck was taken
    // An abandoned dial never hands its stream to a later peer.
    if (calls->state() != session::CallState::Calling) file_to_send.reset();
    flushFiles(from);
    while (const std::optional<session::CallEvent> call_event = calls->takeEvent()) {
        StationEvent event{};
        event.kind = stationEventOf(call_event->kind);
        event.at = from;
        event.peer = call_event->peer;
        event.seq = call_event->seq;
        event.data_rung = call_event->first_rung;
        event.short_code = call_event->short_code;
        event.short_call = call_event->short_code.has_value();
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
                                       .call_seq = calls->callSeq(),
                                       .short_code = calls->acceptanceCode(),
                                       .signature_calls = calls->takesSignatureCalls(),
                                       .answer_from = answerFrom(*calls),
                                       .keys = calls->keys()};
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
    const SampleTime key_lead =
        vox ? 0 : std::max<SampleTime>(0, k.command_latency + k.tx_delay - k.output_latency);
    const SampleTime wanted = not_before - k.output_latency - leadInOf(k);
    return end + key_lead > wanted;
}

void StationCore::Impl::submitJobs(SampleTime take_until) {
    // A job Playout could not key this period stays in session, where a hang-up still revokes it.
    while (playout.readyToKey(take_until - period_size)) {
        const std::optional<SampleTime> due = calls->nextJobAt();
        if (!due || !keysNow(std::max(*due, turn_held_until), take_until)) break;
        const std::optional<session::ControlJobInfo> info = calls->nextJob();
        std::optional<tx::TxJob> job = calls->takeJob();
        if (!job) break;
        audio::KeyDown key_down = keyDownAt(std::max(job->not_before, turn_held_until), take_until);
        key_down.audio = std::make_unique<audio::KeyDownAudio>(
            tx::renderJob(*job, settings.peak, key_down.lead_in));
        const bool queued = playout.submit(std::move(key_down));
        assert(queued);
        (void)queued;
        keyed.push_back(KeyedJob{.kind = KeyedJob::Kind::Control, .control = info});
    }
    submitData(take_until - period_size, take_until);
}

void StationCore::Impl::receiveInline(SampleTime at, std::span<const float> heard) {
    // A half-duplex radio hears nothing from its key until it hears again. Capture sample j left
    // the air at airOf(j); rx keeps stream positions, session and Playout read air times.
    masked.assign(heard.begin(), heard.end());
    for (std::size_t i = 0; i < masked.size(); ++i)
        if (playout.deaf(airOf(at + static_cast<SampleTime>(i)))) masked[i] = 0.0F;
    // Control sees them the decode bound after the period, as a threaded receiver's would come.
    receiveStep(masked, at + static_cast<SampleTime>(heard.size()) + settings.decode_bound);
    for (RxItem& item : step)
        held.push_back(std::move(item));
}

void StationCore::Impl::receiveStep(std::span<const float> samples, SampleTime at) {
    fresh_acks.clear();
    acks.push(samples, fresh_acks);
    for (const auto& ack : fresh_acks)
        receiver.noteAck(ack);
    fresh.clear();
    receiver.push(samples, fresh);
    rx_consumed += static_cast<SampleTime>(samples.size());
    step.clear();
    for (rx::RxEvent& event : fresh)
        step.push_back(RxItem{std::move(event), std::nullopt, 0, at, 0, 0, {}});
    for (rx::AckEvent& event : fresh_acks)
        step.push_back(RxItem{std::nullopt, std::move(event), 0, at, 0, rx_ack_turn, {}});
    // The work is a copy, not a move: rx keeps its readings' reserved capacity across pushes so
    // the receive thread never allocates for them (test_signature_work); moving would hand it away.
    step.push_back(RxItem{std::nullopt, std::nullopt, airOf(receiver.decidedThrough()), at,
                          rx_consumed, 0, receiver.work()});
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
    // The meter reads what the card has played: after the period, as under Threads.
    readDuty(end);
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
    auto stream = link::encodeFile(file);
    if (!stream) return false;
    return impl_->command(Command{Command::Kind::SendFile, {}, std::move(*stream)});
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
    return workerProgress().caughtUp();
}

std::uint64_t StationCore::droppedSamples() const {
    return impl_->dropped.load(std::memory_order_relaxed);
}

}  // namespace ultra::engine
