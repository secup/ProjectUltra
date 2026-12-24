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

#include "base/band.hpp"
#include "engine/data_geometry.hpp"
#include "engine/first_burst.hpp"
#include "engine/station_impl.hpp"
#include "link/file_stream.hpp"
#include "link/turns.hpp"
#include "rate/first_burst.hpp"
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
    for (const fec::CodeSpec& code : controlCodes(std::nullopt))
        shapes.push_back({tx::kControlModulation, code});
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
// the receiver's shapes) the band carries.
std::vector<rx::RobustShape> stationShapes(Band band) {
    std::vector<rx::RobustShape> shapes = controlShapes();
    std::ranges::copy(shortCallShapes(), std::back_inserter(shapes));
    for (const RungCode rung : robustRungsOf(band))
        shapes.push_back(rx::robustDataShape(*rungOfCode(rung)));
    return shapes;
}

namespace {

wire::StationHash answerFrom(const session::CallControl& calls) {
    const auto window = calls.answerWindow();
    return window ? window->callee : wire::kNoStation;
}

std::vector<rx::BandListening> listeningOf(const StationSettings& settings) {
    std::vector<rx::BandListening> listening;
    for (const Band band : kBands)
        if (listensOn(settings, band))
            listening.push_back({.band = band,
                                 .shapes = stationShapes(band),
                                 .max_report_lag = shortCallReportLag(settings, band)});
    return listening;
}

StationEventKind stationEventOf(session::CallEventKind kind) {
    return static_cast<StationEventKind>(static_cast<std::uint8_t>(kind));
}

}  // namespace

StationCore::Impl::Impl(const StationSettings& s)
    : settings(s),
      me(wire::hashCallsign(s.callsign)),
      playout(s.keying, kQueuedKeyDowns),
      receiver(listeningOf(s), session::ControlCheck(session::Acceptance::None, me, me,
                                                     std::nullopt, session::CallKeys{})),
      render_cache(s.peak),
      duty_meter(s.duty_window) {
    assert(validStationSettings(s));
    if (s.trace_capacity > 0)
        traces = std::make_unique<audio::SpscQueue<CallTrace>>(s.trace_capacity);
    if (s.record_to) recorder = std::make_unique<audio::Recorder>(*s.record_to);
}

bool sameAcceptance(const AcceptanceRequest& a, const AcceptanceRequest& b) {
    if (a.kind != b.kind || a.peer != b.peer || a.short_code != b.short_code ||
        a.signature_calls != b.signature_calls || a.answer_from != b.answer_from ||
        a.keys != b.keys || a.first_burst != b.first_burst ||
        a.short_chirp.has_value() != b.short_chirp.has_value())
        return false;
    return a.kind != session::Acceptance::FromPeer || a.call_seq == b.call_seq;
}

void StationCore::Impl::startSession(SampleTime period) {
    // Checked before any timing arithmetic reads the settings.
    assert(validStationSettings(settings, period));
    period_size = period;
    render_allowance = renderAllowance(settings, period);
    session::CallSettings call{};
    call.me = settings.callsign;
    call.seed = settings.seed;
    call.band = settings.band;
    call.deaf_after = audio::deafAfterBound(settings.keying, period);
    // The caller cannot know its peer's timing: both keep to the protocol's envelope.
    call.reply_slack = session::kMaxAnswerLateness;
    call.data_rung = settings.data_rung;
    call.short_attempts = settings.short_attempts;
    call.named_chirp = settings.named_chirp;
    // Both ends time DATA from the whole ticks announced on air. Price the reference
    // with those same times, including this station's recovery after its ACK.
    const SampleTime acker = session::announcedDeafAfter(call.deaf_after);
    call.full_rate = [acker](Band band, RungCode rung, SampleTime caller_deaf_after) {
        return fullRate(band, rung, caller_deaf_after, acker);
    };
    call.delivery_cost = [](Band band, RungCode rung, std::size_t bytes, link::PeerTiming timing,
                            double loss) {
        const auto full = turnSamples(band, rung, timing.my_deaf_after, timing.peer_deaf_after);
        return link::deliveryCost(bytes, senderRungs(band, rung), dataWindow(band, rung), timing,
                                  {.full_turn = full, .member_loss = loss});
    };
    // A first burst lost whole: the sender waits out an unread ACK, then sends it again.
    call.first_burst_retry = [acker](Band band, RungCode rung, SampleTime caller_deaf_after) {
        return missedTurnSamples(band, rung, caller_deaf_after, acker);
    };
    call.first_burst_cap = [acker](Band band, double channel_snr_db,
                                   SampleTime caller_deaf_after) -> std::optional<RungCode> {
        return rate::firstBurstCap(
            band, channel_snr_db,
            firstBurstTimes(band, caller_deaf_after, acker, loneFrameSlots(band)));
    };
    call.first_burst_rung =
        [acker](Band band, const session::FirstBurstOffer& offer) -> std::optional<RungCode> {
        return chosenFirstBurst(band, offer, acker);
    };
    call.grant_timing = grantTiming;
    calls = std::make_unique<session::CallControl>(call);
    calls->takeCalls(settings.answering);
    followAcceptance(0);
}

void StationCore::Impl::emit(StationEvent event) {
    shown.note(event);
    events_out.emit(std::move(event));
}

// The operator's commands, in their order.
void StationCore::Impl::takeCommands() {
    Command command;
    while (commands.tryPop(command)) {
        switch (command.kind) {
            case Command::Kind::Call:
                dial(command.to, command.dial, command.keep_open);
                break;
            case Command::Kind::QueueItem:
                appendItem(command.to, std::move(command.file));
                break;
            case Command::Kind::HangUp:
                hangUpCall(true);
                break;
            case Command::Kind::TakeCalls:
                calls->takeCalls(command.answering);
                break;
            case Command::Kind::AcceptCall:
                calls->acceptCall(command.to, command.seq, command.band);
                break;
            case Command::Kind::RefuseCall:
                calls->refuseCall(command.to, command.seq, command.band);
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
    events_out.flush();
    takeReports(from);
    takeCommands();
    // A hang-up or call just carried out ends the exchange: nothing after it reaches its data.
    dropStaleData();
    for (RxItem& item : batch) {
        dropStaleData();  // a frame heard just before may have ended or renewed the exchange
        if (item.event) deliver(*item.event, item.at);
        if (item.ack) deliverAck(*item.ack, item.ack_turn, item.at);
        if (!item.event && !item.ack) {
            receiving = item.receiving;
            calls->advance(item.decided_through);
            turn_decided = item.decided_through;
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
    driveTurn(from);
    followAcceptance(from);
    renderStep(take_until - period_size);
    submitJobs(take_until);
    installSetups(from);  // the answerer's, published as its ConnectAck was taken
    // An abandoned dial never hands its stream to a later peer; what never went out stays queued.
    if (calls->state() != session::CallState::Calling) abandonDial(from);
    flushFiles(from);
    emitCallEvents(from);
    publishStatus();
}

// Session's events, as they come: a call a first burst makes is up before what the burst or its
// answer delivers.
void StationCore::Impl::emitCallEvents(SampleTime at) {
    while (const std::optional<session::CallEvent> call_event = calls->takeEvent()) {
        StationEvent event{};
        event.kind = stationEventOf(call_event->kind);
        event.at = at;
        event.peer = call_event->peer;
        event.seq = call_event->seq;
        event.data_rung = call_event->first_rung;
        event.short_code = call_event->short_code;
        event.short_call = call_event->short_code.has_value() || call_event->by_burst;
        event.incoming = call_event->incoming;
        event.dial = call_event->dial;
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
                                       .keys = calls->keys(),
                                       .short_chirp = shortChirpPrior(from),
                                       .first_burst = calls->offeredBurst()};
    const std::optional<Band> band = callBand();
    if (band == applied_band && sameAcceptance(acceptance, applied) && !reapply_acceptance) return;
    ReceiverRequest next{};
    next.kind = ReceiverRequest::Kind::Acceptance;
    next.acceptance = acceptance;
    request(std::move(next));
    applied = acceptance;
    applied_band = band;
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

// Playout is free and its last key-down's report is read: what became of that one may hold back the
// next.
bool StationCore::Impl::mayKey(SampleTime take_until) const {
    return keyed.empty() && playout.readyToKey(take_until - period_size);
}

void StationCore::Impl::submitJobs(SampleTime take_until) {
    // A job Playout could not key this period stays in session, where a hang-up still revokes it.
    while (mayKey(take_until)) {
        const std::optional<SampleTime> due = calls->nextJobAt();
        if (!due || !keysNow(std::max(*due, turn_held_until), take_until)) break;
        const std::optional<session::ControlJobInfo> info = calls->nextJob();
        std::optional<tx::TxJob> job = calls->takeJob();
        if (!job) break;
        audio::KeyDown key_down = keyDownAt(std::max(job->not_before, turn_held_until), take_until);
        key_down.start_by = job->start_by;
        key_down.audio = std::make_unique<audio::KeyDownAudio>(
            tx::renderJob(*job, settings.peak, key_down.lead_in));
        const bool queued = playout.submit(std::move(key_down));
        assert(queued);
        (void)queued;
        keyed.push_back(KeyedJob{.kind = KeyedJob::Kind::Control, .control = info});
    }
    submitData(take_until - period_size, take_until);
}

void StationCore::Impl::receiveStep(std::span<const float> samples, SampleTime at) {
    fresh_acks.clear();
    stale_acks.clear();
    for (const Band band : kBands)
        acks[indexOf(band)].push(samples, band == rx_ack_band ? fresh_acks : stale_acks);
    // An ACK that ends after its call holds no span of the next one's.
    if (rx_in_call)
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
                          rx_consumed, 0, receiver.work(), receiver.frameUnderWay()});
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
    assert(s.settings.threading == Threading::Threads || s.period_size == 0 ||
           static_cast<SampleTime>(heard.size()) == s.period_size);
    const bool ptt = s.settings.threading == Threading::Threads ? s.periodThreads(heard, played)
                                                                : s.periodInline(heard, played);
    if (s.recorder) s.recorder->note(heard, played);
    return ptt;
}

std::uint64_t StationCore::recordingLost() const {
    return impl_->recorder ? impl_->recorder->lost() : 0;
}

bool StationCore::recordingFailed() const {
    return impl_->recorder && impl_->recorder->failed();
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
    return impl_->events_out.poll(events);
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
