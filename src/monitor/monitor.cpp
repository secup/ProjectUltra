#include "monitor/monitor.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <utility>
#include <variant>

#include "engine/data_geometry.hpp"
#include "rx/data_shape.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::monitor {

namespace {

Heard heardAt(const rx::RxEvent& event) {
    return {.at = event.evidence.start,
            .band = event.evidence.band,
            .snr_db = event.evidence.channel_snr_db,
            .cfo_hz = event.evidence.cfo_hz,
            .what = Unread{}};
}

// What is told of a moment nothing was measured at.
Heard toldAt(SampleTime at, Band band) {
    return {.at = at,
            .band = band,
            .snr_db = std::numeric_limits<double>::quiet_NaN(),
            .cfo_hz = std::numeric_limits<double>::quiet_NaN(),
            .what = Unread{}};
}

}  // namespace

Monitor::Monitor() {
    for (std::size_t i = 0; i < kBands.size(); ++i)
        sides_[i].ear = std::make_unique<Ear>(kBands[i], keys_);
}

// The receivers decide in steps of the stream, and a key one frame shows opens the next: every step
// is handled before the one after it, however much audio came at once.
void Monitor::push(std::span<const float> audio, bool received, std::vector<Heard>& heard) {
    constexpr SampleTime kStep = rx::RobustReceiver::kStepSamples;
    while (!audio.empty()) {
        const auto left = static_cast<std::size_t>(kStep - now_ % kStep);
        const std::span<const float> piece = audio.first(std::min(left, audio.size()));
        step(piece, received, heard);
        audio = audio.subspan(piece.size());
    }
}

void Monitor::step(std::span<const float> audio, bool received, std::vector<Heard>& heard) {
    now_ += static_cast<SampleTime>(audio.size());
    air_.push(audio, received);
    for (Side& side : sides_) {
        frames_.clear();
        acks_.clear();
        side.ear->push(audio, frames_, acks_);
        for (const rx::AckEvent& ack : acks_)
            takeAck(side, ack, heard);
        takeFrames(side, frames_, heard);
        points_.note(frames_);
    }
    if (now_ % rx::RobustReceiver::kStepSamples == 0) endStep(heard);
}

void Monitor::tellUnread(const std::optional<NotReadable>& ended, std::vector<Heard>& heard) {
    if (!ended) return;
    Heard told = toldAt(ended->start, Band::Wide);
    told.what = *ended;
    heard.push_back(std::move(told));
}

void Monitor::endStep(std::vector<Heard>& heard) {
    const bool reading =
        std::ranges::any_of(sides_, [](const Side& s) { return s.ear->frameUnderWay(); });
    SampleTime decided = now_;
    for (const Side& side : sides_)
        decided = std::min(decided, side.ear->decidedThrough());
    explained_.forget(decided);
    tellUnread(air_.step(now_, decided, reading), heard);
    if (callees_.busy()) tryCallees(heard);
    // A frame begun in time may still be read: only what the receiver has decided is silence.
    for (const Side& side : sides_) {
        const SampleTime before = side.ear->decidedThrough() - engine::kLinkLostSamples;
        for (const CallNumber silent : book_.silentSince(side.ear->band(), before))
            if (Call* call = book_.find(silent))
                end(*call, CallEnd::Lost, toldAt(now_, call->record.band), heard);
    }
}

void Monitor::finish(std::vector<Heard>& heard) {
    const std::array<float, rx::RobustReceiver::kStepSamples> quiet{};
    const SampleTime end = now_;
    while (
        std::ranges::any_of(sides_, [end](const Side& s) { return s.ear->decidedThrough() < end; }))
        pushLost(quiet, heard);
    tellUnread(air_.finish(), heard);
    while (callees_.busy())
        tryCallees(heard);
}

void Monitor::remember(std::span<const wire::Callsign> callsigns) {
    for (const wire::Callsign& callsign : callsigns)
        keys_.names().add(callsign);
}

void Monitor::takeFrames(Side& side, std::span<const rx::RxEvent> frames,
                         std::vector<Heard>& heard) {
    for (const std::vector<std::uint8_t>& block : side.ear->takeSettled())
        if (side.unopened.hold(block, now_)) seekKey(side, wire::keyOfBlock(block), heard);
    for (const rx::RxEvent& event : frames) {
        takeFrame(side, event, heard);
        if (event.last && side.burst.start == event.evidence.start) endBurst(side, event);
    }
}

// A DATA block stands that no key opens. Where its call's callee is remembered only its seq is
// missing; where the other direction's key was shown, the callee's.
void Monitor::seekKey(Side& side, std::uint32_t data_key, std::vector<Heard>& heard) {
    const Burst& burst = side.burst;
    const std::vector<PathKey> held = keys_.ofPath(burst.from, burst.to);
    if (burst.from != wire::kNoStation) {
        seqs_.listen(burst.from, burst.to, keys_.names().of(burst.to));
        if (const std::optional<FoundCall> found = seqs_.fit(data_key))
            return tryFound({&*found, 1}, heard);
    }
    if (std::ranges::any_of(held, &PathKey::proven)) return;
    for (const PathKey& key : keys_.oneSided())
        if (burst.from == wire::kNoStation || key.to() == burst.from) callees_.offer(key);
}

void Monitor::tryCallees(std::vector<Heard>& heard) {
    tryFound(callees_.step(), heard);
}

void Monitor::tryFound(std::span<const FoundCall> found, std::vector<Heard>& heard) {
    bool learned = false;
    for (const FoundCall& call : found)
        learned |= keys_.addBoth(call.call, call.callee_key, false);
    if (!learned) return;
    for (Side& side : sides_)
        openLate(side, heard);
}

void Monitor::takeFrame(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard) {
    switch (event.kind) {
        case rx::RxEventKind::DescriptorDecoded:
            return takeHead(side, event, heard);
        case rx::RxEventKind::FrameDecoded:
            return rx::isDataShape(event.modulation, event.code) ? takeData(side, event, heard)
                                                                 : takeControl(side, event, heard);
        case rx::RxEventKind::DescriptorLost:
        case rx::RxEventKind::FrameFailed:
            return takeUnread(side, event, heard);
    }
}

void Monitor::takeHead(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard) {
    const std::optional<wire::ControlFrame> frame = wire::openControl(event.info);
    if (!frame || !event.descriptor) return;
    const bool opens_call = std::holds_alternative<wire::CallBurst>(frame->body);
    Heard said = heardAt(event);
    said.from = frame->from;
    said.to = frame->to;
    said.proven = !opens_call;
    if (opens_call) {
        keys_.learn(*frame, wire::keyOfBlock(event.info));
        openLate(side, heard);
    } else {
        Call& call = book_.ofBurst(frame->from, frame->to, said.band, said.at);
        noteEvidence(call.record, event.evidence.end);
        said.call = call.record.number;
    }
    side.burst = {.start = said.at,
                  .from = frame->from,
                  .to = frame->to,
                  .rung = event.descriptor->rung,
                  .members = event.descriptor->frames,
                  .call = said.call,
                  .opens_call = opens_call};
    explain(side, event);
    side.ear->noteSender(frame->from, said.at);
    cfos_.note(frame->from, said.cfo_hz);
    said.what = BurstHeard{.rung = event.descriptor->rung, .members = event.descriptor->frames};
    heard.push_back(std::move(said));
}

void Monitor::takeControl(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard) {
    const std::optional<wire::ControlFrame> frame = wire::openControl(event.info);
    if (!frame) return;
    explained_.add({.start = event.evidence.start, .end = event.evidence.end});
    const std::uint32_t key = wire::keyOfBlock(event.info);
    if (keys_.learn(*frame, key)) openLate(side, heard);
    const std::optional<PathKey> held = keys_.ofControl(*frame, key);
    const bool ends_call = std::holds_alternative<wire::Disconnect>(frame->body);
    Heard said = heardAt(event);
    said.from = frame->from;
    said.to = frame->to;
    said.proven = (held && held->proven) || key == wire::publicKey();
    cfos_.note(frame->from, said.cfo_hz);
    Call* call = nullptr;
    if (held && held->proven)
        call = &book_.of(*held, said.band, said.at);
    else if (said.proven || ends_call)  // both ends' hashes are those of a call heard
        call = book_.ofSeq(frame->from, frame->to, frame->seq);
    if (call == nullptr && (said.proven || ends_call)) call = book_.between(frame->from, frame->to);
    if (call != nullptr) {
        said.call = call->record.number;
        noteEvidence(call->record, event.evidence.end);
        noteNames(call->record, *frame, held);
    }
    said.what = ControlHeard{*frame};
    heard.push_back(said);
    if (call == nullptr) return;
    if (ends_call)
        end(*call, CallEnd::Disconnected, said, heard);
    else if (std::holds_alternative<wire::ConnectNak>(frame->body))
        end(*call, CallEnd::Refused, said, heard);
}

void Monitor::takeData(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard) {
    const std::optional<PathKey> key = keys_.ofData(wire::keyOfBlock(event.info));
    if (!key) return;
    side.ear->noteSender(key->from(), event.evidence.start);
    cfos_.note(key->from(), event.evidence.cfo_hz);
    Burst& burst = side.burst;
    if (burst.start != event.evidence.start) {  // a robust burst has no head; its window counts it
        const std::optional<RungCode> rung = rx::rungOfShape(event.modulation, event.code);
        if (!rung) return;
        burst = {.start = event.evidence.start,
                 .rung = rung,
                 .members = engine::dataWindow(side.ear->band(), *rung)};
        explain(side, event);
    }
    burst.from = key->from();
    burst.to = key->to();
    burst.turn = key->turn;
    deliver(*key, event.info, burst.rung, heardAt(event), heard);
    burst.call = book_.of(*key, side.ear->band(), event.evidence.start).record.number;
}

void Monitor::takeUnread(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard) {
    Heard said = heardAt(event);
    if (const Burst& burst = side.burst; burst.start == said.at) {
        said.from = burst.from;
        said.to = burst.to;
        said.call = burst.call;
        said.what = Unread{.rung = burst.rung};
        if (Call* call = book_.find(burst.call)) {
            ++call->record.frames_missed;
            noteEvidence(call->record, event.evidence.end);
        }
    } else if (explained_.covers(chirpOf(event.evidence))) {
        return;
    }
    heard.push_back(std::move(said));
}

void Monitor::deliver(PathKey key, std::span<const std::uint8_t> info, std::optional<RungCode> rung,
                      Heard base, std::vector<Heard>& heard) {
    std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
    wire::openInfoBlock(info, content);
    const std::optional<wire::DataFrame> frame = wire::parseData(content);
    if (!frame) return;
    keys_.prove(key);
    Call& call = book_.of(key, base.band, base.at);
    CallRecord& record = call.record;
    noteEvidence(record, base.at);
    if (!rung && record.frames_missed > 0) --record.frames_missed;
    base.call = record.number;
    base.from = key.from();
    base.to = key.to();
    base.proven = true;
    const Placed placed = place(call, key, *frame);
    if (record.caller_sign) keys_.names().add(*record.caller_sign);
    nameCallee(record, key);
    if (!placed.again) ++record.frames_read;
    base.what = DataHeard{.header = frame->header,
                          .turn = key.turn,
                          .bytes = frame->payload.size(),
                          .rung = rung,
                          .again = placed.again};
    heard.push_back(base);
    for (const link::FoundItem& found : placed.items) {
        base.what = ItemRead{.item = found.item, .turn = key.turn, .described = found.described};
        heard.push_back(base);
    }
    for (const link::DescribedItem& described : placed.described) {
        base.what = ItemDescribed{.what = described, .turn = key.turn};
        heard.push_back(base);
    }
}

void Monitor::openLate(Side& side, std::vector<Heard>& heard) {
    if (side.unopened.empty()) return;
    const auto opened = side.unopened.open(
        [this](std::uint32_t key) { return keys_.ofEarlierData(key).has_value(); });
    for (const UnopenedBlocks::Block& block : opened)
        if (const std::optional<PathKey> key = keys_.ofEarlierData(block.key))
            deliver(*key, block.info, std::nullopt, toldAt(block.at, side.ear->band()), heard);
}

HeardBurst Monitor::heardBurst(const Side& side, const rx::RxEvent& event) const {
    const Band band = side.ear->band();
    const Burst& burst = side.burst;
    const RungCode rung = burst.rung.value_or(kNoRung);
    HeardBurst heard{
        .rung = rung,
        .members = burst.members,
        .end = engine::anchorStart(event.evidence, band) +
               engine::heardChirpToEnd(band, rung, burst.members, event.evidence.clock_ratio,
                                       event.evidence.chirp_length),
        .opens_call = burst.opens_call};
    for (const PathKey& key : keys_.ofPath(burst.from, burst.to))
        if (key.opening && burst.turn.value_or(key.turn) == 0) {
            heard.payload = key.opening->payload_bytes;
            heard.deaf_after = key.opening->deaf_after;
        }
    return heard;
}

void Monitor::explain(const Side& side, const rx::RxEvent& first) {
    const HeardBurst burst = heardBurst(side, first);
    explained_.add({.start = first.evidence.start, .end = burst.end});
    explained_.expectAnswer(side.ear->answerSlot(burst));
}

// Once a burst's last member had its event, its receiver answers. Nothing is asked where the
// answerer's key or CFO is not known.
void Monitor::endBurst(Side& side, const rx::RxEvent& last) {
    const Burst& burst = side.burst;
    std::vector<std::uint32_t> keys;
    for (PathKey key : keys_.ofPath(burst.to, burst.from)) {
        key.turn = burst.turn.value_or(key.turn);
        keys.push_back(key.ackKey());
    }
    const std::optional<double> cfo_hz = cfos_.of(burst.to);
    if (burst.rung && cfo_hz && !keys.empty())
        side.ear->expectAck(heardBurst(side, last), std::move(keys), *cfo_hz);
    side.burst = {};
}

void Monitor::takeAck(Side& side, const rx::AckEvent& event, std::vector<Heard>& heard) {
    if (!event.decoded) return;
    const std::optional<wire::AckWord> word =
        wire::openAck(std::span(event.info).first<wire::kAckBlockBytes>());
    const std::optional<PathKey> key = keys_.ofAck(event.info);
    if (!word || !key) return;
    explained_.addAnswer({.start = event.start, .end = event.end});
    Heard said = toldAt(event.start, side.ear->band());
    said.from = key->from();
    said.to = key->to();
    said.proven = key->proven;
    said.cfo_hz = cfos_.of(key->from()).value_or(said.cfo_hz);
    said.what = AckHeard{*word};
    Call* call = book_.between(said.from, said.to);
    if (call != nullptr) {
        said.call = call->record.number;
        ++call->record.acks;
        noteEvidence(call->record, event.end);
    }
    heard.push_back(said);
    if (call != nullptr && word->type == wire::AckType::Close)
        end(*call, CallEnd::Closed, said, heard);
}

void Monitor::end(Call& call, CallEnd how, Heard base, std::vector<Heard>& heard) {
    if (call.record.end) return;
    call.record.end = how;
    base.call = call.record.number;
    base.from = call.record.caller;
    base.to = call.record.callee;
    base.what = CallEnded{how};
    heard.push_back(std::move(base));
}

void Monitor::noteNames(CallRecord& record, const wire::ControlFrame& frame,
                        const std::optional<PathKey>& held) {
    if (held) nameCallee(record, *held);
    const auto* ident = std::get_if<wire::Ident>(&frame.body);
    if (ident == nullptr) return;
    const bool by_caller = record.caller == frame.from;
    (by_caller ? record.caller_sign : record.callee_sign) = ident->station;
    if (ident->peer) (by_caller ? record.callee_sign : record.caller_sign) = ident->peer;
}

// The callee's key is its callsign's: proven by a checksum, it proves the remembered callsign.
void Monitor::nameCallee(CallRecord& record, const PathKey& key) const {
    if (!key.callee_key) return;
    for (const Names::Name& name : keys_.names().of(record.callee))
        if (name.key == *key.callee_key) record.callee_sign = name.callsign;
}

}  // namespace ultra::monitor
