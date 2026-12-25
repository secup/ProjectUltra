#include "monitor/monitor.hpp"

#include <algorithm>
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

// Stations whose CFO is kept: both ends of the calls KeyRing can hold.
constexpr std::size_t kMaxSenders = KeyRing::kMaxKeys;

Heard heardAt(const rx::RxEvent& event) {
    return {.at = event.evidence.start,
            .band = event.evidence.band,
            .snr_db = event.evidence.channel_snr_db,
            .cfo_hz = event.evidence.cfo_hz,
            .what = Unread{}};
}

}  // namespace

Monitor::Monitor() {
    for (std::size_t i = 0; i < kBands.size(); ++i)
        sides_[i].ear = std::make_unique<Ear>(kBands[i], keys_);
}

// The receivers decide in steps of the stream, and a key one frame shows opens the next: every step
// is handled before the one after it, however much audio came at once.
void Monitor::push(std::span<const float> audio, std::vector<Heard>& heard) {
    constexpr SampleTime kStep = rx::RobustReceiver::kStepSamples;
    while (!audio.empty()) {
        const auto left = static_cast<std::size_t>(kStep - now_ % kStep);
        const std::span<const float> piece = audio.first(std::min(left, audio.size()));
        step(piece, heard);
        audio = audio.subspan(piece.size());
    }
}

void Monitor::step(std::span<const float> audio, std::vector<Heard>& heard) {
    now_ += static_cast<SampleTime>(audio.size());
    for (Side& side : sides_) {
        frames_.clear();
        acks_.clear();
        side.ear->push(audio, frames_, acks_);
        for (const rx::AckEvent& ack : acks_)
            takeAck(side, ack, heard);
        takeFrames(side, frames_, heard);
    }
    for (const CallNumber silent : book_.silentSince(now_ - engine::kLinkLostSamples))
        if (Call* call = book_.find(silent))
            end(*call, CallEnd::Lost,
                {.at = now_,
                 .band = call->record.band,
                 .snr_db = std::numeric_limits<double>::quiet_NaN(),
                 .cfo_hz = std::numeric_limits<double>::quiet_NaN(),
                 .what = Unread{}},
                heard);
}

void Monitor::finish(std::vector<Heard>& heard) {
    for (Side& side : sides_) {
        frames_.clear();
        side.ear->finish(frames_);
        takeFrames(side, frames_, heard);
    }
}

void Monitor::takeFrames(Side& side, std::span<const rx::RxEvent> frames,
                         std::vector<Heard>& heard) {
    for (const std::vector<std::uint8_t>& block : side.ear->takeSettled())
        side.unopened.hold(block, now_);
    for (const rx::RxEvent& event : frames) {
        takeFrame(side, event, heard);
        if (event.last && side.burst.start == event.evidence.start) endBurst(side, event);
    }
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
        call.record.last = std::max(call.record.last, event.evidence.end);
        said.call = call.record.number;
    }
    side.burst = {.start = said.at,
                  .from = frame->from,
                  .to = frame->to,
                  .rung = event.descriptor->rung,
                  .members = event.descriptor->frames,
                  .call = said.call,
                  .opens_call = opens_call};
    side.ear->noteSender(frame->from, said.at);
    noteCfo(frame->from, said.cfo_hz);
    said.what = BurstHeard{.rung = event.descriptor->rung, .members = event.descriptor->frames};
    heard.push_back(std::move(said));
}

void Monitor::takeControl(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard) {
    const std::optional<wire::ControlFrame> frame = wire::openControl(event.info);
    if (!frame) return;
    const std::uint32_t key = wire::keyOfBlock(event.info);
    const std::optional<PathKey> held = keys_.ofControl(*frame, key);
    Heard said = heardAt(event);
    said.from = frame->from;
    said.to = frame->to;
    said.proven = (held && held->proven) || key == wire::publicKey() ||
                  std::holds_alternative<wire::ConnectAck>(frame->body);
    noteCfo(frame->from, said.cfo_hz);
    keys_.learn(*frame, key);
    noteNames(*frame);
    if (std::holds_alternative<wire::ConnectAck>(frame->body))
        if (const std::optional<PathKey> answer = keys_.ofControl(*frame, key)) {
            Call& call = book_.of(*answer, said.band, said.at);
            call.record.callee_sign = std::get<wire::ConnectAck>(frame->body).answerer;
        }
    Call* call = book_.between(frame->from, frame->to);
    if (call != nullptr && said.proven) {
        said.call = call->record.number;
        call->record.last = std::max(call->record.last, event.evidence.end);
    }
    said.what = ControlHeard{*frame};
    heard.push_back(said);
    openLate(side, heard);
    if (call == nullptr || said.call == kNoCall) return;
    if (std::holds_alternative<wire::Disconnect>(frame->body))
        end(*call, CallEnd::Disconnected, said, heard);
    else if (std::holds_alternative<wire::ConnectNak>(frame->body))
        end(*call, CallEnd::Refused, said, heard);
}

void Monitor::takeData(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard) {
    const std::optional<PathKey> key = keys_.ofData(wire::keyOfBlock(event.info));
    if (!key) return;
    side.ear->noteSender(key->from(), event.evidence.start);
    noteCfo(key->from(), event.evidence.cfo_hz);
    Burst& burst = side.burst;
    if (burst.start != event.evidence.start) {  // a robust burst has no head; its window counts it
        const std::optional<RungCode> rung = rx::rungOfShape(event.modulation, event.code);
        if (!rung) return;
        burst = {.start = event.evidence.start,
                 .rung = rung,
                 .members = engine::dataWindow(side.ear->band(), *rung)};
    }
    burst.from = key->from();
    burst.to = key->to();
    deliver(*key, event.info, false, heardAt(event), heard);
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
            call->record.last = std::max(call->record.last, event.evidence.end);
        }
    }
    heard.push_back(std::move(said));
}

void Monitor::deliver(PathKey key, std::span<const std::uint8_t> info, bool late, Heard base,
                      std::vector<Heard>& heard) {
    std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
    wire::openInfoBlock(info, content);
    const std::optional<wire::DataFrame> frame = wire::parseData(content);
    if (!frame) return;
    keys_.prove(key);
    Call& call = book_.of(key, base.band, base.at);
    CallRecord& record = call.record;
    record.last = std::max(record.last, base.at);
    ++record.frames_read;
    if (late && record.frames_missed > 0) --record.frames_missed;
    base.call = record.number;
    base.from = key.from();
    base.to = key.to();
    base.proven = true;
    const std::vector<link::DeliveredItem> items = place(call, key.opening, *frame);
    base.what = DataHeard{.header = frame->header, .bytes = frame->payload.size(), .late = late};
    heard.push_back(base);
    for (const link::DeliveredItem& item : items) {
        base.what = ItemRead{item};
        heard.push_back(base);
    }
}

void Monitor::openLate(Side& side, std::vector<Heard>& heard) {
    for (const PathKey& key : keys_.all())
        for (const UnopenedBlocks::Block& block : side.unopened.open(key.dataKey()))
            deliver(key, block.info, true,
                    {.at = block.at,
                     .band = side.ear->band(),
                     .snr_db = std::numeric_limits<double>::quiet_NaN(),
                     .cfo_hz = std::numeric_limits<double>::quiet_NaN(),
                     .what = Unread{}},
                    heard);
}

// Once a burst's last member had its event, its receiver answers. Nothing is asked where the
// answerer's key or CFO is not known.
void Monitor::endBurst(Side& side, const rx::RxEvent& last) {
    const Burst burst = std::exchange(side.burst, {});
    if (!burst.rung) return;
    std::vector<std::uint32_t> keys;
    for (const PathKey& key : keys_.ofPath(burst.to, burst.from))
        keys.push_back(key.ackKey());
    const std::optional<double> cfo_hz = cfoOf(burst.to);
    if (keys.empty() || !cfo_hz) return;
    const Band band = side.ear->band();
    HeardBurst asked{
        .rung = *burst.rung,
        .members = burst.members,
        .end = engine::anchorStart(last.evidence, band) +
               engine::heardChirpToEnd(band, *burst.rung, burst.members, last.evidence.clock_ratio,
                                       last.evidence.chirp_length),
        .opens_call = burst.opens_call};
    for (const PathKey& key : keys_.ofPath(burst.from, burst.to))
        if (key.opening) {
            asked.payload = key.opening->payload_bytes;
            asked.deaf_after = key.opening->deaf_after;
        }
    side.ear->expectAck(asked, std::move(keys), *cfo_hz);
}

void Monitor::takeAck(Side& side, const rx::AckEvent& event, std::vector<Heard>& heard) {
    if (!event.decoded) return;
    const std::optional<wire::AckWord> word =
        wire::openAck(std::span(event.info).first<wire::kAckBlockBytes>());
    const std::optional<PathKey> key = keys_.ofAck(event.info);
    if (!word || !key) return;
    Heard said{.at = event.start,
               .band = side.ear->band(),
               .from = key->from(),
               .to = key->to(),
               .proven = key->proven,
               .snr_db = std::numeric_limits<double>::quiet_NaN(),
               .cfo_hz = cfoOf(key->from()).value_or(std::numeric_limits<double>::quiet_NaN()),
               .what = AckHeard{*word}};
    Call* call = book_.between(said.from, said.to);
    if (call != nullptr) {
        said.call = call->record.number;
        ++call->record.acks;
        call->record.last = std::max(call->record.last, event.end);
    }
    heard.push_back(said);
    if (call != nullptr && word->type == wire::AckType::Close)
        end(*call, CallEnd::Closed, said, heard);
}

void Monitor::end(Call& call, CallEnd how, Heard base, std::vector<Heard>& heard) {
    call.record.end = how;
    base.call = call.record.number;
    base.from = call.record.caller;
    base.to = call.record.callee;
    base.what = CallEnded{how};
    heard.push_back(std::move(base));
}

void Monitor::noteNames(const wire::ControlFrame& frame) {
    const auto* ident = std::get_if<wire::Ident>(&frame.body);
    if (ident == nullptr) return;
    Call* call = book_.between(frame.from, frame.to);
    if (call == nullptr) return;
    CallRecord& record = call->record;
    const bool by_caller = record.caller == frame.from;
    (by_caller ? record.caller_sign : record.callee_sign) = ident->station;
    if (ident->peer) (by_caller ? record.callee_sign : record.caller_sign) = ident->peer;
}

void Monitor::noteCfo(wire::StationHash station, double cfo_hz) {
    std::erase_if(cfos_, [station](const SenderCfo& s) { return s.station == station; });
    if (cfos_.size() == kMaxSenders) cfos_.erase(cfos_.begin());
    cfos_.push_back({.station = station, .cfo_hz = cfo_hz});
}

std::optional<double> Monitor::cfoOf(wire::StationHash station) const {
    const auto found = std::ranges::find(cfos_, station, &SenderCfo::station);
    return found != cfos_.end() ? std::optional(found->cfo_hz) : std::nullopt;
}

}  // namespace ultra::monitor
