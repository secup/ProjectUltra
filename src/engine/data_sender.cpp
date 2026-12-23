#include "engine/data_sender.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "engine/first_burst.hpp"
#include "engine/opening.hpp"
#include "fec/codec.hpp"
#include "link/callsign_item.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "phy/ofdm.hpp"
#include "rate/decode_odds.hpp"
#include "rx/data_shape.hpp"
#include "session/call_settings.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

// A rung's operating SNR (link.md, The anchor): its 10 % FER point, where its carrier SNR curve's
// decode odds are 9 (x50 + width ln 9). NaN for a rung without a curve.
double operatingSnrDb(RungCode rung) {
    const std::optional<rate::DecodeCurve> curve = rate::carrierCurve(rung);
    if (!curve) return std::nan("");
    return curve->x50 + curve->width * std::log(9.0);
}

sync::ChirpOrder orderOf(bool mark) {
    return mark ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown;
}

}  // namespace

DataSender::DataSender(const session::DataSetup& setup, wire::StationHash me,
                       const link::FileStream& file, double chirpless_floor_db,
                       std::span<const std::uint8_t> prefix)
    : arq_(1),
      prefix_bytes_(static_cast<std::uint32_t>(prefix.size())),
      stream_bytes_(file.bytes.size() + prefix.size()),
      data_key_(wire::dataKey(wire::callPairKey(me, setup.peer, setup.keys.callee), setup.seq)),
      ack_key_(wire::ackKey(wire::callPairKey(setup.peer, me, setup.keys.callee), setup.seq)),
      me_(me),
      peer_(setup.peer),
      band_(setup.band),
      payload_bytes_(setup.payload_bytes),
      chirpless_floor_db_(chirpless_floor_db),
      callee_key_(setup.keys.callee) {
    assert(setup.role == session::CallRole::Caller);
    assert(prefix.size() == (setup.callsign_item ? link::kCallsignItemBytes : 0));
    assert(file.bytes.size() <= wire::kStreamLimit - prefix.size());
    auto rungs = senderRungs(band_, setup.first_rung);
    for (link::StreamPiece& piece :
         link::cutRun(0, file.bytes, rungs.capacity(setup.first_rung), prefix))
        arq_.push(std::move(piece));
    const link::PeerTiming timing{.my_deaf_after = setup.deaf_after,
                                  .peer_deaf_after = setup.peer_deaf_after};
    // A callee that read the first bursts acknowledges all they carried: a stream that starts over
    // reaches as far in its first burst, or that answer names frames it has not sent.
    if (!setup.restarts)
        rungs.opening = openingSlots(band_, setup.first_rung, setup.peer_snr_db, timing);
    turns_ = std::make_unique<link::SenderTurns>(
        arq_, timing, std::move(rungs),
        [band = band_, bytes = payload_bytes_](RungCode rung) {
            return streamWindow(band, rung, bytes);
        },
        setup.peer_free_at);
    turns_->nameFirstChirp(setup.first_chirp == sync::ChirpLength::Short);
    last_burst_.call_seq = setup.seq;
    if (setup.by_burst)
        opening_ = wire::ControlFrame{
            .seq = setup.seq,
            .from = me_,
            .to = peer_,
            .body = wire::CallBurst{
                .frames = 1,
                .rung = setup.first_rung,
                .deaf_after_ms = static_cast<std::uint16_t>(setup.deaf_after / kSamplesPerMs),
                .payload_bytes = setup.payload_bytes}};
}

// What goes in the descriptor's place: a CallBurst while the burst opens the call.
std::vector<std::uint8_t> DataSender::headAir(RungCode rung, std::size_t slots,
                                              const fec::CodeSpec& code, bool anchored) const {
    if (!opening_) return tx::ofdmDescriptorAir(descriptorOf(rung, slots, code, anchored));
    wire::ControlFrame head = *opening_;
    auto& burst = std::get<wire::CallBurst>(head.body);
    burst.frames = static_cast<std::uint8_t>(slots);
    burst.rung = rung;
    return tx::callBurstAir(head, callee_key_);
}

// The burst's descriptor (wire.md, The descriptor): frames is W, the burst's slot count (every
// burst fills its slots with repeats); codewords counts a member's air in 648-bit codewords;
// full_anchor whether the anchor heads it.
wire::ControlFrame DataSender::descriptorOf(RungCode rung, std::size_t slots,
                                            const fec::CodeSpec& code, bool anchored) const {
    return {.seq = 0,
            .from = me_,
            .to = peer_,
            .body = wire::Descriptor{
                .frames = static_cast<std::uint8_t>(slots),
                .codewords = static_cast<std::uint8_t>(code.air_bits / wire::kCodewordAirBits),
                .rung = rung,
                .full_anchor = anchored,
                .window_base = static_cast<std::uint16_t>(arq_.origin() & wire::kWindowBaseMask),
                .move_epoch = arq_.epoch()}};
}

// The anchor rule (link.md, The anchor): an OFDM burst goes without its anchor only when the
// answer to the burst before it was applied and said so, and its rung operates at or above the
// floor, and its frames reach the air by `latest_start` within the receiver's search
// (BurstPlan::anchor_deadline: a late decided ACK leaves too little). Every other burst - a call's
// first, a resend, one after a missed or unusable answer - keeps it.
TraceAnchor DataSender::anchorOf(const link::BurstPlan& plan, SampleTime latest_start) const {
    if (!plan.anchor_optional) return TraceAnchor::Kept;
    if (latest_start > plan.anchor_deadline) return TraceAnchor::Late;
    // NaN (no curve) fails the comparison: the anchor stays.
    if (!(operatingSnrDb(plan.rung) >= chirpless_floor_db_)) return TraceAnchor::BelowFloor;
    return TraceAnchor::Omitted;
}

void DataSender::trackItems(std::span<const std::uint32_t> unprefixed_ends) {
    assert(!receipts_ && last_burst_.slots.empty());
    if (unprefixed_ends.empty()) return;
    if (prefix_bytes_ == 0) {
        receipts_ = link::ReceiptTracker::make(unprefixed_ends);
        return;
    }
    std::vector<std::uint32_t> ends;
    ends.reserve(unprefixed_ends.size());
    for (const auto end : unprefixed_ends) {
        if (end == 0 || end > wire::kStreamLimit - prefix_bytes_) return;
        ends.push_back(prefix_bytes_ + end);
    }
    receipts_ = link::ReceiptTracker::make(ends);
}

// The anchor the receiver named for this burst (BurstPlan::short_chirp), where the band has a
// short chirp; every retry and RTO resend goes Full (link left the name clear), and so does an
// OFDM burst this station cannot render behind the Short one in time.
sync::ChirpLength DataSender::chirpOf(const link::BurstPlan& plan,
                                      const std::optional<phy::OfdmShape>& shape,
                                      const std::optional<RenderRoom>& room) const {
    using enum sync::ChirpLength;
    if (!plan.short_chirp || !sync::hasShortChirp(band_)) return Full;
    if (shape && room && !rendersInTime(*shape, plan.seqs.size(), Short, *room)) return Full;
    return Short;
}

// Whether one member may go alone behind a Short chirp (tailFloor): this station renders it in
// time, and the burst surely keeps its anchor, whose report is what the floor rests on.
bool DataSender::aloneShort(const Rung& rung, const std::optional<phy::OfdmShape>& shape,
                            const std::optional<RenderRoom>& room) const {
    if (!shape || !sync::hasShortChirp(band_)) return false;
    if (operatingSnrDb(rung.code) >= chirpless_floor_db_) return false;
    return !room || rendersInTime(*shape, 1, sync::ChirpLength::Short, *room);
}

std::optional<tx::TxJob> DataSender::nextJob(SampleTime now, SampleTime lateness,
                                             const std::optional<RenderRoom>& room) {
    if (done()) return std::nullopt;
    const Rung& rung = *rungOfCode(turns_->rung());
    const bool ofdm = isOfdm(rung);
    const fec::CodeSpec code = rx::dataShapeOf(rung).code;
    const std::optional<phy::OfdmShape> shape =
        ofdm ? phy::ofdmShape(phy::ofdmOf(band_), rung.code, code.air_bits) : std::nullopt;
    const std::optional<link::BurstPlan> plan = turns_->next(now, aloneShort(rung, shape, room));
    if (!plan) return std::nullopt;
    newly_received_ = {};
    const fec::Codec& codec = codecOf(code);
    tx::TxJob job;
    job.not_before = plan->not_before;
    job.shape = ofdm ? tx::TxShape::OfdmBurst : tx::TxShape::RobustBurst;
    job.rung = rung.code;
    job.band = band_;
    job.chirp = chirpOf(*plan, shape, room);
    const TraceAnchor anchor =
        ofdm ? anchorOf(*plan, std::max(plan->not_before, now + lateness)) : TraceAnchor::None;
    if (ofdm) {
        job.anchored = anchor != TraceAnchor::Omitted;
        job.descriptor_air = headAir(rung.code, plan->seqs.size(), code, job.anchored);
    }
    job.order = orderOf(plan->mark);
    for (const std::uint16_t seq : plan->seqs)
        job.frames.push_back(frameOf(seq, rung, codec));
    noteBurst(*plan, shape, anchor, job.chirp);
    return job;
}

// The burst as the trace reports it: each slot's unwrapped seq and stream interval, a repeat
// marked; an OFDM burst's first frame (its chirp, or its descriptor without one) follows the band
// filter's precursor (tx's layout), a robust burst's starts its audio.
void DataSender::noteBurst(const link::BurstPlan& plan, const std::optional<phy::OfdmShape>& shape,
                           TraceAnchor anchor, sync::ChirpLength chirp) {
    last_burst_.rung = plan.rung;
    last_burst_.epoch = arq_.epoch();
    last_burst_.descriptor = shape.has_value();
    last_burst_.anchor = anchor;
    last_burst_.chirp = chirp;
    last_burst_.opens_call = opening_.has_value();
    last_burst_.chirp_lead =
        shape ? static_cast<SampleTime>(tx::ofdmBurstLayout(*shape, plan.seqs.size(), true).lead)
              : 0;
    last_burst_.slots.clear();
    for (std::size_t i = 0; i < plan.seqs.size(); ++i) {
        const link::StreamPiece& piece = arq_.piece(plan.seqs[i]);
        const bool repeat =
            std::find(plan.seqs.begin(), plan.seqs.begin() + static_cast<std::ptrdiff_t>(i),
                      plan.seqs[i]) != plan.seqs.begin() + static_cast<std::ptrdiff_t>(i);
        last_burst_.slots.push_back({.seq = arq_.unwrapped(plan.seqs[i]),
                                     .offset = piece.offset,
                                     .length = static_cast<std::uint32_t>(piece.bytes.size()),
                                     .repeat = repeat});
    }
}

std::optional<DataSender::Ahead> DataSender::ahead(std::size_t limit) const {
    const Rung& rung = *rungOfCode(turns_->rung());
    if (!isOfdm(rung) || !arq_.awaitingAck()) return std::nullopt;
    const fec::CodeSpec code = rx::ofdmDataCode(rung);
    const fec::Codec& codec = codecOf(code);
    // The descriptor names the stream's window, a full burst's (repeats pad it), which
    // theNextBurstIsTheOneRenderedAhead pins; a tail burst names fewer (link.md, The tail), so its
    // head renders when keyed. Its anchor waits on the answer, so the head is rendered with one: a
    // burst that then goes without it renders its descriptor frame when keyed (its members are the
    // ones kept).
    Ahead out{.rung = rung.code,
              .order = orderOf(turns_->mark()),
              .descriptor_air = tx::ofdmDescriptorAir(descriptorOf(
                  rung.code, streamWindow(band_, rung.code, payload_bytes_), code, true)),
              .frames = {}};
    for (const std::uint16_t seq : turns_->ahead()) {
        if (out.frames.size() == limit) break;
        out.frames.push_back(frameOf(seq, rung, codec));
    }
    return out;
}

const fec::Codec& DataSender::codecOf(const fec::CodeSpec& code) const {
    if (!codec_ || !(codec_->spec() == code)) codec_.emplace(code);
    return *codec_;
}

// DATA frame `seq` at `rung`, sealed under the call's key and encoded by `codec` (the rung's).
tx::TxFrame DataSender::frameOf(std::uint16_t seq, const Rung& rung,
                                const fec::Codec& codec) const {
    const std::size_t block_bytes = dataBlockBytes(band_, rung.code);
    std::vector<std::uint8_t> content(wire::contentBytes(block_bytes));
    std::vector<std::uint8_t> block(block_bytes);
    const link::StreamPiece& piece = arq_.piece(seq);
    // Every sent frame is of the newest epoch (a re-cut abandons the old sent seqs). An OFDM
    // burst's descriptor announces where the epoch starts, and only it moves an OFDM epoch; a
    // robust burst has none, so on a robust rung the epoch's first frame says it on every send of
    // it, and the receiver adopts the epoch from that frame (link.md, The receiver adopts a
    // re-cut): a crossing down re-cuts into a robust epoch.
    const wire::DataHeader header{
        .seq = seq,
        .offset = piece.offset,
        .epoch_rebase = rung.waveform != Waveform::Ofdm && seq == arq_.origin(),
        .move_epoch = arq_.epoch()};
    wire::packData(header, piece.bytes, content);
    wire::sealInfoBlock(content, data_key_, block);
    tx::TxFrame frame{.modulation = rung.modulation,
                      .air = std::vector<std::uint8_t>(fec::airBytes(codec.spec())),
                      .air_bits = codec.spec().air_bits};
    codec.encode(block, frame.air);
    return frame;
}

SampleTime DataSender::lateBy() const {
    const std::size_t slots = last_burst_.slots.size();
    const std::size_t window = streamWindow(band_, last_burst_.rung, payload_bytes_);
    if (!last_burst_.descriptor || slots >= window) return 0;
    if (last_burst_.opens_call) return 0;  // a callee that lost its header answers nothing
    const bool anchored = last_burst_.anchor != TraceAnchor::Omitted;
    const sync::ChirpLength chirp = last_burst_.chirp;
    return dataBurstSamples(band_, last_burst_.rung, window, anchored, chirp) -
           dataBurstSamples(band_, last_burst_.rung, slots, anchored, chirp);
}

rx::AckWindow DataSender::asked(SampleTime frame_end, SampleTime input_latency, double cfo_hz) {
    return ackWindow(turns_->sent(frame_end), input_latency, cfo_hz);
}

rx::AckWindow DataSender::sent(SampleTime frame_end, SampleTime input_latency, double cfo_hz) {
    // A burst shorter than the stream's window: a receiver that lost its descriptor reads all the
    // window's places and answers from where that would have ended (link.md, The tail).
    const SampleTime late_by = lateBy();
    const link::ReplyWindow early = turns_->sent(
        frame_end, late_by > 0 ? std::optional<SampleTime>(frame_end + late_by) : std::nullopt);
    return ackWindow(early, input_latency, cfo_hz);
}

rx::AckWindow DataSender::ackWindow(const link::ReplyWindow& early, SampleTime input_latency,
                                    double cfo_hz) const {
    const auto starts = [input_latency](const link::ReplyWindow& w) {
        return rx::AckStarts{.from = tx::ackSyncOfAudioStart(w.earliest) + input_latency,
                             .to = tx::ackSyncOfAudioStart(w.latest) + input_latency};
    };
    const rx::AckStarts first = starts(early);
    const std::uint32_t key = ack_key_;
    rx::AckWindow out{
        .from = first.from,
        .to = first.to,
        .cfo_hz = cfo_hz,
        .accepts = [key](std::span<const std::uint8_t> info,
                         const fec::CodeSpec&) { return wire::ackAccepts(info, &key); },
        .code = ackShape().code};
    if (turns_->lateWindow()) out.late = starts(*turns_->lateWindow());
    return out;
}

std::optional<wire::AckWord> ackWordOf(const rx::AckEvent& event) {
    if (!event.decoded || event.info.size() != wire::kAckBlockBytes) return std::nullopt;
    return wire::openAck(std::span(event.info).first<wire::kAckBlockBytes>());
}

bool DataSender::closedBy(const rx::AckEvent& event) {
    const std::optional<wire::AckWord> word = ackWordOf(event);
    return word && word->type == wire::AckType::Close;
}

bool DataSender::answered(const rx::AckEvent& event, SampleTime input_latency) {
    newly_received_ = {};
    const std::optional<wire::AckWord> word = ackWordOf(event);
    // wire refuses a word naming no catalog rung; every catalog rung is obeyed (a call has no
    // type: a command across the robust/OFDM boundary is a crossing, re-cut at its block).
    if (!word) {
        turns_->missed(ackShape().rendered_samples);
        disposition_ = event.decoded ? TraceDisposition::Unusable : TraceDisposition::Missed;
        return false;
    }
    const bool answered =
        turns_->acked(*word, event.start - input_latency + ackShape().sync_to_end);
    // Both Applied and OwnRung counted the mask. Only those turns have fresh claims:
    // a duplicate outside its window can still see the previous ArqSender intervals.
    if (answered) opening_.reset();
    if (answered && receipts_) newly_received_ = receipts_->acknowledge(arq_.newlyReleased());
    switch (turns_->lastFate()) {
        case link::AckFate::Applied:
            disposition_ = TraceDisposition::Applied;
            break;
        case link::AckFate::OwnRung:
            disposition_ = TraceDisposition::OwnRung;
            break;
        case link::AckFate::Unusable:
        case link::AckFate::NoWindow:
            disposition_ = TraceDisposition::Unusable;
            break;
    }
    return answered;
}

SampleTime DataSender::peerFreeBound() const {
    return turns_->peerFreeBound(ackShape().rendered_samples);
}

}  // namespace ultra::engine
