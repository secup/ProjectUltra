#include "engine/data_sender.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <optional>
#include <vector>

#include "engine/data_geometry.hpp"
#include "fec/codec.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

sync::ChirpOrder orderOf(bool mark) {
    return mark ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown;
}

// The stream bytes one DATA frame at `rung` on `band` carries.
std::size_t capacityOf(Band band, RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(band, rung)));
}

}  // namespace

DataSender::DataSender(const session::DataSetup& setup, wire::StationHash me,
                       std::span<const std::uint8_t> file)
    : arq_(1),
      data_key_(wire::dataKey(wire::callPairKey(me, setup.peer, setup.keys.callee), setup.seq)),
      ack_key_(wire::ackKey(wire::callPairKey(setup.peer, me, setup.keys.callee), setup.seq)),
      me_(me),
      peer_(setup.peer),
      band_(setup.band) {
    assert(setup.role == session::CallRole::Caller);
    for (link::StreamPiece& piece : link::cutFile(file, capacityOf(band_, setup.first_rung)))
        arq_.push(std::move(piece));
    const link::PeerTiming timing{.my_deaf_after = setup.deaf_after,
                                  .peer_deaf_after = setup.peer_deaf_after};
    turns_ = std::make_unique<link::SenderTurns>(
        arq_, timing,
        link::SenderRungs{
            .first = setup.first_rung,
            .capacity = [band = band_](RungCode rung) { return capacityOf(band, rung); }},
        [band = band_](RungCode rung) { return dataWindow(band, rung); }, setup.peer_free_at);
}

// The burst's descriptor (wire.md, The descriptor): frames is W, the burst's slot count (every
// burst fills its slots with repeats); codewords counts a member's air in 648-bit codewords; the
// anchor is full until chirpless bursts exist (S7).
wire::ControlFrame DataSender::descriptorOf(RungCode rung, std::size_t slots,
                                            const fec::CodeSpec& code) const {
    return {.seq = 0,
            .from = me_,
            .to = peer_,
            .body = wire::Descriptor{
                .frames = static_cast<std::uint8_t>(slots),
                .codewords = static_cast<std::uint8_t>(code.air_bits / wire::kCodewordAirBits),
                .rung = rung,
                .full_anchor = true,
                .window_base = static_cast<std::uint16_t>(arq_.origin() & wire::kWindowBaseMask),
                .move_epoch = arq_.epoch()}};
}

std::optional<tx::TxJob> DataSender::nextJob(SampleTime now) {
    const std::optional<link::BurstPlan> plan = turns_->next(now);
    if (!plan) return std::nullopt;
    const Rung& rung = *rungOfCode(plan->rung);
    const bool ofdm = isOfdm(rung);
    const fec::CodeSpec code = ofdm ? rx::ofdmDataCode(rung) : rx::robustDataShape(rung).code;
    const fec::Codec codec(code);
    tx::TxJob job;
    job.not_before = plan->not_before;
    job.shape = ofdm ? tx::TxShape::OfdmBurst : tx::TxShape::RobustBurst;
    job.rung = rung.code;
    job.band = band_;
    if (ofdm) {
        job.descriptor_air =
            tx::ofdmDescriptorAir(descriptorOf(rung.code, plan->seqs.size(), code));
    }
    job.order = orderOf(plan->mark);
    for (const std::uint16_t seq : plan->seqs)
        job.frames.push_back(frameOf(seq, rung, codec));
    noteBurst(*plan,
              ofdm ? phy::ofdmShape(phy::ofdmOf(band_), rung.code, code.air_bits) : std::nullopt);
    return job;
}

// The burst as the trace reports it: each slot's unwrapped seq and stream interval, a repeat
// marked; an OFDM burst's chirp follows the band filter's precursor (tx's layout), a robust
// burst's starts its audio.
void DataSender::noteBurst(const link::BurstPlan& plan,
                           const std::optional<phy::OfdmShape>& shape) {
    last_burst_.rung = plan.rung;
    last_burst_.epoch = arq_.epoch();
    last_burst_.descriptor = shape.has_value();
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

std::optional<DataSender::Ahead> DataSender::ahead() const {
    const Rung& rung = *rungOfCode(turns_->rung());
    if (!isOfdm(rung) || !arq_.awaitingAck()) return std::nullopt;
    const fec::CodeSpec code = rx::ofdmDataCode(rung);
    const fec::Codec codec(code);
    // The descriptor names W frames, as nextJob's does: every OFDM burst fills its W slots
    // (repeats pad it), which theNextBurstIsTheOneRenderedAhead pins.
    Ahead out{.rung = rung.code,
              .order = orderOf(turns_->mark()),
              .descriptor_air = tx::ofdmDescriptorAir(
                  descriptorOf(rung.code, dataWindow(band_, rung.code), code)),
              .frames = {}};
    for (const std::uint16_t seq : turns_->ahead())
        out.frames.push_back(frameOf(seq, rung, codec));
    return out;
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

rx::AckWindow DataSender::sent(SampleTime frame_end, SampleTime input_latency, double cfo_hz) {
    const link::ReplyWindow window = turns_->sent(frame_end);
    const std::uint32_t key = ack_key_;
    return rx::AckWindow{
        .from = tx::ackSyncOfAudioStart(window.earliest) + input_latency,
        .to = tx::ackSyncOfAudioStart(window.latest) + input_latency,
        .cfo_hz = cfo_hz,
        .accepts = [key](std::span<const std::uint8_t> info,
                         const fec::CodeSpec&) { return wire::ackAccepts(info, &key); },
        .code = ackShape().code};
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
