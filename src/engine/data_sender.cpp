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
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

// A rung an ACK may name for this call: none, or a catalog rung whose block is the call's (its
// frames go there as they were cut).
bool isOfdm(RungCode rung) {
    const Rung* entry = rungOfCode(rung);
    return entry != nullptr && entry->waveform == Waveform::Ofdm;
}

// A command the call can obey: none, or a rung on the call's side of the crossing (an OFDM call
// re-cuts at an OFDM rung of another block; the robust rungs share one block; the crossing
// between them is M5 S6).
bool obeyable(RungCode rung, bool ofdm_call) {
    if (rung == kNoRung) return true;
    return rungOfCode(rung) != nullptr && isOfdm(rung) == ofdm_call;
}

// The slowest rung on the call's side: where unheard turns stop stepping down.
RungCode floorRung(bool ofdm_call) {
    for (const Rung& rung : kRungs)
        if (isOfdm(rung.code) == ofdm_call) return rung.code;
    return RungCode{1};
}

sync::ChirpOrder orderOf(bool mark) {
    return mark ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown;
}

// The stream bytes one DATA frame at `rung` carries.
std::size_t capacityOf(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(rung)));
}

}  // namespace

DataSender::DataSender(const session::DataSetup& setup, wire::StationHash me,
                       std::span<const std::uint8_t> file)
    : arq_(1),
      data_key_(wire::dataKey(wire::callPairKey(me, setup.peer, setup.keys.callee), setup.seq)),
      ack_key_(wire::ackKey(wire::callPairKey(setup.peer, me, setup.keys.callee), setup.seq)),
      me_(me),
      peer_(setup.peer),
      ofdm_call_(isOfdm(setup.first_rung)) {
    assert(setup.role == session::CallRole::Caller);
    for (link::StreamPiece& piece : link::cutFile(file, capacityOf(setup.first_rung)))
        arq_.push(std::move(piece));
    const link::PeerTiming timing{.my_deaf_after = setup.deaf_after,
                                  .peer_deaf_after = setup.peer_deaf_after};
    turns_ = std::make_unique<link::SenderTurns>(
        arq_, timing,
        link::SenderRungs{
            .first = setup.first_rung, .floor = floorRung(ofdm_call_), .capacity = &capacityOf},
        &dataWindow, setup.peer_free_at);
}

// The burst's descriptor (wire.md, The descriptor): frames is W, the burst's slot count (every
// burst fills its slots with repeats); codewords counts a member's air in 648-bit codewords; the
// anchor is full until chirpless bursts exist (S7).
wire::ControlFrame DataSender::descriptorOf(RungCode rung, std::size_t slots,
                                            const fec::CodeSpec& code) const {
    constexpr std::uint16_t kWindowBaseMask = (1U << 13) - 1;
    constexpr std::size_t kCodewordAirBits = 648;
    return {.seq = 0,
            .from = me_,
            .to = peer_,
            .body = wire::Descriptor{
                .frames = static_cast<std::uint8_t>(slots),
                .codewords = static_cast<std::uint8_t>(code.air_bits / kCodewordAirBits),
                .rung = rung,
                .full_anchor = true,
                .window_base = static_cast<std::uint16_t>(arq_.origin() & kWindowBaseMask),
                .move_epoch = arq_.epoch()}};
}

std::optional<tx::TxJob> DataSender::nextJob(SampleTime now) {
    const std::optional<link::BurstPlan> plan = turns_->next(now);
    if (!plan) return std::nullopt;
    const Rung& rung = *rungOfCode(plan->rung);
    const bool ofdm = rung.waveform == Waveform::Ofdm;
    const fec::CodeSpec code = ofdm ? rx::ofdmDataCode(rung) : rx::robustDataShape(rung).code;
    const fec::Codec codec(code);
    tx::TxJob job;
    job.not_before = plan->not_before;
    job.shape = ofdm ? tx::TxShape::OfdmBurst : tx::TxShape::RobustBurst;
    if (ofdm) {
        job.geometry = &kDataOfdmGeometry;
        job.rung = rung.code;
        job.descriptor_air =
            tx::ofdmDescriptorAir(descriptorOf(rung.code, plan->seqs.size(), code));
    }
    job.order = orderOf(plan->mark);
    for (const std::uint16_t seq : plan->seqs)
        job.frames.push_back(frameOf(seq, rung, codec));
    noteBurst(*plan,
              ofdm ? phy::ofdmShape(kDataOfdmGeometry, rung.code, code.air_bits) : std::nullopt);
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
    if (rung.waveform != Waveform::Ofdm || !arq_.awaitingAck()) return std::nullopt;
    const fec::CodeSpec code = rx::ofdmDataCode(rung);
    const fec::Codec codec(code);
    // The descriptor names W frames, as nextJob's does: every OFDM burst fills its W slots
    // (repeats pad it), which theNextBurstIsTheOneRenderedAhead pins.
    Ahead out{.rung = rung.code,
              .order = orderOf(turns_->mark()),
              .descriptor_air =
                  tx::ofdmDescriptorAir(descriptorOf(rung.code, dataWindow(rung.code), code)),
              .frames = {}};
    for (const std::uint16_t seq : turns_->ahead())
        out.frames.push_back(frameOf(seq, rung, codec));
    return out;
}

// DATA frame `seq` at `rung`, sealed under the call's key and encoded by `codec` (the rung's).
tx::TxFrame DataSender::frameOf(std::uint16_t seq, const Rung& rung,
                                const fec::Codec& codec) const {
    const std::size_t block_bytes = dataBlockBytes(rung.code);
    std::vector<std::uint8_t> content(wire::contentBytes(block_bytes));
    std::vector<std::uint8_t> block(block_bytes);
    const link::StreamPiece& piece = arq_.piece(seq);
    const wire::DataHeader header{
        .seq = seq, .offset = piece.offset, .epoch_rebase = false, .move_epoch = arq_.epoch()};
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

bool DataSender::closedBy(const rx::AckEvent& event) {
    if (!event.decoded || event.info.size() != wire::kAckBlockBytes) return false;
    const std::optional<wire::AckWord> word =
        wire::openAck(std::span<const std::uint8_t, wire::kAckBlockBytes>(event.info.data(),
                                                                          wire::kAckBlockBytes));
    return word && word->type == wire::AckType::Close;
}

bool DataSender::answered(const rx::AckEvent& event, SampleTime input_latency) {
    std::optional<wire::AckWord> word;
    if (event.decoded && event.info.size() == wire::kAckBlockBytes)
        word = wire::openAck(std::span<const std::uint8_t, wire::kAckBlockBytes>(
            event.info.data(), wire::kAckBlockBytes));
    if (!word || !obeyable(word->rung, ofdm_call_)) {
        turns_->missed(ackShape().rendered_samples);
        disposition_ = !event.decoded ? TraceDisposition::Missed
                       : word         ? TraceDisposition::Unobeyable
                                      : TraceDisposition::Unusable;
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
        case link::AckFate::Missed:
            disposition_ = TraceDisposition::Missed;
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
