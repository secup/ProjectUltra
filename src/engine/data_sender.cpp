#include "engine/data_sender.hpp"

#include <cassert>
#include <vector>

#include "engine/data_geometry.hpp"
#include "fec/codec.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

// A rung an ACK may name for this call: none, or a catalog rung whose block is the call's (its
// frames go there as they were cut).
bool carriesBlock(RungCode rung, std::size_t block_bytes) {
    if (rung == kNoRung) return true;
    return rungOfCode(rung) != nullptr && dataBlockBytes(rung) == block_bytes;
}

// The slowest rung whose block is `block_bytes`: where unheard turns stop stepping down.
RungCode floorRung(std::size_t block_bytes) {
    for (const Rung& rung : kRungs)
        if (dataBlockBytes(rung.code) == block_bytes) return rung.code;
    return RungCode{1};
}

}  // namespace

DataSender::DataSender(const session::DataSetup& setup, wire::StationHash me,
                       std::span<const std::uint8_t> file)
    : arq_(1),
      data_key_(wire::dataKey(wire::pairKey(me, setup.peer), setup.seq)),
      ack_key_(wire::ackKey(wire::pairKey(setup.peer, me), setup.seq)),
      block_bytes_(dataBlockBytes(setup.first_rung)) {
    assert(setup.role == session::CallRole::Caller);
    for (link::StreamPiece& piece :
         link::cutFile(file, wire::dataCapacityBytes(wire::contentBytes(block_bytes_))))
        arq_.push(std::move(piece));
    const link::PeerTiming timing{.my_deaf_after = setup.deaf_after,
                                  .peer_deaf_after = setup.peer_deaf_after};
    turns_ = std::make_unique<link::SenderTurns>(
        arq_, timing,
        link::SenderRungs{.first = setup.first_rung, .floor = floorRung(block_bytes_)}, &dataWindow,
        setup.peer_free_at);
}

std::optional<tx::TxJob> DataSender::nextJob(SampleTime now) {
    const std::optional<link::BurstPlan> plan = turns_->next(now);
    if (!plan) return std::nullopt;
    const Rung& rung = *rungOfCode(plan->rung);
    assert(dataBlockBytes(rung.code) == block_bytes_);
    const bool ofdm = rung.waveform == Waveform::Ofdm;
    const fec::CodeSpec code = ofdm ? rx::ofdmDataCode(rung) : rx::robustDataShape(rung).code;
    const fec::Codec codec(code);
    tx::TxJob job;
    job.not_before = plan->not_before;
    job.shape = ofdm ? tx::TxShape::OfdmBurst : tx::TxShape::RobustBurst;
    if (ofdm) {
        job.geometry = &kDataOfdmGeometry;
        job.rung = rung.code;
    }
    job.order = plan->mark ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown;
    std::vector<std::uint8_t> content(wire::contentBytes(block_bytes_));
    std::vector<std::uint8_t> block(block_bytes_);
    for (const std::uint16_t seq : plan->seqs) {
        const link::StreamPiece& piece = arq_.piece(seq);
        const wire::DataHeader header{
            .seq = seq, .offset = piece.offset, .epoch_rebase = false, .move_epoch = arq_.epoch()};
        wire::packData(header, piece.bytes, content);
        wire::sealInfoBlock(content, data_key_, block);
        tx::TxFrame frame{.modulation = rung.modulation,
                          .air = std::vector<std::uint8_t>((code.air_bits + 7) / 8),
                          .air_bits = code.air_bits};
        codec.encode(block, frame.air);
        job.frames.push_back(std::move(frame));
    }
    return job;
}

rx::AckWindow DataSender::sent(SampleTime frame_end, SampleTime input_latency, double cfo_hz) {
    const link::ReplyWindow window = turns_->sent(frame_end);
    const std::uint32_t key = ack_key_;
    return rx::AckWindow{.from = tx::ackSyncOfAudioStart(window.earliest) + input_latency,
                         .to = tx::ackSyncOfAudioStart(window.latest) + input_latency,
                         .cfo_hz = cfo_hz,
                         .accepts = [key](std::span<const std::uint8_t> info) {
                             return wire::ackAccepts(info, &key);
                         }};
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
    if (!word || !carriesBlock(word->rung, block_bytes_)) {
        turns_->missed(tx::renderedAckSamples());
        return false;
    }
    return turns_->acked(*word, tx::ackEndOfSync(event.start - input_latency));
}

SampleTime DataSender::peerFreeBound() const {
    return turns_->peerFreeBound(tx::renderedAckSamples());
}

}  // namespace ultra::engine
