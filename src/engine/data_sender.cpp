#include "engine/data_sender.hpp"

#include <array>
#include <cassert>
#include <vector>

#include "engine/data_geometry.hpp"
#include "fec/codec.hpp"
#include "link/file_stream.hpp"
#include "rx/data_shape.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kDataBlockBytes = rx::kDataInfoBits / 8;
constexpr std::size_t kDataContentBytes = wire::contentBytes(kDataBlockBytes);

bool robustOrNone(RungCode rung) {
    if (rung == kNoRung) return true;
    for (const RungCode robust : robustDataRungs())
        if (robust == rung) return true;
    return false;
}

}  // namespace

DataSender::DataSender(const session::DataSetup& setup, wire::StationHash me,
                       std::span<const std::uint8_t> file)
    : arq_(1),
      data_key_(wire::dataKey(wire::pairKey(me, setup.peer), setup.seq)),
      ack_key_(wire::ackKey(wire::pairKey(setup.peer, me), setup.seq)) {
    assert(setup.role == session::CallRole::Caller);
    for (std::vector<std::uint8_t>& payload :
         link::cutFile(file, wire::dataCapacityBytes(kDataContentBytes)))
        arq_.push(std::move(payload));
    const link::PeerTiming timing{.my_deaf_after = setup.deaf_after,
                                  .peer_deaf_after = setup.peer_deaf_after};
    turns_ = std::make_unique<link::SenderTurns>(arq_, timing, setup.first_rung, &dataWindow,
                                                 setup.peer_free_at);
}

std::optional<tx::TxJob> DataSender::nextJob(SampleTime now) {
    const std::optional<link::BurstPlan> plan = turns_->next(now);
    if (!plan) return std::nullopt;
    const rx::RobustShape shape = rx::robustDataShape(*rungOfCode(plan->rung));
    const fec::Codec codec(shape.code);
    tx::TxJob job;
    job.not_before = plan->not_before;
    job.shape = tx::TxShape::RobustBurst;
    job.order = plan->mark ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown;
    std::array<std::uint8_t, kDataContentBytes> content{};
    std::array<std::uint8_t, kDataBlockBytes> block{};
    for (const std::uint16_t seq : plan->seqs) {
        const wire::DataHeader header{
            .seq = seq, .epoch_rebase = false, .move_epoch = arq_.epoch()};
        wire::packData(header, arq_.payload(seq), content);
        wire::sealInfoBlock(content, data_key_, block);
        tx::TxFrame frame{.modulation = shape.modulation,
                          .air = std::vector<std::uint8_t>((shape.code.air_bits + 7) / 8),
                          .air_bits = shape.code.air_bits};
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
    if (!word || !robustOrNone(word->rung)) {
        turns_->missed(tx::renderedAckSamples());
        return false;
    }
    return turns_->acked(*word, tx::ackEndOfSync(event.start - input_latency));
}

SampleTime DataSender::peerFreeBound() const {
    return turns_->peerFreeBound(tx::renderedAckSamples());
}

}  // namespace ultra::engine
