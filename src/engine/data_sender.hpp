#pragma once

// The caller's side of a transfer (docs/design/engine.md, The sender's turn): link's SenderTurns
// over an ArqSender, the file cut once, each burst packed, sealed under the call's data key and
// coded at its rung's shape, and each ACK window and outcome converted between rx's stream and
// the air. No audio and no threads: the engine's control step drives it.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "link/arq.hpp"
#include "link/turns.hpp"
#include "rx/ack_receiver.hpp"
#include "session/call_control.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

class DataSender {
   public:
    // `setup`: the caller's DataSetup; `me`: this station. The file goes in one transfer.
    DataSender(const session::DataSetup& setup, wire::StationHash me,
               std::span<const std::uint8_t> file);
    // SenderTurns holds a reference to arq_: a moved sender would plan against the source's
    // queue (Codex on v2-engine-data). Built in place.
    DataSender(const DataSender&) = delete;
    DataSender& operator=(const DataSender&) = delete;
    DataSender(DataSender&&) = delete;
    DataSender& operator=(DataSender&&) = delete;
    ~DataSender() = default;

    // The next burst's job, keyed no earlier than `now` nor before the peer hears again; nullopt
    // while the last burst awaits its answer, or when nothing waits. A plan charges its frames'
    // sends, so the engine asks only when it will submit the job.
    std::optional<tx::TxJob> nextJob(SampleTime now);
    // When the next burst may key, if one is due; asking charges nothing.
    std::optional<SampleTime> readyAt() const { return turns_->readyAt(); }
    SampleTime peerFreeAt() const { return turns_->peerFreeAt(); }
    // When the peer surely hears again, an answer still on its way included.
    SampleTime peerFreeBound() const;
    bool awaitingEnd() const { return turns_->awaitingEnd(); }
    const link::PeerTiming& timing() const { return turns_->timing(); }

    // The burst's key-down report (its frames' end on the air): the window rx's AckReceiver
    // searches, in stream positions (`input_latency` later than the air), with the peer's CFO
    // and the call's ACK key. rx times the ACK's sync, which follows peak control's lead-in.
    rx::AckWindow sent(SampleTime frame_end, SampleTime input_latency, double cfo_hz);

    // Whether the window's word is the receiver's Close (it passed the call's ACK-key CRC, as rx
    // decodes only under that key): the receiver ended the call (docs/design/link.md, Close).
    static bool closedBy(const rx::AckEvent& event);

    // The window's outcome. Returns whether an ACK answered the burst: only that is the peer's
    // evidence for the link-lost timer. A word wire refuses, or one commanding a rung outside the
    // call's robust set, is a miss.
    bool answered(const rx::AckEvent& event, SampleTime input_latency);

    bool done() const { return arq_.done(); }
    bool failed() const { return arq_.failed(); }
    // Failed on no progress (rather than a frame's sends spent): ArqSender fails on it the moment
    // the count reaches its bound, and on spent sends only at a later plan.
    bool withoutProgress() const {
        return arq_.burstsWithoutProgress() >= link::kMaxBurstsWithoutProgress;
    }
    std::uint16_t base() const { return arq_.base(); }

   private:
    wire::ControlFrame descriptorOf(RungCode rung, std::size_t slots,
                                    const fec::CodeSpec& code) const;

    link::ArqSender arq_;
    std::unique_ptr<link::SenderTurns> turns_;  // holds arq_
    std::uint32_t data_key_;
    std::uint32_t ack_key_;
    wire::StationHash me_;
    wire::StationHash peer_;
    // The first seq of the sender's newest epoch: the descriptor's window base (wire.md, The
    // descriptor). No re-cut moves it yet (they land with S3's link part), so it stays 0.
    std::uint16_t epoch_origin_ = 0;
    // The call's data block (dataBlockBytes of its first rung): the file is cut for it, and a
    // rung whose block differs cannot carry its frames.
    std::size_t block_bytes_;
};

}  // namespace ultra::engine
