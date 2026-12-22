// Two lost ACKs step an OFDM sender down on its own (link.md, Timeouts and failure), and its re-cut
// sends again bytes the receiver has placed. The receiver's count of what is left, which ends
// rate's horizon (rate.md, The horizon ends with the file), then says far less than the sender
// owes, until the ACKs it does hear pass the re-cut pieces. The file still completes.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/arq.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "link/turns.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

constexpr RungCode kFirst{5};
constexpr RungCode kStepped{4};
constexpr link::PeerTiming kTiming{.my_deaf_after = 4800, .peer_deaf_after = 9600};
constexpr SampleTime kAckSamples = 60'000;

std::size_t capacityOf(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(Band::Wide, rung)));
}

// One transfer's two ends, without the air between them.
struct Transfer {
    explicit Transfer(std::uint16_t stream)
        : stream_bytes(stream),
          tx(dataWindow(Band::Wide, kFirst)),
          turns(
              tx, kTiming, senderRungs(Band::Wide, kFirst),
              [](RungCode rung) { return dataWindow(Band::Wide, rung); }, 0),
          file(wire::kNoStation, stream) {
        for (link::StreamPiece& piece : link_fixture::piecesOf(
                 link_fixture::noiseFile(stream - link::kFileHeaderBytes), capacityOf(kFirst)))
            tx.push(std::move(piece));
    }

    // One burst heard whole, its ACK heard, with the rung it commands, or lost; the rung it went
    // at.
    RungCode turn(bool ack_heard, RungCode command = kNoRung) {
        const std::optional<link::BurstPlan> plan = turns.next(now);
        CHECK(plan.has_value());
        if (!plan) return kNoRung;
        first_offset = tx.piece(plan->seqs.front()).offset;
        if (rx.epoch() != tx.epoch())
            CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
        for (const std::uint16_t seq : plan->seqs)
            rx.receive(seq, tx.piece(seq));
        for (const link::StreamPiece& piece : rx.takeDelivered())
            file.add(piece.offset, piece.bytes);
        const link::ReplyWindow window = turns.sent(plan->not_before + kAckSamples);
        now = window.latest + kAckSamples;
        if (ack_heard)
            CHECK(turns.acked(rx.ack(command, wire::DriveAdvice::Hold), now));
        else
            turns.missed(kAckSamples);
        for (const link::StreamInterval& passed : tx.newlyAcked())
            acked += passed.length;
        return plan->rung;
    }

    // What the sender still has to send or see acknowledged.
    std::size_t owed() const { return stream_bytes - acked; }

    std::size_t stream_bytes;
    std::size_t acked = 0;         // bytes the heard ACKs passed
    std::size_t first_offset = 0;  // where the last burst's first frame starts in the stream
    link::ArqSender tx;
    link::ArqReceiver rx;
    link::SenderTurns turns;
    link::FileAssembler file;
    SampleTime now = 0;
};

// What one burst at the lower rung carries.
constexpr std::size_t kSteppedBurst = std::size_t{13} * 152;

// One byte past the first window.
std::uint16_t streamBytes() {
    return static_cast<std::uint16_t>(dataWindow(Band::Wide, kFirst) * capacityOf(kFirst) + 1);
}

// The first window heard whole twice and both ACKs lost: everything is cut again for the lower
// rung, though the receiver lacks one byte.
void stepDownOnLostAcks(Transfer& call) {
    CHECK(kSteppedBurst == dataWindow(Band::Wide, kStepped) * capacityOf(kStepped));
    CHECK(call.turn(false) == kFirst);
    CHECK(call.turn(false) == kFirst);
    CHECK(call.turns.rung() == kStepped && call.tx.epoch() == 1);
    CHECK(call.file.missingBytes(call.rx.claimed()) == 1U);
    CHECK(call.owed() == call.stream_bytes);
}

}  // namespace

ULTRA_TEST(aStepDownOnLostAcksLeavesTheReceiverCountingTooLittle) {
    Transfer call(streamBytes());
    stepDownOnLostAcks(call);

    // The re-cut's first burst brings nothing new, and the ACK's mask hides nothing.
    CHECK(call.turn(true) == kStepped);
    CHECK(call.file.missingBytes(call.rx.claimed()) == 1U && call.rx.unreportedBytes() == 0);
    CHECK(call.owed() == call.stream_bytes - kSteppedBurst);
    CHECK(call.owed() > kSteppedBurst);  // two bursts more, for one byte

    // The counts meet as the ACKs pass the re-cut pieces, and the file completes.
    CHECK(call.turn(true) == kStepped);
    CHECK(call.file.missingBytes(call.rx.claimed()) == 1U);
    CHECK(call.owed() == call.stream_bytes - 2 * kSteppedBurst);
    CHECK(call.turn(true) == kStepped);
    CHECK(call.file.missingBytes(call.rx.claimed()) == 0U && call.tx.done());
    CHECK(call.file.status() == link::FileAssembler::Status::Complete);
}

// Two more ACKs lost and the sender crosses to rung 3, its frames cut again far smaller. The
// receiver keeps every byte it has placed, and the file completes in order.
ULTRA_TEST(aJumpToTheRobustRungsKeepsWhatTheReceiverHolds) {
    Transfer call(streamBytes());
    stepDownOnLostAcks(call);
    CHECK(call.turn(false) == kStepped);
    CHECK(call.turn(false) == kStepped);
    CHECK(call.turns.rung() == kRobustRungCodes.back() && call.tx.epoch() == 2);
    CHECK(call.file.missingBytes(call.rx.claimed()) == 1U);
    for (std::size_t n = 0; !call.tx.done() && n < call.stream_bytes; ++n) {
        CHECK(call.turn(true) == kRobustRungCodes.back());
        CHECK(call.file.missingBytes(call.rx.claimed()).value_or(2U) <= 1U);
    }
    CHECK(call.owed() == 0 && call.tx.done() && !call.tx.failed());
    CHECK(call.file.status() == link::FileAssembler::Status::Complete);
}

// The first ACK heard after that step commands a change. The mask hides nothing, yet the change
// does not clear what the step left: only ACKs that cover those bytes do.
ULTRA_TEST(aCommandedChangeKeepsWhatAnEarlierStepLeftOwed) {
    Transfer call(streamBytes());
    stepDownOnLostAcks(call);
    CHECK(call.turn(true, kFirst) == kStepped);
    CHECK(call.turns.rung() == kFirst && call.tx.epoch() == 2);
    CHECK(call.rx.unreportedBytes() == 0);
    CHECK(call.file.missingBytes(call.rx.claimed()) == 1U);
    CHECK(call.owed() == call.stream_bytes - kSteppedBurst);

    // The new cut starts where that ACK ended, over bytes the receiver has placed.
    CHECK(call.turn(true) == kFirst);
    CHECK(call.first_offset == kSteppedBurst);
    CHECK(call.owed() == 0 && call.tx.done());
    CHECK(call.file.missingBytes(call.rx.claimed()) == 0U);
    CHECK(call.file.status() == link::FileAssembler::Status::Complete);
}

}  // namespace ultra::engine
