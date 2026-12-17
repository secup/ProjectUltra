#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "check.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "wire/data_frame.hpp"

using namespace ultra;
using link::FileAssembler;

namespace {

std::vector<std::uint8_t> fileOf(std::size_t size) {
    std::vector<std::uint8_t> file(size);
    for (std::size_t i = 0; i < size; ++i)
        file[i] = static_cast<std::uint8_t>(i * 37 + 11);
    return file;
}

}  // namespace

ULTRA_TEST(aFileIsCutIntoFullPayloadsAndOneShortOne) {
    const std::vector<std::uint8_t> file = fileOf(1024);
    const auto pieces = link::cutFile(file, 52);
    CHECK(pieces.size() == 20);  // 1032 bytes: 19 x 52 + 44
    for (std::size_t i = 0; i + 1 < pieces.size(); ++i)
        CHECK(pieces[i].bytes.size() == 52 && pieces[i].offset == 52 * i);
    CHECK(pieces.back().bytes.size() == 44 && pieces.back().offset == 52 * 19);
    const std::vector<std::uint8_t>& head = pieces.front().bytes;
    CHECK(head[0] == 0 && head[1] == 0 && head[2] == 4 && head[3] == 0);  // 1024, big-endian
}

ULTRA_TEST(theHeaderIsTheLengthThenTheCrcBigEndianThenTheFile) {
    // CRC-32C's check value: "123456789" is 0xE3069283.
    const std::vector<std::uint8_t> file{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const auto pieces = link::cutFile(file, 64);
    const std::vector<std::uint8_t> stream{0,   0,   0,   9,   0xE3, 0x06, 0x92, 0x83, '1',
                                           '2', '3', '4', '5', '6',  '7',  '8',  '9'};
    CHECK(pieces.size() == 1 && pieces.front().offset == 0 && pieces.front().bytes == stream);
}

ULTRA_TEST(aFileCrossesTheArqWithLosses) {
    const std::vector<std::uint8_t> file = fileOf(1024);
    link::ArqSender tx(3);
    link::ArqReceiver rx;
    for (auto& piece : link::cutFile(file, 52))
        tx.push(std::move(piece));
    FileAssembler assembler;
    int burst_count = 0;
    while (!tx.done()) {
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        CHECK(!burst.empty() && !tx.failed() && burst_count < 1000);
        if (burst.empty() || burst_count >= 1000) break;
        for (std::size_t i = 0; i < burst.size(); ++i)
            if ((burst_count + static_cast<int>(i)) % 4 != 1)  // a loss in most bursts
                rx.receive(burst[i], tx.piece(burst[i]));
        CHECK(tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold)));
        for (const auto& piece : rx.takeDelivered())
            assembler.add(piece.offset, piece.bytes);
        ++burst_count;
    }
    CHECK(assembler.status() == FileAssembler::Status::Complete);
    CHECK(std::vector<std::uint8_t>(assembler.file().begin(), assembler.file().end()) == file);
}

ULTRA_TEST(anEmptyFileIsItsHeaderAlone) {
    const auto pieces = link::cutFile({}, 52);
    CHECK(pieces.size() == 1 && pieces[0].bytes.size() == link::kFileHeaderBytes);
    FileAssembler assembler;
    assembler.add(pieces[0].offset, pieces[0].bytes);
    CHECK(assembler.status() == FileAssembler::Status::Complete && assembler.file().empty());
}

ULTRA_TEST(aDamagedOrOverlongStreamIsCorrupt) {
    const std::vector<std::uint8_t> file = fileOf(100);
    auto pieces = link::cutFile(file, 30);
    pieces[2].bytes[5] ^= 0x01;
    FileAssembler damaged;
    for (const auto& piece : pieces)
        damaged.add(piece.offset, piece.bytes);
    CHECK(damaged.status() == FileAssembler::Status::Corrupt);

    FileAssembler overlong;
    for (const auto& piece : link::cutFile(file, 30))
        overlong.add(piece.offset, piece.bytes);
    CHECK(overlong.status() == FileAssembler::Status::Complete);
    overlong.add(static_cast<std::uint32_t>(link::kFileHeaderBytes + file.size()),
                 std::vector<std::uint8_t>{0});
    CHECK(overlong.status() == FileAssembler::Status::Corrupt);
}

ULTRA_TEST(aPayloadRunningPastTheLengthIsCorrupt) {
    std::vector<std::uint8_t> stream = link::cutFile(fileOf(10), 64)[0].bytes;
    stream.push_back(0xEE);  // one byte the header does not count
    FileAssembler assembler;
    assembler.add(0, stream);
    CHECK(assembler.status() == FileAssembler::Status::Corrupt);
}

ULTRA_TEST(aFrameLostOnEverySendFailsTheTransferInBoundedTime) {
    link::ArqSender tx(3);
    link::ArqReceiver rx;
    for (auto& piece : link::cutFile(fileOf(1024), 52))
        tx.push(std::move(piece));
    FileAssembler assembler;
    int bursts = 0;
    while (!tx.done() && bursts < 1000) {
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        if (burst.empty()) break;
        for (const std::uint16_t seq : burst)
            if (seq != 0) rx.receive(seq, tx.piece(seq));  // seq 0 never arrives
        tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold));
        for (const auto& piece : rx.takeDelivered())
            assembler.add(piece.offset, piece.bytes);
        ++bursts;
    }
    CHECK(tx.failed());
    CHECK(bursts == link::kMaxSends);
    CHECK(assembler.status() == FileAssembler::Status::Receiving);
}

// Pieces placed by offset (S2): any order, a later piece overlapping held bytes with the same
// values, and a re-cut of the same bytes at another size, all assemble the file once.
ULTRA_TEST(piecesAssembleByOffsetInAnyOrderAndOverlap) {
    const std::vector<std::uint8_t> file = fileOf(500);
    const auto pieces = link::cutFile(file, 64);
    FileAssembler assembler;
    for (std::size_t i = pieces.size(); i-- > 0;)  // last first
        assembler.add(pieces[i].offset, pieces[i].bytes);
    CHECK(assembler.status() == FileAssembler::Status::Complete);
    // The same stream cut at 40 overlaps every 64-byte piece: placed again, nothing changes.
    for (const auto& piece : link::cutFile(file, 40))
        assembler.add(piece.offset, piece.bytes);
    CHECK(assembler.status() == FileAssembler::Status::Complete);
    CHECK(std::vector<std::uint8_t>(assembler.file().begin(), assembler.file().end()) == file);

    FileAssembler holes;  // the middle last: Receiving until it arrives
    for (std::size_t i = 0; i < pieces.size(); ++i)
        if (i != 3) holes.add(pieces[i].offset, pieces[i].bytes);
    CHECK(holes.status() == FileAssembler::Status::Receiving);
    holes.add(pieces[3].offset, pieces[3].bytes);
    CHECK(holes.status() == FileAssembler::Status::Complete);
}

// Mac (S2): a byte held already with another value is a bug or a false CRC pass, so the file is
// Corrupt at once, before the file CRC could say so.
ULTRA_TEST(aConflictingOverlapIsCorruptAtOnce) {
    const std::vector<std::uint8_t> file = fileOf(500);
    const auto pieces = link::cutFile(file, 64);
    FileAssembler assembler;
    assembler.add(pieces[0].offset, pieces[0].bytes);
    assembler.add(pieces[1].offset, pieces[1].bytes);
    std::vector<std::uint8_t> conflict(pieces[1].bytes.begin() + 10, pieces[1].bytes.begin() + 20);
    conflict[4] ^= 0x01;
    assembler.add(pieces[1].offset + 10, conflict);
    CHECK(assembler.status() == FileAssembler::Status::Corrupt);
}

// The offset's 24 bits bound the stream: a piece reaching past them is Corrupt.
ULTRA_TEST(aPiecePastTheStreamLimitIsCorrupt) {
    FileAssembler assembler;
    assembler.add(wire::kStreamLimit - 1, std::vector<std::uint8_t>{1, 2});
    CHECK(assembler.status() == FileAssembler::Status::Corrupt);
    static_assert(link::kMaxFileBytes + link::kFileHeaderBytes == wire::kStreamLimit);
}

// A run keeps its stream offsets through the cut: full pieces, then one short one; nothing to
// cut gives no piece.
ULTRA_TEST(aRunIsCutAtItsOwnOffset) {
    const std::vector<std::uint8_t> run = fileOf(25);
    const std::vector<link::StreamPiece> pieces = link::cutRun(1000, run, 10);
    CHECK(pieces.size() == 3);
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        CHECK(pieces[i].offset == 1000 + 10 * i);
        CHECK(pieces[i].bytes.size() == (i < 2 ? 10U : 5U));
        CHECK(pieces[i].bytes.front() == run[10 * i]);
    }
    CHECK(link::cutRun(1000, {}, 10).empty());
}
