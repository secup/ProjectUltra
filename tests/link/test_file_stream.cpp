#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "check.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"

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
    const auto payloads = link::cutFile(file, 52);
    CHECK(payloads.size() == 20);  // 1032 bytes: 19 x 52 + 44
    for (std::size_t i = 0; i + 1 < payloads.size(); ++i)
        CHECK(payloads[i].size() == 52);
    CHECK(payloads.back().size() == 44);
    CHECK(payloads.front()[0] == 0 && payloads.front()[1] == 0 && payloads.front()[2] == 4 &&
          payloads.front()[3] == 0);  // 1024, big-endian
}

ULTRA_TEST(theHeaderIsTheLengthThenTheCrcBigEndianThenTheFile) {
    // CRC-32C's check value: "123456789" is 0xE3069283.
    const std::vector<std::uint8_t> file{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const auto payloads = link::cutFile(file, 64);
    const std::vector<std::uint8_t> stream{0,   0,   0,   9,   0xE3, 0x06, 0x92, 0x83, '1',
                                           '2', '3', '4', '5', '6',  '7',  '8',  '9'};
    CHECK(payloads.size() == 1 && payloads.front() == stream);
}

ULTRA_TEST(aFileCrossesTheArqWithLosses) {
    const std::vector<std::uint8_t> file = fileOf(1024);
    link::ArqSender tx(3);
    link::ArqReceiver rx;
    for (auto& payload : link::cutFile(file, 52))
        tx.push(std::move(payload));
    FileAssembler assembler;
    int burst_count = 0;
    while (!tx.done()) {
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        CHECK(!burst.empty() && !tx.failed() && burst_count < 1000);
        if (burst.empty() || burst_count >= 1000) break;
        for (std::size_t i = 0; i < burst.size(); ++i)
            if ((burst_count + static_cast<int>(i)) % 4 != 1)  // a loss in most bursts
                rx.receive(burst[i], tx.payload(burst[i]));
        CHECK(tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold)));
        for (const auto& payload : rx.takeDelivered())
            assembler.add(payload);
        ++burst_count;
    }
    CHECK(assembler.status() == FileAssembler::Status::Complete);
    CHECK(std::vector<std::uint8_t>(assembler.file().begin(), assembler.file().end()) == file);
}

ULTRA_TEST(anEmptyFileIsItsHeaderAlone) {
    const auto payloads = link::cutFile({}, 52);
    CHECK(payloads.size() == 1 && payloads[0].size() == link::kFileHeaderBytes);
    FileAssembler assembler;
    assembler.add(payloads[0]);
    CHECK(assembler.status() == FileAssembler::Status::Complete && assembler.file().empty());
}

ULTRA_TEST(aDamagedOrOverlongStreamIsCorrupt) {
    const std::vector<std::uint8_t> file = fileOf(100);
    auto payloads = link::cutFile(file, 30);
    payloads[2][5] ^= 0x01;
    FileAssembler damaged;
    for (const auto& payload : payloads)
        damaged.add(payload);
    CHECK(damaged.status() == FileAssembler::Status::Corrupt);

    FileAssembler overlong;
    for (const auto& payload : link::cutFile(file, 30))
        overlong.add(payload);
    CHECK(overlong.status() == FileAssembler::Status::Complete);
    overlong.add(std::vector<std::uint8_t>{0});
    CHECK(overlong.status() == FileAssembler::Status::Corrupt);
}

ULTRA_TEST(aPayloadRunningPastTheLengthIsCorrupt) {
    std::vector<std::uint8_t> stream = link::cutFile(fileOf(10), 64)[0];
    stream.push_back(0xEE);  // one byte the header does not count
    FileAssembler assembler;
    assembler.add(stream);
    CHECK(assembler.status() == FileAssembler::Status::Corrupt);
}

ULTRA_TEST(aFrameLostOnEverySendFailsTheTransferInBoundedTime) {
    link::ArqSender tx(3);
    link::ArqReceiver rx;
    for (auto& payload : link::cutFile(fileOf(1024), 52))
        tx.push(std::move(payload));
    FileAssembler assembler;
    int bursts = 0;
    while (!tx.done() && bursts < 1000) {
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        if (burst.empty()) break;
        for (const std::uint16_t seq : burst)
            if (seq != 0) rx.receive(seq, tx.payload(seq));  // seq 0 never arrives
        tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold));
        for (const auto& payload : rx.takeDelivered())
            assembler.add(payload);
        ++bursts;
    }
    CHECK(tx.failed());
    CHECK(bursts == link::kMaxSends);
    CHECK(assembler.status() == FileAssembler::Status::Receiving);
}
