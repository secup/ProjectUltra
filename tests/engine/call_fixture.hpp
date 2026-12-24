#pragma once

// One call's two ends as the engine's data tests build them: stations A (caller) and B
// (answerer), the call's seq and keys, a DataSetup at a first rung, a file, and a frame decoded as
// a receiver holding the call's key would decode it.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/station_pair.hpp"
#include "fec/codec.hpp"
#include "fec/llr.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "session/call_control.hpp"
#include "tx/tx_job.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace call_fixture {

using namespace ultra;

inline constexpr wire::StationHash kA{0x1234};
inline constexpr wire::StationHash kB{0x5678};
inline constexpr std::uint16_t kSeq = 77;
// The call's keys: the callee's callsign key, arbitrary here (the test seals both ends itself).
inline constexpr session::CallKeys kKeys{0x5EA1ED01U, 0x5EA1ED01U};
inline constexpr RungCode kRung5{5};  // QPSK R1/2

inline session::DataSetup setupAt(session::DataRole role, RungCode rung) {
    return session::DataSetup{.role = role,
                              .peer = role == session::DataRole::Sender ? kB : kA,
                              .seq = kSeq,
                              .generation = 1,
                              .band = Band::Wide,
                              .first_rung = rung,
                              .deaf_after = 4800,
                              .peer_deaf_after = 9600,
                              .peer_free_at = 600000,
                              .peer_frame_start = 100000,
                              .keys = kKeys};
}

// These senders need the full number of frames at each rung. A repeating file would
// compress into a tail burst before link cuts it.
inline std::vector<std::uint8_t> fileOf(std::size_t bytes) {
    return engine::station_pair::fileOf(bytes, 77);
}

inline link::FileStream streamOf(std::size_t bytes) {
    auto stream = link_fixture::encodedFile(fileOf(bytes));
    CHECK(stream.bytes.size() == bytes + link::kFileHeaderBytes);
    return stream;
}

// The frame's information block as a receiver decodes it at `code` under `key`, or nothing.
inline std::optional<std::vector<std::uint8_t>> decodeBlock(const tx::TxFrame& frame,
                                                            const fec::CodeSpec& code,
                                                            std::uint32_t key) {
    if (frame.air_bits != code.air_bits || frame.air.size() < (code.air_bits + 7) / 8)
        return std::nullopt;
    std::vector<fec::Llr> llrs(frame.air_bits);
    for (std::size_t i = 0; i < frame.air_bits; ++i)
        llrs[i] = ((frame.air[i / 8] >> (7 - i % 8)) & 1U) != 0 ? -8.0F : 8.0F;
    std::vector<std::uint8_t> block(code.info_bits / 8);
    const fec::DecodeOutcome outcome =
        fec::Codec(code).decode(llrs, fec::InfoCheck{&wire::infoBlockAccepts, &key}, block);
    if (outcome.stop != fec::DecodeStop::Accepted) return std::nullopt;
    return block;
}

// The frame's content as a receiver decodes it at `code` under `key`, or nothing.
inline std::optional<std::vector<std::uint8_t>> decodeFrame(const tx::TxFrame& frame,
                                                            const fec::CodeSpec& code,
                                                            std::uint32_t key) {
    const std::optional<std::vector<std::uint8_t>> block = decodeBlock(frame, code, key);
    if (!block) return std::nullopt;
    std::vector<std::uint8_t> content(wire::contentBytes(block->size()));
    wire::openInfoBlock(*block, content);
    return content;
}

}  // namespace call_fixture
