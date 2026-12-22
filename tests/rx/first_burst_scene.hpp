#pragma once

// A station that takes a burst from a caller it does not know yet (rx.md, A burst from a new
// caller): its expectation, and the path its bursts are heard on.

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx::burst_test {

inline constexpr auto kOrder = sync::ChirpOrder::UpDown;

// Opens a descriptor to station 2 by its own claimed sender, sealed under their pair key and
// `twist` (0: the key the fixture's sender used).
inline FirstContact contact(std::uint32_t twist, int* opened) {
    return [twist, opened](std::span<const std::uint8_t> info) -> std::optional<FirstBurst> {
        std::vector<std::uint8_t> content(wire::kShortContentBytes);
        wire::openInfoBlock(info, content);
        const auto frame = wire::parseControl(content);
        if (!frame || frame->to != wire::StationHash{2}) return std::nullopt;
        const std::uint32_t key = wire::pairKey(frame->from, frame->to) ^ twist;
        const auto* body = std::get_if<wire::Descriptor>(&frame->body);
        if (!body || !wire::infoBlockAccepts(info, &key)) return std::nullopt;
        ++*opened;
        return FirstBurst{.from = frame->from,
                          .descriptor = *body,
                          .accepts = [data = keyFor(kCall)](std::span<const std::uint8_t> block,
                                                            const fec::CodeSpec&) {
                              return wire::infoBlockAccepts(block, &data);
                          }};
    };
}

inline Expectation expectAnyone(std::uint32_t twist, int* opened) {
    auto expected = expect(phy::kWideOfdm, kOrder, 13);
    if (expected.ofdm_burst) {
        expected.ofdm_burst->from = wire::kNoStation;
        expected.ofdm_burst->accepts = {};
        expected.ofdm_burst->first_contact = contact(twist, opened);
    }
    return expected;
}

inline test::Heard hear(const Burst& sent) {
    return test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = 7.3, .seed = 52011});
}

}  // namespace ultra::rx::burst_test
