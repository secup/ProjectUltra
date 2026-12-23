// A call's stream size (docs/design/wire.md, Control frames) occupies two bytes of either request.

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <variant>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "wire/control_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

template <typename Request>
void checkSize(Request request, std::size_t offset, std::size_t bytes) {
    const Callsign caller = makeCallsign("VE2ABC").value_or(Callsign{});
    const Callsign callee = makeCallsign("W1AW").value_or(Callsign{});
    const CalledStation station{hashCallsign(callee), callsignKey(callee)};
    const StationHash from = hashCallsign(caller);
    const auto key = callPairKey(from, station.me, station.key);
    CHECK(request.payload_bytes == 0);
    for (const std::uint16_t size : std::array<std::uint16_t, 6>{0, 1, 255, 256, 0x1234, 65535}) {
        request.payload_bytes = announcedPayloadBytes(size);
        const ControlFrame frame{1, from, station.me, request};
        CHECK(controlContentBytes(frame.body) == bytes);
        CHECK(controlKey(frame, station.key) == key);
        std::vector<std::uint8_t> content(bytes);
        packControl(frame, content);
        CHECK(content[offset] == (size >> 8));
        CHECK(content[offset + 1] == (size & 0xff));
        std::vector<std::uint8_t> block(bytes + kCrcBytes);
        sealInfoBlock(content, key, block);
        CHECK(infoBlockAccepts(block, &key));
        CHECK(firstContactAccepts(block, &station) == (bytes == kLongContentBytes));
        const auto parsed = openControl(block);
        CHECK(parsed && std::get<Request>(parsed->body).payload_bytes == size);
        block[offset] ^= 1;
        CHECK(!infoBlockAccepts(block, &key));
    }
}

}  // namespace

ULTRA_TEST(bothCallRequestsCarryTheStreamSizeInBigEndianOrder) {
    const Callsign caller = makeCallsign("VE2ABC").value_or(Callsign{});
    checkSize(Connect{caller, catalogWaveformMask(Band::Wide), kNoRung, 0, 450}, 23, 36);
    checkSize(ShortConnect{catalogWaveformMask(Band::Wide), kNoRung, 0, 450, ControlCode::Bits336},
              14, 16);
}

ULTRA_TEST(anOversizeStreamSaturatesBeforeNarrowing) {
    CHECK(announcedPayloadBytes(0) == 0);
    CHECK(announcedPayloadBytes(65534) == 65534);
    CHECK(announcedPayloadBytes(65535) == 65535);
    CHECK(announcedPayloadBytes(65536) == 65535);
    CHECK(announcedPayloadBytes(std::numeric_limits<std::size_t>::max()) == 65535);
}

}  // namespace ultra::wire
