// Independent blocks from whitening_reference.py. Both versions can parse these bodies.
// Only the CRC seed distinguishes them, including a request with both size bytes zero.

#include <array>
#include <cstdint>
#include <span>
#include <variant>

#include "check.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

static_assert(kWireVersion == 3);
constexpr StationHash kCaller{0xb4dc2c};  // VE2ABC
constexpr StationHash kCallee{0xeffaa8};  // W1AW
constexpr std::uint16_t kSeq = 0x0102;

std::uint32_t calleeKey() {
    return callsignKey(makeCallsign("W1AW").value_or(Callsign{}));
}

}  // namespace

ULTRA_TEST(previousVersionRequestsFailTheCurrentCallCheck) {
    constexpr std::uint32_t kOldKey = 0x700604A3U;
    constexpr std::array<std::uint8_t, kLongBlockBytes> kLong{
        0x53, 0xc3, 0xbc, 0x38, 0x9d, 0x6c, 0xa3, 0x0e, 0x75, 0xdb, 0x01, 0xcd, 0x33, 0x91,
        0x02, 0xff, 0xef, 0x9d, 0x69, 0xc1, 0x66, 0x06, 0xce, 0x3c, 0x69, 0xdb, 0x97, 0x74,
        0xa2, 0x88, 0x34, 0x4b, 0xc2, 0xcf, 0x1a, 0x1e, 0x1c, 0x7e, 0x3c, 0x7c};
    constexpr std::array<std::uint8_t, kShortBlockBytes> kShort{
        0x59, 0xc3, 0xbc, 0x38, 0x9d, 0x6c, 0xa3, 0x0e, 0x75, 0xe2,
        0x50, 0xbf, 0xbb, 0x5a, 0xc7, 0xce, 0xc0, 0x99, 0x74, 0xe1};
    const CalledStation called{kCallee, calleeKey()};
    const auto key = callPairKey(kCaller, kCallee, called.key);
    CHECK(key == 0xF2B8741BU);
    for (const auto block :
         {std::span<const std::uint8_t>(kLong), std::span<const std::uint8_t>(kShort)}) {
        const auto frame = openControl(block);
        CHECK(frame && frame->from == kCaller && frame->to == kCallee && frame->seq == kSeq);
        CHECK(infoBlockAccepts(block, &kOldKey));
        CHECK(!infoBlockAccepts(block, &key));
    }
    CHECK(!firstContactAccepts(kLong, &called));
}

ULTRA_TEST(aPreviousVersionPublicIdentFailsTheCurrentPublicCheck) {
    constexpr std::uint32_t kOldPublic = 0x79B18EC1U;
    constexpr std::array<std::uint8_t, kLongBlockBytes> kIdent{
        0x51, 0x68, 0x4e, 0x38, 0x9d, 0x6c, 0xa3, 0x0e, 0x75, 0xeb, 0xd9, 0x53, 0xbd, 0xe1,
        0x0b, 0x2d, 0xb5, 0x1a, 0x9b, 0xc2, 0xfa, 0x81, 0x68, 0x8a, 0xc0, 0x2c, 0x7a, 0xaa,
        0x4d, 0x4f, 0x92, 0x19, 0xfa, 0x88, 0x94, 0x84, 0xb7, 0x24, 0x84, 0x11};
    const auto frame = openControl(kIdent);
    CHECK(frame && std::holds_alternative<Ident>(frame->body));
    CHECK(infoBlockAccepts(kIdent, &kOldPublic));
    const auto key = publicKey();
    CHECK(!infoBlockAccepts(kIdent, &key));
}

ULTRA_TEST(aPreviousVersionDescriptorFailsTheCurrentPairCheck) {
    constexpr std::uint32_t kOldPair = 0xBF38E8E8U;
    constexpr std::array<std::uint8_t, kShortBlockBytes> kDescriptor{
        0x5a, 0xc2, 0xbe, 0x38, 0x9d, 0x6c, 0xa3, 0x0e, 0x75, 0xe5,
        0x0e, 0x8d, 0x57, 0x4b, 0x70, 0xe9, 0xae, 0xd4, 0x04, 0x47};
    const auto frame = openControl(kDescriptor);
    CHECK(frame && std::holds_alternative<Descriptor>(frame->body));
    CHECK(infoBlockAccepts(kDescriptor, &kOldPair));
    const auto key = pairKey(kCaller, kCallee);
    CHECK(!infoBlockAccepts(kDescriptor, &key));
}

ULTRA_TEST(theSameCallSequenceCannotCarryDataOrAcksAcrossVersions) {
    constexpr std::uint32_t kOldDataKey = 0x30625721U;
    constexpr std::uint32_t kOldAckKey = 0x174F2A20U;
    constexpr std::array<std::uint8_t, 17> kOldData{0xd7, 0x7c, 0x51, 0x9e, 0x75, 0x16,
                                                    0x4c, 0x74, 0xdc, 0xb3, 0xee, 0x08,
                                                    0x36, 0xbc, 0x51, 0x87, 0x4c};
    constexpr std::array<std::uint8_t, 17> kData{0xd7, 0x7c, 0x51, 0x9e, 0x75, 0x16,
                                                 0x4c, 0x74, 0xdc, 0xb3, 0xee, 0x08,
                                                 0x36, 0xd1, 0xfb, 0x1b, 0x14};
    constexpr std::array<std::uint8_t, kAckBlockBytes> kOldAck{0x53, 0xc2, 0xbe, 0x8c,
                                                               0x14, 0xa3, 0x26};
    constexpr std::array<std::uint8_t, kAckBlockBytes> kAck{0x53, 0xc2, 0xbe, 0x8c,
                                                            0x27, 0xe4, 0x93};
    const auto data = dataKey(callPairKey(kCaller, kCallee, calleeKey()), kSeq);
    const auto ack = ackKey(callPairKey(kCallee, kCaller, calleeKey()), kSeq);
    CHECK(data == 0x5DC8CB79U && ack == 0xE77C6D95U);
    CHECK(infoBlockAccepts(kOldData, &kOldDataKey) && infoBlockAccepts(kData, &data));
    CHECK(!infoBlockAccepts(kOldData, &data) && !infoBlockAccepts(kData, &kOldDataKey));
    CHECK(ackAccepts(kOldAck, &kOldAckKey) && ackAccepts(kAck, &ack));
    CHECK(!ackAccepts(kOldAck, &ack) && !ackAccepts(kAck, &kOldAckKey));
    CHECK(sealAck(AckWord{}, ack) == kAck);
}

}  // namespace ultra::wire
