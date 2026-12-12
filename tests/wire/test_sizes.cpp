#include "check.hpp"
#include "wire/ack_word.hpp"
#include "wire/frames.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

ULTRA_TEST(controlFramesFillTheirCodes) {
    // LDPC N = 648: R1/4 holds 162 information bits, R1/2 324. A short frame and its CRC fit one
    // R1/4 codeword; a long frame and its CRC fit two R1/4 codewords or one R1/2.
    CHECK((kShortContentBytes + kCrcBytes) * 8 <= 162);
    CHECK((kLongContentBytes + kCrcBytes) * 8 <= 324);
    // The short frame's fixed part (version and kind, seq, two stations) leaves 6 bytes of fields,
    // the long frame's (the same plus the callsign) 16.
    CHECK(kShortContentBytes - 10 == 6);
    CHECK(kLongContentBytes - 10 - kMaxCallsignChars == 16);
}

ULTRA_TEST(dataPayloadIsTheBlockLessHeaderAndCrc) {
    // Three R1/4 codewords' worth of a robust frame: 60 information bytes.
    CHECK(contentBytes(60) == 56);
    CHECK(dataPayloadBytes(60) == 50);
}

ULTRA_TEST(ackWordBitBudget) {
    // group 6 + mask 16 + type 1 + CRC 12 + rung 5 + drive 2 + epoch 2 = 44 = four 11-bit blocks.
    CHECK(6 + 16 + 1 + 12 + 5 + 2 + 2 == kAckInfoBits);
    CHECK(kAckInfoBits == 4 * 11);
    CHECK(kAckCodedBits == 4 * 15);
}

}  // namespace ultra::wire
