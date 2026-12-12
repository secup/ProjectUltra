// Compile-time facts of the frame shapes: each fits the code that carries it.

#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

// LDPC N = 648: R1/4 holds 162 information bits, R1/2 324. A short frame and its CRC fit one R1/4
// codeword; a long frame and its CRC fit two R1/4 codewords or one R1/2.
static_assert((kShortContentBytes + kCrcBytes) * 8 <= 162);
static_assert((kLongContentBytes + kCrcBytes) * 8 <= 324);

// The short frame's fixed part (version and kind, seq, two stations) leaves 6 bytes of fields, the
// long frame's (the same plus the callsign) 16.
static_assert(kShortContentBytes - 10 == 6);
static_assert(kLongContentBytes - 10 - kMaxCallsignChars == 16);

// Three R1/4 codewords' worth of a robust data frame: 60 information bytes, 52 of payload.
static_assert(contentBytes(60) == 56);
static_assert(dataCapacityBytes(contentBytes(60)) == 52);

// The ACK word: group 6 + mask 16 + type 1 + CRC 12 + rung 5 + drive 2 + epoch 2 = 44 bits, four
// 11-bit Hamming blocks coded to 15 bits each; the rung code fills its 5 bits.
static_assert(6 + 16 + 1 + 12 + 5 + 2 + 2 == kAckInfoBits);
static_assert(kAckInfoBits == 4 * 11);
static_assert(kAckCodedBits == 4 * 15);
static_assert(kMaxRungCode == (1 << 5) - 1);

}  // namespace ultra::wire
