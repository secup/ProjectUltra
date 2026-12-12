// Compile-time facts of the frame shapes: each fits the code that carries it.

#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

// A short frame and its CRC are the 160-bit turbo block of a 648-bit control frame, a long frame
// and its CRC the 320-bit block (docs/design/fec.md measures both).
static_assert((kShortContentBytes + kCrcBytes) * 8 == 160);
static_assert((kLongContentBytes + kCrcBytes) * 8 == 320);

// The short frame's fixed part (kind, seq, two stations) leaves 7 bytes of fields, the long
// frame's (the same plus the callsign) 17.
static_assert(kShortContentBytes - 9 == 7);
static_assert(kLongContentBytes - 9 - kCallsignBytes == 17);

// A callsign packs into its bytes: 6 bits per character, 4 for the SSID.
static_assert(kMaxCallsignChars * 6 + 4 <= kCallsignBytes * 8);

// A robust data frame of 60 information bytes (three 648-bit codewords' worth at R1/4) carries 52
// payload bytes.
static_assert(contentBytes(60) == 56);
static_assert(dataCapacityBytes(contentBytes(60)) == 52);

// The ACK word: group 6 + mask 16 + type 1 + CRC 12 + rung 5 + drive 2 + epoch 2 = 44 bits, four
// 11-bit Hamming blocks coded to 15 bits each; the rung code fills its 5 bits.
static_assert(6 + 16 + 1 + 12 + 5 + 2 + 2 == kAckInfoBits);
static_assert(kAckInfoBits == 4 * 11);
static_assert(kAckCodedBits == 4 * 15);
static_assert(kMaxRungCode == (1 << 5) - 1);

}  // namespace ultra::wire
