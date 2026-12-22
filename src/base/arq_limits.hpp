#pragma once

// The ARQ's limits that both ends of a transfer read: link's sender spends them, rx bounds what it
// keeps by them (docs/design/link.md, Timeouts and failure).

namespace ultra {

// Sends of one frame at one rung before the transfer fails (v1's MC-DPSK ARQ: 1 send and 9
// resends). An obeyed rung command restarts the count. A frame known missing goes in the
// next burst (holes go first), so kMaxSends later bursts of one shape bound how long rx holds a
// reception. One the ACK's mask cannot report yet waits (link.md, The reach): its held copy may go
// first, which costs a join and never a frame.
inline constexpr int kMaxSends = 10;

}  // namespace ultra
