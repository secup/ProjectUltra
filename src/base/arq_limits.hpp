#pragma once

// The ARQ's limits that both ends of a transfer read: link's sender spends them, rx bounds what it
// keeps by them (docs/design/link.md, Timeouts and failure).

namespace ultra {

// Sends of one frame at one rung before the transfer fails (v1's MC-DPSK ARQ: 1 send and 9
// resends). An obeyed rung command restarts the count. While a frame is unacknowledged every
// burst carries it (holes go first), so kMaxSends later bursts of one shape each held a copy of
// every frame a reception of that shape could have been.
inline constexpr int kMaxSends = 10;

}  // namespace ultra
