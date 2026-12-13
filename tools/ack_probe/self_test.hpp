#pragma once

// ack_probe's own checks: its runner's failure paths and its noise study's counting.

namespace ultra::ackprobe {

// 0 when every check passes; prints each failure.
int selfTest();

}  // namespace ultra::ackprobe
