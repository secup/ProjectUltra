#pragma once

// robust_fer --self-test: the row's statistics and the frame's judge on values built by hand, then
// frames end to end on the SNR scale. Returns 0 when every check passes, throws on the first that
// fails.

namespace ultra::robustfer {

int selfTest();

}  // namespace ultra::robustfer
