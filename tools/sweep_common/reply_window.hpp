#pragma once

// S7: the starts of the reply window rx searches for a chirpless burst (link::replyWindow at the
// protocol's answer envelope), inclusive. sync_cost's chirpless arm and lts_null search it.

#include <cstddef>

#include "wire/reply_timing.hpp"

namespace ultra::sweep {

inline constexpr auto kReplyStarts =
    static_cast<std::size_t>(2 * wire::kReplyGuard + wire::kMaxAnswerLateness + 1);

}  // namespace ultra::sweep
