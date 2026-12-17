#pragma once

// What became of a harness's scripted wish (ofdm_wishes.hpp): told by the wishes, recorded by the
// call trace (call_trace.hpp).

#include <cstdint>

namespace ultra::engine {

enum class ScriptedOutcome : std::uint8_t {
    Taken,    // it became link's outstanding command
    Ignored,  // link ignored it: a command already out, a provisional rung, or the rung held
    Carried,  // a later burst settled at its rung: the sender moved
    Retired,  // dropped uncarried: link abandoned it (a decoded descriptor elsewhere settled the
              // burst after it, or the sender stepped down on its own, proven by a robust burst
              // or by a flipped mark that a second burst confirmed); no rung need have decoded
};

}  // namespace ultra::engine
