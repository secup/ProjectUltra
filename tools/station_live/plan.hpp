#pragma once

// station_live's command line, read and checked before any device is touched: a malformed or
// misspelt option must never leave a station answering calls, and every timing must fit the wire
// and the protocol's answer envelope.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "audio/sound_card.hpp"
#include "engine/station_core.hpp"

namespace ultra::live {

struct Plan {
    bool list = false;
    bool self_test = false;
    engine::StationSettings settings;  // Threads, VOX
    std::optional<wire::Callsign> call;
    audio::SoundCardConfig card;
    double seconds = 120.0;
    // --send-file (with --call): the file's bytes, read before any device opens; sent once the
    // call connects, and the caller hangs up at its FileSent or TransferFailed.
    std::optional<std::vector<std::uint8_t>> file;
    // --save-file (with --take-calls 1): where a received file's bytes go, checked writable first.
    std::optional<std::string> save_path;
};

// The largest file --send-file takes: 1 MiB, hours on the air at any rung (the wire's own bound is
// 4 GiB, the file stream's 32-bit length); a larger one is a wrong path, not a test.
inline constexpr std::size_t kMaxSendBytes = std::size_t{1} << 20U;

// The plan, or none and `error`.
std::optional<Plan> planOf(const std::vector<std::string>& args, std::string& error);

// The checks of planOf; failures to stderr. Returns how many failed.
int selfTest();

}  // namespace ultra::live
