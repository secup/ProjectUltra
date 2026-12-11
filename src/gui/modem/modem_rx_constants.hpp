#pragma once

// ModemEngine RX constants: the audio-file injection pacing (ModemEngine::injectSignalFromFile)

#include <cstddef>

namespace ultra {
namespace gui {
namespace rx_constants {

// Audio injection
constexpr size_t INJECT_CHUNK_SIZE = 4800;           // 100ms chunks
constexpr int INJECT_CHUNK_DELAY_MS = 10;
constexpr int INJECT_FINAL_DELAY_MS = 500;

} // namespace rx_constants
} // namespace gui
} // namespace ultra
