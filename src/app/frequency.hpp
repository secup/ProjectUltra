#pragma once

// A radio's frequency and mode as an operator reads and types them.

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace ultra::app {

// "7.102.000": MHz, kHz and Hz, as the radio's own dial has it.
std::string frequencyText(std::int64_t hz);
// What was typed, in Hz: the dial's form, or a number with one point or comma (7.102 is MHz, 7102.5
// is kHz) or none (7 MHz, 7102 kHz, 7102000 Hz). None when it is no frequency of a radio.
std::optional<std::int64_t> frequencyOf(std::string_view text);

// Hamlib's name for a mode, in words: "USB data" for PKTUSB.
std::string modeText(const std::string& mode);
// Whether the radio sends the modem's sound as every other station expects it: the upper sideband,
// or its data mode. A mode not read is not said to be wrong.
bool isUpperSideband(const std::string& mode);

}  // namespace ultra::app
