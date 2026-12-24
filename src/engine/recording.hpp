#pragma once

// Offline station audio. No device, keying, call state or reply. A session's DATA is sealed to
// its call and is not decoded here. Following a live call belongs to the monitor.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "base/band.hpp"
#include "rx/rx_event.hpp"
#include "wire/control_frame.hpp"

namespace ultra::engine {

struct IdentRecording {
    Band band;
    std::string_view station;
    std::optional<std::string_view> peer{};
};

enum class ExistingRecording : std::uint8_t { Replace, Refuse };

// A standalone public Ident from the station's transmitter, through the last sample of its
// filter tail. Writes mono 16-bit PCM at the modem rate. A named peer must be a distinct station.
// Refuse claims the output name in one step, even with concurrent exports.
bool writeIdent(const std::filesystem::path& path, const IdentRecording& ident, std::string& error,
                ExistingRecording existing = ExistingRecording::Replace);

// A directional filter for call traffic. Public Idents from any station remain visible.
struct RecordingCall {
    std::string_view caller;
    std::string_view callee;
};

struct RecordedFrame {
    rx::RxEvent event;
    std::optional<wire::ControlFrame> control;
    // The supplied station corresponding to the sender of an addressed control, if any.
    std::optional<wire::Callsign> sender{};
};

// Both bands on one zero-based channel of a 48 kHz WAV. Every receiver event in order of
// chirp start, including failed reads. Only public Idents can decode without a call here.
// Naming both stations adds full-chirp controls in either direction, across all sequences.
// Signatures, short chirps, burst descriptors, DATA and tone ACKs need further context.
// An empty vector means nothing heard. A file or format error returns nullopt and sets error.
std::optional<std::vector<RecordedFrame>> readRecording(
    const std::filesystem::path& path, std::size_t channel, std::string& error,
    std::optional<RecordingCall> call = std::nullopt);

}  // namespace ultra::engine
