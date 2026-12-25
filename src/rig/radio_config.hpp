#pragma once

// A radio as its operator describes it (docs/design/rig.md).

#include <cstdint>
#include <string>
#include <string_view>

namespace ultra::rig {

// What keys the radio. Rts and Dtr are lines of the port CAT itself uses, which one program can
// hold only once; a line of another port is audio::openPtt's.
enum class RadioKeying : std::uint8_t { Cat, Rts, Dtr, Elsewhere };

// How the lines of the CAT port that do not key are held.
enum class CatLines : std::uint8_t { Low, High };
// For the setting that chooses it.
inline constexpr std::string_view kCatLinesHelp =
    "Low suits most radios. High is for an interface that takes its power from the RTS and DTR "
    "lines: with Low it stays dead. With High, a radio whose menu keys it by RTS or DTR transmits "
    "as soon as the program connects.";

// Which of its inputs a radio keyed by CAT sends. Offered only for RadioModel::chooses_audio.
enum class RadioAudio : std::uint8_t {
    Unset,  // Data where the radio can choose, its plain PTT elsewhere
    Data,   // the USB or rear input
    Microphone,
};
inline constexpr std::string_view kKeyingAudioHelp =
    "Which input the radio sends when the program keys it. Data is the USB or rear input, where "
    "the modem's sound arrives. With the wrong one the radio sends silence, or the sound of the "
    "room.";

struct RadioConfig {
    int model = 0;                   // RadioModel::number
    std::string port{};              // a serial radio's, as audio::listSerialPorts names it
    int baud = 0;                    // the serial port's speed; 0: the model's own
    std::string host = "127.0.0.1";  // a network radio's; rigctld's defaults
    std::uint16_t tcp_port = 4532;
    RadioKeying keying = RadioKeying::Cat;
    RadioAudio audio = RadioAudio::Unset;
    CatLines cat_lines = CatLines::Low;  // a serial radio's

    friend bool operator==(const RadioConfig&, const RadioConfig&) = default;
};

}  // namespace ultra::rig
