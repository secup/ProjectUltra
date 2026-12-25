#pragma once

// A radio as its operator describes it (docs/design/rig.md).

#include <cstdint>
#include <string>

namespace ultra::rig {

// What keys the radio. Rts and Dtr are lines of the port CAT itself uses, which one program can
// hold only once; a line of another port is audio::openPtt's.
enum class RadioKeying : std::uint8_t { Cat, Rts, Dtr, Elsewhere };

struct RadioConfig {
    int model = 0;                   // RadioModel::number
    std::string port{};              // a serial radio's, as audio::listSerialPorts names it
    int baud = 0;                    // the serial port's speed; 0: the model's own
    std::string host = "127.0.0.1";  // a network radio's; rigctld's defaults
    std::uint16_t tcp_port = 4532;
    RadioKeying keying = RadioKeying::Cat;
};

}  // namespace ultra::rig
