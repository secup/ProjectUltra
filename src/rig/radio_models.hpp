#pragma once

// The radios Hamlib can control, for a frontend's settings (docs/design/rig.md).

#include <cstdint>
#include <string>
#include <vector>

namespace ultra::rig {

// How a radio is reached: what its settings ask the operator for.
enum class RadioPort : std::uint8_t {
    None,     // nothing to name: Hamlib's dummy
    Serial,   // a serial port and its speed
    Network,  // a host and a port: rigctld, or a radio's own server
    Other,    // Hamlib's own name for a USB or other device, in RadioConfig::port
};

// Hamlib's numbers for its dummy radio and for a running rigctld.
inline constexpr int kDummyRadio = 1;
inline constexpr int kRigctld = 2;

struct RadioModel {
    int number = 0;  // Hamlib's, the same in every release
    std::string maker{};
    std::string name{};
    std::string status{};  // how far Hamlib vouches for it: Stable, Beta, Alpha, Untested or Buggy
    RadioPort port = RadioPort::None;
    std::uint16_t tcp_port = 0;  // where a network radio's server usually listens
    std::string unusable{};      // why this program cannot use it, empty when it can
    bool chooses_audio = false;  // CAT can key it on its data input or its microphone
    bool tells_ptt = false;      // it can be asked whether it transmits
    bool keys_by_cat = false;    // by a command: a few models key by a line of the port instead
};

// Every radio of this Hamlib, by maker and name.
const std::vector<RadioModel>& radioModels();

// Whether the radio's port moves RTS by itself, as a hardware handshake: nobody can hold it low,
// nor key by it.
bool holdsRts(const RadioModel& model);

// None when this Hamlib does not know `number`.
const RadioModel* findRadioModel(int number);

}  // namespace ultra::rig
