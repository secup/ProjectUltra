#pragma once

// A radio as its operator types it, on a settings page, in a file or on a command line
// (docs/design/rig.md, The settings).

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"

namespace ultra::rig {

// "Maker model", as every list shows it. radioNamed finds the same radio by it again.
std::string radioTitle(const RadioModel& model);

// The radio of a Hamlib number, of its title, or of its model name alone where one maker has it.
// Capitals do not count, nor do blanks and dashes where that leaves one radio. None, and `error`
// with the nearest titles, for a name of no radio or of several.
const RadioModel* radioNamed(std::string_view text, std::string& error,
                             const std::vector<RadioModel>& among = radioModels());

// Each setting's text, named as in the file. An empty one is the default.
struct RadioSettings {
    std::string radio{};         // as radioNamed takes it
    std::string keying{};        // vox | rts | dtr | cat; cat by default
    std::string keying_port{};   // a serial port, or host:port of a network radio
    std::string keying_baud{};   // a serial port's speed; the radio's own by default
    std::string keying_audio{};  // data | mic
    std::string cat_lines{};     // low | high
    // The radio's CAT port, as keying_port, where RTS or DTR of another port keys it; empty: the
    // same port. Vox and cat have keying_port alone.
    std::string cat_port{};
};

// None, and `error` in plain words, when a text means nothing. What the radio itself cannot do is
// Radio::open's to say.
std::optional<RadioConfig> radioConfigOf(const RadioSettings& settings, std::string& error);

}  // namespace ultra::rig
