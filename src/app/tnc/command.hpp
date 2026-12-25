#pragma once

// One command of a host, read whole or not at all (docs/design/app.md, The TNC).

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace ultra::app::tnc {

enum class Verb : std::uint8_t {
    Version,
    MyCall,
    Bandwidth,
    Listen,
    Accept,
    Reject,
    Connect,
    Disconnect,
    Abort,
    Buffer,
    Snr,
    Bitrate,
    Stats,
    SendMessage,
    SendFile,
    Monitor,
    Nothing,  // answered OK, for hosts that send it, and changes nothing: `notice` says why
};

struct Command {
    Verb verb = Verb::Nothing;
    std::vector<std::string> words;  // what follows the verb, in capitals
    std::string rest;                // the same as it was written
    std::string notice;
};

// None for a verb nobody knows, arguments it does not take, or a control character.
std::optional<Command> readCommand(const std::string& line);

// Whether a connection that begins with `start` speaks HTTP: a browser, on behalf of any page.
// Eight bytes tell. No command begins so.
bool isHttp(std::string_view start);

}  // namespace ultra::app::tnc
