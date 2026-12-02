#pragma once

// ultra_tnc --console: an operator at the TNC's own terminal, as a second command-port host.
//
// The console speaks the TNC's command language to the same TNCSession a TCP host (Winlink, Pat,
// tools/tnc_chat.py) talks to - TNCServer::postHostLine in, TNCServer::setLineObserver out - so it
// cannot drift from what a host sees. This header is the pure part: what a typed line becomes, and
// how a command-port line reads to a person. No I/O, no threads (CTest TNCConsole).

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace ultra::tnc::console {

struct Action {
    enum class Kind { None, Commands, Help, Quit, Error };
    Kind kind = Kind::None;
    std::vector<std::string> commands;  // TNC command lines (no CR), Kind::Commands
    std::string text;                   // Kind::Error: what to tell the operator
};

// One typed line -> TNC commands. Plain text is a chat message (SENDMSG); '/' starts a command:
//   /connect CALL  /disconnect  /abort  /listen on|off  /send PATH  /mycall CALL  /status
//   /raw LINE  /help  /quit
// `mycall` is the console's current callsign (CONNECT names it as the source).
Action translate(std::string_view typed, const std::string& mycall);

// A command-port line as the operator reads it, or nothing for the protocol chatter a person does
// not need (OK, IAMALIVE, BUFFER, PTT, SN). `mycall` tells the peer apart in CONNECTED.
std::optional<std::string> format(std::string_view tnc_line, const std::string& mycall);

// The /help text.
std::string helpText();

}  // namespace ultra::tnc::console
