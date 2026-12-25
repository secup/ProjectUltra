#pragma once

// A server on ports of this computer that nothing else uses.

#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "app/tnc/server.hpp"

namespace ultra::app::tnc {

// From `first` on; `port` is the command port found, and none is a machine with none free.
inline std::unique_ptr<Server> openServer(Session& session, const Note& note, std::uint16_t first,
                                          std::uint16_t& port) {
    std::string error;
    for (port = first; port < first + 2000; port = static_cast<std::uint16_t>(port + 2))
        if (auto server = Server::open("127.0.0.1", port, session, note, error)) return server;
    return nullptr;
}

}  // namespace ultra::app::tnc
