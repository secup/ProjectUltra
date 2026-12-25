#include "app/tnc/server.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "audio/os_socket.hpp"

namespace ultra::app::tnc {

namespace {

namespace os = audio::os;

// A host that leaves so much unread has stopped reading.
constexpr std::size_t kMostUnread = std::size_t{1} << 20U;

struct Connection {
    os::Socket socket;
    std::vector<std::uint8_t> unsent;

    void close() {
        socket.close();
        unsent.clear();
    }
    // False once it is over.
    bool send() {
        std::size_t sent = 0;
        while (socket.open() && sent < unsent.size()) {
            const auto count = os::sendSome(socket.handle(), std::span(unsent).subspan(sent));
            if (!count) return false;
            if (*count == 0) break;
            sent += *count;
        }
        unsent.erase(unsent.begin(), unsent.begin() + static_cast<std::ptrdiff_t>(sent));
        return true;
    }
};

os::Socket listenAt(const std::string& address, std::uint16_t port, std::string& error) {
    sockaddr_in at{};
    at.sin_family = AF_INET;
    at.sin_port = htons(port);
    os::Socket socket(::socket(AF_INET, SOCK_STREAM, 0));
#if defined(_WIN32)
    // There, address reuse would let another program take the port over.
    constexpr int kOwn = SO_EXCLUSIVEADDRUSE;
#else
    constexpr int kOwn = SO_REUSEADDR;  // a port whose last connection has only just closed
#endif
    if (socket.open() && inet_pton(AF_INET, address.c_str(), &at.sin_addr) == 1 &&
        os::setOption(socket.handle(), SOL_SOCKET, kOwn) &&
        ::bind(socket.handle(), reinterpret_cast<const sockaddr*>(&at), sizeof(at)) == 0 &&
        ::listen(socket.handle(), 4) == 0 && os::unblock(socket.handle()))
        return socket;
    error = "cannot listen at " + address + " port " + std::to_string(port) +
            ": another program may use it";
    return {};
}

os::Socket acceptOne(const os::Socket& listener) {
    os::Socket socket(::accept(listener.handle(), nullptr, nullptr));
    if (!socket.open()) return socket;
    // A host on another computer that is gone without a word is found out in the end.
    const bool ready = os::unblock(socket.handle()) && os::quiet(socket.handle()) &&
                       os::setOption(socket.handle(), SOL_SOCKET, SO_KEEPALIVE) &&
                       os::setOption(socket.handle(), IPPROTO_TCP, TCP_NODELAY);
    if (!ready) socket.close();
    return socket;
}

}  // namespace

struct Server::Connections {
    os::Network network;
    os::Socket command_port;
    os::Socket data_port;
    Connection commands;
    Connection data;
};

Server::Server(Session& session, Note note)
    : session_(session), note_(std::move(note)), connections_(std::make_unique<Connections>()) {}

Server::~Server() = default;

std::unique_ptr<Server> Server::open(const std::string& address, std::uint16_t port,
                                     Session& session, Note note, std::string& error) {
    std::unique_ptr<Server> server(new Server(session, std::move(note)));
    Connections& all = *server->connections_;
    if (!all.network.up) {
        error = "this computer's network is not available";
        return nullptr;
    }
    all.command_port = listenAt(address, port, error);
    if (!all.command_port.open()) return nullptr;
    all.data_port = listenAt(address, static_cast<std::uint16_t>(port + 1), error);
    if (!all.data_port.open()) return nullptr;
    return server;
}

void Server::listen(std::chrono::milliseconds wait, double now) {
    const Connections& all = *connections_;
    // Only what is wanted is asked about: a connection that is over would else end every wait.
    std::vector<pollfd> asked;
    const auto ask = [&asked](const os::Socket& socket, bool reads, bool writes) {
        if (!socket.open() || (!reads && !writes)) return;
        pollfd on{};
        on.fd = socket.handle();
        on.events = static_cast<short>((reads ? POLLIN : 0) | (writes ? POLLOUT : 0));
        asked.push_back(on);
    };
    ask(all.command_port, true, false);
    ask(all.data_port, true, false);
    ask(all.commands.socket, session_.takesCommands(), !all.commands.unsent.empty());
    ask(all.data.socket, session_.dataRoom() != 0, !all.data.unsent.empty());
    static_cast<void>(os::waitOn(asked, static_cast<int>(wait.count())));
    // Nothing waits below: each takes what there is. Bytes come before the commands that may end
    // their call.
    welcome(now);
    welcomeData();
    readData(now);
    readCommands();
}

// A new host takes the place of the last, whose connections both end.
void Server::welcome(double now) {
    Connections& all = *connections_;
    os::Socket host = acceptOne(all.command_port);
    if (!host.open()) return;
    if (all.commands.socket.open()) dropHost("another host takes its place");
    all.commands.socket = std::move(host);
    session_.hostCame(now);
    note_("a host is connected");
}

void Server::welcomeData() {
    Connections& all = *connections_;
    os::Socket host = acceptOne(all.data_port);
    if (!host.open() || !all.commands.socket.open()) return;
    // What waited for a data connection goes to this one; the last one's rest does not.
    if (all.data.socket.open()) all.data.close();
    all.data.socket = std::move(host);
}

void Server::readData(double now) {
    Connection& data = connections_->data;
    std::array<std::uint8_t, 16384> block{};
    while (data.socket.open() && session_.dataRoom() != 0) {
        const auto into = std::span(block).first(std::min(block.size(), session_.dataRoom()));
        const auto count = os::receiveSome(data.socket.handle(), into);
        if (!count) data.socket.close();
        if (!count || *count == 0) return;
        session_.data(into.first(*count), now);
    }
}

void Server::readCommands() {
    const Connection& commands = connections_->commands;
    std::array<std::uint8_t, 4096> block{};
    while (commands.socket.open() && session_.takesCommands()) {
        const auto count = os::receiveSome(commands.socket.handle(), block);
        if (!count) dropHost("it closed its command connection");
        if (!count || *count == 0) return;
        session_.command(std::span(block).first(*count));
    }
}

void Server::send() {
    Connections& all = *connections_;
    const std::string replies = session_.takeReplies();
    const std::vector<std::uint8_t> bytes = session_.takeData();
    if (!all.commands.socket.open()) return;
    all.commands.unsent.insert(all.commands.unsent.end(), replies.begin(), replies.end());
    all.data.unsent.insert(all.data.unsent.end(), bytes.begin(), bytes.end());
    if (!all.commands.send())
        dropHost("its command connection broke");
    else if (all.commands.unsent.size() > kMostUnread || all.data.unsent.size() > kMostUnread)
        dropHost("it does not read what it is sent");
    else if (!all.data.send())
        all.data.socket.close();
}

void Server::dropHost(const std::string& why) {
    connections_->commands.close();
    connections_->data.close();
    session_.hostLeft();
    note_("the host is gone: " + why);
}

}  // namespace ultra::app::tnc
