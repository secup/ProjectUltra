#include "app/tnc/server.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include "app/tnc/command.hpp"
#include "app/tnc/line_reader.hpp"
#include "audio/os_socket.hpp"

namespace ultra::app::tnc {

namespace {

namespace os = audio::os;

// A host that leaves so much unread has stopped reading.
constexpr std::size_t kMostUnread = std::size_t{1} << 20U;
// Connections that have not said what they are: a new one ends the oldest.
constexpr std::size_t kMostNew = 8;
// Read at once from a data connection.
constexpr std::size_t kBlock = 16384;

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

std::string_view textOf(std::span<const std::uint8_t> bytes) {
    return {reinterpret_cast<const char*>(bytes.data()), bytes.size()};
}

// Whether what a data connection begins with is a browser's request to that very port, which its
// Host line always names. Any other is the host's own bytes.
bool isRequestTo(std::uint16_t port, std::string_view start) {
    if (!isHttp(start)) return false;
    const std::string end = ":" + std::to_string(port) + "\r";
    const std::size_t at = start.find("\r\nHost:");
    if (at == std::string_view::npos) return false;
    const std::string_view line = start.substr(at + 2);
    return line.substr(0, line.find('\r') + 1).ends_with(end);
}

// A command connection before its first command.
struct Newcomer {
    Connection link;
    std::uint64_t order = 0;
    std::string start{};  // its first bytes, until they tell a browser
    LineReader lines{};

    enum class Is : std::uint8_t { Unknown, Gone, Host };

    // `commands`: its first command, and what came with it.
    Is hear(std::string& commands) {
        std::array<std::uint8_t, 4096> block{};
        const auto count = os::receiveSome(link.socket.handle(), block);
        if (!count) return Is::Gone;
        std::string_view text = textOf(std::span(block).first(*count));
        if (start.size() < kTells) start.append(text.substr(0, kTells));
        if (isHttp(start)) return Is::Gone;
        while (!text.empty()) {
            const std::string_view piece = text.substr(0, text.find('\r'));
            const std::size_t taken = std::min(piece.size() + 1, text.size());
            lines.take({reinterpret_cast<const std::uint8_t*>(text.data()), taken});
            text.remove_prefix(taken);
            const std::optional<HostLine> line = lines.next();
            if (!line) continue;
            if (!line->too_long && readCommand(line->text)) {
                commands = line->text + "\r" + std::string(text);
                return Is::Host;
            }
            constexpr std::string_view kWrong = "WRONG\r";
            link.unsent.insert(link.unsent.end(), kWrong.begin(), kWrong.end());
        }
        return link.unsent.size() > block.size() ? Is::Gone : Is::Unknown;
    }

   private:
    static constexpr std::size_t kTells = 8;
};

// A data connection that is no host's yet.
struct NewData {
    os::Socket socket;
    std::uint64_t order = 0;
};

}  // namespace

struct Server::Connections {
    os::Network network;
    os::Socket command_port;
    os::Socket data_port;
    Connection commands;
    Connection data;
    std::uint64_t data_order = 0;
    bool data_silent = false;         // it has brought nothing yet
    std::uint64_t call = 0;           // the one data.unsent came in
    std::vector<Newcomer> newcomers;  // oldest first, as these
    std::vector<NewData> new_data;
    std::uint64_t accepted = 0;  // how many came: the order of each
    std::uint16_t port = 0;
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
    all.port = port;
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
    ask(all.data.socket, takesData(), !all.data.unsent.empty());
    for (const Newcomer& one : all.newcomers)
        ask(one.link.socket, true, !one.link.unsent.empty());
    static_cast<void>(os::waitOn(asked, static_cast<int>(wait.count())));
    // Nothing waits below: each takes what there is. Bytes come before the commands that may end
    // their call.
    welcome();
    hearNewcomers(now);
    attachData();
    readData(now);
    readCommands();
}

void Server::welcome() {
    Connections& all = *connections_;
    for (os::Socket one = acceptOne(all.command_port); one.open();
         one = acceptOne(all.command_port)) {
        if (all.newcomers.size() == kMostNew) all.newcomers.erase(all.newcomers.begin());
        Newcomer newcomer{.link = {.socket = std::move(one), .unsent = {}},
                          .order = ++all.accepted};
        all.newcomers.push_back(std::move(newcomer));
    }
    for (os::Socket one = acceptOne(all.data_port); one.open(); one = acceptOne(all.data_port)) {
        if (all.new_data.size() == kMostNew) all.new_data.erase(all.new_data.begin());
        all.new_data.push_back({.socket = std::move(one), .order = ++all.accepted});
    }
}

// The first that gives a command takes the place of the host there was.
void Server::hearNewcomers(double now) {
    Connections& all = *connections_;
    std::string commands;
    for (std::size_t k = 0; k < all.newcomers.size();) {
        const Newcomer::Is is = all.newcomers[k].hear(commands);
        if (is == Newcomer::Is::Host) {
            if (all.commands.socket.open()) dropHost("replaced by another");
            all.commands = std::move(all.newcomers[k].link);
            session_.hostCame(now);
            session_.command(
                {reinterpret_cast<const std::uint8_t*>(commands.data()), commands.size()});
            note_("host connected");
        }
        if (is == Newcomer::Is::Unknown)
            ++k;
        else
            all.newcomers.erase(all.newcomers.begin() + static_cast<std::ptrdiff_t>(k));
    }
}

// The newest one, where the host has none open.
void Server::attachData() {
    Connections& all = *connections_;
    if (!all.commands.socket.open() || all.data.socket.open() || all.new_data.empty()) return;
    all.data.socket = std::move(all.new_data.back().socket);
    all.data_order = all.new_data.back().order;
    all.data_silent = true;
    all.new_data.pop_back();
}

// Room for a block at first, so that a browser's request is seen whole.
bool Server::takesData() const {
    return session_.dataRoom() >= (connections_->data_silent ? kBlock : 1);
}

void Server::readData(double now) {
    Connections& all = *connections_;
    Connection& data = all.data;
    std::array<std::uint8_t, kBlock> block{};
    while (data.socket.open() && takesData()) {
        const auto into = std::span(block).first(std::min(block.size(), session_.dataRoom()));
        const auto count = os::receiveSome(data.socket.handle(), into);
        const auto got = into.first(count.value_or(0));
        const bool request =
            all.data_silent && isRequestTo(static_cast<std::uint16_t>(all.port + 1), textOf(got));
        if (request) note_("web request on the data port refused");
        if (!count || request) data.socket.close();
        attachData();
        if (!count || request) continue;
        if (got.empty()) return;
        all.data_silent = false;
        session_.data(got, now);
    }
}

void Server::readCommands() {
    const Connection& commands = connections_->commands;
    std::array<std::uint8_t, 4096> block{};
    while (commands.socket.open() && session_.takesCommands()) {
        const auto count = os::receiveSome(commands.socket.handle(), block);
        if (!count) dropHost("connection closed");
        if (!count || *count == 0) return;
        session_.command(std::span(block).first(*count));
    }
}

void Server::send() {
    Connections& all = *connections_;
    const std::string replies = session_.takeReplies();
    const std::vector<std::uint8_t> bytes = session_.takeData();
    // What one call brought and no connection took does not go in the next.
    if (std::exchange(all.call, session_.callsTold()) != session_.callsTold())
        all.data.unsent.clear();
    std::erase_if(all.newcomers, [](Newcomer& one) { return !one.link.send(); });
    if (!all.commands.socket.open()) return;
    all.commands.unsent.insert(all.commands.unsent.end(), replies.begin(), replies.end());
    all.data.unsent.insert(all.data.unsent.end(), bytes.begin(), bytes.end());
    if (!all.commands.send())
        dropHost("connection broken");
    else if (all.commands.unsent.size() > kMostUnread || all.data.unsent.size() > kMostUnread)
        dropHost("replies not read");
    else if (!all.data.send())
        all.data.socket.close();
}

// A data connection opened after the next host's command connection is that one's.
void Server::dropHost(const std::string& why) {
    Connections& all = *connections_;
    all.commands.close();
    const bool next = std::ranges::any_of(
        all.newcomers, [&](const Newcomer& one) { return one.order < all.data_order; });
    if (next && all.data.socket.open())
        all.new_data.push_back({.socket = std::move(all.data.socket), .order = all.data_order});
    all.data.close();
    session_.hostLeft();
    note_("host disconnected: " + why);
}

}  // namespace ultra::app::tnc
