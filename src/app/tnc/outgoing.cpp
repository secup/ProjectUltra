#include "app/tnc/outgoing.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <utility>

#include "app/files.hpp"

namespace ultra::app::tnc {

namespace {

// A host writes one line in several pieces, and each would else cost a turn of the call: they go
// once it has written nothing for a moment, or the first has waited long enough.
constexpr double kQuiet = 0.5;
constexpr double kLongest = 2.0;
// The stream is confirmed a piece at a time.
constexpr std::size_t kPiece = 4096;

}  // namespace

void Outgoing::begin(const std::string& peer) {
    peer_ = peer;
}

void Outgoing::write(std::span<const std::uint8_t> bytes, double now) {
    if (staged_.empty()) first_at_ = now;
    last_at_ = now;
    staged_.insert(staged_.end(), bytes.begin(), bytes.end());
}

void Outgoing::queueStaged() {
    std::string error;
    std::size_t queued = 0;
    while (queued < staged_.size() && !broken_) {
        const auto piece = std::span(staged_).subspan(queued);
        const auto bytes = piece.first(std::min(piece.size(), kPiece));
        broken_ = !station_.sendData(peer_, {bytes.begin(), bytes.end()}, error);
        if (broken_) break;
        sent_.push_back({.entry = lastEntry(), .stream_bytes = bytes.size()});
        queued += bytes.size();
    }
    staged_.erase(staged_.begin(), staged_.begin() + static_cast<std::ptrdiff_t>(queued));
    unconfirmed_ += queued;
}

bool Outgoing::sendMessage(const std::string& text, std::uint64_t& id, std::string& error) {
    queueStaged();
    if (broken_ || !station_.sendText(peer_, text, error)) return false;
    id = lastEntry();
    sent_.push_back({.entry = id});
    return true;
}

bool Outgoing::sendFile(const std::string& path, std::string& queued_as, std::string& error) {
    const std::filesystem::path file = pathOf(path);
    std::optional<std::vector<std::uint8_t>> bytes = readToSend(file, error);
    if (!bytes) return false;
    const std::string name = pathText(file.filename());
    const std::size_t size = bytes->size();
    queueStaged();
    if (broken_ || !station_.sendFile(peer_, name, std::move(*bytes), error)) return false;
    sent_.push_back({.entry = lastEntry(), .file = name});
    queued_as = std::to_string(size) + " " + name;
    return true;
}

bool Outgoing::update(double now) {
    removeLeftovers();
    const bool due =
        flush_ || room() == 0 || now - last_at_ >= kQuiet || now - first_at_ >= kLongest;
    if (!staged_.empty() && due) queueStaged();
    if (staged_.empty()) flush_ = false;
    return !broken_;
}

void Outgoing::outcome(const Sent& sent, bool delivered) {
    if (sent.stream_bytes != 0) {
        if (delivered)
            unconfirmed_ -= sent.stream_bytes;
        else
            broken_ = true;
    } else if (!sent.file.empty()) {
        replies_.say((delivered ? "FILE SENT " : "FILE FAILED ") + sent.file);
    } else {
        replies_.say((delivered ? "MSG DELIVERED " : "MSG FAILED ") + std::to_string(sent.entry));
    }
    leftovers_.push_back(sent.entry);
}

void Outgoing::told(const Event& item) {
    if (item.progress != Progress::Delivered && item.progress != Progress::Failed) return;
    const auto sent = std::ranges::find(sent_, item.entry, &Sent::entry);
    if (sent == sent_.end()) return;
    const Sent done = std::move(*sent);
    sent_.erase(sent);
    outcome(done, item.progress == Progress::Delivered);
}

std::size_t Outgoing::end() {
    const std::size_t lost = backlog();
    for (const Sent& sent : sent_)
        outcome(sent, false);
    sent_.clear();
    staged_.clear();
    unconfirmed_ = 0;
    flush_ = broken_ = false;
    removeLeftovers();
    return lost;
}

// One that a call still has a hold on, or that finds the station busy, goes at a later look.
void Outgoing::removeLeftovers() {
    std::erase_if(leftovers_, [this](std::uint64_t entry) {
        std::string refused;
        return station_.remove(std::array{entry}, refused);
    });
}

}  // namespace ultra::app::tnc
