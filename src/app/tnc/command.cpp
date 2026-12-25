#include "app/tnc/command.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <string_view>
#include <utility>

namespace ultra::app::tnc {

namespace {

constexpr std::string_view kSpace = " \t";

char capital(char c) {
    return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
}

std::vector<std::string> capitalWords(std::string_view text) {
    std::vector<std::string> words;
    while (true) {
        const std::size_t first = text.find_first_not_of(kSpace);
        if (first == std::string_view::npos) return words;
        text.remove_prefix(first);
        std::string word(text.substr(0, text.find_first_of(kSpace)));
        text.remove_prefix(word.size());
        std::ranges::transform(word, word.begin(), capital);
        words.push_back(std::move(word));
    }
}

using Words = std::vector<std::string>;

bool none(const Words& words) {
    return words.empty();
}
bool one(const Words& words) {
    return words.size() == 1;
}
bool two(const Words& words) {
    return words.size() == 2;
}
bool some(const Words& words) {
    return !words.empty();
}
bool any(const Words& /*words*/) {
    return true;
}
bool onOrOff(const Words& words) {
    return one(words) && (words[0] == "ON" || words[0] == "OFF");
}
bool listening(const Words& words) {
    return onOrOff(words) || (one(words) && (words[0] == "CQ" || words[0] == "ASK"));
}
bool monitoring(const Words& words) {
    return onOrOff(words) || (words.size() >= 2 && words[0] == "SAVE");
}
bool compression(const Words& words) {
    return none(words) || onOrOff(words) ||
           (one(words) && (words[0] == "TEXT" || words[0] == "FILES"));
}
bool session(const Words& words) {
    return none(words) || (one(words) && words[0] == "SESSION");
}
bool number(const Words& words) {
    return one(words) && words[0].size() < 10 &&
           words[0].find_first_not_of("0123456789") == std::string::npos;
}

struct Form {
    std::string_view name;
    Verb verb;
    bool (*fits)(const Words&);
    const char* notice = "";
};
constexpr const char* kNoMode = "not supported, ignored";
constexpr std::array kForms{
    Form{"VERSION", Verb::Version, none},
    Form{"MYCALL", Verb::MyCall, one},
    Form{"BW500", Verb::Bandwidth, none},
    Form{"BW2300", Verb::Bandwidth, none},
    Form{"BW2750", Verb::Bandwidth, none},
    Form{"LISTEN", Verb::Listen, listening},
    Form{"ACCEPT", Verb::Accept, none},
    Form{"REJECT", Verb::Reject, none},
    Form{"CONNECT", Verb::Connect, two},
    Form{"DISCONNECT", Verb::Disconnect, none},
    Form{"ABORT", Verb::Abort, none},
    Form{"BUFFER", Verb::Buffer, none},
    Form{"SN", Verb::Snr, none},
    Form{"BITRATE", Verb::Bitrate, none},
    Form{"STATS", Verb::Stats, none},
    Form{"SENDMSG", Verb::SendMessage, some},
    Form{"SENDFILE", Verb::SendFile, some},
    Form{"MONITOR", Verb::Monitor, monitoring},
    Form{"COMPRESSION", Verb::Nothing, compression, "COMPRESSION ignored: always automatic"},
    Form{"CHAT", Verb::Nothing, onOrOff, kNoMode},
    Form{"CWID", Verb::Nothing, onOrOff, "CWID ignored: no Morse ID"},
    Form{"PUBLIC", Verb::Nothing, onOrOff, kNoMode},
    Form{"P2P", Verb::Nothing, session, kNoMode},
    Form{"WINLINK", Verb::Nothing, session, kNoMode},
    Form{"IGNOREKISSDCD", Verb::Nothing, any, "IGNOREKISSDCD ignored: no KISS port"},
    Form{"RETRIES", Verb::Nothing, number, "RETRIES ignored: automatic"},
    Form{"CALLINT", Verb::Nothing, number, "CALLINT ignored: automatic"},
};

}  // namespace

bool isHttp(std::string_view start) {
    constexpr std::array<std::string_view, 9> kMethods{
        "GET ", "HEAD ", "POST ", "PUT ", "DELETE ", "OPTIONS ", "PATCH ", "TRACE ", "PRI "};
    return std::ranges::any_of(kMethods,
                               [&](std::string_view method) { return start.starts_with(method); });
}

std::optional<Command> readCommand(const std::string& line) {
    const auto control = [](char c) { return (c >= 0 && c < ' ' && c != '\t') || c == '\x7F'; };
    if (std::ranges::any_of(line, control)) return std::nullopt;
    Command command{.verb = {}, .words = capitalWords(line), .rest = {}, .notice = {}};
    if (command.words.empty()) return std::nullopt;
    const std::string name = std::move(command.words.front());
    command.words.erase(command.words.begin());
    const std::span forms(kForms);
    const auto form = std::ranges::find(forms, name, &Form::name);
    if (form == forms.end() || !form->fits(command.words)) return std::nullopt;
    command.verb = form->verb;
    command.notice = form->notice;
    if (form->verb == Verb::Bandwidth) command.words.push_back(name.substr(2));
    const std::size_t after = line.find_first_not_of(kSpace, line.find_first_of(kSpace));
    if (after != std::string::npos) command.rest = line.substr(after);
    return command;
}

}  // namespace ultra::app::tnc
