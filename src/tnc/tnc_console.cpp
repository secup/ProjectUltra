#include "tnc_console.hpp"
#include "protocol/frame_v2.hpp"

#include <algorithm>
#include <cctype>

namespace ultra::tnc::console {

namespace {

std::string_view trim(std::string_view s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.remove_suffix(1);
    return s;
}

std::string upper(std::string_view s) {
    std::string out(s);
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return out;
}

bool startsWith(std::string_view s, std::string_view prefix) {
    return s.size() >= prefix.size() && s.substr(0, prefix.size()) == prefix;
}

// "word rest..." -> {word, rest}
std::pair<std::string_view, std::string_view> splitFirst(std::string_view s) {
    s = trim(s);
    const auto space = s.find_first_of(" \t");
    if (space == std::string_view::npos) return {s, {}};
    return {s.substr(0, space), trim(s.substr(space + 1))};
}

// A callsign the TNC will take: the protocol's rule (INV-CALLSIGN-CODEC-001), with its reason.
std::string callRefusal(std::string_view call) {
    const auto parsed = protocol::parseCallsign(call);
    return parsed.call ? std::string{} : parsed.reason;
}

Action commands(std::vector<std::string> lines) {
    Action a;
    a.kind = Action::Kind::Commands;
    a.commands = std::move(lines);
    return a;
}

Action error(std::string text) {
    Action a;
    a.kind = Action::Kind::Error;
    a.text = std::move(text);
    return a;
}

// "key=value" -> value ("" when the token is not that key's).
std::string_view valueOf(std::string_view token, std::string_view key) {
    if (token.size() > key.size() && token.substr(0, key.size()) == key &&
        token[key.size()] == '=') {
        return token.substr(key.size() + 1);
    }
    return {};
}

// A MONITOR line (TNC extension, tnc_monitor.hpp) for a person: what was heard, one line.
std::string formatMonitor(std::string_view body) {
    const auto [event, after_event] = splitFirst(body);
    const auto [t, after_t] = splitFirst(after_event);
    const std::string when = "[monitor " + std::string(t) + "] ";  // UTC, HH:MM:SSZ
    if (event == "PING") {
        std::string snr = "?";
        std::string_view rest = after_t;
        while (!rest.empty()) {
            const auto [tok, more] = splitFirst(rest);
            if (auto v = valueOf(tok, "snr"); !v.empty()) snr = std::string(v);
            rest = more;
        }
        return "  " + when + "PING, SNR " + snr + " dB";
    }
    if (event == "LOST") return "  " + when + "fell behind: " + std::string(after_t);
    const auto [from, after_from] = splitFirst(after_t);
    const auto [to, rest] = splitFirst(after_from);
    const std::string pair = std::string(from) + " -> " + std::string(to);
    if (event == "START") return "*** " + when + "session " + pair;
    if (event == "END") {
        // copied=<n> missed=<n> dur=<s> <reason>
        std::string copied, missed, dur;
        std::string_view r = rest;
        for (int i = 0; i < 3 && !r.empty(); ++i) {
            const auto [tok, more] = splitFirst(r);
            if (auto v = valueOf(tok, "copied"); !v.empty()) {
                copied = std::string(v);
            } else if (auto w = valueOf(tok, "missed"); !w.empty()) {
                missed = std::string(w);
            } else if (auto d = valueOf(tok, "dur"); !d.empty()) {
                dur = std::string(d);
            } else {
                break;
            }
            r = more;
        }
        std::string out = "*** " + when + "session " + pair + " ended: " + std::string(r);
        if (!copied.empty() && copied != "-") {
            out += " (" + copied + " frames copied, " + missed + " missed, " + dur + " s)";
        }
        return out;
    }
    if (event == "MSG") return "<" + pair + "> " + std::string(rest);
    if (event == "DATA") return "  " + when + pair + ": data block, " + std::string(rest) + " bytes";
    if (event == "FILE") {
        // receiving|incomplete heard=<n>/<m|?> holes=<n> size=<n> <name>
        // complete crc=<ok|fail> size=<n> <name>
        const auto [state, fields] = splitFirst(rest);
        std::string heard = "?", holes = "0", crc, size = "?";
        std::string_view r = fields;
        while (!r.empty()) {
            const auto [tok, more] = splitFirst(r);
            if (auto v = valueOf(tok, "heard"); !v.empty()) {
                heard = std::string(v);
            } else if (auto w = valueOf(tok, "holes"); !w.empty()) {
                holes = std::string(w);
            } else if (auto c = valueOf(tok, "crc"); !c.empty()) {
                crc = std::string(c);
            } else if (auto z = valueOf(tok, "size"); !z.empty()) {
                size = std::string(z);
                r = more;
                break;  // the name is the rest
            } else {
                break;
            }
            r = more;
        }
        const std::string head = "  " + when + pair + ": file " + std::string(r) + ", ";
        const std::string holes_text = holes == "0" ? "" : ", " + holes + (holes == "1" ? " hole" : " holes");
        if (state == "complete") {
            return head + size + " bytes, " +
                   (crc == "ok" ? "complete, CRC OK" : "complete, CRC FAIL (not the sender's file)");
        }
        if (state == "incomplete") {
            return head + "incomplete: " + heard + " bytes heard" + holes_text;
        }
        return head + heard + " bytes heard" + holes_text;
    }
    if (event == "SAVED") return "  " + when + pair + ": intercepted file saved as " + std::string(rest);
    if (event == "SAVEFAIL") return "  " + when + pair + ": intercepted file NOT saved: " + std::string(rest);
    if (event == "FRAME") {
        // <type> seq= bytes= mode= mod= rate= snr= cfo=
        const auto [type, fields] = splitFirst(rest);
        std::string mode, mod, rate, snr;
        std::string_view r = fields;
        while (!r.empty()) {
            const auto [tok, more] = splitFirst(r);
            if (auto v = valueOf(tok, "mode"); !v.empty()) mode = std::string(v);
            if (auto v = valueOf(tok, "mod"); !v.empty()) mod = std::string(v);
            if (auto v = valueOf(tok, "rate"); !v.empty()) rate = std::string(v);
            if (auto v = valueOf(tok, "snr"); !v.empty()) snr = std::string(v);
            r = more;
        }
        std::string out = "  " + when + std::string(type) + " " + pair;
        if (!mode.empty() && mode != "-") out += "  " + mode + " " + mod + " " + rate;
        if (!snr.empty() && snr != "-") out += "  SNR " + snr + " dB";
        return out;
    }
    return "  [monitor] " + std::string(body);
}

}  // namespace

Action translate(std::string_view typed, const std::string& mycall) {
    const std::string_view line = trim(typed);
    if (line.empty()) return {};
    if (line.front() != '/') {
        // A chat message. CR/LF cannot be in it (one typed line), and the TNC reads a command per
        // CR, so the text goes as-is.
        return commands({"SENDMSG " + std::string(line)});
    }
    const auto [verb_raw, rest] = splitFirst(line.substr(1));
    const std::string verb = upper(verb_raw);
    if (verb == "QUIT" || verb == "EXIT" || verb == "Q") {
        Action a;
        a.kind = Action::Kind::Quit;
        return a;
    }
    if (verb == "HELP" || verb == "H" || verb == "?") {
        Action a;
        a.kind = Action::Kind::Help;
        return a;
    }
    if (verb == "CONNECT" || verb == "C" || verb == "CALL") {
        const std::string call = upper(rest);
        if (const auto why = callRefusal(call); !why.empty()) return error("usage: /connect CALLSIGN (" + why + ")");
        if (mycall.empty() || upper(mycall) == "NOCALL") {
            return error("set your callsign first: /mycall CALLSIGN (or start with --callsign)");
        }
        return commands({"CONNECT " + mycall + " " + call});
    }
    if (verb == "DISCONNECT" || verb == "D" || verb == "BYE") return commands({"DISCONNECT"});
    if (verb == "ABORT") return commands({"ABORT"});
    if (verb == "LISTEN") {
        const std::string arg = upper(rest);
        if (arg != "ON" && arg != "OFF" && arg != "ASK") return error("usage: /listen on|off|ask");
        return commands({"LISTEN " + arg});
    }
    if (verb == "MONITOR") {
        const auto [sub, dir] = splitFirst(rest);
        if (upper(sub) == "SAVE") {
            // A directory keeps its case and spaces; OFF stops saving.
            if (trim(dir).empty()) return error("usage: /monitor save DIR|off");
            const std::string d(trim(dir));
            return commands({"MONITOR SAVE " + (upper(d) == "OFF" ? std::string("OFF") : d)});
        }
        const std::string arg = upper(rest);
        if (arg != "ON" && arg != "OFF") return error("usage: /monitor on|off|save DIR|save off");
        return commands({"MONITOR " + arg});
    }
    if (verb == "ACCEPT") return commands({"ACCEPT"});
    if (verb == "REJECT") return commands({"REJECT"});
    if (verb == "SEND" || verb == "SENDFILE" || verb == "FILE") {
        if (rest.empty()) return error("usage: /send PATH");
        std::string path(rest);
        // The TNC takes a quoted path as one argument (spaces allowed).
        if (path.front() != '"') path = "\"" + path + "\"";
        return commands({"SENDFILE " + path});
    }
    if (verb == "MYCALL") {
        const std::string call = upper(rest);
        if (const auto why = callRefusal(call); !why.empty()) return error("usage: /mycall CALLSIGN (" + why + ")");
        return commands({"MYCALL " + call});
    }
    if (verb == "STATUS" || verb == "STATS") return commands({"STATS"});
    if (verb == "RAW") {
        if (rest.empty()) return error("usage: /raw TNC-COMMAND");
        return commands({std::string(rest)});
    }
    return error("unknown command /" + std::string(verb_raw) + " (/help lists them)");
}

std::optional<std::string> format(std::string_view tnc_line, const std::string& mycall) {
    const std::string_view line = trim(tnc_line);
    if (line.empty()) return std::nullopt;
    // Protocol chatter for a host program, not for a person.
    if (line == "OK" || line == "IAMALIVE" || line == "PTT ON" || line == "PTT OFF" ||
        startsWith(line, "BUFFER ") || startsWith(line, "SN ")) {
        return std::nullopt;
    }
    if (startsWith(line, "MONITOR ")) return formatMonitor(line.substr(8));
    if (startsWith(line, "MSG RECEIVED ")) {
        const auto [from, text] = splitFirst(line.substr(13));
        return "<" + std::string(from) + "> " + std::string(text);
    }
    if (startsWith(line, "MSG QUEUED ")) return std::nullopt;  // the delivery receipt follows
    if (startsWith(line, "MSG DELIVERED ")) return std::string("  [delivered]");
    if (startsWith(line, "MSG FAILED ")) return std::string("  [NOT delivered - the session ended first]");
    if (startsWith(line, "CONNECTED ")) {
        const auto [src, rest] = splitFirst(line.substr(10));
        const auto [dst, bw] = splitFirst(rest);
        const std::string me = upper(mycall);
        const std::string peer = (upper(src) == me) ? std::string(dst) : std::string(src);
        return "*** Connected to " + peer + " - type to chat, /disconnect to end";
    }
    if (line == "DISCONNECTED") return std::string("*** Disconnected");
    if (line == "PENDING") return std::string("*** Incoming call...");
    if (startsWith(line, "INCOMING ")) {
        return "*** " + std::string(trim(line.substr(9))) + " is calling - /accept or /reject";
    }
    if (startsWith(line, "CANCELINCOMING ")) {
        return "*** " + std::string(trim(line.substr(15))) + " is no longer calling";
    }
    if (line == "CANCELPENDING") return std::nullopt;  // the call did not happen (or a PENDING follows)
    if (startsWith(line, "BITRATE ")) {
        // "BITRATE (0) 550 BPS" -> "[link: 550 bps]"
        const auto close = line.find(')');
        std::string_view rate = close == std::string_view::npos ? line.substr(8) : line.substr(close + 1);
        rate = trim(rate);
        if (rate.size() > 4 && rate.substr(rate.size() - 4) == " BPS") rate.remove_suffix(4);
        return "  [link: " + std::string(rate) + " bps]";
    }
    if (startsWith(line, "FILE QUEUED ")) {
        const auto [bytes, name] = splitFirst(line.substr(12));
        return "  [sending " + std::string(name) + ", " + std::string(bytes) + " bytes]";
    }
    if (startsWith(line, "FILE SENT ")) return "  [file delivered: " + std::string(line.substr(10)) + "]";
    if (startsWith(line, "FILE FAILED ")) return "  [file NOT delivered: " + std::string(line.substr(12)) + "]";
    if (startsWith(line, "FILE RECEIVED ")) {
        const auto [bytes, path] = splitFirst(line.substr(14));
        return "*** File received (" + std::string(bytes) + " bytes): " + std::string(path);
    }
    if (line == "WRONG") return std::string("  [the TNC refused that - not connected, or a bad argument]");
    return "  " + std::string(line);
}

std::string helpText() {
    return "Type a line and press Enter to send it to the station you are connected to.\n"
           "Commands:\n"
           "  /connect CALL     call a station\n"
           "  /disconnect       end the session\n"
           "  /listen on|off    answer calls or not (on at start)\n"
           "  /listen ask       ask before answering a call\n"
           "  /accept /reject   answer the call you are asked about\n"
           "  /monitor on|off   hear every station on the frequency, answer none, never transmit\n"
           "  /monitor save DIR|off  write intercepted files whose CRC matches to DIR\n"
           "  /send PATH        send a file\n"
           "  /mycall CALL      change your callsign\n"
           "  /status           link statistics\n"
           "  /abort            stop everything now (unkey)\n"
           "  /raw LINE         send any TNC command\n"
           "  /quit             leave ultra_tnc\n";
}

}  // namespace ultra::tnc::console
