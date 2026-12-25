#include "app/monitor_words.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <variant>

#include "app/contact_log.hpp"
#include "app/words.hpp"

namespace ultra::app {

namespace {

// A line of the heard list, its time and stations beside it.
constexpr std::size_t kShownBytes = 200;

std::string controlText(const wire::FrameBody& body) {
    if (std::holds_alternative<wire::Connect>(body) ||
        std::holds_alternative<wire::ShortConnect>(body))
        return "calls";
    if (std::holds_alternative<wire::ConnectAck>(body) ||
        std::holds_alternative<wire::ShortConnectAck>(body))
        return "answers";
    if (std::holds_alternative<wire::ConnectNak>(body)) return "refuses the call";
    if (std::holds_alternative<wire::Disconnect>(body)) return "ends the call";
    if (std::holds_alternative<wire::ModeChange>(body)) return "changes speed";
    if (const auto* over = std::get_if<wire::TurnOver>(&body))
        return over->word == wire::TurnWord::Grant ? "gives the turn" : "has nothing to send";
    if (const auto* ident = std::get_if<wire::Ident>(&body))
        return "identifies as " + callsignText(ident->station) +
               (ident->peer ? " to " + callsignText(*ident->peer) : std::string());
    return "control frame";
}

std::string endText(monitor::CallEnd how) {
    switch (how) {
        case monitor::CallEnd::Disconnected:
            return "ended by its Disconnect";
        case monitor::CallEnd::Closed:
            return "closed by the receiving station";
        case monitor::CallEnd::Refused:
            return "refused";
        case monitor::CallEnd::Lost:
            return "nothing more heard";
    }
    return "?";
}

std::string itemText(const monitor::ItemRead& read) {
    const link::DeliveredItem& item = read.item;
    const std::string shown = summaryText(item.metadata, item.bytes, kShownBytes);
    if (!read.described) return sizeText(item.bytes.size()) + ", name and type not heard";
    if (item.metadata.type == link::ContentType::Message) return "message: " + shown;
    return "file " + shown + ", " + sizeText(item.bytes.size());
}

std::string unreadText(SampleTime samples, const std::optional<rx::HeardSignal>& signal) {
    const std::string text =
        "on the air for " + numberText(secondsFromSamples(samples), 0) + " s, not readable";
    return signal ? text + ": " + signalText(*signal) : text;
}

}  // namespace

std::string whatText(const monitor::Heard& heard) {
    struct Words {
        bool proven;

        std::string operator()(const monitor::ControlHeard& w) const {
            return controlText(w.frame.body) + (proven ? "" : " (not confirmed)");
        }
        std::string operator()(const monitor::BurstHeard& w) const {
            return "burst of " + std::to_string(w.members) + ", " + rungText(w.rung);
        }
        std::string operator()(const monitor::DataHeard& w) const {
            return "frame " + std::to_string(w.header.seq) + (w.again ? " again" : "") + ", " +
                   std::to_string(w.bytes) + " bytes" + (!w.rung ? ", read later" : "");
        }
        std::string operator()(const monitor::Unread& w) const {
            return w.rung ? "frame not readable" : "transmission not readable";
        }
        std::string operator()(const monitor::AckHeard& w) const {
            return w.word.type == wire::AckType::Close ? "closes the call" : "acknowledges";
        }
        std::string operator()(const monitor::ItemRead& w) const { return itemText(w); }
        std::string operator()(const monitor::ItemDescribed& w) const {
            const link::ItemMetadata& what = w.what.metadata;
            if (what.type == link::ContentType::Message) return "that was a message";
            return "that was the file " + summaryText(what, {}, kShownBytes);
        }
        std::string operator()(const monitor::NotReadable& w) const {
            return unreadText(w.samples, w.signal);
        }
        std::string operator()(const monitor::CallEnded& w) const {
            return "call " + endText(w.how);
        }
        std::string operator()(const monitor::CallResumed&) const { return "call goes on"; }
    };
    return std::visit(Words{heard.proven}, heard.what);
}

std::string howEnded(const monitor::CallRecord& call) {
    if (!call.end) return "In progress";
    switch (*call.end) {
        case monitor::CallEnd::Disconnected:
            return "Disconnected";
        case monitor::CallEnd::Closed:
            return "Closed by the receiving station";
        case monitor::CallEnd::Refused:
            return "Declined";
        case monitor::CallEnd::Lost:
            return "Signal lost";
    }
    return "?";
}

std::string howText(const monitor::CallRecord& call) {
    return howEnded(call) + ", " + std::to_string(call.frames_read) + " frames received, " +
           std::to_string(call.frames_missed) + " missed";
}

std::string stationText(wire::StationHash station, std::span<const wire::Callsign> names) {
    if (station == wire::kEveryStation) return "all";
    const auto name = std::ranges::find(names, station, wire::hashCallsign);
    if (name != names.end()) return callsignText(*name);
    std::array<char, 8> hash{};
    std::snprintf(hash.data(), hash.size(), "#%06X", static_cast<unsigned>(station.value));
    return hash.data();
}

std::string markedText(const HeardList& heard, wire::StationHash station) {
    const std::string text = stationText(station, heard.names());
    const bool named = station != wire::kEveryStation && !text.starts_with('#');
    return named && heard.remembered(station) ? text + " (remembered)" : text;
}

std::string heardText(const monitor::Heard& heard, std::span<const wire::Callsign> names) {
    std::string what = whatText(heard);
    if (heard.from == wire::kNoStation) return what;
    return stationText(heard.from, names) + " to " + stationText(heard.to, names) + ": " + what;
}

std::string airText(const monitor::OnAir& air) {
    if (air.reading) return "Receiving";
    if (air.unread_for != 0)
        return "Unreadable Signal, " + numberText(secondsFromSamples(air.unread_for), 0) + " s";
    return channelText(air.channel);
}

std::string callText(const monitor::CallRecord& call, std::span<const wire::Callsign> names) {
    const auto end = [names](const std::optional<wire::Callsign>& sign, wire::StationHash station) {
        return sign ? callsignText(*sign) : stationText(station, names);
    };
    return end(call.caller_sign, call.caller) + " to " + end(call.callee_sign, call.callee) + ": " +
           howText(call);
}

std::string streamText(const monitor::StreamRecord& stream, std::span<const wire::Callsign> names) {
    std::string text =
        "From " + stationText(stream.from, names) + ": " + std::to_string(stream.held);
    if (stream.total) text += " of " + std::to_string(*stream.total);
    text += " bytes received";
    if (stream.total)
        text += " (" + std::to_string(100 * std::min(stream.held, *stream.total) / *stream.total) +
                " %)";
    if (stream.holes != 0)
        text += ", " + std::to_string(stream.holes) + (stream.holes == 1 ? " gap" : " gaps");
    return text + ", " + std::to_string(stream.items) + (stream.items == 1 ? " item" : " items") +
           " complete";
}

}  // namespace ultra::app
