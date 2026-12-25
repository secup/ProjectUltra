#include "app/heard_log.hpp"

#include <cmath>
#include <optional>
#include <string_view>

#include "app/contact_log.hpp"
#include "app/monitor_words.hpp"
#include "app/words.hpp"

namespace ultra::app {

namespace {

// Both ends by name, a name only remembered marked as that.
std::string betweenText(const HeardList& heard, wire::StationHash from, wire::StationHash to) {
    return markedText(heard, from) + " to " + markedText(heard, to);
}

std::string readingsText(double snr_db, double cfo_hz) {
    std::string text;
    if (std::isfinite(snr_db)) text += ", SNR " + numberText(snr_db, 1) + " dB";
    if (std::isfinite(cfo_hz)) text += ", " + numberText(cfo_hz, 1, true) + " Hz off";
    return text;
}

std::string lineText(const HeardList& heard, const HeardList::Line& line) {
    std::string text = dateText(line.at) + "  ";
    if (line.heard.from != wire::kNoStation)
        text += betweenText(heard, line.heard.from, line.heard.to) + ": ";
    text += whatText(line.heard) + readingsText(line.heard.snr_db, line.heard.cfo_hz);
    if (!line.saved.empty()) text += ", " + line.saved;
    return text + "\n";
}

// An end of a call, by the callsign its own frames proved.
std::string endOf(const HeardList& heard, const std::optional<wire::Callsign>& sign,
                  wire::StationHash station) {
    return sign ? callsignText(*sign) : markedText(heard, station);
}

std::string callLines(const HeardList& heard, const HeardList::Call& call) {
    const monitor::CallRecord& record = call.record;
    std::string text = dateText(call.first) + " to " + clockText(call.last) + "  " +
                       endOf(heard, record.caller_sign, record.caller) + " to " +
                       endOf(heard, record.callee_sign, record.callee) + ": " + howText(record) +
                       "\n";
    for (const monitor::StreamRecord& stream : record.streams)
        text += "    " + streamText(stream, heard.names()) + "\n";
    return text;
}

std::string stationLine(const HeardList& heard, const HeardList::Station& station) {
    std::string text = markedText(heard, station.hash) + ": last heard " + dateText(station.last);
    if (std::isfinite(station.best_snr_db))
        text += ", best SNR " + numberText(station.best_snr_db, 1) + " dB";
    if (station.rung) text += ", " + rungText(*station.rung);
    return text + "\n";
}

}  // namespace

std::string heardLog(const HeardList& heard) {
    std::string text = "Monitor Log (UTC)\n\n";
    for (const HeardList::Line& line : heard.lines())
        text += lineText(heard, line);
    text += "\nCalls\n\n";
    for (const HeardList::Call& call : heard.calls())
        text += callLines(heard, call);
    text += "\nStations\n\n";
    for (const HeardList::Station& station : heard.stations())
        text += stationLine(heard, station);
    return text;
}

}  // namespace ultra::app
