#include "app/tnc/telemetry.hpp"

#include <algorithm>
#include <cmath>

#include "app/words.hpp"
#include "base/rung.hpp"

namespace ultra::app::tnc {

namespace {

constexpr double kAliveEvery = 60.0;
constexpr double kBacklogAtMostEvery = 0.5;
constexpr double kBacklogAtLeastEvery = 20.0;  // while any waits, for a host that times it

}  // namespace

std::string snrLine(double snr_db) {
    return "SN " + numberText(snr_db, 1);
}

std::string bitrateLine(const StationSnapshot& station) {
    return "BITRATE (0) " + numberText(station.speed.rung_bps.value_or(0.0), 0) + " BPS";
}

std::string statsLine(const StationSnapshot& station, std::size_t backlog) {
    const CallStatus& call = station.call;
    const Rung* const rung =
        call.phase == CallPhase::Connected && call.rung ? rungOfCode(*call.rung) : nullptr;
    std::string modulation = rung != nullptr ? modulationText(rung->modulation) : "none";
    std::ranges::replace(modulation, ' ', '-');
    const double bps = rung != nullptr ? station.speed.rung_bps.value_or(0.0) : 0.0;
    return "STATS frames_sent=none frames_recv=none retx=none timeouts=none failed=none "
           "out_of_order=none rate=" +
           (rung != nullptr ? rateText(rung->rate) : "none") + " mod=" + modulation + " mode=" +
           (rung == nullptr ? "none"
            : isOfdm(*rung) ? "OFDM"
                            : "ROBUST") +
           " snr=" + (call.snr_db ? numberText(*call.snr_db, 1) : "none") +
           " snr_source=" + (call.snr_db ? "last_frame" : "none") + " bps=" + numberText(bps, 0) +
           " backlog=" + std::to_string(backlog);
}

void Telemetry::begin(double now) {
    alive_at_ = now;
    backlog_ = 0;
    backlog_at_ = now;
    snr_.clear();
    bitrate_.clear();
    busy_ = false;
}

void Telemetry::backlog(std::size_t bytes, double now) {
    const bool edge = (bytes == 0) != (backlog_ == 0);
    const double waited = now - backlog_at_;
    const bool due = bytes != backlog_ ? waited >= kBacklogAtMostEvery
                                       : bytes != 0 && waited >= kBacklogAtLeastEvery;
    if (!edge && !due) return;
    backlog_ = bytes;
    backlog_at_ = now;
    replies_.say("BUFFER " + std::to_string(bytes));
}

void Telemetry::changed(std::string& told, const std::string& line) {
    if (told == line) return;
    told = line;
    replies_.say(line);
}

void Telemetry::look(const StationSnapshot& station, double now) {
    if (now - alive_at_ >= kAliveEvery) {
        alive_at_ = now;
        replies_.say("IAMALIVE");
    }
    if (station.call.phase == CallPhase::Connected) {
        if (station.call.snr_db) changed(snr_, snrLine(*station.call.snr_db));
        if (station.speed.rung_bps) changed(bitrate_, bitrateLine(station));
    } else {
        snr_.clear();
        bitrate_.clear();
    }
    // A station that does not listen first cannot say.
    const bool busy = station.frequency && station.frequency->reading.use == rx::ChannelUse::Busy;
    if (busy != busy_) replies_.say(busy ? "BUSY ON" : "BUSY OFF");
    busy_ = busy;
}

}  // namespace ultra::app::tnc
