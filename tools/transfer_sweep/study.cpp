#include "transfer_sweep/study.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <iterator>
#include <optional>

#include "fec/rs16.hpp"
#include "phy/robust_family.hpp"
#include "rx/data_shape.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sweep_common/outcomes.hpp"
#include "sweep_common/stations.hpp"
#include "tx/control_tx.hpp"

namespace ultra::sweep {

namespace {

using Kind = engine::StationEventKind;
using Event = engine::StationEvent;
using session::ControlJob;

bool decoded(const Event& event) {
    return event.kind == Kind::FrameHeard && event.frame_kind == rx::RxEventKind::FrameDecoded;
}

// The index of the first event at or after `from` that `match` accepts; none if no event does.
template <typename Match>
std::optional<std::size_t> firstFrom(const StationRun& station, std::size_t from,
                                     const Match& match) {
    for (std::size_t i = from; i < station.events.size(); ++i)
        if (match(station.events[i])) return i;
    return std::nullopt;
}

template <typename Match>
std::optional<std::size_t> first(const StationRun& station, const Match& match) {
    return firstFrom(station, 0, match);
}

int count(const StationRun& station, ControlJob control) {
    return static_cast<int>(std::ranges::count_if(station.events, [control](const Event& event) {
        return event.kind == Kind::ControlSent && event.control == control;
    }));
}

double airS(const StationRun& station, std::size_t event) {
    return airSeconds(station.events[event].at, station.clock_ppm);
}

// A link key-down: a FrameSent with no ControlSent for the same key-down (same end on the air).
bool linkKeyDown(const StationRun& station, std::size_t i) {
    const Event& event = station.events[i];
    if (event.kind != Kind::FrameSent) return false;
    return std::ranges::none_of(station.events, [&event](const Event& other) {
        return other.kind == Kind::ControlSent && other.at == event.at;
    });
}

// A data frame found: a robust rung's data shape, or any OFDM frame (descriptors are their own
// kinds).
bool dataFrame(const Event& event) {
    if (event.kind != Kind::FrameHeard) return false;
    if (event.frame_kind != rx::RxEventKind::FrameDecoded &&
        event.frame_kind != rx::RxEventKind::FrameFailed)
        return false;
    return !phy::robustModemRow(event.modulation) || event.code.info_bits == rx::kDataInfoBits;
}

std::size_t airBitsOf(wire::ControlCode code) {
    const std::optional<fec::CodeSpec> spec = tx::shortCallCode(code);
    return spec ? spec->air_bits : 0;
}

// The code a station's first `control` key-down went at; none if it never keyed one.
std::optional<fec::CodeSpec> sentCode(const StationRun& station, ControlJob control) {
    for (const Event& event : station.events)
        if (event.kind == Kind::ControlSent && event.control == control)
            return event.short_code ? tx::shortCallCode(*event.short_code) : std::nullopt;
    return std::nullopt;
}

// The bit information of the last decoded `code` frame before the station's first `control`.
std::optional<double> readingBefore(const StationRun& station, const fec::CodeSpec& code,
                                    ControlJob control) {
    std::optional<double> reading;
    for (const Event& event : station.events) {
        if (event.kind == Kind::ControlSent && event.control == control) return reading;
        if (decoded(event) && event.code == code) reading = event.evidence.bit_information;
    }
    return std::nullopt;
}

// The first decoded frame at `code`, naming the next frame's code or not.
const Event* decodedAt(const StationRun& station, const fec::CodeSpec& code, bool naming) {
    const auto found = first(station, [&code, naming](const Event& event) {
        return decoded(event) && event.code == code && event.named.has_value() == naming;
    });
    return found ? &station.events[*found] : nullptr;
}

// Frame 3 and frame 4 of the caller's short exchange, each when it went out.
void addShortFrames(const StationRun& caller, const StationRun& callee, StudyCall& out) {
    // The caller's decoded answer names frame 3's code; frame 4's was named from its reading.
    const Event* answer = decodedAt(caller, fec::kAnswerSignatureCode, true);
    const std::optional<fec::CodeSpec> code3 = sentCode(caller, ControlJob::ShortConnect);
    // The callee named frame 3's code from the call signature it answered.
    const std::optional<double> call_reading =
        readingBefore(callee, fec::kCallSignatureCode, ControlJob::AnswerSignature);
    if (answer == nullptr || !answer->named || !code3 || !call_reading) return;
    const Event* heard3 = decodedAt(callee, *code3, true);
    out.frame3 = NamedFrame{.reading = *call_reading,
                            .named_air_bits = airBitsOf(*answer->named),
                            .sent_air_bits = code3->air_bits,
                            .decoded = heard3 != nullptr};
    const std::optional<fec::CodeSpec> code4 = sentCode(callee, ControlJob::ShortConnectAck);
    if (heard3 == nullptr || !heard3->named || !code4) return;
    out.frame4 = NamedFrame{.reading = answer->evidence.bit_information,
                            .named_air_bits = airBitsOf(*heard3->named),
                            .sent_air_bits = code4->air_bits,
                            .decoded = decodedAt(caller, *code4, false) != nullptr};
}

// The first burst: every data frame the callee found from its Connected to its first ACK.
void addFirstBurst(const StationRun& callee, std::size_t connected, StudyCall& out) {
    std::size_t found = 0;
    bool all = true;
    for (std::size_t i = connected + 1; i < callee.events.size() && !linkKeyDown(callee, i); ++i) {
        if (!dataFrame(callee.events[i])) continue;
        ++found;
        all = all && decoded(callee.events[i]);
    }
    if (found == 0) return;
    out.burst1_rung = callee.events[connected].data_rung;
    out.burst1_named = callee.events[connected].short_call;
    out.burst1_decoded = all;
}

std::size_t copiesOf(const StationRun& station, std::span<const std::uint8_t> file) {
    return static_cast<std::size_t>(std::ranges::count_if(
        station.taken, [&file](const auto& taken) { return std::ranges::equal(taken, file); }));
}

std::optional<std::size_t> connectedTo(const StationRun& station, wire::StationHash peer) {
    return first(station, [peer](const Event& event) {
        return event.kind == Kind::Connected && event.peer == peer;
    });
}

bool sameSetup(const Event& one, const Event& other) {
    return one.seq == other.seq && one.data_rung == other.data_rung &&
           one.short_code == other.short_code;
}

// The callee's proof of the caller in this call, at or before its first link key-down after
// `connected` (its time on the air: the key-down's report comes after it ends). The call's span at
// the callee runs between the Disconnecteds around `connected`: a full Connect proves the caller
// before Connected, a short call's Ident after.
bool identifiedBeforeAck(const StationRun& callee, std::size_t connected,
                         wire::StationHash caller) {
    std::size_t start = 0;
    for (std::size_t i = 0; i < connected; ++i)
        if (callee.events[i].kind == Kind::Disconnected) start = i + 1;
    const std::size_t end = firstFrom(callee, connected, [](const Event& event) {
                                return event.kind == Kind::Disconnected;
                            }).value_or(callee.events.size());
    std::optional<SampleTime> ack;
    for (std::size_t i = connected + 1; !ack && i < end; ++i)
        if (linkKeyDown(callee, i)) ack = callee.events[i].at;
    for (std::size_t i = start; i < end; ++i) {
        const Event& event = callee.events[i];
        if (event.kind == Kind::PeerIdentified && event.peer == caller &&
            (!ack || event.at <= *ack))
            return true;
    }
    return false;
}

// The call's connection: both ends' setups, who connected to the caller, the callee's proof of it.
void addConnection(std::span<const StationRun> stations, const SceneCall& call, StudyCall& out) {
    const StationRun& caller = stations[call.caller];
    const StationRun& callee = stations[call.callee];
    const auto caller_up = connectedTo(caller, callee.hash);
    const auto callee_up = connectedTo(callee, caller.hash);
    out.short_done = caller_up && caller.events[*caller_up].short_call;
    out.same_setup =
        caller_up && callee_up && sameSetup(caller.events[*caller_up], callee.events[*callee_up]);
    bool others_connected = false;
    for (std::size_t s = 0; s < stations.size(); ++s)
        if (s != call.caller && s != call.callee)
            others_connected = others_connected || connectedTo(stations[s], caller.hash);
    out.reached_intended = callee_up && !others_connected;
    if (!callee_up) return;
    out.caller_identified = identifiedBeforeAck(callee, *callee_up, caller.hash);
    addFirstBurst(callee, *callee_up, out);
}

// The station's first Disconnected from event `from` on, within kIdleWithinS of `sent_s`.
bool hungUpBy(const StationRun& station, std::size_t from, double sent_s) {
    const auto down = firstFrom(
        station, from, [](const Event& event) { return event.kind == Kind::Disconnected; });
    return down && airS(station, *down) <= sent_s + kIdleWithinS;
}

// The callee's FileReceived for its copy of `file`: its k-th is its k-th file taken.
std::optional<std::size_t> receivedEvent(const StationRun& callee,
                                         std::span<const std::uint8_t> file) {
    const auto taken = std::ranges::find_if(
        callee.taken, [&file](const auto& bytes) { return std::ranges::equal(bytes, file); });
    if (taken == callee.taken.end()) return std::nullopt;
    auto index = std::distance(callee.taken.begin(), taken);
    for (std::size_t i = 0; i < callee.events.size(); ++i)
        if (callee.events[i].kind == Kind::FileReceived && index-- == 0) return i;
    return std::nullopt;
}

// The file, by its bytes: who took it, and the caller's FileSent against the callee's copy.
void addFiles(std::span<const StationRun> stations, const SceneCall& call,
              std::span<const std::uint8_t> file, StudyCall& out) {
    const StationRun& caller = stations[call.caller];
    const StationRun& callee = stations[call.callee];
    out.delivered_once = copiesOf(callee, file) == 1;
    for (std::size_t s = 0; s < stations.size(); ++s)
        if (s != call.callee) out.unintended_bytes += copiesOf(stations[s], file) * file.size();
    const auto received = receivedEvent(callee, file);
    const auto sent =
        first(caller, [](const Event& event) { return event.kind == Kind::FileSent; });
    if (!sent) return;
    out.false_filesent = copiesOf(callee, file) == 0;
    if (!received) return;
    const double sent_s = airS(caller, *sent);
    out.early_filesent = sent_s < airS(callee, *received);
    out.idle_60s = hungUpBy(caller, *sent, sent_s) && hungUpBy(callee, *received, sent_s);
    out.delivered = out.same_setup && out.caller_identified && out.reached_intended &&
                    out.delivered_once && !out.early_filesent && out.idle_60s &&
                    out.unintended_bytes == 0;
    if (out.delivered) out.time_s = sent_s;
}

}  // namespace

StudyCall studyCall(std::span<const StationRun> stations, const SceneCall& call,
                    std::span<const std::uint8_t> file) {
    const StationRun& caller = stations[call.caller];
    StudyCall out;
    out.airtime_caller_s = caller.played_s;
    out.airtime_callee_s = stations[call.callee].played_s;
    const int connects = count(caller, ControlJob::Connect);
    out.retries = std::max(0, connects + count(caller, ControlJob::CallSignature) - 1);
    out.ident_rekeys = std::max(0, count(caller, ControlJob::Ident) - 1);
    out.fallback = caller.short_attempts > 0 && connects > 0;
    addShortFrames(caller, stations[call.callee], out);
    addConnection(stations, call, out);
    addFiles(stations, call, file, out);  // last: its verdict reads the checks above
    return out;
}

StudyFile::StudyFile(const std::string& path) : run_(runId()) {
    if (!path.empty()) failed_ = openAppend(path, kStudyHeader, file_);
}

namespace {

std::string number(std::optional<double> value, const char* format) {
    if (!value) return "";
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), format, *value);
    return text.data();
}

std::string frameColumns(const std::optional<NamedFrame>& frame) {
    if (!frame) return ",,,";
    std::array<char, 64> text{};
    std::snprintf(text.data(), text.size(), "%.6f,%zu,%zu,%d", frame->reading,
                  frame->named_air_bits, frame->sent_air_bits, frame->decoded ? 1 : 0);
    return text.data();
}

}  // namespace

void StudyFile::write(const StudyCell& cell, std::uint64_t seed, std::span<const StudyCall> calls) {
    if (!file_.is_open() || failed_) return;
    std::array<char, 1024> line{};
    for (std::size_t k = 0; k < calls.size(); ++k) {
        const StudyCall& c = calls[k];
        const std::string burst_rung =
            c.burst1_rung ? std::to_string(static_cast<unsigned>(c.burst1_rung->value)) : "";
        const std::string burst =
            c.burst1_rung
                ? (std::string(c.burst1_named ? "1" : "0") + "," + (c.burst1_decoded ? "1" : "0"))
                : ",";
        const int length = std::snprintf(
            line.data(), line.size(),
            "%s,%zu,%s,%s,%s,%s,%s,%s,%d,%d,%s,%llu,%zu,%d,%s,%d,%d,%d,%d,%d,%d,%d,%d,%zu,%d,%d,%d,"
            "%.3f,%.3f,%s,%s,%s,%s\n",
            run_.c_str(), cell.file_bytes, cell.cell.c_str(), cell.channel.c_str(),
            cell.snr_db.c_str(), cell.dial_hz.c_str(), cell.clock_ppm.c_str(),
            cell.vox ? "vox" : "ptt", cell.caller_short, cell.callee_short,
            contentionName(cell.contention), static_cast<unsigned long long>(seed), k,
            c.delivered ? 1 : 0, number(c.time_s, "%.3f").c_str(), c.fallback ? 1 : 0,
            c.short_done ? 1 : 0, c.same_setup ? 1 : 0, c.caller_identified ? 1 : 0,
            c.reached_intended ? 1 : 0, c.delivered_once ? 1 : 0, c.early_filesent ? 1 : 0,
            c.idle_60s ? 1 : 0, c.unintended_bytes, c.false_filesent ? 1 : 0, c.ident_rekeys,
            c.retries, c.airtime_caller_s, c.airtime_callee_s, frameColumns(c.frame3).c_str(),
            frameColumns(c.frame4).c_str(), burst_rung.c_str(), burst.c_str());
        if (length < 0 || static_cast<std::size_t>(length) >= line.size()) {
            failed_ = true;  // a line the buffer cannot hold is refused, never cut
            return;
        }
        file_.write(line.data(), length);
    }
    file_.flush();
    failed_ = !file_;
}

void StudyFile::close() {
    if (!file_.is_open()) return;
    file_.flush();
    file_.close();
    failed_ = failed_ || file_.fail();
}

}  // namespace ultra::sweep
