// The session's commands: what each needs, and what it does (docs/design/app.md, The TNC).

#include <array>
#include <filesystem>
#include <system_error>
#include <utility>

#include "app/files.hpp"
#include "app/tnc/session.hpp"
#include "app/version.hpp"

namespace ultra::app::tnc {

namespace {

// A host waits some seconds for its answer: the station may be busy for less.
constexpr double kPatience = 4.0;

// Whether a file can be made in `folder`: tried.
bool takesFiles(const std::filesystem::path& folder, std::string& error) {
    const std::filesystem::path trial = folder / "ultra-write-test";
    const Saved saved = saveWhole(trial, {}, Existing::Refuse, error);
    std::error_code ignored;
    if (saved == Saved::Yes) std::filesystem::remove(trial, ignored);
    return saved != Saved::Failed;
}

}  // namespace

// The next command to carry out; lines that hold none are answered here.
bool Session::readNext() {
    while (const std::optional<HostLine> line = lines_.next()) {
        std::optional<Command> command = line->too_long ? std::nullopt : readCommand(line->text);
        if (command) {
            held_ = {.waits = true, .command = std::move(*command), .until = now_ + kPatience};
            return true;
        }
        replies_.say("WRONG");
    }
    return false;
}

void Session::carryOut() {
    while (held_.waits || readNext()) {
        Answer answer = run(held_.command);
        const bool connecting = station_.snapshot().power == Power::Connecting;
        if (answer == Answer::Later && (connecting || now_ < held_.until)) return;
        if (answer == Answer::Later) answer = refused("the station did not take it in time");
        held_ = {};
        if (answer != Answer::Replied) replies_.say(answer == Answer::Ok ? "OK" : "WRONG");
    }
}

Session::Answer Session::refused(const std::string& why) {
    if (why == kStationBusy) return Answer::Later;
    note_("a command of the host's was refused: " + why);
    return Answer::Wrong;
}

Session::Answer Session::run(const Command& command) {
    switch (command.verb) {
        case Verb::MyCall:
            return setCallsign(command.words[0]);
        case Verb::Bandwidth:
            return setBandwidth(command.words[0]);
        case Verb::Listen:
            return listen(command.words[0]);
        case Verb::Accept:
        case Verb::Reject:
            return decide(command.verb == Verb::Accept);
        case Verb::Connect:
            return connect(command);
        case Verb::Disconnect:
            return disconnect();
        case Verb::Abort:
            return abort();
        case Verb::SendMessage:
            return sendMessage(command.rest);
        case Verb::SendFile:
            return sendFile(command.rest);
        case Verb::Monitor:
            return monitor(command);
        case Verb::Nothing:
            note_(command.notice);
            return Answer::Ok;
        default:
            return ask(command);
    }
}

// The questions.
Session::Answer Session::ask(const Command& command) {
    const StationSnapshot& station = station_.snapshot();
    if (command.verb == Verb::Version) {
        replies_.say("VERSION " + std::string(version()));
    } else if (command.verb == Verb::Buffer) {
        replies_.say("BUFFER " + std::to_string(outgoing_.backlog()));
    } else if (command.verb == Verb::Bitrate) {
        replies_.say(bitrateLine(station));
    } else if (command.verb == Verb::Stats) {
        replies_.say(statsLine(station, outgoing_.backlog()));
    } else {
        if (!station.call.snr_db) return refused("no station was heard yet");
        replies_.say(snrLine(*station.call.snr_db));
    }
    return Answer::Replied;
}

Session::Answer Session::setCallsign(const std::string& callsign) {
    std::string error;
    const std::optional<wire::Callsign> named = stationNamed(callsign, error);
    if (!named) return refused(error);
    OperatorSettings wanted = station_.settings();
    wanted.callsign = callsignText(*named);
    return reconfigure(wanted);
}

Session::Answer Session::setBandwidth(const std::string& hz) {
    OperatorSettings wanted = station_.settings();
    wanted.band = hz == "500" ? Band::Narrow : Band::Wide;
    const Answer answer = reconfigure(wanted);
    if (answer == Answer::Ok) bandwidth_ = hz;
    return answer;
}

// OK once a station runs on `wanted`, or only the callsign is missing for one: a radio on CAT may
// take its time to be reached.
Session::Answer Session::reconfigure(const OperatorSettings& wanted) {
    const auto power = [this] { return station_.snapshot().power; };
    if (power() == Power::Connecting) return Answer::Later;
    if (held_.begun) return power() == Power::On ? Answer::Ok : Answer::Wrong;
    if (inCall()) return refused("a call is up");
    if (monitoring_.on()) return refused(kOnlyListens);
    if (!idle()) return Answer::Later;
    if (wanted == station_.settings() && power() == Power::On) return Answer::Ok;
    std::string error;
    if (!station_.configure(wanted, error)) return refused(error);
    if (wanted.callsign.empty()) return Answer::Ok;
    if (power() == Power::Off && !station_.start(error)) return refused(error);
    held_.begun = true;
    listen_due_ = true;
    return power() == Power::Connecting ? Answer::Later : Answer::Ok;
}

Session::Answer Session::listen(const std::string& how) {
    if (station_.settings().callsign.empty()) return refused("no callsign is set");
    standing_ = how == "OFF"   ? session::Answering::Off
                : how == "ASK" ? session::Answering::Ask
                               : session::Answering::Automatic;
    listen_due_ = true;
    applyListening();
    return Answer::Ok;
}

Session::Answer Session::decide(bool accept) {
    const std::optional<Offer> offer = offers_.shown();
    std::string error;
    if (!offer) return refused("no call is offered");
    if (!(accept ? station_.acceptCall(*offer, error) : station_.refuseCall(*offer, error)))
        return refused(error);
    if (!accept) {
        offers_.reject();
        return Answer::Ok;
    }
    offers_.accept();
    call_.pending = true;
    replies_.say("OK");
    replies_.say("PENDING");
    return Answer::Replied;
}

Session::Answer Session::connect(const Command& command) {
    std::string error;
    const std::optional<wire::Callsign> from = stationNamed(command.words[0], error);
    const std::optional<wire::Callsign> to = stationNamed(command.words[1], error);
    if (!from || !to) return refused(error);
    if (from != wire::makeCallsign(station_.settings().callsign))
        return refused(command.words[0] + " is not this station's callsign");
    if (inCall()) return refused("a call is up");
    if (monitoring_.on()) return refused(kOnlyListens);
    // The last call may still close, or its bytes be on their way out of the queue.
    if (station_.snapshot().power == Power::Connecting || !outgoing_.clear() ||
        station_.snapshot().call.phase != CallPhase::Idle)
        return Answer::Later;
    const std::string peer = callsignText(*to);
    if (!station_.call(peer, error)) return refused(error);
    call_ = {.number = station_.snapshot().call.number, .peer = peer, .placed = true};
    return Answer::Ok;
}

// What the host wrote before it goes first, once the call is up: endWhatIsDone() then hangs up.
Session::Answer Session::disconnect() {
    if (!inCall()) return refused("no call is up");
    call_.leaves = true;
    outgoing_.flush();
    if (call_.told) return Answer::Ok;
    std::string error;
    if (const std::optional<Offer> accepted = offers_.accepted())
        static_cast<void>(station_.refuseCall(*accepted, error));
    hang_up_due_ = true;
    return Answer::Ok;
}

Session::Answer Session::abort() {
    if (!inCall()) return refused("no call is up");
    std::string error;
    if (!call_.aborted && !station_.abort(error)) return refused(error);
    call_.leaves = call_.aborted = aborted_ = true;
    return Answer::Ok;
}

Session::Answer Session::sendMessage(const std::string& text) {
    if (!call_.told || call_.leaves) return refused("a message goes only in a call");
    std::uint64_t id = 0;
    std::string error;
    if (!outgoing_.sendMessage(text, id, error)) return refused(error);
    replies_.say("MSG QUEUED " + std::to_string(id));
    return Answer::Replied;
}

Session::Answer Session::sendFile(const std::string& path) {
    if (!call_.told || call_.leaves) return refused("a file goes only in a call");
    std::string queued_as;
    std::string error;
    if (!outgoing_.sendFile(path, queued_as, error)) return refused(error);
    replies_.say("FILE QUEUED " + queued_as);
    return Answer::Replied;
}

Session::Answer Session::monitor(const Command& command) {
    if (command.words[0] == "SAVE") {
        const std::string folder = command.rest.substr(command.rest.find_first_not_of(" \t", 4));
        return saveWhatIsHeard(command.words == std::vector<std::string>{"SAVE", "OFF"} ? ""
                                                                                        : folder);
    }
    if (inCall()) return refused("a call is up");
    const bool on = command.words[0] == "ON";
    if (monitoring_.on() == on) return Answer::Ok;
    if (!idle() || station_.snapshot().power == Power::Connecting) return Answer::Later;
    std::string error;
    if (on) return monitoring_.start(error) ? Answer::Ok : refused(error);
    listen_due_ = true;
    return monitoring_.stop(error) ? Answer::Ok : refused(error);
}

Session::Answer Session::saveWhatIsHeard(const std::string& folder) {
    std::string error;
    if (!folder.empty() && !takesFiles(pathOf(folder), error)) return refused(error);
    OperatorSettings wanted = station_.settings();
    wanted.monitor_save = !folder.empty();
    if (!folder.empty()) wanted.monitor_folder = folder;
    if (!monitoring_.on()) return reconfigure(wanted);
    if (!station_.configure(wanted, error) || !monitoring_.takeSettings(error))
        return refused(error);
    return Answer::Ok;
}

}  // namespace ultra::app::tnc
