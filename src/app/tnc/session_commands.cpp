// The session's commands: what each needs, and what it does (docs/design/app.md, The TNC).

#include <algorithm>
#include <array>
#include <utility>

#include "app/files.hpp"
#include "app/received_files.hpp"
#include "app/tnc/session.hpp"
#include "app/version.hpp"

namespace ultra::app::tnc {

namespace {

// A host waits some seconds for its answer: the station may be busy for less.
constexpr double kPatience = 4.0;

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

bool Session::abortWaits() const {
    return std::ranges::any_of(lines_.lines(), [](const HostLine& line) {
        const auto command = readCommand(line.text);
        return command && command->verb == Verb::Abort;
    });
}

// Whether `held` may wait longer: for the radio or an earlier change as long as they take, else a
// moment. Nothing does before an ABORT.
bool Session::busy(const Held& held) const {
    const bool connecting = station_.snapshot().power == Power::Connecting;
    const bool for_change = changes_.waits() && !held.begun;
    return !abortWaits() && (connecting || for_change || now_ < held.until);
}

void Session::carryOut() {
    while (held_.waits || readNext()) {
        Answer answer = run(held_.command);
        if (answer == Answer::Later && busy(held_)) return;
        // Settings already taken are made all the same.
        if (answer == Answer::Later)
            answer = held_.begun ? Answer::Ok : refused("station busy, not carried out");
        held_ = {};
        if (answer != Answer::Replied) replies_.say(answer == Answer::Ok ? "OK" : "WRONG");
    }
}

Session::Answer Session::refused(const std::string& why) {
    if (why == kStationBusy) return Answer::Later;
    note_("command refused: " + why);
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
        if (!station.call.snr_db) return refused("no station heard");
        replies_.say(snrLine(*station.call.snr_db));
    }
    return Answer::Replied;
}

Session::Answer Session::setCallsign(const std::string& callsign) {
    std::string error;
    const std::optional<wire::Callsign> named = stationNamed(callsign, error);
    if (!named) return refused(error);
    OperatorSettings wanted = changes_.settings();
    if (named != wire::makeCallsign(wanted.callsign)) wanted.callsign = callsignText(*named);
    return reconfigure(wanted);
}

Session::Answer Session::setBandwidth(const std::string& hz) {
    OperatorSettings wanted = changes_.settings();
    wanted.band = hz == "500" ? Band::Narrow : Band::Wide;
    const Answer answer = reconfigure(wanted);
    if (answer == Answer::Ok && wanted.band == Band::Wide) wide_ = hz;
    return answer;
}

// OK once a station runs on `wanted`, or only the callsign is missing for one; and at once where
// that must wait for the end of a call or the ID it owes, which is the old callsign's.
Session::Answer Session::reconfigure(const OperatorSettings& wanted) {
    if (held_.begun) return changed();
    if (wanted == changes_.settings()) {
        changes_.known();
        if (monitoring_.on() || wanted.callsign.empty()) return Answer::Ok;
        if (changes_.waits() && !idle()) return Answer::Ok;
        static_cast<void>(changes_.up());
    } else {
        if (inCall()) return refused("call in progress");
        if (monitoring_.on()) return refused(kOnlyListens);
        if (station_.snapshot().ident_owed && !wanted.ident_after_abort)
            return refused("station ID not sent");
        std::string error;
        if (!changes_.take(wanted, error)) return refused(error);
        if (!idle()) return Answer::Ok;
        changes_.update(true, false, now_);
    }
    held_.begun = true;
    return changed();
}

Session::Answer Session::changed() {
    if (changes_.waits()) return Answer::Later;
    const bool refused = changes_.refused();
    changes_.known();
    if (refused) return Answer::Wrong;
    const bool runs = station_.snapshot().power == Power::On;
    return runs || station_.settings().callsign.empty() ? Answer::Ok : Answer::Wrong;
}

// OK when the station runs on what the host was told it does.
Session::Answer Session::needStation() {
    if (changes_.settings().callsign.empty()) return refused("no callsign");
    if (changes_.refused()) return refused("the last settings were refused");
    if (monitoring_.on() || changes_.waits() || changes_.up()) return Answer::Ok;
    return refused("station off");
}

Session::Answer Session::listen(const std::string& how) {
    if (how != "OFF" || changes_.settings().callsign.empty())
        if (const Answer station = needStation(); station != Answer::Ok) return station;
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
    if (const Answer station = needStation(); station != Answer::Ok) return station;
    if (from != wire::makeCallsign(changes_.settings().callsign))
        return refused(command.words[0] + " is not this station's callsign");
    if (inCall()) return refused("call in progress");
    if (monitoring_.on()) return refused(kOnlyListens);
    // The last call may still close, or its bytes be on their way out of the queue.
    if (changes_.waits() || !outgoing_.clear() || station_.snapshot().call.phase != CallPhase::Idle)
        return Answer::Later;
    const std::string peer = callsignText(*to);
    if (!station_.call(peer, error)) return refused(error);
    call_ = {.number = station_.snapshot().call.number, .peer = peer, .placed = true};
    return Answer::Ok;
}

// What the host wrote before it goes first, once the call is up: endWhatIsDone() then hangs up.
Session::Answer Session::disconnect() {
    if (!inCall()) return refused("no call");
    call_.leaves = true;
    outgoing_.flush();
    if (call_.told) return Answer::Ok;
    std::string error;
    if (const std::optional<Offer> accepted = offers_.accepted())
        static_cast<void>(station_.refuseCall(*accepted, error));
    hang_up_due_ = true;
    return Answer::Ok;
}

// Whatever the station sends stops, also in a call that is no more the host's or never was.
Session::Answer Session::abort() {
    const StationSnapshot& now = station_.snapshot();
    if (!inCall() && now.call.phase == CallPhase::Idle && !now.call.answers && !now.transmitting)
        return refused("nothing to abort");
    std::string error;
    if (!call_.aborted && !station_.abort(error)) return refused(error);
    if (inCall()) call_.leaves = call_.aborted = true;
    aborted_ = true;
    ident_until_.reset();
    hang_up_due_ = false;
    return Answer::Ok;
}

Session::Answer Session::sendMessage(const std::string& text) {
    if (!call_.told || call_.leaves) return refused("no call");
    std::uint64_t id = 0;
    std::string error;
    if (!outgoing_.sendMessage(text, id, error)) return refused(error);
    replies_.say("MSG QUEUED " + std::to_string(id));
    return Answer::Replied;
}

Session::Answer Session::sendFile(const std::string& path) {
    if (!call_.told || call_.leaves) return refused("no call");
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
    if (inCall()) return refused("call in progress");
    const bool on = command.words[0] == "ON";
    if (monitoring_.on() == on) return Answer::Ok;
    if (!idle() || changes_.waits()) return Answer::Later;
    std::string error;
    if (on) return monitoring_.start(error) ? Answer::Ok : refused(error);
    listen_due_ = true;
    return monitoring_.stop(error) ? Answer::Ok : refused(error);
}

Session::Answer Session::saveWhatIsHeard(const std::string& folder) {
    std::string error;
    if (!folder.empty() && !takesFiles(pathOf(folder), error)) return refused(error);
    OperatorSettings wanted = changes_.settings();
    wanted.monitor_save = !folder.empty();
    if (!folder.empty()) wanted.monitor_folder = folder;
    if (!monitoring_.on()) return reconfigure(wanted);
    if (!station_.configure(wanted, error) || !monitoring_.takeSettings(error))
        return refused(error);
    return Answer::Ok;
}

}  // namespace ultra::app::tnc
