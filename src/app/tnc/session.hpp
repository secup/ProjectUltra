#pragma once

// The station as one host program sees it (docs/design/app.md, The TNC): the host's commands and
// bytes in, lines and bytes out, over the same StationController as every frontend. It knows no
// socket and reads no clock: `now` is its caller's, in seconds.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "app/event_feed.hpp"
#include "app/monitoring.hpp"
#include "app/operator_settings.hpp"
#include "app/station_controller.hpp"
#include "app/tnc/changes.hpp"
#include "app/tnc/command.hpp"
#include "app/tnc/kept_files.hpp"
#include "app/tnc/line_reader.hpp"
#include "app/tnc/monitor_lines.hpp"
#include "app/tnc/offers.hpp"
#include "app/tnc/outgoing.hpp"
#include "app/tnc/replies.hpp"
#include "app/tnc/telemetry.hpp"

namespace ultra::app::tnc {

// The operator's settings as a host needs them: a call stays open until one side ends it, and
// nobody is answered before the host says LISTEN.
OperatorSettings hostSettings(OperatorSettings settings);

class Session {
   public:
    // `received_to`: HostPlan's. Both others outlive this, and `note` takes what is the operator's
    // to know.
    Session(StationController& station, Monitoring& monitoring, std::filesystem::path received_to,
            Note note);

    // One host at a time. Without one the station answers nobody, and the call the last one left
    // is hung up.
    void hostCame(double now);
    void hostLeft();

    void command(std::span<const std::uint8_t> bytes) { lines_.take(bytes); }
    // Bytes for the other station; none are taken out of a call. At most dataRoom().
    void data(std::span<const std::uint8_t> bytes, double now);
    std::size_t dataRoom() const { return outgoing_.room(); }
    // Behind so many commands not carried out yet, no more are read.
    bool takesCommands() const { return lines_.waiting() < 100; }

    // After the station's own update() and the monitor's, as often.
    void update(double now);

    std::string takeReplies() { return replies_.take(); }
    std::vector<std::uint8_t> takeData() { return std::exchange(received_, {}); }
    // The calls told so far: the number of the one that takeData()'s bytes came in.
    std::uint64_t callsTold() const { return calls_told_; }

    // The program ends: a station that is off stays off.
    void stationEnds() { changes_.end(); }
    // No update() follows.
    void end() { files_.end(); }

   private:
    // Later: not known yet, or the station is busy for a moment. Replied: more than OK was said.
    enum class Answer : std::uint8_t { Ok, Wrong, Later, Replied };
    // The host's call, from CONNECT or PENDING to DISCONNECTED or CANCELPENDING.
    struct Call {
        std::uint32_t number = 0;  // the station's; 0: it has not said one yet
        std::string peer{};
        bool placed = false;
        bool pending = false;  // PENDING was said
        bool told = false;     // CONNECTED was said
        bool leaves = false;   // the host has ended it
        bool aborted = false;
        std::optional<double> done_since{};  // leaves, and all it wrote is confirmed
        bool hung_up = false;                // after that
        std::vector<std::uint64_t> early{};  // received before the host knew of the call
    };
    // The command being carried out: some wait for the station.
    struct Held {
        bool waits = false;
        Command command;
        double until = 0.0;
        bool begun = false;  // its new settings are taken
    };

    bool inCall() const { return call_.number != 0 || call_.pending; }
    bool idle() const;

    // session_commands.cpp
    void carryOut();
    bool readNext();
    bool abortWaits() const;
    Answer run(const Command& command);
    Answer ask(const Command& command);
    Answer setCallsign(const std::string& callsign);
    Answer setBandwidth(const std::string& hz);
    Answer reconfigure(const OperatorSettings& wanted);
    Answer changed();
    Answer needStation();
    bool busy(const Held& held) const;
    Answer listen(const std::string& how);
    Answer decide(bool accept);
    Answer connect(const Command& command);
    Answer disconnect();
    Answer abort();
    Answer sendMessage(const std::string& text);
    Answer sendFile(const std::string& path);
    Answer monitor(const Command& command);
    Answer saveWhatIsHeard(const std::string& folder);
    Answer refused(const std::string& why);

    // session.cpp
    void take(const Event& event);
    void connected(const Event& event);
    void tellConnected();
    void ended(const Event& event);
    void offerGone(const Offer& offer);
    // `ours`: in a call this host knows of.
    void received(std::uint64_t entry, bool ours);
    void lookAtAnswer();
    void lookAtIdent();
    void lookAtChanges();
    void finish();
    void endWhatIsDone();
    void hangUp();
    void applyListening();

    StationController& station_;
    Monitoring& monitoring_;
    Note note_;
    EventFeed::Reader events_;
    double now_ = 0.0;
    bool hosted_ = false;

    LineReader lines_;
    Replies replies_;
    Telemetry telemetry_{replies_};
    MonitorLines monitor_lines_;
    Held held_;
    std::vector<std::uint8_t> received_;

    // What the host calls the band: 2300 and 2750 are the same station.
    std::string bandwidth() const;
    std::string wide_ = "2300";
    session::Answering standing_ = session::Answering::Off;  // by the last LISTEN
    bool listen_due_ = false;                                // the station is not told yet
    bool aborted_ = false;               // what follows an abort is still to come
    std::optional<double> ident_until_;  // an abort's ID is awaited: nobody is answered before
    bool hang_up_due_ = false;           // likewise, that a call must end
    Offers offers_;
    Call call_;
    std::uint32_t last_call_ = 0;  // what it brought may be told a moment after its end
    std::uint64_t calls_told_ = 0;
    Outgoing outgoing_{station_, replies_};
    Changes changes_{station_, note_};
    KeptFiles files_;
};

}  // namespace ultra::app::tnc
