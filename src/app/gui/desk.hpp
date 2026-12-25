#pragma once

// The operator's desk: what the window's fields hold and what its buttons do, with no window, so
// that it is tested without one (docs/design/app.md, The window).

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "app/files.hpp"
#include "app/input_level.hpp"
#include "app/monitoring.hpp"
#include "app/spectrum.hpp"
#include "app/station_controller.hpp"

namespace ultra::app::gui {

// The settings on disk, or the defaults when there is no file yet; `error` when there is one that
// cannot be read, and the defaults with it.
OperatorSettings settingsAtStart(const std::filesystem::path& file, std::string& error);

class Desk {
   public:
    // `settings_file`: where every accepted change is kept, and beside it the callsigns the monitor
    // remembers; empty, nowhere.
    Desk(StationController& station, std::filesystem::path settings_file);

    // What the operator is typing.
    struct Form {
        std::string to;    // the station to call, and what is queued goes to
        std::string text;  // a message
        std::string file;  // a file's path
    };
    Form form;

    const StationController& station() const { return station_; }

    // The monitor in the station's place (Monitoring), and back. Refused, the window stays where it
    // is. A listening that stopped by itself leaves it in the monitor: toMonitor() listens again.
    void toMonitor();
    void toStation();
    // True once after listening or the station was refused because no sound device is chosen.
    bool takeSoundWanted() { return std::exchange(sound_wanted_, false); }
    bool inMonitor() const { return in_monitor_; }
    const Monitoring& monitoring() const { return monitoring_; }
    // The radio on CAT, as whoever has it now says: the station or the monitor.
    const std::optional<rig::RadioState>& radio() const {
        return in_monitor_ ? monitoring_.radio() : station_.snapshot().radio;
    }
    void clearHeard() { monitoring_.clearHeard(); }

    void turnOn();
    void turnOff();  // after its last transmission
    void abort();    // off the air at once
    void sendOwedIdent();
    void call();
    void hangUp();
    void callAnyway();  // without waiting for the frequency
    // The radio on CAT; `mode` by Hamlib's name, empty to leave it.
    void tune(std::int64_t frequency_hz, const std::string& mode);
    // Once the operator has said that the radio may transmit. False, and `error`, when none began.
    bool testRadio(const OperatorSettings& settings, std::string& error);
    void setAnswering(session::Answering answering);
    void accept(const std::string& caller);
    void refuseCaller(const std::string& caller);
    void setBand(Band band);
    // Clears the field it took from.
    void queueText();
    void queueFile();
    void remove(const std::vector<std::uint64_t>& ids);
    void removeQueued();  // every station's
    // Those of `ids` that were sent, delivered or not.
    void sendAgain(const std::vector<std::uint64_t>& ids);
    std::vector<std::uint64_t> sentOf(const std::vector<std::uint64_t>& ids) const;
    // What to ask before removing `ids`; empty when nothing is lost that a click cannot restore,
    // or only one queued entry.
    std::string questionBefore(const std::vector<std::uint64_t>& ids) const;
    // False when they are refused, `error` saying why. The reason goes to the caller, not to
    // refusal(): the settings form shows it itself.
    bool apply(const OperatorSettings& settings, std::string& error);

    // What the next call to the form's station takes, in words; empty: nothing.
    std::string queuedForCall() const;
    // How long that should take; empty with nothing queued for it.
    std::string timeForCall() const;

    // The last command's refusal, until one is accepted or it is dismissed.
    const std::string& refusal() const { return refusal_; }
    void refuse(const std::string& why) { refusal_ = why; }
    void dismiss() { refusal_.clear(); }
    // What is wrong with the radio on CAT, until it is dismissed or something else is.
    std::string radioTrouble() const;
    void dismissTrouble();

    // The operator closed the window: the station stops first, and closing again stops it at once.
    void close();
    bool closing() const { return closing_; }
    // Not while the radio may be transmitting: only radioIsReleased(), the operator's word, ends
    // that, and closing once more does not.
    bool closed() const;
    void radioIsReleased() { station_.radioIsReleased(); }

    // The station, and what it heard since.
    void update();
    // Whether a sound card is open: the station's, or the monitor's.
    bool hears() const { return monitoring_.on() || station_.snapshot().power != Power::Off; }
    const ReceivedConstellation& constellation() const {
        return in_monitor_ ? monitoring_.constellation() : station_.constellation();
    }
    // The station's call; in the monitor the one on the air between others, of which only the speed
    // is given.
    CallStatus callStatus() const;
    const Spectrum& spectrum() const { return spectrum_; }
    const InputLevel& level() const { return level_; }

   private:
    bool took(bool accepted, const std::string& error);
    void keepSettings();

    StationController& station_;
    std::filesystem::path settings_file_;
    Monitoring monitoring_;
    bool in_monitor_ = false;
    bool sound_wanted_ = false;
    Spectrum spectrum_;
    InputLevel level_;
    std::string refusal_;
    std::string dismissed_;  // the radio's trouble that the operator has read
    bool closing_ = false;
};

}  // namespace ultra::app::gui
