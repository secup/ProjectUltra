#pragma once

// The operator's station as one that only listens (docs/design/monitor.md): the switch from the
// station to the monitor and back, what was heard, and the files it leaves. For the window, a
// host's commands and a command line alike, from one frontend thread.

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "app/card.hpp"
#include "app/heard_audio.hpp"
#include "app/heard_list.hpp"
#include "app/listener.hpp"
#include "app/names_file.hpp"
#include "app/radio_reader.hpp"
#include "app/received_constellation.hpp"
#include "app/received_files.hpp"
#include "app/station_controller.hpp"
#include "wire/station.hpp"

namespace ultra::app {

class Monitoring {
   public:
    // Listens on the card `station`, which outlives this, is set to hear with. `names_file`: the
    // callsigns remembered; empty: remembered only while it listens.
    Monitoring(StationController& station, Machine machine, std::filesystem::path names_file);
    ~Monitoring();  // stops at once; the station stays off
    Monitoring(const Monitoring&) = delete;
    Monitoring& operator=(const Monitoring&) = delete;

    // The station stands aside, and the card only listens. False, and `error`, when the station
    // cannot now (StationController::standAside) or the settings do not allow it (planMonitor): the
    // station is then as it was. So it is when the card does not open, unless it does not open for
    // the station any more either: that is then off, and `error` says both.
    bool start(std::string& error);
    // The station again, as it was before.
    bool stop(std::string& error);
    // Settings were changed: listens on by them, at once where nothing it uses is another. A card
    // that then does not open ends the listening, as one that fails does (fault()).
    bool takeSettings(std::string& error);
    // Listens no more, and the station stays off.
    void finish();
    bool on() const { return listener_ != nullptr; }

    // Takes what was heard since the last look, as often as StationController::update().
    void update();

    const HeardList& heard() const { return list_; }
    // Empties that list, once the files that waited for a name are saved.
    void clearHeard();
    // The OFDM constellation of whoever is on the air, as StationController::constellation().
    const ReceivedConstellation& constellation() const { return constellation_; }
    // What is on the air now (airText).
    const monitor::OnAir& air() const { return air_; }
    // The device opened, by name.
    const std::string& capture() const { return capture_; }
    // Where the operator's radio on CAT stands, read and never commanded; none where the settings
    // name no radio, or it does not listen.
    const std::optional<rig::RadioState>& radio() const { return radio_; }
    // Why it stopped, unasked; the station then stays off. Empty: it did not.
    const std::string& fault() const { return fault_; }
    // What the remembered callsigns' file could not do; empty: nothing.
    const std::string& filesProblem() const { return files_problem_; }
    // Seconds of the band this computer was too slow to read.
    double lostSeconds() const;
    // As StationController::takeHeard.
    bool takeHeard(HeardBlock& block) { return shown_.tryPop(block); }

   private:
    bool listen(const MonitorPlan& plan, std::string& error);
    void close();
    void take();
    void saveItems(std::chrono::system_clock::time_point now);
    void saveNames();

    StationController& station_;
    Machine machine_;
    std::filesystem::path names_file_;
    HeardList list_;
    std::vector<wire::Callsign> callsigns_;  // remembered, the least recently heard first
    HeardQueue shown_;
    std::optional<NamesFile> names_;
    std::optional<ReceivedFiles> files_;
    MonitorPlan plan_;  // what it listens by
    monitor::OnAir air_;
    ReceivedConstellation constellation_;
    std::string capture_;
    std::string fault_;
    std::string files_problem_;
    std::uint64_t lost_ = 0;
    std::unique_ptr<Listener> listener_;
    std::unique_ptr<RadioReader> reader_;
    std::optional<rig::RadioState> radio_;
    std::unique_ptr<Card> card_;  // after the listener it calls: destroyed first
};

}  // namespace ultra::app
