#pragma once

// The operator's station as one that only listens (docs/design/monitor.md): the switch from the
// station to the monitor and back, what was heard, and the files it leaves. For the window, a
// host's commands and a command line alike, from one frontend thread.

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "app/card.hpp"
#include "app/heard_audio.hpp"
#include "app/heard_list.hpp"
#include "app/listener.hpp"
#include "app/names_file.hpp"
#include "app/received_files.hpp"
#include "app/station_controller.hpp"

namespace ultra::app {

struct MonitorSettings {
    std::filesystem::path names_file;  // the callsigns remembered; empty: only while it listens
    // Files read whole are saved here, only so many bytes a UTC day; none: nothing is saved.
    std::optional<std::filesystem::path> save_to{};
    std::uint64_t bytes_a_day = 0;
};

class Monitoring {
   public:
    // Listens on the sound card `station` is set to. Both outlive this.
    Monitoring(StationController& station, Machine machine);
    ~Monitoring();  // stops at once; the station stays off
    Monitoring(const Monitoring&) = delete;
    Monitoring& operator=(const Monitoring&) = delete;

    // The station stands aside, and the card only listens. False, and `error`, when the station
    // cannot now (StationController::standAside) or the card does not open: the station is then as
    // it was.
    bool start(const MonitorSettings& settings, std::string& error);
    // The station again, as it was before.
    bool stop(std::string& error);
    bool on() const { return listener_ != nullptr; }

    // Takes what was heard since the last look, as often as StationController::update().
    void update();

    const HeardList& heard() const { return list_; }
    // Why it stopped, unasked; the station then stays off. Empty: it did not.
    const std::string& fault() const { return fault_; }
    // What the remembered callsigns' file could not do; empty: nothing.
    const std::string& filesProblem() const { return files_problem_; }
    // Seconds of the band this computer was too slow to read.
    double lostSeconds() const;
    // As StationController::takeHeard.
    bool takeHeard(HeardBlock& block) { return shown_.tryPop(block); }

   private:
    bool listen(std::string& error);
    void close();
    void take();
    void saveItems(std::chrono::system_clock::time_point now);
    void saveNames();

    StationController& station_;
    Machine machine_;
    HeardList list_;
    HeardQueue shown_;
    std::optional<NamesFile> names_;
    std::optional<ReceivedFiles> files_;
    std::string fault_;
    std::string files_problem_;
    std::uint64_t lost_ = 0;
    std::unique_ptr<Listener> listener_;
    std::unique_ptr<Card> card_;  // after the listener it calls: destroyed first
};

}  // namespace ultra::app
