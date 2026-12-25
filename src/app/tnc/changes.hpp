#pragma once

// The host's changes of the station's settings: taken at once, made when the station is idle, and
// undone when no station runs on them (docs/design/app.md, The TNC). It also brings back a station
// that such a change, or the monitor's end, left off.

#include <cstdint>
#include <optional>
#include <string>

#include "app/operator_settings.hpp"
#include "app/station_controller.hpp"
#include "app/tnc/replies.hpp"

namespace ultra::app::tnc {

class Changes {
   public:
    Changes(StationController& station, const Note& note) : station_(station), note_(note) {}

    // As the host has made them, whether the station runs on them yet or not.
    const OperatorSettings& settings() const { return taken_ ? *taken_ : station_.settings(); }
    // To be made by update(). False, and `error`, for settings no station can run on.
    bool take(const OperatorSettings& wanted, std::string& error);
    // `idle`: a restart now cuts nothing short. `asleep`: the station is off for the monitor.
    void update(bool idle, bool asleep, double now);
    // A change is not made yet, or the station is on its way.
    bool waits() const;
    // The last change failed, and the station has its former settings. known(): the host was told.
    bool refused() const { return refused_; }
    void known() { refused_ = false; }
    // Whether the station is there, or on its way: one that is off is tried at once.
    bool up();
    // The program ends: a station that is off stays off.
    void end() { ended_ = true; }

   private:
    enum class Step : std::uint8_t { None, Changing, Restoring, Returning };

    Power power() const { return station_.snapshot().power; }
    void make(const OperatorSettings& wanted);
    void start(Step step);
    void look();
    void failed(const std::string& why);
    void tell(const std::string& what);

    StationController& station_;
    const Note& note_;
    std::optional<OperatorSettings> taken_;
    OperatorSettings former_;
    Step step_ = Step::None;
    std::string error_;  // why the step's start failed at once
    bool refused_ = false;
    bool ended_ = false;
    std::string told_;                  // the last fault, said once
    std::optional<double> next_try_{};  // while the station is off
};

}  // namespace ultra::app::tnc
