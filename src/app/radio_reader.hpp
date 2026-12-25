#pragma once

// The operator's radio on CAT while they only listen: where it stands, read on a thread of its own.
// It is never keyed, released or set from here (docs/design/monitor.md).

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rig/radio.hpp"
#include "rig/radio_config.hpp"

namespace ultra::app {

class RadioReader {
   public:
    // Reaches it by itself, and again as long as it does not answer. Throws std::system_error when
    // the system refuses a thread.
    explicit RadioReader(rig::RadioConfig config);
    // Waits for the command under way: tenths of a second, three seconds at most where a radio
    // being reached is silent.
    ~RadioReader();
    RadioReader(const RadioReader&) = delete;
    RadioReader& operator=(const RadioReader&) = delete;

    rig::RadioState state() const;

   private:
    void run();

    const rig::RadioConfig config_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    bool stop_ = false;
    std::shared_ptr<rig::Radio> radio_;  // once reached
    std::string error_;                  // why it was not yet
    std::thread thread_;                 // after all it uses
};

}  // namespace ultra::app
