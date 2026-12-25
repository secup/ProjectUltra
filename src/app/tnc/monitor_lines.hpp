#pragma once

// What the monitor hears, for a host: one line each, once, as the window and the log word it
// (docs/design/app.md, The TNC).

#include <cstdint>

#include "app/monitoring.hpp"
#include "app/tnc/replies.hpp"

namespace ultra::app::tnc {

class MonitorLines {
   public:
    void look(const Monitoring& monitoring, Replies& replies);

   private:
    std::uint64_t next_ = 0;  // the list's id
};

}  // namespace ultra::app::tnc
