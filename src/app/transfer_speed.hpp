#pragma once

// How fast a call moves its content, measured: from when a transfer first shows to its latest
// receipt, turnarounds and resends included.

#include <cstdint>
#include <optional>

#include "base/sample_time.hpp"
#include "engine/station_status.hpp"

namespace ultra::app {

class TransferSpeed {
   public:
    // The transfer of `call`, by its number, as shown at `now`; none: none is under way, and the
    // speed of that call's last one stands. Another call, or none (0), starts from nothing.
    void look(std::uint32_t call, const std::optional<engine::TransferProgress>& transfer,
              SampleTime now);
    // Bits of the encoded stream a second, once something was received whole.
    std::optional<double> bitsPerSecond() const { return bits_per_second_; }

   private:
    std::uint32_t call_ = 0;
    std::optional<engine::TransferProgress> last_;
    SampleTime begun_ = 0;
    std::uint32_t done_then_ = 0;  // at `begun_`
    std::optional<double> bits_per_second_;
};

}  // namespace ultra::app
