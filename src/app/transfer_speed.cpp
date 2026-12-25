#include "app/transfer_speed.hpp"

namespace ultra::app {

void TransferSpeed::look(const std::optional<engine::TransferProgress>& transfer, SampleTime now) {
    if (transfer) {
        const bool same =
            last_ && transfer->sending == last_->sending && transfer->done >= last_->done;
        if (!same) {
            begun_ = now;
            done_then_ = transfer->done;
        } else if (transfer->done > last_->done && now > begun_) {
            bits_per_second_ =
                8.0 * (transfer->done - done_then_) / secondsFromSamples(now - begun_);
        }
    }
    last_ = transfer;
}

}  // namespace ultra::app
