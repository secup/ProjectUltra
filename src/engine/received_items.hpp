#pragma once

// The received items on their way from control to the frontend. The sender was told that each one
// arrived, so none is dropped: they wait here, however late the frontend looks, also once the
// station has stopped. The card's callback never comes here.

#include <deque>
#include <mutex>
#include <optional>
#include <utility>

#include "engine/station_core.hpp"

namespace ultra::engine {

class ReceivedItems {
   public:
    void push(ReceivedItem&& item) {
        const std::scoped_lock lock(mutex_);
        items_.push_back(std::move(item));
    }

    std::optional<ReceivedItem> take() {
        const std::scoped_lock lock(mutex_);
        if (items_.empty()) return std::nullopt;
        std::optional<ReceivedItem> oldest(std::move(items_.front()));
        items_.pop_front();
        return oldest;
    }

   private:
    std::mutex mutex_;  // held for one move
    std::deque<ReceivedItem> items_;
};

}  // namespace ultra::engine
