#pragma once

// The calls a host is asked about, one at a time (LISTEN ASK), by the call itself and not by its
// station's name: a decision never falls on a later call.

#include <algorithm>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>

#include "app/event_feed.hpp"

namespace ultra::app::tnc {

class Offers {
   public:
    enum class Was : std::uint8_t { Unknown, Waiting, Shown, Accepted };

    void add(const Offer& offer) { waiting_.push_back(offer); }
    // The next one to ask about, once: none while one is asked about or accepted.
    std::optional<Offer> next() {
        if (shown_ || accepted_ || waiting_.empty()) return std::nullopt;
        shown_ = std::move(waiting_.front());
        waiting_.pop_front();
        return shown_;
    }
    const std::optional<Offer>& shown() const { return shown_; }
    const std::optional<Offer>& accepted() const { return accepted_; }
    void accept() { accepted_ = std::exchange(shown_, std::nullopt); }
    void reject() { shown_.reset(); }
    // It is gone: what the host knew of it.
    Was gone(const Offer& offer) {
        if (shown_ == offer) {
            shown_.reset();
            return Was::Shown;
        }
        if (accepted_ == offer) {
            accepted_.reset();
            return Was::Accepted;
        }
        const auto waited = std::ranges::find(waiting_, offer);
        if (waited == waiting_.end()) return Was::Unknown;
        waiting_.erase(waited);
        return Was::Waiting;
    }
    // `caller` is connected, or a call is and whoever it is: an accepted offer ends with it.
    void connected(const std::string& caller) {
        accepted_.reset();
        if (shown_ && shown_->caller == caller) shown_.reset();
        std::erase_if(waiting_, [&](const Offer& offer) { return offer.caller == caller; });
    }
    void clear() { *this = {}; }

   private:
    std::deque<Offer> waiting_;
    std::optional<Offer> shown_;
    std::optional<Offer> accepted_;
};

}  // namespace ultra::app::tnc
