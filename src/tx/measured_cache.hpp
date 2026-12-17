#pragma once

// A deterministic measurement kept per key for the process: the first caller of a key measures it
// outside the lock (callers may measure different keys at once), and a key measured twice keeps
// the first, which is the same value. std::map never moves its values, so a returned reference
// stays valid.

#include <map>
#include <mutex>
#include <utility>

namespace ultra::tx {

template <class Key, class Value>
class MeasuredCache {
   public:
    template <class Measure>
    const Value& get(const Key& key, Measure&& measure) {
        {
            const std::scoped_lock lock(mutex_);
            const auto found = kept_.find(key);
            if (found != kept_.end()) return found->second;
        }
        Value measured = std::forward<Measure>(measure)();
        const std::scoped_lock lock(mutex_);
        return kept_.emplace(key, std::move(measured)).first->second;
    }

   private:
    std::mutex mutex_;
    std::map<Key, Value> kept_;
};

}  // namespace ultra::tx
