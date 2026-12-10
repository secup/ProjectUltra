#pragma once

// A short label any thread may read while another changes it: a log prefix
// (BUG-LISTENER-SETTINGS-CROSS-THREAD) or the RX address filter's callsign
// (BUG-FILTER-CALLSIGN-CROSS-THREAD).
//
// A decoder's prefix is printed by its decode thread, its feeding thread and the session threads
// that call its setters, and the operator can change it at runtime (a callsign change re-prefixes
// the modem). A std::string assigned on one thread while another reads c_str() is a data race - a
// reallocation frees the buffer under the reader. Here each distinct prefix is interned once and
// never freed (a station sees a handful: one per callsign it was given), and the member holds an
// atomic pointer to it: c_str() is one load, an assignment one store.

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace ultra {

class AtomicLabel {
public:
    explicit AtomicLabel(const char* initial) : text_(intern(initial)) {}
    AtomicLabel(const AtomicLabel&) = delete;
    AtomicLabel& operator=(const AtomicLabel&) = delete;

    AtomicLabel& operator=(const std::string& prefix) {
        text_.store(intern(prefix), std::memory_order_release);
        return *this;
    }
    const char* c_str() const { return text_.load(std::memory_order_acquire); }
    std::string str() const { return c_str(); }

private:
    static const char* intern(const std::string& prefix) {
        // Leaked on purpose: a thread still logging during static destruction keeps a valid prefix.
        static auto* mutex = new std::mutex;
        static auto* pool = new std::unordered_map<std::string, std::unique_ptr<std::string>>;
        std::lock_guard<std::mutex> lock(*mutex);
        auto& slot = (*pool)[prefix];
        if (!slot) slot = std::make_unique<std::string>(prefix);
        return slot->c_str();
    }

    std::atomic<const char*> text_;
};

using LogPrefix = AtomicLabel;

}  // namespace ultra
