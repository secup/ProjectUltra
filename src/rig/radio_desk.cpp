#include "rig/radio_desk.hpp"

#include <array>
#include <chrono>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace ultra::rig {

namespace {

// A refused look at the station is not repeated at once: its status has other readers.
constexpr std::chrono::milliseconds kLookAgain{50};
constexpr std::chrono::milliseconds kConnectEvery{5000};
constexpr std::chrono::milliseconds kHold{1000};

using Kind = RadioStep::Kind;
// The dial is what an operator watches.
constexpr std::array kReadsInTurn{Kind::ReadPtt, Kind::ReadFrequency, Kind::ReadMode,
                                  Kind::ReadFrequency};
// One reading may still see a VOX radio's hang after the station's last sound.
constexpr int kSureOnAir = 2;

}  // namespace

std::optional<RadioStep> Radio::Desk::next(Clock::time_point now) {
    const std::scoped_lock lock(mutex_);
    if (now < look_at_ || now < held_until_) return std::nullopt;
    const bool due =
        !wanted_.empty() || (known_.connected ? now >= read_due_ : now >= connect_due_);
    if (!due) return std::nullopt;
    const RadioUse allowed = use_();
    std::optional<RadioStep> step;
    if (allowed == RadioUse::Station)
        drop();
    else
        step = choose(allowed, now);
    if (!step) look_at_ = now + kLookAgain;
    under_way_ = step.has_value();
    return step;
}

std::optional<RadioStep> Radio::Desk::choose(RadioUse allowed, Clock::time_point now) {
    operators_ = false;
    if (!known_.connected) {
        // Connecting may take a second, in which no caller can be answered. A lost connection that
        // keys the radio has lost that already; beside another path it waits for a better time.
        const bool worth_it = keys_radio_ || allowed == RadioUse::Free;
        if (wanted_.empty() && (!worth_it || now < connect_due_)) return std::nullopt;
        connect_due_ = now + kConnectEvery;
        return RadioStep{.kind = Kind::Connect};
    }
    if (!wanted_.empty()) {
        RadioStep step = std::move(wanted_.front());
        wanted_.pop_front();
        operators_ = true;
        return step;
    }
    if (allowed != RadioUse::Free || now < read_due_) return std::nullopt;
    read_due_ = now + kReadEvery;
    const Kind kind = kReadsInTurn[read_next_];
    read_next_ = (read_next_ + 1) % kReadsInTurn.size();
    return RadioStep{.kind = kind};
}

// A tune cut in two leaves the radio on the one half: the state names the other.
void Radio::Desk::drop() {
    if (wanted_.empty()) return;
    std::string missing;
    for (const RadioStep& step : wanted_) {
        if (step.kind == Kind::SetFrequency)
            missing += " the frequency " + std::to_string(step.frequency_hz) + " Hz was not set";
        if (step.kind == Kind::SetMode)
            missing += (missing.empty() ? "" : ",") + (" the mode " + step.mode + " was not set");
    }
    wanted_.clear();
    if (!missing.empty())
        wish_fault_ = "a call took the radio first:" + missing;
    else if (wish_fault_.empty())
        wish_fault_ = "a call took the radio first: ask again";
}

void Radio::Desk::answer(const RadioStep& step, const RadioAnswer& got, Clock::time_point now) {
    const std::scoped_lock lock(mutex_);
    under_way_ = false;
    known_.connected = got.connected && got.answered;
    if (got.frequency_hz) {
        known_.frequency_hz = got.frequency_hz;
        read_at_ = now;
    }
    if (got.mode) known_.mode = *got.mode;
    if (got.transmitting) {
        on_air_ = *got.transmitting ? on_air_ + 1 : 0;
        known_.alarm = on_air_ >= kSureOnAir ? kStuckOnAir : "";
    }
    if (got.done) {
        link_fault_.clear();
        return;
    }
    if (!got.answered) link_fault_ = got.error;
    const bool set = step.kind == Kind::SetFrequency || step.kind == Kind::SetMode;
    // The wish this was a step of ends here, or cannot begin. One that only waited goes on, and a
    // radio that has no such reading is not at fault.
    const bool ends = operators_ ? set || !got.answered : step.kind == Kind::Connect;
    if (!ends || (!operators_ && wanted_.empty())) return;
    wish_fault_ = got.answered ? got.error : "not carried out: " + got.error;
    wanted_.clear();
    // What the radio now stands at is worth a look all the same.
    if (got.answered) wanted_ = {{.kind = Kind::ReadFrequency}, {.kind = Kind::ReadMode}};
}

void Radio::Desk::keyed(bool connected, const std::string& error) {
    const std::scoped_lock lock(mutex_);
    known_.connected = connected;
    link_fault_ = error;
}

void Radio::Desk::closed() {
    const std::scoped_lock lock(mutex_);
    known_.connected = false;
    wanted_.clear();
}

bool Radio::Desk::ask(std::deque<RadioStep> steps) {
    const std::scoped_lock lock(mutex_);
    if (busy() || use_() == RadioUse::Station) return false;
    wish_fault_.clear();
    wanted_ = std::move(steps);
    look_at_ = {};
    return true;
}

bool Radio::Desk::holdForCall(Clock::time_point now) {
    const std::scoped_lock lock(mutex_);
    if (under_way_ || !wanted_.empty()) return false;
    held_until_ = now + kHold;
    return true;
}

bool Radio::Desk::busy() const {
    return !wanted_.empty() || (under_way_ && operators_);
}

RadioState Radio::Desk::state(Clock::time_point now) const {
    const std::scoped_lock lock(mutex_);
    RadioState seen = known_;
    seen.busy = busy();
    seen.error = link_fault_.empty() ? wish_fault_ : link_fault_;
    if (read_at_) seen.age_s = std::chrono::duration<double>(now - *read_at_).count();
    return seen;
}

}  // namespace ultra::rig
