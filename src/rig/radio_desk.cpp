#include "rig/radio_desk.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "audio/ptt.hpp"
#include "base/sample_time.hpp"
#include "rig/radio_use.hpp"

namespace ultra::rig {

namespace {

// A refused look at the station is not repeated at once: its status has other readers.
constexpr std::chrono::milliseconds kLookAgain{50};
constexpr std::chrono::milliseconds kConnectEvery{5000};  // and the release after one
constexpr std::chrono::milliseconds kHold{1000};

using Kind = RadioStep::Kind;
// The dial is what an operator watches.
constexpr std::array kReadsInTurn{Kind::ReadPtt, Kind::ReadFrequency, Kind::ReadMode,
                                  Kind::ReadFrequency};
// One reading may still see a VOX radio's hang after the station's last sound, or a line's pulse.
constexpr int kSure = 2;
// A read may take half the room a caller's answer leaves. One that fails takes more, and is over in
// time by a little: it is not risked again soon.
constexpr std::chrono::milliseconds kReadFits = kAnswerRoom / 2;
// Longer than a caller waits between two of its calls (61 s at 500 Hz): no caller meets two.
constexpr std::chrono::minutes kPause{2};
// The dial is read every second.
constexpr std::chrono::milliseconds kLive{2500};
constexpr std::chrono::milliseconds kSilentLong(audio::kLongestCommand / kSamplesPerMs);

bool isRead(Kind kind) {
    return kind == Kind::ReadPtt || kind == Kind::ReadFrequency || kind == Kind::ReadMode;
}

bool sets(const RadioStep& step) {
    return step.kind == Kind::SetFrequency || step.kind == Kind::SetMode;
}

}  // namespace

std::optional<RadioStep> RadioDesk::next(Clock::time_point now) {
    const std::scoped_lock lock(mutex_);
    if (now < look_at_ || now < held_until_) return std::nullopt;
    const bool checks = known_.connected && (release_owed_ || looks_owed_ > 0) && now >= check_due_;
    const bool due =
        checks || !wanted_.empty() || (known_.connected ? now >= read_due_ : now >= connect_due_);
    if (!due) return std::nullopt;
    const RadioUse allowed = use_();
    std::optional<RadioStep> step;
    looking_ = false;
    if (checks && release_owed_) {
        // Whatever the station does by now: a radio left transmitting hears nobody.
        operators_ = false;
        step = RadioStep{.kind = Kind::Release};
    } else if (allowed == RadioUse::Station) {
        drop();
    } else {
        step = choose(allowed, now);
    }
    if (!step) look_at_ = now + kLookAgain;
    under_way_ = step.has_value();
    asked_at_ = now;
    return step;
}

std::optional<RadioStep> RadioDesk::choose(RadioUse allowed, Clock::time_point now) {
    operators_ = false;
    const bool follows = allowed == RadioUse::Free || now >= paused_until_;
    if (!known_.connected) {
        // Without the connection that keys the radio no caller is answered at all; beside another
        // path it is worth no late answer.
        const bool may = keys_radio_ || follows;
        if (wanted_.empty() && (!may || now < connect_due_)) return std::nullopt;
        connect_due_ = now + kConnectEvery;
        return RadioStep{.kind = Kind::Connect};
    }
    if (!wanted_.empty()) {
        RadioStep step = std::move(wanted_.front());
        wanted_.pop_front();
        operators_ = true;
        return step;
    }
    if (looks_owed_ > 0 && now >= check_due_) {
        looking_ = true;
        return RadioStep{.kind = Kind::ReadPtt};
    }
    if (!follows || now < read_due_) return std::nullopt;
    read_due_ = now + kReadEvery;
    const Kind kind = kReadsInTurn[read_next_];
    read_next_ = (read_next_ + 1) % kReadsInTurn.size();
    return RadioStep{.kind = kind};
}

void RadioDesk::openedAgain(bool released) {
    release_owed_ = keys_radio_ && !released;
    looks_owed_ = kSure;
    receives_ = 0;
    check_due_ = {};
}

void RadioDesk::noteTransmitting(bool on_air, Clock::time_point now) {
    int& row = on_air ? on_air_ : receives_;
    (on_air ? receives_ : on_air_) = 0;
    if (row == 0 || now - counted_at_ >= kSettles) {
        ++row;
        counted_at_ = now;
    }
    known_.alarm = on_air_ >= kSure ? kStuckOnAir : "";
    if (on_air_ == 1 && looks_owed_ == 0) {
        looks_owed_ = 1;
        if (!release_owed_) check_due_ = now + kSettles;
    }
    if (receives_ >= kSure) releaseConfirmed();
}

void RadioDesk::releaseConfirmed() {
    release_owed_ = false;
    release_fault_.clear();
}

void RadioDesk::releaseFailed(const std::string& error) {
    release_fault_ = "the radio did not take its release: " + error;
    receives_ = 0;
}

// A tune cut in two leaves the radio on the one half: the state names the other.
void RadioDesk::drop() {
    if (wanted_.empty()) return;
    std::string missing;
    for (const RadioStep& step : wanted_) {
        if (step.kind == Kind::SetFrequency)
            missing += " the frequency " + std::to_string(step.frequency_hz) + " Hz was not set";
        if (step.kind == Kind::SetMode) {
            if (!missing.empty()) missing += ",";
            missing += " the mode ";
            missing += step.mode;
            missing += " was not set";
        }
    }
    wanted_.clear();
    if (!missing.empty())
        wish_fault_ = "a call took the radio first:" + missing;
    else if (wish_fault_.empty())
        wish_fault_ = "a call took the radio first: ask again";
}

void RadioDesk::answer(const RadioStep& step, const RadioAnswer& got, Clock::time_point now) {
    const std::scoped_lock lock(mutex_);
    under_way_ = false;
    known_.connected = got.connected;
    if (got.frequency_hz) {
        known_.frequency_hz = got.frequency_hz;
        read_at_ = now;
    }
    if (got.mode) known_.mode = *got.mode;
    if (step.kind == Kind::Connect && got.done) openedAgain(false);
    if (step.kind == Kind::Release) {
        got.done ? releaseConfirmed() : releaseFailed(got.error);
        check_due_ = got.done ? now : now + kConnectEvery;
    }
    if (looking_) {
        looks_owed_ = got.answered ? looks_owed_ - 1 : 0;
        check_due_ = now + kSettles;
    }
    const bool bad = !got.answered || got.took > kReadFits;
    // A look ends no pause: a radio that comes and goes would be read again after each opening.
    if (isRead(step.kind) && (bad || !looking_)) paused_until_ = bad ? now + kPause : now;
    if (got.transmitting) noteTransmitting(*got.transmitting, now);
    if (got.done) {
        link_fault_.clear();
        return;
    }
    if (!got.answered) link_fault_ = got.error;
    // The wish this was a step of ends here, or cannot begin. One that only waited goes on, and a
    // radio that has no such reading is not at fault.
    const bool opens = step.kind == Kind::Connect || step.kind == Kind::Release;
    const bool ends = operators_ ? sets(step) || !got.answered : opens;
    if (!ends || (!operators_ && wanted_.empty())) return;
    wish_fault_ = operators_ && got.answered ? got.error : "not carried out: " + got.error;
    wanted_.clear();
    // What the radio now stands at is worth a look all the same.
    if (operators_ && got.answered)
        wanted_ = {{.kind = Kind::ReadFrequency}, {.kind = Kind::ReadMode}};
}

void RadioDesk::keying() {
    const std::scoped_lock lock(mutex_);
    receives_ = 0;
}

void RadioDesk::keyed(const KeyOutcome& got) {
    const std::scoped_lock lock(mutex_);
    if (got.opened) openedAgain(true);
    known_.connected = got.connected;
    if (got.done || got.opened) link_fault_.clear();
    if (!got.connected) link_fault_ = got.error;
    if (got.done)
        got.keyed ? key_fault_.clear() : releaseConfirmed();
    else if (got.error.empty())
        return;  // the opening took its time: the line sends the command again
    else if (got.keyed)
        key_fault_ = "the radio was not keyed: " + got.error;
    else
        releaseFailed(got.error);
}

void RadioDesk::closed() {
    const std::scoped_lock lock(mutex_);
    known_.connected = false;
    wanted_.clear();
}

bool RadioDesk::ask(std::deque<RadioStep> steps) {
    const std::scoped_lock lock(mutex_);
    if (busy() || use_() == RadioUse::Station) return false;
    // A radio that may be transmitting is not moved to another frequency.
    if (!release_fault_.empty() && std::ranges::any_of(steps, sets)) return false;
    wish_fault_.clear();
    wanted_ = std::move(steps);
    look_at_ = {};
    return true;
}

bool RadioDesk::holdForCall(Clock::time_point now) {
    const std::scoped_lock lock(mutex_);
    // It said that it transmits, and is asked again: a call would go out unheard, or over itself.
    const bool in_doubt = known_.connected && on_air_ > 0 && looks_owed_ > 0;
    if (under_way_ || !wanted_.empty() || in_doubt) return false;
    held_until_ = now + kHold;
    return true;
}

bool RadioDesk::busy() const {
    return !wanted_.empty() || (under_way_ && operators_);
}

RadioState RadioDesk::state(Clock::time_point now) const {
    const std::scoped_lock lock(mutex_);
    RadioState seen = known_;
    seen.busy = busy();
    seen.receives = known_.connected && receives_ >= kSure;
    for (const std::string* fault : {&link_fault_, &release_fault_, &wish_fault_, &key_fault_})
        if (seen.error.empty()) seen.error = *fault;
    if (seen.alarm.empty() && !release_fault_.empty()) seen.alarm = kReleaseUnconfirmed;
    if (read_at_) seen.age_s = std::chrono::duration<double>(now - *read_at_).count();
    seen.live = seen.connected && read_at_ && now - *read_at_ < kLive;
    // Nothing takes the connection from a command inside Hamlib: a key-up waits for it.
    if (under_way_ && now - asked_at_ > kSilentLong)
        seen.error =
            "the radio has not answered for over a second: it cannot be keyed until it does";
    return seen;
}

}  // namespace ultra::rig
