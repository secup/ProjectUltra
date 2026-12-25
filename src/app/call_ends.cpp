// How a call ended, as its frontend is told and as the operator reads it.

#include <algorithm>
#include <string>

#include "app/call_tracker.hpp"

namespace ultra::app {

CallEnd CallTracker::endOf(const engine::StationEvent& event, std::uint32_t number) const {
    using Kind = engine::StationEventKind;
    const Dial* const placed = dial(event.dial);
    const CallEnd left = placed != nullptr ? placed->left : up_ ? up_->left : CallEnd::None;
    if (event.kind == Kind::Yielded) return CallEnd::Crossed;
    if (left != CallEnd::None) return left;
    if (event.kind != Kind::CallFailed)
        return failed_call_ == number ? CallEnd::Failed : CallEnd::Over;
    switch (event.call_failure) {
        case session::CallFailure::FrequencyBusy:
            return CallEnd::FrequencyBusy;
        case session::CallFailure::NoAudio:
            return CallEnd::NoAudio;
        case session::CallFailure::None:
            break;
    }
    return placed != nullptr && !placed->begun ? CallEnd::NotPlaced : CallEnd::NotTaken;
}

void CallTracker::tellEnd(const engine::StationEvent& event) {
    const std::uint32_t number = numberOf(event);
    if (number == 0) return;  // one that never came up, and was not told of
    const CallEnd end = endOf(event, number);
    const Dial* const placed = dial(event.dial);
    std::string why = placed != nullptr ? placed->left_why : std::string{};
    if (end == CallEnd::Failed) why = failed_why_;
    feed_.tell({.kind = EventKind::Ended,
                .call = number,
                .peer = stationOf(event),
                .placed = event.dial != 0,
                .end = end,
                .why = why});
}

void CallTracker::noteEnd(const engine::StationEvent& event) {
    using Kind = engine::StationEventKind;
    const std::string name = shownStation(event);
    const Dial* const placed = dial(event.dial);
    // The engine ends one taken back before it came up in the same way.
    const bool placed_only = event.dial != 0 && (!up_ || up_->dial != event.dial);
    if (event.kind == Kind::Disconnected && !placed_only)
        return notice("the call with " + name + " ended");
    switch (endOf(event, numberOf(event))) {
        case CallEnd::Crossed:
            return notice(name + " called at the same time: its call is answered first");
        case CallEnd::HungUp:
        case CallEnd::Aborted:
            return notice("the call to " + name + " was taken back");
        case CallEnd::FrequencyBusy:
            return notice("the call to " + name + " was given up: the frequency stayed in use");
        case CallEnd::NoAudio:
            return notice("the call to " + name +
                          " was given up: no sound comes in, check the cable and the sound card");
        case CallEnd::NotPlaced:
            return notice(name + " was not called: " +
                          (placed != nullptr && !placed->left_why.empty()
                               ? placed->left_why
                               : "another call was under way"));
        default:
            return notice(name + " did not take the call");
    }
}

void CallTracker::neverPlaced(std::uint32_t number, CallEnd end, const std::string& why) {
    const Dial* const placed = dial(number);
    if (placed == nullptr) return;
    const std::string name = placed->name;
    notice(end == CallEnd::NotPlaced ? name + " was not called: " + why
                                     : "the call to " + name + " was taken back");
    feed_.tell({.kind = EventKind::Ended,
                .call = number,
                .peer = name,
                .placed = true,
                .end = end,
                .why = why});
    std::erase_if(dials_, [number](const Dial& dial) { return dial.number == number; });
    showCall();
}

// A dial's one end, or that of the call that came in. What its sender never took is queued still;
// what it took has an outcome of its own, before or after this.
void CallTracker::ended(const engine::StationEvent& event) {
    noteEnd(event);
    tellEnd(event);
    if (up_ && up_->dial == event.dial && event.kind == engine::StationEventKind::Disconnected)
        up_.reset();
    std::erase_if(dials_, [&event](const Dial& dial) { return dial.number == event.dial; });
    // The next call's station is another; the one that called first was heard already.
    if (!up_ && event.kind != engine::StationEventKind::Yielded) status_.cfo_hz.reset();
    showCall();
}

}  // namespace ultra::app
