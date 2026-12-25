#pragma once

// What the station did, as one stream in the order it happened, for a frontend that must tell of
// every change once and in its place (docs/design/app.md, Events). A frontend that draws the state
// anew each time reads the snapshot instead.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "app/contact_log.hpp"
#include "base/band.hpp"

namespace ultra::app {

// A station's call waiting for the operator's word. The same station calling anew makes another.
struct Offer {
    std::string caller;
    std::uint16_t seq = 0;
    Band band = Band::Wide;

    friend bool operator==(const Offer&, const Offer&) = default;
};

enum class EventKind : std::uint8_t {
    Offered,       // `offer`, at `snr_db`. It ends once: OfferGone, or `peer`'s Connected
    OfferGone,     // `offer`: it stopped calling, was refused, or is answered no more
    Calling,       // `call`, placed by this station: accepted, not yet on the air
    Connected,     // `call`. The first word of one that came in
    Named,         // `call`'s other station, whose callsign was not known when it connected
    Turn,          // `call`: this station's turn; its Items follow
    Item,          // `entry` of the log, sent in `call`: now `progress`, `why` if it failed
    Received,      // `entry` of the log, whole
    Ended,         // `call`: once for each Calling, and each Connected that came in
    IdentSettled,  // the ID the operator asked for: on the air whole, unless `ident_owed` still
    Keyed,         // the station's own transmission begins
    Unkeyed,       // and ends; whether the radio followed is StationSnapshot::may_transmit's to say
};

// Why a call ended, as far as this station knows.
enum class CallEnd : std::uint8_t {
    None,
    Over,           // with nothing under way: all of it done, the other station gone, or not heard
    Failed,         // with what was being sent or received: `why`
    HungUp,         // by this operator
    Aborted,        // by this operator, in the middle of whatever was sent
    NotTaken,       // nobody answered
    Crossed,        // the other station called at the same time: its call goes first
    NotPlaced,      // another call was under way; or `why`, before the station was told of it
    FrequencyBusy,  // the frequency stayed in use
    NoAudio,        // nothing came in to judge the frequency by: the sound card or the radio
    StationOff,     // the station was turned off
};

struct Event {
    EventKind kind = EventKind::Ended;
    // The call's number, never used twice. 0: of no call.
    std::uint32_t call = 0;
    std::string peer{};   // its other station; empty while the callsign is not known
    bool placed = false;  // Connected's and Ended's: this station called
    CallEnd end = CallEnd::None;
    std::string why{};
    std::uint64_t entry = 0;
    Progress progress = Progress::Queued;
    bool ident_owed = false;
    std::optional<Offer> offer{};
    std::optional<double> snr_db{};
};

// Every reader gets every event from its opening on, each once. All on the controller's thread.
class EventFeed {
   public:
    // Oldest first: the reader pops what it took. Dropped, it is told no more.
    using Reader = std::shared_ptr<std::deque<Event>>;

    Reader open();
    void tell(const Event& event);

   private:
    std::vector<std::weak_ptr<std::deque<Event>>> readers_;
};

}  // namespace ultra::app
