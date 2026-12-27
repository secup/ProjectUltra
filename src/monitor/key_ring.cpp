#include "monitor/key_ring.hpp"

#include <algorithm>
#include <variant>

#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"

namespace ultra::monitor {

namespace {

std::optional<Opening> openingOf(const wire::FrameBody& body) {
    if (const auto* connect = std::get_if<wire::Connect>(&body))
        return Opening{connect->payload_bytes, connect->callsign_item,
                       samplesFromMs(connect->deaf_after_ms),
                       static_cast<bool>(connect->continued)};
    // A short call that carries anything carries its caller's callsign first (session.md).
    if (const auto* request = std::get_if<wire::ShortConnect>(&body))
        return Opening{request->payload_bytes, request->payload_bytes != 0,
                       samplesFromMs(request->deaf_after_ms)};
    if (const auto* burst = std::get_if<wire::CallBurst>(&body))
        return Opening{burst->payload_bytes, true, samplesFromMs(burst->deaf_after_ms)};
    return std::nullopt;
}

bool samePath(const PathKey& a, const PathKey& b) {
    return a.call == b.call && a.from_caller == b.from_caller;
}

// The key in one of the turns `first` to `last`, that `fits`.
template <typename Fits>
std::optional<PathKey> inTurns(const PathKey& key, unsigned first, unsigned last, Fits fits) {
    PathKey in = key;
    for (unsigned turn = first; turn <= last && turn <= 0xFFFF; ++turn) {
        in.turn = static_cast<std::uint16_t>(turn);
        if (fits(in)) return in;
    }
    return std::nullopt;
}

unsigned lastTurn(const PathKey& key) {
    return key.turn + (key.proven ? KeyRing::kTurnsAhead : 0U);
}

}  // namespace

std::uint32_t PathKey::dataKey() const {
    return wire::dataKey(wire::turnPairKey(pair, turn), call.seq);
}

std::uint32_t PathKey::ackKey() const {
    return wire::ackKey(wire::turnPairKey(pair, turn), call.seq);
}

std::optional<PathKey> candidateOf(const wire::ControlFrame& frame, std::uint32_t key) {
    if (std::holds_alternative<wire::ShortConnectAck>(frame.body))
        return PathKey{
            .call = {frame.to, frame.from, frame.seq}, .from_caller = false, .pair = key};
    PathKey shown{.call = {frame.from, frame.to, frame.seq}, .from_caller = true, .pair = key};
    if (const auto* over = std::get_if<wire::TurnOver>(&frame.body)) {
        shown.turn = over->turn;
        return shown;
    }
    if (std::holds_alternative<wire::Disconnect>(frame.body)) return shown;
    shown.opening = openingOf(frame.body);
    return shown.opening ? std::optional(shown) : std::nullopt;
}

// Every frame of a call but an Ident and a descriptor is sealed with the callee's key: a remembered
// callee whose key gives the frame's own opens it as the callee itself would.
std::optional<PathKey> KeyRing::named(const wire::ControlFrame& frame, std::uint32_t key) const {
    for (const bool from_caller : {true, false})
        for (const Names::Name& callee : names_.of(from_caller ? frame.to : frame.from)) {
            if (wire::callPairKey(frame.from, frame.to, callee.key) != key) continue;
            const CallId call = from_caller ? CallId{frame.from, frame.to, frame.seq}
                                            : CallId{frame.to, frame.from, frame.seq};
            return PathKey{.call = call,
                           .from_caller = from_caller,
                           .pair = key,
                           .callee_key = callee.key,
                           .proven = true};
        }
    return std::nullopt;
}

bool KeyRing::learn(const wire::ControlFrame& frame, std::uint32_t key) {
    if (const auto* ident = std::get_if<wire::Ident>(&frame.body)) return learnIdent(frame, *ident);
    if (const auto* answer = std::get_if<wire::ConnectAck>(&frame.body)) {
        names_.add(answer->answerer);
        return addBoth({frame.to, frame.from, frame.seq}, wire::callsignKey(answer->answerer),
                       true);
    }
    bool learned = false;
    const std::optional<PathKey> known = ofControl(frame, key);
    if (known && known->proven && known->callee_key) {
        learned = addBoth(known->call, *known->callee_key, true);
        if (const auto* connect = std::get_if<wire::Connect>(&frame.body))
            names_.add(connect->caller);
    }
    std::optional<PathKey> shown = candidateOf(frame, key);
    if (!shown) return learned;
    if (!shown->opening && shown->from_caller) return learnMidCall(frame, *shown) || learned;
    return add(*shown) || learned;
}

// A TurnOver or a Disconnect does not say who called: a call already known does.
bool KeyRing::learnMidCall(const wire::ControlFrame& frame, PathKey shown) {
    const CallId back{frame.to, frame.from, frame.seq};
    if (std::ranges::any_of(keys_, [&](const PathKey& k) { return k.call == back; })) {
        shown.call = back;
        shown.from_caller = false;
    }
    const bool learned = add(shown);
    if (std::optional<PathKey> held = ofControl(frame, shown.pair)) {
        held->turn = shown.turn;
        reachTurn(*held);
    }
    return learned;
}

// The turn a proven key was heard in is its call's. A candidate's is its own: it may be wrong, and
// the right one beside it is still where it was.
void KeyRing::reachTurn(const PathKey& shown) {
    for (PathKey& k : keys_)
        if (k.call == shown.call && (shown.proven || k.pair == shown.pair))
            k.turn = std::max(k.turn, shown.turn);
}

// An Ident proves its callsigns and the call's seq, not which end called: a known call says, else
// both ways are candidates and the call's DATA chooses.
bool KeyRing::learnIdent(const wire::ControlFrame& frame, const wire::Ident& ident) {
    const std::optional<wire::Callsign>& peer = ident.peer;
    if (wire::hashCallsign(ident.station) == frame.from) names_.add(ident.station);
    if (peer && wire::hashCallsign(*peer) == frame.to) names_.add(*peer);
    const wire::StationHash other = peer ? wire::hashCallsign(*peer) : frame.to;
    if (other == wire::kNoStation || other == wire::kEveryStation || other == frame.from)
        return false;
    bool learned = addBoth({other, frame.from, frame.seq}, wire::callsignKey(ident.station), false);
    if (peer) learned |= addBoth({frame.from, other, frame.seq}, wire::callsignKey(*peer), false);
    return learned;
}

bool KeyRing::addBoth(const CallId& call, std::uint32_t callee_key, bool proven) {
    bool learned = false;
    for (const bool from_caller : {true, false}) {
        PathKey key{.call = call,
                    .from_caller = from_caller,
                    .pair = 0,
                    .callee_key = callee_key,
                    .proven = proven};
        key.pair = wire::callPairKey(key.from(), key.to(), callee_key);
        learned |= add(key);
    }
    return learned;
}

// A key shown again moves to the end and keeps what it already had; a proven one is final, so no
// further candidate stands beside it.
bool KeyRing::add(const PathKey& key) {
    const auto held = std::ranges::find_if(
        keys_, [&](const PathKey& k) { return samePath(k, key) && k.pair == key.pair; });
    if (held != keys_.end()) {
        held->proven = held->proven || key.proven;
        if (!held->opening) held->opening = key.opening;
        // A search finds more than one callee's key for the same pair: only proof tells which.
        if (key.proven) held->callee_key = key.callee_key;
        const PathKey shown = *held;
        std::rotate(held, held + 1, keys_.end());
        if (shown.proven) prove(shown);
        return false;
    }
    if (std::ranges::any_of(keys_, [&](const PathKey& k) { return samePath(k, key) && k.proven; }))
        return false;
    makeRoom();
    keys_.push_back(key);
    if (key.proven) prove(key);
    return true;
}

void KeyRing::makeRoom() {
    if (keys_.size() < kMaxKeys) return;
    const auto unproven = std::ranges::find_if(keys_, [](const PathKey& k) { return !k.proven; });
    keys_.erase(unproven != keys_.end() ? unproven : keys_.begin());
}

void KeyRing::prove(const PathKey& key) {
    std::erase_if(keys_, [&](const PathKey& k) { return samePath(k, key) && k.pair != key.pair; });
    const auto held =
        std::ranges::find_if(keys_, [&](const PathKey& k) { return samePath(k, key); });
    if (held == keys_.end()) return;
    held->proven = true;
    PathKey other = *held;
    std::rotate(held, held + 1, keys_.end());
    if (other.callee_key) {
        other.from_caller = !other.from_caller;
        other.pair = wire::callPairKey(other.from(), other.to(), *other.callee_key);
        const auto back =
            std::ranges::find_if(keys_, [&](const PathKey& k) { return samePath(k, other); });
        other.opening = back != keys_.end() ? back->opening : std::nullopt;
        std::erase_if(keys_, [&](const PathKey& k) { return samePath(k, other); });
        makeRoom();
        keys_.push_back(other);
    }
    other.turn = key.turn;
    reachTurn(other);
}

std::vector<PathKey> KeyRing::oneSided() const {
    std::vector<PathKey> out;
    for (const PathKey& key : keys_)
        if (std::ranges::none_of(keys_, [&](const PathKey& k) {
                return k.call.seq == key.call.seq && k.from() == key.to() && k.to() == key.from();
            }))
            out.push_back(key);
    return out;
}

std::optional<PathKey> KeyRing::ofData(std::uint32_t key) const {
    for (const PathKey& k : keys_)
        if (const auto in = inTurns(k, k.turn, lastTurn(k),
                                    [key](const PathKey& t) { return t.dataKey() == key; }))
            return in;
    return std::nullopt;
}

std::optional<PathKey> KeyRing::ofEarlierData(std::uint32_t key) const {
    for (const PathKey& k : keys_)
        if (const auto in = inTurns(k, k.turn - std::min(k.turn, kTurnsBack), k.turn + kTurnsAhead,
                                    [key](const PathKey& t) { return t.dataKey() == key; }))
            return in;
    return std::nullopt;
}

// Two stations' calls to the same callee have the same pair keys, so one call's open the next one's
// request. A key the callee's own callsign gives proves the frame, whoever showed it first.
std::optional<PathKey> KeyRing::ofControl(const wire::ControlFrame& frame,
                                          std::uint32_t key) const {
    std::optional<PathKey> held;
    for (const PathKey& k : keys_) {
        if (k.pair != key || k.from() != frame.from || k.to() != frame.to) continue;
        held = k;
        if (k.call.seq == frame.seq) break;
    }
    if (!held || !held->proven)
        if (const std::optional<PathKey> known = named(frame, key)) {
            if (held && held->call == known->call) {
                held->callee_key = known->callee_key;
                held->proven = true;
                return held;
            }
            return known;
        }
    if (!held || held->call.seq == frame.seq) return held;
    held->call.seq = frame.seq;
    held->turn = 0;
    held->opening.reset();
    return held;
}

std::optional<PathKey> KeyRing::ofAck(std::span<const std::uint8_t> block) const {
    for (const PathKey& k : keys_)
        if (const auto in = inTurns(k, k.turn, lastTurn(k), [block](const PathKey& t) {
                const std::uint32_t key = t.ackKey();
                return wire::ackAccepts(block, &key);
            }))
            return in;
    return std::nullopt;
}

std::vector<PathKey> KeyRing::ofPath(wire::StationHash from, wire::StationHash to) const {
    std::vector<PathKey> out;
    for (const PathKey& k : keys_)
        if (k.from() == from && k.to() == to) out.push_back(k);
    return out;
}

}  // namespace ultra::monitor
