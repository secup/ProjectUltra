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
                       samplesFromMs(connect->deaf_after_ms)};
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

}  // namespace

std::uint32_t PathKey::dataKey() const {
    return wire::dataKey(pair, call.seq);
}

std::uint32_t PathKey::ackKey() const {
    return wire::ackKey(pair, call.seq);
}

std::optional<PathKey> candidateOf(const wire::ControlFrame& frame, std::uint32_t key) {
    if (std::holds_alternative<wire::ShortConnectAck>(frame.body))
        return PathKey{
            .call = {frame.to, frame.from, frame.seq}, .from_caller = false, .pair = key};
    const std::optional<Opening> opening = openingOf(frame.body);
    if (!opening) return std::nullopt;
    return PathKey{.call = {frame.from, frame.to, frame.seq},
                   .from_caller = true,
                   .pair = key,
                   .opening = opening};
}

bool KeyRing::learn(const wire::ControlFrame& frame, std::uint32_t key) {
    if (const auto* ident = std::get_if<wire::Ident>(&frame.body)) return learnIdent(frame, *ident);
    if (const auto* answer = std::get_if<wire::ConnectAck>(&frame.body))
        return addBoth({frame.to, frame.from, frame.seq}, wire::callsignKey(answer->answerer),
                       true);
    const std::optional<PathKey> candidate = candidateOf(frame, key);
    return candidate && add(*candidate);
}

// An Ident proves its callsigns and the call's seq, not which end called: a known call says, else
// both ways are candidates and the call's DATA chooses.
bool KeyRing::learnIdent(const wire::ControlFrame& frame, const wire::Ident& ident) {
    const std::optional<wire::Callsign>& peer = ident.peer;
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
        PathKey key{.call = call, .from_caller = from_caller, .pair = 0, .proven = proven};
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
        const PathKey shown = *held;
        std::rotate(held, held + 1, keys_.end());
        if (shown.proven) prove(shown);
        return false;
    }
    if (std::ranges::any_of(keys_, [&](const PathKey& k) { return samePath(k, key) && k.proven; }))
        return false;
    if (keys_.size() == kMaxKeys) {
        const auto unproven =
            std::ranges::find_if(keys_, [](const PathKey& k) { return !k.proven; });
        keys_.erase(unproven != keys_.end() ? unproven : keys_.begin());
    }
    keys_.push_back(key);
    if (key.proven) prove(key);
    return true;
}

void KeyRing::prove(const PathKey& key) {
    std::erase_if(keys_, [&](const PathKey& k) { return samePath(k, key) && k.pair != key.pair; });
    const auto held =
        std::ranges::find_if(keys_, [&](const PathKey& k) { return samePath(k, key); });
    if (held == keys_.end()) return;
    held->proven = true;
    std::rotate(held, held + 1, keys_.end());
}

std::optional<PathKey> KeyRing::ofData(std::uint32_t key) const {
    const auto found =
        std::ranges::find_if(keys_, [key](const PathKey& k) { return k.dataKey() == key; });
    return found != keys_.end() ? std::optional(*found) : std::nullopt;
}

std::optional<PathKey> KeyRing::ofControl(const wire::ControlFrame& frame,
                                          std::uint32_t key) const {
    const auto found = std::ranges::find_if(keys_, [&](const PathKey& k) {
        return k.pair == key && k.from() == frame.from && k.to() == frame.to;
    });
    return found != keys_.end() ? std::optional(*found) : std::nullopt;
}

std::optional<PathKey> KeyRing::ofAck(std::span<const std::uint8_t> block) const {
    const auto found = std::ranges::find_if(keys_, [block](const PathKey& k) {
        const std::uint32_t key = k.ackKey();
        return wire::ackAccepts(block, &key);
    });
    return found != keys_.end() ? std::optional(*found) : std::nullopt;
}

std::vector<PathKey> KeyRing::ofPath(wire::StationHash from, wire::StationHash to) const {
    std::vector<PathKey> out;
    for (const PathKey& k : keys_)
        if (k.from() == from && k.to() == to) out.push_back(k);
    return out;
}

}  // namespace ultra::monitor
