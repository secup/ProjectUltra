#include "engine/continuing.hpp"

#include <algorithm>
#include <iterator>
#include <limits>
#include <span>
#include <utility>

#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

namespace {

std::uint32_t crcOfFirst(const std::vector<std::uint8_t>& bytes, std::uint32_t count) {
    return wire::crc32c(std::span(bytes).first(count));
}

// The whole stream's announced count, the interrupted part before `start` included. One at its
// limit, or absent, still names no end.
std::uint16_t announcedFrom(std::uint32_t start, std::uint16_t payload_bytes) {
    const bool names_end =
        payload_bytes != 0 && payload_bytes != std::numeric_limits<std::uint16_t>::max();
    return names_end ? wire::announcedPayloadBytes(std::size_t{start} + payload_bytes)
                     : std::numeric_limits<std::uint16_t>::max();
}

// Up to where the call's stream can go on: its own end, should the interrupted one reach further.
std::uint32_t reachOf(const link::KeptStream& kept, std::uint32_t start,
                      std::uint16_t payload_bytes) {
    const auto held = static_cast<std::uint32_t>(kept.bytes.size());
    const bool names_end =
        payload_bytes != 0 && payload_bytes != std::numeric_limits<std::uint16_t>::max();
    return names_end ? std::min(held, start + payload_bytes) : held;
}

}  // namespace

std::uint32_t Continuing::Sent::unreceipted() const {
    const auto next = std::ranges::upper_bound(ends, acknowledged);
    return next == ends.begin() ? first_item : *std::prev(next);
}

std::optional<wire::ContinuedStream> Continuing::offer(const wire::Callsign& to,
                                                       const link::ContentQueue& queue) const {
    const auto stream = std::ranges::find(sent_, to, &Sent::peer);
    if (stream == sent_.end()) return std::nullopt;
    const std::uint32_t start = stream->unreceipted();
    const std::vector<std::uint8_t> next = queue.plannedContent();
    const auto rest = std::span(stream->bytes).subspan(start);
    const std::size_t common = std::min(rest.size(), next.size());
    if (stream->acknowledged <= start || next.size() > wire::kMaxContinuedOffset - start ||
        !std::ranges::equal(rest.first(common), std::span(next).first(common)))
        return std::nullopt;
    return wire::ContinuedStream{.start = start,
                                 .held = stream->acknowledged,
                                 .crc = crcOfFirst(stream->bytes, stream->acknowledged)};
}

link::PreparedBatch Continuing::started(const session::DataSetup& setup, const wire::Callsign& peer,
                                        link::PreparedBatch batch,
                                        const std::vector<std::uint8_t>& callsign_item) {
    const auto earlier = std::ranges::find(sent_, peer, &Sent::peer);
    const auto& [offered, at] = setup.continued;
    if (offered && at != 0 && earlier != sent_.end()) {
        auto& bytes = batch.stream.bytes;
        bytes.insert(bytes.begin(), earlier->bytes.begin(),
                     earlier->bytes.begin() + static_cast<std::ptrdiff_t>(offered->start));
        for (std::uint32_t& end : batch.ends)
            end += offered->start;
        sending_ = Sent{peer, bytes, batch.ends, offered->start};
    } else {
        const auto first = static_cast<std::uint32_t>(callsign_item.size());
        Sent sent{peer, callsign_item, batch.ends, first};
        sent.bytes.insert(sent.bytes.end(), batch.stream.bytes.begin(), batch.stream.bytes.end());
        for (std::uint32_t& end : sent.ends)
            end += first;
        sending_ = std::move(sent);
    }
    if (offered && earlier != sent_.end()) sent_.erase(earlier);
    return batch;
}

void Continuing::interrupted(std::uint32_t acknowledged) {
    if (!sending_) return;
    sending_->acknowledged = acknowledged;
    if (acknowledged > sending_->unreceipted() && acknowledged <= wire::kMaxContinuedOffset) {
        std::erase_if(sent_, [&](const Sent& s) { return s.peer == sending_->peer; });
        sent_.push_front(std::move(*sending_));
        if (sent_.size() > kMostKept) sent_.pop_back();
    }
    sending_.reset();
}

const Continuing::Held* Continuing::find(wire::StationHash caller,
                                         const wire::ContinuedStream& stream) const {
    const auto found = std::ranges::find_if(held_, [&](const Held& h) {
        return h.caller == caller && h.stream.bytes.size() >= stream.held &&
               crcOfFirst(h.stream.bytes, stream.held) == stream.crc;
    });
    return found == held_.end() ? nullptr : &*found;
}

std::uint32_t Continuing::heldFor(wire::StationHash caller, const wire::Connect& connect) const {
    if (!connect.continued) return 0;
    const Held* const held = find(caller, *connect.continued);
    return held == nullptr ? 0
                           : reachOf(held->stream, connect.continued->start, connect.payload_bytes);
}

std::optional<link::FileAssembler> Continuing::assemblerFor(const session::DataSetup& setup) const {
    const auto& [stream, at] = setup.continued;
    if (setup.turn != 0 || !stream || at == 0) return std::nullopt;
    const Held* const held = find(setup.peer, *stream);
    if (held == nullptr || held->stream.bytes.size() < at) return std::nullopt;
    link::KeptStream kept = held->stream;
    kept.bytes.resize(at);
    kept.delivered = std::min(kept.delivered, at);
    return link::FileAssembler(std::move(kept), announcedFrom(stream->start, setup.payload_bytes));
}

void Continuing::forget(wire::StationHash caller) {
    std::erase_if(held_, [caller](const Held& h) { return h.caller == caller; });
}

// A stream gone on with grew out of one kept: that one goes.
void Continuing::keep(wire::StationHash caller, std::optional<link::KeptStream> stream) {
    if (!stream || stream->bytes.size() > wire::kMaxContinuedOffset) return;
    std::erase_if(held_, [&](const Held& h) {
        const auto& old = h.stream.bytes;
        return h.caller == caller && old.size() <= stream->bytes.size() &&
               std::ranges::equal(old, std::span(stream->bytes).first(old.size()));
    });
    held_.push_front({caller, std::move(*stream)});
    if (held_.size() > kMostKept) held_.pop_back();
}

}  // namespace ultra::engine
