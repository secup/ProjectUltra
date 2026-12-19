#pragma once

// One ordered queue on a single call. Either station can be polled first, so pair
// confirmations with verified receiver items only after both queues are drained.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "link/callsign_item.hpp"
#include "link/item_metadata.hpp"
#include "v2_audit.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::parity {

struct BatchItem {
    link::ItemMetadata metadata;
    std::vector<std::uint8_t> payload;
    std::uint32_t end;  // cumulative encoded end before any caller prefix
};

struct ItemTimes {
    SampleTime received = -1;
    SampleTime confirmed = -1;
};

class BatchAudit {
   public:
    // The run owns the immutable plan and keeps it alive for the entire audit.
    explicit BatchAudit(std::span<const BatchItem> items) : items_(items) {
        // The four slots in StationCore's received-item queue can fill in one burst.
        if (items.empty() || items.size() > 4) throw std::runtime_error("invalid batch count");
        std::uint32_t previous = 0;
        for (const auto& item : items) {
            if (item.end <= previous || item.end > wire::kStreamLimit)
                throw std::runtime_error("invalid batch item boundary");
            previous = item.end;
        }
        times_.resize(items.size());
    }

    void observe(const engine::StationEvent& event, StationAudit& station, End& end,
                 SampleTime limit) {
        using Kind = engine::StationEventKind;
        auto& side = station.sender ? sender_ : receiver_;
        const auto i = side.count;
        if (event.kind != (station.sender ? Kind::FileSent : Kind::FileReceived) ||
            i == items_.size() || event.at < side.last || by(end.failed, event.at) ||
            (!station.sender && awaiting_) || end.successes != 0 || end.success >= 0)
            throw std::runtime_error("unexpected batch receipt");
        if (!side.consistent(station, end)) throw std::runtime_error("batch changed exchange");

        // Apply the usual event checks at this item's end. Only the last event
        // advances the whole-call verdict. The station retains the total size.
        End partial = end;
        itemView(station, i).observe(event, i + 1 == items_.size() ? end : partial, limit);
        side.setup = setupOf(station);
        side.connected = end.connected;
        ++side.count;
        side.last = event.at;
        if (station.sender) {
            times_[i].confirmed = event.at;
        } else {
            times_[i].received = event.at;
            awaiting_ = true;
        }
    }

    void accept(const engine::ReceivedItem& item, const StationAudit& peer) {
        if (!awaiting_ || peer.sender || receiver_.setup != setupOf(peer))
            throw std::runtime_error("unpaired batch content");
        const auto i = receiver_.count - 1;
        const auto& expected = items_[i];
        // A lookahead item must also match. Its own stamp admits it to this
        // integrity check. Only complete() assigns credit at the trial limit.
        const auto at = times_[i].received;
        if (!itemView(peer, i).matches(item, expected.metadata, expected.payload, at, at))
            throw std::runtime_error("batch content mismatch");
        awaiting_ = false;
    }

    bool complete(SampleTime limit) const {
        return !awaiting_ && receiver_.count == items_.size() && by(receiver_.last, limit);
    }

    std::span<const ItemTimes> times() const { return times_; }

    void check(const StationAudit& caller, const StationAudit& peer, const Result& result,
               SampleTime limit) const {
        if (awaiting_ || !caller.sender || peer.sender || caller.peer == peer.peer ||
            result.matches != complete(limit))
            throw std::runtime_error("inconsistent batch evidence");
        checkSide(sender_, caller, result.sender);
        checkSide(receiver_, peer, result.receiver);
        if (by(times_.front().confirmed, limit) && (!by(result.sender.connected, peer.first_ack) ||
                                                    !by(result.receiver.connected, peer.first_ack)))
            throw std::runtime_error("batch ACK outside the exchange");
        // A later failure leaves each earlier item intact. Apply the same identity,
        // first ACK and DATA evidence rules to every item, including a partial batch.
        Result item = result;
        for (const auto& stamps : times_) {
            item.sender.success = stamps.confirmed;
            item.receiver.success = stamps.received;
            item.matches = by(stamps.received, limit);
            if (stamps.received >= 0 &&
                (!by(result.sender.connected, stamps.received) ||
                 !peer.identifiedBy(stamps.received) ||
                 (stamps.confirmed >= 0 && stamps.confirmed < stamps.received)))
                throw std::runtime_error("out-of-order batch receipt");
            checkReceipts(caller, peer, item, limit);
        }
    }

   private:
    struct Setup {
        wire::StationHash peer;
        std::uint16_t seq;
        std::optional<wire::ControlCode> code;
        RungCode rung;
        bool operator==(const Setup&) const = default;
    };

    static Setup setupOf(const StationAudit& station) {
        return {station.peer, station.seq, station.code, station.rung};
    }

    struct Side {
        std::size_t count = 0;
        SampleTime last = -1;
        SampleTime connected = -1;
        std::optional<Setup> setup{};

        bool consistent(const StationAudit& station, const End& end) const {
            return !setup || (*setup == setupOf(station) && connected == end.connected);
        }
    };

    void checkSide(const Side& side, const StationAudit& station, const End& end) const {
        const bool final = side.count == items_.size();
        if (station.peer == wire::kNoStation || station.peer.value >= wire::kEveryStation.value ||
            station.bytes != items_.back().end || !side.consistent(station, end) ||
            end.success != (final ? side.last : -1) || end.successes != (final ? 1U : 0U))
            throw std::runtime_error("inconsistent batch result");
    }

    StationAudit itemView(const StationAudit& station, std::size_t i) const {
        const auto prefix =
            station.code ? static_cast<std::uint32_t>(link::kCallsignItemBytes) : 0U;
        if (station.bytes != items_.back().end || station.bytes > wire::kStreamLimit - prefix ||
            station.expected_end != station.bytes + prefix)
            throw std::runtime_error("wrong batch stream size");
        auto view = station;
        view.expected_end = items_[i].end + prefix;
        return view;
    }

    std::span<const BatchItem> items_;
    std::vector<ItemTimes> times_;
    Side sender_;
    Side receiver_;
    bool awaiting_ = false;
};

}  // namespace ultra::parity
