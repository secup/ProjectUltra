#pragma once

// Evidence for one finite item on a two-station wideband call. The station events
// and completed key-downs describe what happened, independently of the verdict.
#include <algorithm>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "link/callsign_item.hpp"
#include "parity_call.hpp"
#include "transfer_sweep/calls.hpp"

namespace ultra::parity {

// Identify the comparison's actual settings, including all direction costs
// and bounds. Refuse a different policy instead of giving it this label.
inline std::string_view checkedPolicy(const engine::StationSettings& caller,
                                      const engine::StationSettings& peer) {
    const auto expected = sweep::provisionalOfdmPolicy();
    for (const auto* station : {&caller, &peer}) {
        if (!station->receiver_commands || !station->ofdm_rate ||
            !station->scripted_ofdm_wishes.empty() || station->band != Band::Wide ||
            station->data_rung != kNoRung)
            throw std::runtime_error("unexpected v2 station policy");
        const auto& actual = *station->ofdm_rate;
        if (actual.horizon_s != expected.horizon_s || actual.bound != expected.bound ||
            actual.cost.up_s != expected.cost.up_s || actual.cost.down_s != expected.cost.down_s ||
            actual.cost.retry_up_s != expected.cost.retry_up_s)
            throw std::runtime_error("unexpected v2 rate policy");
    }
    return "provisional";
}

struct StationAudit {
    bool sender;
    wire::StationHash peer;
    std::uint32_t bytes;
    std::uint16_t seq = 0;
    std::uint32_t expected_end = 0;
    RungCode rung = kNoRung;
    std::optional<wire::ControlCode> code{};
    std::uint16_t identified_seq = 0;
    SampleTime identified = -1;
    std::vector<SampleTime> ack_starts{};
    std::optional<engine::CallTrace> span{};
    V2Evidence evidence{};
    // The call's first bursts, sent behind the answer signature before anything connected: their
    // seq (the answerer's audit takes the caller's), and whether one of them made this connection.
    std::optional<std::uint16_t> burst_seq{};
    bool by_burst = false;
    bool prefixed = false;  // the stream begins with the caller's callsign item
    bool signature = false;
    bool short_request = false;
    bool full_request = false;
    SampleTime last_request = -1;
    SampleTime connected = -1;
    SampleTime last_end = -1;
    std::uint32_t generation = 0;
    std::uint32_t turn = 0;
    // After a first burst that did not make the call: its generation, and when the stream sent
    // again began.
    std::uint32_t missed_generation = 0;
    SampleTime resumed = -1;

    // One outgoing dial. A sender can retry a full request without ever
    // attempting a short call, for instance when the prefix would not fit. Frame 3
    // asks once after an unanswered first burst.
    void request(const engine::StationEvent& event) {
        using Job = session::ControlJob;
        const auto job = event.control;
        if (job != Job::CallSignature && job != Job::ShortConnect && job != Job::Connect) return;
        if (event.peer != peer || connected >= 0 || event.at <= last_request ||
            (job != Job::Connect && full_request) ||
            (job == Job::ShortConnect && (!signature || (burst_seq && short_request))))
            throw std::runtime_error("inconsistent v2 setup transmission");
        last_request = event.at;
        if (job == Job::CallSignature) signature = true;
        if (job == Job::ShortConnect) short_request = true;
        if (job == Job::Connect) {
            full_request = true;
            evidence.fallback = signature;
        }
    }

    void selected(SampleTime at) {
        if (connected >= 0 || !by(last_request, at) ||
            (by_burst ? !burst_seq || full_request
             : code   ? !short_request || full_request
                      : !full_request) ||
            (burst_seq && seq != *burst_seq))
            throw std::runtime_error("unbacked v2 caller connection");
        connected = at;
        if (burst_seq && !by_burst) missed_generation = std::exchange(generation, 0);
        evidence.setup = setupName();
        evidence.picked_rung = rung;
        evidence.stream_bytes = expected_end;
    }

    std::string_view setupName() const {
        if (by_burst) return "burst";
        if (code) return burst_seq ? "burst-short" : "short";
        if (burst_seq) return "burst-fallback";
        return evidence.fallback ? "fallback" : "full";
    }

    // When the caller could first have delivered anything: its first burst, else its connection.
    SampleTime dataFrom(const End& end) const {
        return evidence.first_data >= 0 ? evidence.first_data : end.connected;
    }

    void observe(const engine::StationEvent& event, End& end, SampleTime limit) {
        using Kind = engine::StationEventKind;
        switch (event.kind) {
            case Kind::ControlSent:
                if (sender && by(event.at, limit)) request(event);
                break;
            case Kind::Connected:
                if (event.peer != peer || !engine::bandCarries(Band::Wide, event.data_rung) ||
                    (event.short_code && !event.short_call))
                    throw std::runtime_error("wrong v2 connection");
                // A lost frame 4 can renew the answerer's setup under a different seq.
                end.connected = event.at;
                end.disconnected = -1;
                seq = event.seq;
                rung = event.data_rung;
                code = event.short_code;
                by_burst = event.short_call && !code;
                // A Connect after a first burst sends the burst's stream again, item and all.
                prefixed = event.short_call || burst_seq.has_value();
                expected_end =
                    bytes + (prefixed ? static_cast<std::uint32_t>(link::kCallsignItemBytes) : 0U);
                ack_starts.clear();
                if (sender && by(event.at, limit)) selected(event.at);
                break;
            case Kind::PeerIdentified:
                // On a full Connect this can precede the previous call's Disconnected.
                if (event.peer != peer) throw std::runtime_error("unexpected v2 peer");
                identified_seq = event.seq;
                identified = event.at;
                break;
            case Kind::Disconnected:
                end.disconnected = event.at;
                break;
            case Kind::TransferFailed:
            case Kind::CallFailed:
                if (end.failed < 0) end.failed = event.at;
                break;
            case Kind::FileReceived:
            case Kind::FileSent:
                if ((event.kind == Kind::FileSent) != sender || event.peer != peer ||
                    !by(end.connected, event.at) || by(end.disconnected, event.at) ||
                    event.seq != seq || event.item_end != expected_end)
                    throw std::runtime_error("wrong v2 item receipt");
                end.success = event.at;
                ++end.successes;
                break;
            default:
                break;
        }
    }

    // Trace call is a station generation, distinct from the setup's wire seq.
    // This caller opens one exchange. Its first reported ACK window is turn 1.
    void countBurst(const engine::CallTrace& row, SampleTime begin) {
        const bool opening = connected < 0 && signature && !short_request && !full_request;
        if (!sender || !(opening || by(connected, begin)) || begin < last_end || row.call == 0 ||
            (opening && begin < last_request) || (generation != 0 && generation != row.call) ||
            row.call == missed_generation || row.turn != turn + 1 ||
            row.seq != (opening ? burst_seq.value_or(row.seq) : seq))
            throw std::runtime_error("stale or missing v2 DATA turn");
        if (opening) burst_seq = static_cast<std::uint16_t>(row.seq);
        if (evidence.first_data < 0) evidence.first_data = begin;
        if (missed_generation != 0 && resumed < 0) resumed = begin;
        generation = row.call;
        turn = row.turn;
        last_end = row.at;
        if (evidence.first_sent_rung == kNoRung) evidence.first_sent_rung = row.rung;
        ++evidence.bursts.at(row.rung.value);
        evidence.members.at(row.rung.value) += row.count;
    }

    // StationCore emits KeyedSpan then DataKeyDown together for a completed
    // burst on a live call. A clean early render stop need not count as an
    // underrun. A key-down still in flight at the limit has no completed span.
    void trace(const engine::CallTrace& row, SampleTime limit) {
        using engine::TraceKey;
        using engine::TraceKind;
        if (row.at > limit) return;
        if (row.kind == TraceKind::KeyedSpan && row.key == TraceKey::Ack) {
            if (!by(row.begin, row.at) || (!ack_starts.empty() && row.begin <= ack_starts.back()))
                throw std::runtime_error("invalid v2 ACK order");
            ack_starts.push_back(row.begin);
        }
        if (row.kind == TraceKind::DataKeyDown) {
            if (!span || span->at != row.at || span->call != row.call || span->begin < 0 ||
                row.at < span->begin || row.count == 0 ||
                !engine::bandCarries(Band::Wide, row.rung) ||
                row.count > engine::dataWindow(Band::Wide, row.rung))
                throw std::runtime_error("missing or inconsistent v2 DATA span");
            const bool anchored = row.anchor != engine::TraceAnchor::Omitted;
            if (row.at - span->begin !=
                engine::dataBurstSamples(Band::Wide, row.rung, row.count, anchored, row.chirp))
                throw std::runtime_error("partial v2 DATA burst");
            countBurst(row, span->begin);
            span.reset();
        } else if (span) {
            throw std::runtime_error("missing v2 DATA trace");
        } else if (row.kind == TraceKind::KeyedSpan && row.key == TraceKey::Data && row.call != 0) {
            // A stale job reported after its call was dropped has no live generation.
            span = row;
        }
    }

    void drained(std::uint64_t underruns, std::uint64_t dropped, bool lost_trace) const {
        if (underruns || dropped || lost_trace || span)
            throw std::runtime_error("v2 playout, capture or trace fault");
    }

    bool identifiedBy(SampleTime at) const { return identified_seq == seq && by(identified, at); }

    // A full request can repeat after this station connected. An empty reply then says
    // nothing about a later delivery. One later ACK can cover several items together.
    bool repliedBetween(SampleTime received, SampleTime confirmed) const {
        return std::ranges::any_of(
            ack_starts, [=](SampleTime at) { return by(received, at) && by(at, confirmed); });
    }

    bool matches(const engine::ReceivedItem& item, const link::ItemMetadata& meta,
                 const std::vector<std::uint8_t>& payload, SampleTime received,
                 SampleTime limit) const {
        return by(received, limit) && item.peer == peer && item.seq == seq &&
               item.content.end == expected_end && item.content.metadata.type == meta.type &&
               item.content.metadata.name == meta.name && item.content.bytes == payload;
    }
};

// A receipt without a sender confirmation is possible when the final ACK is
// lost. The reverse is an integrity failure even if the call later times out.
inline void checkReceipts(const StationAudit& caller, const StationAudit& peer,
                          const Result& result, SampleTime limit) {
    const auto received = result.receiver.success;
    const auto confirmed = result.sender.success;
    if (by(confirmed, limit) &&
        (!by(caller.dataFrom(result.sender), received) ||
         !by(result.receiver.connected, received) || !peer.repliedBetween(received, confirmed)))
        throw std::runtime_error("early or unbacked v2 confirmation");
    const bool connected =
        by(result.sender.connected, limit) && by(result.receiver.connected, limit);
    // Frame 4 after a first burst, lost: the full Connect that follows at the same seq is a repeat
    // to the answerer, which keeps the setup it answered with.
    const bool kept = peer.code && !caller.code && caller.burst_seq && caller.short_request &&
                      caller.full_request;
    if (connected &&
        (caller.seq != peer.seq || caller.rung != peer.rung ||
         (caller.code != peer.code && !kept) || caller.expected_end != peer.expected_end))
        throw std::runtime_error("mismatched v2 setup");
    if (!by(received, limit)) return;
    // A first burst delivers before its answer connects the caller.
    const bool opened = connected || (caller.burst_seq && by(result.receiver.connected, received));
    if (!opened || !result.matches || caller.turn == 0)
        throw std::runtime_error("unbacked v2 content");
    // An answerer that another request connected read nothing of a first burst: what it has came
    // later.
    if (caller.burst_seq && !peer.by_burst && !by(caller.resumed, received))
        throw std::runtime_error("v2 content from a missed first burst");
    // The short reply omits the answerer's name. The answerer must have verified the caller's
    // in-band name before it hands over content; an ACK before that asks for the name again.
    if (!peer.identifiedBy(received) ||
        ((peer.code || peer.by_burst) && peer.identified < result.receiver.connected) ||
        (by(result.sender.connected, limit) && !caller.code && !caller.by_burst &&
         !caller.identifiedBy(result.sender.connected)))
        throw std::runtime_error("missing or late v2 peer identity");
}

}  // namespace ultra::parity
