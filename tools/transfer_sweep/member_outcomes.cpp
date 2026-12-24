#include "transfer_sweep/member_outcomes.hpp"

#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "base/rung.hpp"
#include "sweep_common/stations.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::sweep {

SampleTime airEdge(SampleTime at, double clock_ppm) {
    // Divide once: a detour through seconds can round an integer edge into the next sample.
    const double rate = 1.0 + clock_ppm * 1e-6;
    if (!std::isfinite(rate) || rate <= 0.0) throw std::invalid_argument("invalid card rate");
    const double position = static_cast<double>(at);
    double edge = std::ceil(position / rate);
    // At coincident edges division and the card's forward multiplication can round on
    // opposite sides. Test the candidate and its predecessor with the card's own rule.
    if ((edge - 1.0) * rate >= position)
        --edge;
    else if (edge * rate < position)
        ++edge;
    if (!std::isfinite(edge) ||
        edge < static_cast<double>(std::numeric_limits<SampleTime>::min()) ||
        edge >= -static_cast<double>(std::numeric_limits<SampleTime>::min()))
        throw std::invalid_argument("invalid air edge");
    return static_cast<SampleTime>(edge);
}

SampleTime radioDelay(const sim::Air& air, std::size_t sender, std::size_t receiver) {
    const auto path = air.truth(sender, receiver);
    // DataKeyDown includes output latency. Settled already subtracts input latency.
    // The remaining first-ray offset is the filters' integral delay on the air clock.
    const auto& card = air.card(receiver);
    const double output = static_cast<double>(air.card(sender).outputLatencySamples());
    const double input = static_cast<double>(card.inputLatencySamples());
    return std::llround((path.offset_samples - input - output * path.clock_ratio) /
                        (1.0 + card.clockPpm() * 1e-6));
}

MemberUse MemberOutcome::use(bool peer_deaf) const {
    if (duplicate) return MemberUse::Duplicate;
    if (accepted) return MemberUse::Useful;
    if (read == engine::TraceRead::Decoded) return MemberUse::Redundant;
    if (read == engine::TraceRead::Refused) return MemberUse::Refused;
    return peer_deaf ? MemberUse::Deaf : MemberUse::Lost;
}

namespace {

using engine::CallTrace;
using engine::TraceKind;
using engine::TraceRead;

// Sender turns and receiver bursts are local counters. Only a unique chirp inside the
// protocol's timing guard can pair them. Never slide the pairing after a missed chirp.
using Anchors = std::multimap<SampleTime, std::size_t>;

std::optional<std::size_t> firstMember(const Anchors& anchors, const CallTrace& settled,
                                       double ppm) {
    if (settled.chirp_at == engine::kTraceUnsetTime) return std::nullopt;
    const auto at = airEdge(settled.chirp_at, ppm);
    if (at < -wire::kReplyGuard || at > std::numeric_limits<SampleTime>::max() - wire::kReplyGuard)
        return std::nullopt;
    const auto it = anchors.lower_bound(at - wire::kReplyGuard);
    if (it == anchors.end() || it->first > at + wire::kReplyGuard) return std::nullopt;
    const auto next = std::next(it);
    if (next != anchors.end() && next->first <= at + wire::kReplyGuard) return std::nullopt;
    return it->second;
}

std::optional<std::size_t> slotOf(const AuditCall& call, const SentData& data,
                                  const CallTrace& read, std::size_t first) {
    if (read.slot >= data.members.size() - first) return std::nullopt;
    const auto& slot = data.members[first + read.slot];
    if (slot.burst != data.members[first].burst) return std::nullopt;
    const auto& burst = call.sender.records[slot.burst];
    const auto& frame = call.sender.records[slot.record];
    if (frame.slot != read.slot) return std::nullopt;
    if (read.read == TraceRead::Decoded &&
        (read.epoch != burst.epoch || read.seq != static_cast<std::uint16_t>(frame.seq)))
        return std::nullopt;
    return first + read.slot;
}

// The burst a Settled closes, by its call and number, and where its first member lies in the sent
// data; none for a burst that names none of them.
struct ReadBurst {
    const CallTrace* settled;
    std::optional<std::size_t> first;
};
using ReadBursts = std::map<std::pair<std::uint32_t, std::uint32_t>, ReadBurst>;

ReadBursts readBursts(const AuditCall& call, const SentData& data, const Anchors& anchors,
                      std::size_t& wrong_rung_bursts) {
    ReadBursts bursts;
    for (const CallTrace& row : call.receiver.records) {
        if (row.kind != TraceKind::Settled ||
            airSeconds(row.at, call.receiver.clock_ppm) > call.elapsed_s)
            continue;
        auto first = firstMember(anchors, row, call.receiver.clock_ppm);
        // A lost descriptor or an unheard step can leave the reader on a different
        // layout. Its slot numbers then have no claim on the transmitted members.
        if (first && row.read_rung != call.sender.records[data.members[*first].burst].rung) {
            if (row.read_rung != kNoRung) ++wrong_rung_bursts;
            first.reset();
        }
        bursts.insert_or_assign({row.call, row.rx_burst}, ReadBurst{&row, first});
    }
    return bursts;
}

// The sent member each MemberRead read. Bursts read side by side mix their rows, so each is
// placed by its burst's number; an abandoned burst has no Settled, and its reads no member.
std::vector<std::optional<std::size_t>> pairReads(const AuditCall& call, const SentData& data,
                                                  const Anchors& anchors,
                                                  std::size_t& wrong_rung_bursts) {
    const auto records = call.receiver.records;
    const ReadBursts bursts = readBursts(call, data, anchors, wrong_rung_bursts);
    std::vector<std::optional<std::size_t>> slots(records.size());
    for (std::size_t i = 0; i < records.size(); ++i) {
        const auto& row = records[i];
        if (row.kind != TraceKind::MemberRead ||
            airSeconds(row.at, call.receiver.clock_ppm) > call.elapsed_s)
            continue;
        const auto burst = bursts.find({row.call, row.rx_burst});
        if (burst == bursts.end()) continue;
        const auto& [settled, first] = burst->second;
        if (first && row.slot < settled->count + settled->failed)
            slots[i] = slotOf(call, data, row, *first);
    }
    return slots;
}

// A staged frame can be accepted on a different burst. The receiver keeps the first
// decoded copy. Include its stream interval as well as the wrapping wire identity.
using Piece = std::tuple<std::uint32_t, std::uint8_t, std::uint32_t, std::uint32_t, std::uint32_t>;

Piece piece(const CallTrace& read, const CallTrace& bytes) {
    return {read.call, read.epoch, read.seq, bytes.offset, bytes.length};
}

// One transmission can be read twice (its chirp found twice, an echo): its member is what the
// better read made of it.
int worth(TraceRead read) {
    switch (read) {
        case TraceRead::None:
            return 0;
        case TraceRead::Failed:
            return 1;
        case TraceRead::Refused:
            return 2;
        case TraceRead::Decoded:
            return 3;
    }
    return 0;
}

}  // namespace

MemberOutcomes memberOutcomes(const AuditCall& call, const SentData& data, SampleTime delay) {
    MemberOutcomes result;
    Anchors anchors;
    const double ppm = call.sender.clock_ppm;
    for (const auto& slot : data.members) {
        const auto& frame = call.sender.records[slot.record];
        if (frame.slot == 0) {
            const auto at = airEdge(call.sender.records[slot.burst].chirp_at, ppm);
            if (delay < 0 || at > std::numeric_limits<SampleTime>::max() - delay)
                throw std::invalid_argument("invalid path delay");
            anchors.emplace(at + delay, result.members.size());
        }
        MemberOutcome outcome{};
        outcome.span = {airEdge(slot.begin, ppm), airEdge(slot.end, ppm)};
        outcome.duplicate = slot.duplicate;
        result.members.push_back(outcome);
    }
    const auto slots = pairReads(call, data, anchors, result.wrong_rung_bursts);
    std::map<Piece, std::size_t> decoded;
    for (std::size_t i = 0; i < call.receiver.records.size(); ++i) {
        const auto& row = call.receiver.records[i];
        if (airSeconds(row.at, call.receiver.clock_ppm) > call.elapsed_s) continue;
        if (row.kind == TraceKind::MemberRead) {
            if (row.read == TraceRead::Refused) ++result.refusals;
            const auto slot = slots[i];
            if (!slot || result.members[*slot].read != TraceRead::None) ++result.unpaired_reads;
            if (!slot || worth(row.read) <= worth(result.members[*slot].read)) continue;
            const auto index = *slot;
            result.members[index].read = row.read;
            if (row.read == TraceRead::Decoded)
                decoded.try_emplace(piece(row, call.sender.records[data.members[index].record]),
                                    index);
        }
        if (row.kind == TraceKind::Accepted) {
            const auto it = decoded.find(piece(row, row));
            if (it == decoded.end()) {
                ++result.unpaired_acceptances;
                continue;
            }
            result.members[it->second].accepted = i;
            decoded.erase(it);
        }
    }
    return result;
}

}  // namespace ultra::sweep
