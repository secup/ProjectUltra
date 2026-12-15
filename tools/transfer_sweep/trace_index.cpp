#include "transfer_sweep/trace_index.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <set>
#include <sstream>
#include <vector>

#include "base/rung.hpp"
#include "link/arq.hpp"

namespace ultra::sweep {

namespace {

using Kind = engine::TraceKind;
using Disposition = engine::TraceDisposition;

// Keep the anchor order for matching. Member numbers may skip or repeat.
struct Anchors {
    std::vector<SampleTime> times;
    std::vector<std::uint32_t> ids;

    bool add(std::uint32_t id, const engine::CallTrace& record) {
        if (record.chirp_at == engine::kTraceUnsetTime || id == 0 ||
            (!ids.empty() && id <= ids.back()))
            return false;
        times.push_back(record.chirp_at);
        ids.push_back(id);
        return true;
    }
};

bool senderTurns(const std::vector<engine::CallTrace>& records, Anchors& turns) {
    std::size_t expected = 0;
    std::size_t slots = 0;
    bool open = false;
    Disposition verdict = Disposition::None;
    for (const auto& e : records) {
        if (e.call != records.front().call) return false;
        if (e.kind == Kind::LateAck) continue;
        if (e.kind == Kind::DataKeyDown) {
            if (open || !turns.add(e.turn, e) || !rungOfCode(e.rung) ||
                e.epoch == engine::kTraceUnsetEpoch || !e.count || e.count > link::kMaxWindow)
                return false;
            open = true;
            expected = e.count;
            slots = 0;
            verdict = Disposition::None;
            continue;
        }
        if (turns.ids.empty() || e.turn != turns.ids.back()) return false;
        if (e.kind == Kind::Member) {
            if (!open || e.slot != slots || slots >= expected) return false;
            ++slots;
        } else if (e.kind == Kind::AckDisposition) {
            if (!open || slots != expected || e.disposition == Disposition::None) return false;
            open = false;
            verdict = e.disposition;
        } else if (e.kind == Kind::Acknowledged) {
            if (verdict != Disposition::Applied && verdict != Disposition::OwnRung) return false;
        } else if (e.kind != Kind::Recut || open || verdict == Disposition::Pending) {
            return false;
        }
    }
    return !open;
}

bool receiverBursts(const std::vector<engine::CallTrace>& records, Anchors& bursts) {
    std::set<std::uint32_t> answered;
    for (const auto& e : records) {
        if (e.call != records.front().call || !e.rx_burst) return false;
        if (e.kind == Kind::Settled) {
            if (!bursts.add(e.rx_burst, e)) return false;
        } else if (e.kind == Kind::AckSent) {
            if (!e.word_set || !std::ranges::binary_search(bursts.ids, e.rx_burst) ||
                !answered.insert(e.rx_burst).second)
                return false;
        } else if (e.kind != Kind::Covered) {
            return false;
        }
        // A covered interval can precede settlement, even at the deadline.
    }
    return true;
}

std::string histogram(const std::vector<engine::CallTrace>& records) {
    std::array<std::size_t, kMaxRungCode + 1> sent{};
    for (const auto& record : records) {
        if (record.kind == Kind::DataKeyDown) ++sent.at(record.rung.value);
    }
    std::ostringstream out;
    for (std::size_t i = 1; i < sent.size(); ++i) {
        if (sent[i] == 0) continue;
        if (out.tellp() > 0) out << ' ';
        out << i << '=' << sent[i];
    }
    return out.str();
}

}  // namespace

std::optional<TraceIndex> indexTrace(const CallLog& log) {
    Anchors a;
    Anchors b;
    if (!senderTurns(log.sender, a) || !receiverBursts(log.receiver, b)) return std::nullopt;
    const auto pairs = matchBursts(a.times, b.times, log.clock);
    if (!pairs) return std::nullopt;
    TraceIndex result;
    result.sent_rungs = histogram(log.sender);
    for (std::size_t i = 0; i < a.ids.size(); ++i) {
        if (const auto j = pairs->settlement_for_turn[i]) {
            result.pairs.push_back({a.ids[i], b.ids[*j]});
        }
    }
    return result;
}

}  // namespace ultra::sweep
