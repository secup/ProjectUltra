#include "transfer_sweep/air_cost.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>

#include "link/turn_timing.hpp"

namespace ultra::sweep {

namespace {

struct Report {
    std::size_t index;
    engine::TraceKey key;
    SampleTime scheduled;
    SampleTime begin;
    SampleTime end;
    SampleTime latest;
};

struct Keys {
    AirSide side;
    std::vector<Report> reports{};
    std::optional<SampleTime> open{};
};

struct Boundaries {
    SampleTime elapsed;
    std::vector<SampleTime> cuts{};
    std::optional<SampleTime> first{};
    SampleTime last = 0;
    std::optional<SampleTime> late{};
};

void addReport(Keys& keys, const Report& report, Boundaries& bounds) {
    auto& list = keys.reports;
    if (!list.empty() && list.back().end > report.begin)
        throw std::invalid_argument("overlapping station reports");
    list.push_back(report);
    for (const auto at : {report.scheduled, report.begin, report.end, report.latest})
        bounds.cuts.push_back(at);
}

Keys keysOf(AirSide side, StationTrace trace, RadioLog radio, Boundaries& bounds) {
    Keys keys{side};
    const auto edge = [ppm = trace.clock_ppm](SampleTime at) { return airEdge(at, ppm); };
    if (radio.announced < 0 || radio.announced > std::numeric_limits<SampleTime>::max() / 2)
        throw std::invalid_argument("invalid announced deaf-after");
    const auto wait = link::replyWindow(0, radio.announced).latest;
    for (std::size_t i = 0; i < trace.records.size(); ++i) {
        const auto& row = trace.records[i];
        if (row.kind != engine::TraceKind::KeyedSpan) continue;
        const auto begin = edge(row.begin);
        if (begin >= bounds.elapsed) continue;
        const auto delay = keyDelay(row);
        if (row.at > std::numeric_limits<SampleTime>::max() - wait)
            throw std::invalid_argument("reply time overflow");
        const auto latest = link::replyWindow(row.at, radio.announced).latest;
        addReport(keys, {i, row.key, edge(row.scheduled), begin, edge(row.at), edge(latest)},
                  bounds);
        if (delay.past_limit && (!bounds.late || begin < *bounds.late)) bounds.late = begin;
    }
    for (const auto& span : radio.spans.keyed) {
        if (span.begin >= bounds.elapsed) break;
        if (!bounds.first || span.begin < *bounds.first) bounds.first = span.begin;
        bounds.last = std::max(bounds.last, span.end);
        // A reported transmission's hang is still overhead when it reaches the cutoff.
        if (span.end >= bounds.elapsed &&
            (keys.reports.empty() || keys.reports.back().end <= span.begin))
            keys.open = span.begin;
    }
    return keys;
}

// The next report whose audio hasn't finished, and the preceding turn's reply deadline.
struct Turn {
    AirSide side;
    const Report* next;
    SampleTime ended;
    SampleTime latest;
    bool open;
    bool audio;
};

Turn turnAt(const Keys& keys, SampleTime at) {
    const auto it = std::ranges::upper_bound(keys.reports, at, {}, &Report::end);
    const auto* next = it == keys.reports.end() ? nullptr : &*it;
    const auto* last = it == keys.reports.begin() ? nullptr : &*std::prev(it);
    return {keys.side,
            next,
            last ? last->end : 0,
            last ? last->latest : 0,
            keys.open && *keys.open <= at,
            next && next->begin <= at};
}

AirUse memberUse(MemberUse use) {
    switch (use) {
        case MemberUse::Duplicate:
            return AirUse::Duplicate;
        case MemberUse::Useful:
            return AirUse::Useful;
        case MemberUse::Redundant:
            return AirUse::Redundant;
        case MemberUse::Refused:
            return AirUse::Refused;
        case MemberUse::Deaf:
            return AirUse::Deaf;
        case MemberUse::Lost:
            return AirUse::Lost;
    }
    throw std::invalid_argument("unknown member use");
}

AirCharge dataAt(const MemberOutcomes& outcomes, const AirSlice& row, std::size_t key) {
    const auto& members = outcomes.members;
    const auto at = row.span.begin;
    const auto it = std::ranges::upper_bound(
        members, at, {}, [](const MemberOutcome& member) { return member.span.end; });
    if (it == members.end() || it->span.begin > at) return {AirUse::DataHead, AirSide::Sender, key};
    const auto index = static_cast<std::size_t>(it - members.begin());
    return {memberUse(it->use(row.receiver.gate.receiver_deaf)), AirSide::Sender, key, index};
}

AirCharge activity(const Turn& turn, const AirSlice& row, const MemberOutcomes& outcomes) {
    if (turn.open) return {AirUse::Open, turn.side};
    const auto& radio = turn.side == AirSide::Sender ? row.sender : row.receiver;
    if (!turn.audio || !radio.gate.on_air) return {AirUse::Keying, turn.side};
    const auto& report = *turn.next;
    switch (report.key) {
        case engine::TraceKey::Control:
            return {AirUse::Control, turn.side, report.index};
        case engine::TraceKey::Ack:
            return {AirUse::Ack, turn.side, report.index};
        case engine::TraceKey::Data:
            if (turn.side == AirSide::Sender) return dataAt(outcomes, row, report.index);
            break;
        case engine::TraceKey::None:
            break;
    }
    throw std::invalid_argument("unexpected key kind or station");
}

AirCharge charge(const AirSlice& row, const Turn& a, const Turn& b, const MemberOutcomes& outcomes,
                 const Boundaries& bounds) {
    const auto& tx = row.sender.gate;
    const auto& rx = row.receiver.gate;
    if (tx.keyed && rx.keyed) return {AirUse::BothKeyed, AirSide::Both};
    if (tx.keyed) return activity(a, row, outcomes);
    if (rx.keyed) return activity(b, row, outcomes);
    if (tx.receiver_deaf && rx.receiver_deaf) return {AirUse::Keying, AirSide::Both};
    if (tx.receiver_deaf) return {AirUse::Keying, AirSide::Sender};
    if (rx.receiver_deaf) return {AirUse::Keying, AirSide::Receiver};

    const auto at = row.span.begin;
    for (const auto* turn : {&a, &b}) {
        if (turn->next && !turn->audio && turn->next->scheduled <= at)
            return {AirUse::Late, turn->side, turn->next->index};
    }
    if (!bounds.first || at < *bounds.first) return {AirUse::Listen};
    if (at >= bounds.last) return {AirUse::Close};
    const auto& previous = a.ended > b.ended ? a : b;
    return {at < previous.latest ? AirUse::Turnaround : AirUse::Dead};
}

void classify(AirCost& cost, const Boundaries& bounds, const Keys& sender, const Keys& receiver,
              const MemberOutcomes& outcomes) {
    std::optional<std::size_t> survived;
    for (auto& row : cost.rows) {
        const Turn a = turnAt(sender, row.span.begin);
        const Turn b = turnAt(receiver, row.span.begin);
        row.charge = charge(row, a, b, outcomes, bounds);
        const auto samples = row.span.end - row.span.begin;
        cost.samples[static_cast<std::size_t>(row.charge.use)] += samples;
        if ((a.audio && row.sender.clipped) || (b.audio && row.receiver.clipped))
            cost.clipped += samples;
        if (row.charge.use == AirUse::Useful && row.receiver.gate.receiver_deaf &&
            row.charge.member != survived) {
            ++cost.survived;
            survived = row.charge.member;
        }
    }
}

}  // namespace

AirCost airCost(const AuditCall& call, const MemberOutcomes& outcomes, RadioLog sender,
                RadioLog receiver) {
    const double end = call.elapsed_s * kSampleRateHz;
    if (!std::isfinite(end) || end < 0.0 ||
        end >= -static_cast<double>(std::numeric_limits<SampleTime>::min()))
        throw std::invalid_argument("invalid call duration");
    // Multiplication can round an exact edge up or a partial sample down.
    // Include the last candidate only if its start precedes the scored end.
    const auto whole = static_cast<SampleTime>(end);
    Boundaries bounds{whole + (secondsFromSamples(whole) < call.elapsed_s ? 1 : 0)};
    const auto a = keysOf(AirSide::Sender, call.sender, sender, bounds);
    const auto b = keysOf(AirSide::Receiver, call.receiver, receiver, bounds);
    SampleTime previous = 0;
    for (const auto& member : outcomes.members) {
        if (member.span.begin < previous || member.span.end <= member.span.begin)
            throw std::invalid_argument("invalid member span");
        bounds.cuts.push_back(member.span.begin);
        bounds.cuts.push_back(member.span.end);
        previous = member.span.end;
    }
    AirCost cost;
    cost.rows = airTimeline(sender.spans, receiver.spans, bounds.elapsed, bounds.cuts);
    classify(cost, bounds, a, b, outcomes);
    cost.check = checkTimeline(cost.rows, bounds.elapsed);
    cost.late = bounds.late;
    return cost;
}

}  // namespace ultra::sweep
