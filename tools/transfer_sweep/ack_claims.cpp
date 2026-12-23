#include "transfer_sweep/ack_claims.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>

#include "link/arq.hpp"
#include "sweep_common/stations.hpp"
#include "wire/field_widths.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceDisposition;
using engine::TraceKind;

void fail(AckChecks& result, double seconds) {
    if (!result.false_ack_s || seconds < *result.false_ack_s) result.false_ack_s = seconds;
}

bool sameBytes(const CallTrace& a, const CallTrace& b) {
    return a.offset == b.offset && a.length == b.length;
}

// A re-cut starts a new sequence of frames. Moving to it abandons any earlier holes.
// Index by the sender's unwrapped seq, so neither a group wrap nor a repeated slot
// can give one mask bit two byte ranges.
struct Epoch {
    struct Frame {
        const CallTrace* member;
        bool started;
    };

    std::size_t first = 0;
    std::vector<Frame> frames;
    std::size_t proved = 0;  // cumulative prefix already checked against a smaller accepted union

    bool check(const wire::AckWord& word, const FileCoverage& held,
               std::span<const CallTrace> newly) {
        // There is at most one possible next in the last kMaxSpan frames through one past
        // the last sent. The group is the low six bits of that next (wire/ack_word.hpp).
        constexpr std::size_t kGroups = 64;
        static_assert(link::kMaxSpan < kGroups);
        if (word.group >= kGroups || (word.frame_mask & 1U) != 0) return false;
        const auto behind = (first + frames.size() + kGroups - word.group) % kGroups;
        if (behind > frames.size()) return false;
        const auto next = frames.size() - behind;
        const auto accepted = [&held](const Frame& frame) {
            return frame.started && held.holds(frame.member->offset, frame.member->length);
        };
        for (std::size_t i = proved; i < next; ++i)
            if (!accepted(frames[i])) return false;
        proved = std::max(proved, next);
        for (std::size_t bit = 1; bit < wire::kAckMaskBits; ++bit) {
            if ((word.frame_mask >> bit & 1U) == 0) continue;
            if (bit >= behind || !accepted(frames[next + bit])) return false;
        }
        // The sender emits newly acknowledged frames in sequence order. Each one must
        // be in this particular claim, even if the receiver also holds other bytes.
        const auto claimed = [&](std::size_t i) {
            if (i < next) return true;
            const auto bit = i - next;
            return bit < wire::kAckMaskBits && ((word.frame_mask >> bit) & 1U) != 0;
        };
        for (std::size_t i = 0; i < frames.size() && !newly.empty(); ++i) {
            if (claimed(i) && sameBytes(*frames[i].member, newly.front())) newly = newly.subspan(1);
        }
        return newly.empty();
    }
};

// The frames one sender has sent. A call set up again after an unanswered first burst sends its
// stream from seq 0, under a new generation (session.md, Longer streams).
struct History {
    std::array<Epoch, wire::kEpochs> epochs{};
    std::uint8_t current = engine::kTraceUnsetEpoch;
    std::size_t next = 0;
    std::optional<std::uint32_t> call{};

    void add(const CallTrace& burst, const CallTrace& member, bool started) {
        if (call != burst.call) *this = History{.call = burst.call};
        auto& epoch = epochs.at(burst.epoch);
        if (current != burst.epoch) {
            current = burst.epoch;
            epoch = Epoch{};
            epoch.first = next;
        }
        if (member.seq == next) {
            epoch.frames.push_back({&member, started});
            ++next;
            return;
        }
        if (member.seq < epoch.first || member.seq > next)
            throw std::invalid_argument("ambiguous sent sequence");
        auto& frame = epoch.frames.at(member.seq - epoch.first);
        if (!sameBytes(*frame.member, member))
            throw std::invalid_argument("ambiguous sent sequence");
        // A repeat may be the first attempt to reach the air, or itself be stopped.
        frame.started = frame.started || started;
    }
};

// What an old receiver held proves nothing of a new one's words.
void forgetProof(History& sent) {
    for (Epoch& epoch : sent.epochs)
        epoch.proved = 0;
}

// The bytes one receiver holds. Set up under another generation it is a new one, holding nothing.
struct Holdings {
    FileCoverage bytes;
    std::optional<std::uint32_t> call{};

    // Whether that generation is a new one.
    bool under(std::uint32_t generation, const StreamLayout& stream) {
        const bool fresh = call && *call != generation;
        if (fresh) bytes = FileCoverage(stream);
        call = generation;
        return fresh;
    }
};

std::vector<AckClaim> replies(const AuditCall& call) {
    std::vector<AckClaim> result;
    const auto records = call.receiver.records;
    for (std::size_t i = 0; i < records.size(); ++i) {
        const auto& ack = records[i];
        if (ack.kind != TraceKind::AckSent ||
            airSeconds(ack.at, call.receiver.clock_ppm) > call.elapsed_s)
            continue;
        const auto* key = i == 0 ? nullptr : &records[i - 1];
        const bool valid = key && key->kind == TraceKind::KeyedSpan &&
                           key->key == engine::TraceKey::Ack && key->call == ack.call &&
                           key->at == ack.at && key->begin >= 0 && key->begin < key->at &&
                           ack.word_set;
        result.push_back({i, valid ? key->begin : ack.at, valid});
    }
    return result;
}

// Repeated identical ACKs are normal: in different turns, and in one turn when the sender keyed
// again after a word it never heard (frame 3 of a short call). A word must have started after the
// sender's last key-down ended, at `heard_from`, and finished by this verdict, comparing the two
// card clocks.
std::optional<std::size_t> origin(const AuditCall& call, std::span<const AckClaim> replies,
                                  const CallTrace& burst, SampleTime heard_from,
                                  const CallTrace& verdict) {
    if (!verdict.word_set || verdict.word.type != wire::AckType::Ack ||
        burst.call != verdict.call || burst.turn != verdict.turn)
        return std::nullopt;
    const double after = airSeconds(std::max(burst.at, heard_from), call.sender.clock_ppm);
    const double by = airSeconds(verdict.at, call.sender.clock_ppm);
    std::optional<std::size_t> match;
    for (std::size_t i = 0; i < replies.size(); ++i) {
        const auto& sent = call.receiver.records[replies[i].record];
        if (!replies[i].valid || sent.word != verdict.word ||
            airSeconds(replies[i].begin, call.receiver.clock_ppm) < after ||
            airSeconds(sent.at, call.receiver.clock_ppm) > by)
            continue;
        if (match) return std::nullopt;
        match = i;
    }
    return match;
}

using Ranges = std::span<const CallTrace>;

std::vector<Ranges> matchClaims(AckChecks& result, const AuditCall& call) {
    std::vector<Ranges> uses(result.claims.size());
    const auto records = call.sender.records;
    const CallTrace* burst = nullptr;
    SampleTime keyed_until = 0;
    for (std::size_t i = 0; i < records.size(); ++i) {
        const auto& row = records[i];
        const double at = airSeconds(row.at, call.sender.clock_ppm);
        if (at > call.elapsed_s) continue;
        if (row.kind == TraceKind::KeyedSpan) keyed_until = row.at;
        if (row.kind == TraceKind::DataKeyDown) burst = &row;
        if (row.kind == TraceKind::Acknowledged) fail(result, at);
        if (row.kind != TraceKind::AckDisposition) continue;
        if (row.disposition == TraceDisposition::Applied ||
            row.disposition == TraceDisposition::OwnRung) {
            const auto match =
                burst ? origin(call, result.claims, *burst, keyed_until, row) : std::nullopt;
            if (!match) fail(result, at);
            const auto start = i + 1;
            while (i + 1 < records.size() && records[i + 1].kind == TraceKind::Acknowledged) {
                const auto& range = records[++i];
                if (range.turn != row.turn || range.call != row.call || range.at != row.at)
                    fail(result, at);
            }
            if (match) uses[*match] = records.subspan(start, i + 1 - start);
        }
        burst = nullptr;
    }
    return uses;
}

// The callee knows the caller's name from a decoded Connect, or once all of its bytes arrived.
void checkProof(AckChecks& result, const AuditCall& call) {
    const auto prefix = call.stream.callsignBytes();
    if (prefix == 0 || !call.identified || call.identified->by_connect) return;
    FileCoverage held(call.stream);
    for (const auto& row : call.receiver.records)
        if (row.kind == TraceKind::Accepted && row.at <= call.identified->at)
            (void)held.acknowledge(row.offset, row.length);
    if (!held.holds(0, prefix))
        fail(result, airSeconds(call.identified->at, call.receiver.clock_ppm));
}

}  // namespace

AckChecks checkAcks(const AuditCall& call, const SentData& data) {
    AckChecks result;
    result.claims = replies(call);
    checkProof(result, call);
    const auto uses = matchClaims(result, call);
    Holdings holdings{FileCoverage(call.stream)};
    const FileCoverage& held = holdings.bytes;
    History sent;
    std::size_t member = 0;
    std::size_t read = 0;
    for (std::size_t i = 0; i < result.claims.size(); ++i) {
        auto& claim = result.claims[i];
        const double start = airSeconds(claim.begin, call.receiver.clock_ppm);
        while (member < data.planned.size() &&
               airSeconds(data.planned[member].end, call.sender.clock_ppm) <= start) {
            const auto& slot = data.planned[member++];
            sent.add(call.sender.records[slot.burst], call.sender.records[slot.record],
                     slot.started);
        }
        while (read < claim.record && call.receiver.records[read].at < claim.begin) {
            const auto& row = call.receiver.records[read++];
            if (row.kind != TraceKind::Accepted) continue;
            if (holdings.under(row.call, call.stream)) forgetProof(sent);
            if (!holdings.bytes.acknowledge(row.offset, row.length))
                throw std::invalid_argument("invalid accepted range");
        }
        if (holdings.under(call.receiver.records[claim.record].call, call.stream))
            forgetProof(sent);
        const auto& word = call.receiver.records[claim.record].word;
        if (claim.valid && word.type == wire::AckType::Ack) {
            // Once the caller's name arrived, no ACK precedes its acceptance; until then the word
            // must own to the hole at offset zero, which the epoch's check compares with `held`.
            // Before any DATA there is nothing to claim: the check then asks for exactly that.
            const auto prefix = call.stream.callsignBytes();
            const bool identified = prefix == 0 || !held.holds(0, prefix) ||
                                    (call.identified && call.identified->at < claim.begin);
            claim.valid = identified && word.move_epoch < wire::kEpochs &&
                          (sent.next == 0 || !sent.epochs[word.move_epoch].frames.empty()) &&
                          sent.epochs[word.move_epoch].check(word, held, uses[i]);
        }
        if (!claim.valid) fail(result, start);
    }
    return result;
}

}  // namespace ultra::sweep
