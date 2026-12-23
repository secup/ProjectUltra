// The ACK audit across a call set up again after an unanswered first burst: a new sender from seq
// 0 and a new receiver holding nothing, each under the new generation (session.md, Longer streams).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/ack_claims.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceKind;

CallTrace row(TraceKind kind, std::uint32_t call, SampleTime at) {
    CallTrace made{};
    made.kind = kind;
    made.call = call;
    made.at = at;
    return made;
}

struct Restarted {
    std::vector<CallTrace> tx;
    std::vector<CallTrace> rx;
    SentData data;

    void send(std::uint32_t call, SampleTime at, std::uint32_t seq, std::uint32_t offset,
              std::uint32_t length) {
        auto burst = row(TraceKind::DataKeyDown, call, at);
        burst.epoch = 0;
        auto frame = row(TraceKind::Member, call, at);
        frame.seq = seq;
        frame.offset = offset;
        frame.length = length;
        data.planned.push_back({tx.size(), tx.size() + 1, at, true});
        tx.push_back(burst);
        tx.push_back(frame);
    }

    void accept(std::uint32_t call, SampleTime at, std::uint32_t offset, std::uint32_t length) {
        auto taken = row(TraceKind::Accepted, call, at);
        taken.offset = offset;
        taken.length = length;
        rx.push_back(taken);
    }

    void reply(std::uint32_t call, SampleTime begin, std::uint8_t group) {
        auto key = row(TraceKind::KeyedSpan, call, begin + 5);
        key.begin = begin;
        key.key = engine::TraceKey::Ack;
        auto sent = row(TraceKind::AckSent, call, key.at);
        sent.word_set = true;
        sent.word.group = group;
        rx.push_back(key);
        rx.push_back(sent);
    }

    // The sender's own key-down, and the word it then took from the receiver.
    void keyAgain(std::uint32_t call, SampleTime begin) {
        auto key = row(TraceKind::KeyedSpan, call, begin + 5);
        key.begin = begin;
        key.key = engine::TraceKey::Control;
        tx.push_back(key);
    }

    void apply(std::uint32_t call, SampleTime at, std::uint8_t group) {
        auto verdict = row(TraceKind::AckDisposition, call, at);
        verdict.word_set = true;
        verdict.word.group = group;
        verdict.disposition = engine::TraceDisposition::Applied;
        tx.push_back(verdict);
    }

    bool falseAck() const {
        return checkAcks({{tx}, {rx}, rawStream(1000), 1.0}, data).false_ack_s.has_value();
    }
};

}  // namespace

// The second sender cuts the same bytes otherwise, at another rung.
ULTRA_TEST(aCallSetUpAgainSendsItsStreamFromTheStart) {
    Restarted call;
    call.send(1, 30, 0, 0, 152);
    call.send(1, 30, 1, 152, 24);
    call.send(2, 60, 0, 0, 176);
    call.accept(2, 65, 0, 176);
    call.reply(2, 70, 1);
    CHECK(!call.falseAck());
    call.rx.back().word.group = 2;  // two frames, as the first sender cut them
    CHECK(call.falseAck());
}

// What the first receiver held is no evidence for the second's word.
ULTRA_TEST(aNewReceiverCannotClaimWhatTheOldOneHeld) {
    Restarted call;
    call.send(1, 30, 0, 0, 100);
    call.accept(1, 35, 0, 100);
    call.send(2, 60, 0, 0, 100);
    call.reply(2, 70, 1);
    CHECK(call.falseAck());
    call.rx.front().call = 2;
    CHECK(!call.falseAck());
}

// Nor is what the first receiver's words had proved: its new one may claim nothing before DATA.
ULTRA_TEST(aNewReceiversWordIsCheckedFromTheStart) {
    Restarted call;
    call.send(1, 30, 0, 0, 100);
    call.accept(1, 35, 0, 100);
    call.reply(1, 40, 1);
    call.reply(2, 70, 1);
    CHECK(call.falseAck());
    call.rx.back().word.group = 0;
    CHECK(!call.falseAck());
}

// The caller misses the first reply and keys frame 3; the callee keys the same word again. Only the
// second can be the one heard, and two in that window are still ambiguous.
ULTRA_TEST(aWordKeyedAgainAfterTheSendersOwnKeyIsTheOneHeard) {
    Restarted call;
    call.send(1, 30, 0, 0, 100);
    call.accept(1, 35, 0, 100);
    call.reply(1, 40, 1);
    call.keyAgain(1, 50);
    call.reply(1, 60, 1);
    call.apply(1, 100, 1);
    CHECK(!call.falseAck());
    call.reply(1, 70, 1);
    CHECK(call.falseAck());
}

// A callee answers a burst it could not read before the caller has sent DATA (it was a Connect).
ULTRA_TEST(anAckBeforeAnyDataMayOnlyClaimNothing) {
    Restarted call;
    call.reply(1, 40, 0);
    CHECK(!call.falseAck());
    call.rx.back().word.group = 1;
    CHECK(call.falseAck());
    call.rx.back().word.group = 0;
    call.rx.back().word.frame_mask = 2;
    CHECK(call.falseAck());
}

}  // namespace ultra::sweep
