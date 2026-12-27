// Two stations handing the turn back and forth over a channel that loses frames (docs/design/
// link.md, Turn hand-over): no key-down ever meets the other station's, or lands while it is deaf,
// whatever is lost; and a channel that loses nothing carries every batch both ways.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_types.hpp"
#include "session/turn_keeper.hpp"
#include "wire/control_frame.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::session {

namespace {

constexpr SampleTime kStep = 480;
constexpr SampleTime kWordSamples = 100'000;  // a Grant, an Empty, a Disconnect
constexpr SampleTime kAnswerSamples = 60'000;
constexpr SampleTime kBurstSamples = 250'000;
constexpr SampleTime kQuiet = 12'000'000;  // nothing keyed this long: the call is over
constexpr SampleTime kDecodeLag = 20'000;  // the longest from a frame's arrival to its decision
constexpr int kSenderTries = 6;
constexpr int kBatchBursts = 3;

class Dice {
   public:
    explicit Dice(std::uint64_t seed) : state_(seed) {}
    SampleTime below(SampleTime n) {
        return static_cast<SampleTime>(splitmix64Next(state_) % static_cast<std::uint64_t>(n));
    }
    bool percent(int p) { return below(100) < p; }

   private:
    std::uint64_t state_;
};

enum class Kind : std::uint8_t { Burst, Answer, Word, Disconnect };

struct KeyDown {
    Kind kind;
    std::uint16_t turn;
    wire::TurnOver word{};
    SampleTime start = 0;
    SampleTime end = 0;
};

struct Station {
    explicit Station(DataRole role) : keeper(role) {}

    TurnKeeper keeper;
    SampleTime deaf_after = 0;
    int batches = 0;  // still to send
    int unsent = 0;   // of all it had, not yet acknowledged whole
    int bursts = 0;   // of the running batch, not yet answered
    int tries = 0;
    SampleTime ready = 0;             // the peer hears again
    std::optional<SampleTime> waits;  // for an answer, until then
    std::optional<SampleTime> owes;   // an answer, due then
    std::optional<KeyDown> on_air{};
    SampleTime hears_at = 0;
    bool ended = false;
    std::optional<KeyDown> arriving{};  // the peer's, not yet decided
    SampleTime decided_at = 0;
};

struct Outcome {
    int overlaps = 0;
    int two_holders = 0;
    int batches_left = 0;
    int turns = 0;
};

class Exchange {
   public:
    Exchange(std::uint64_t seed, int loss_percent)
        : dice_(seed),
          loss_(loss_percent),
          path_(dice_.below(wire::kMaxPropagation + 1)),
          stations_{Station(DataRole::Sender), Station(DataRole::Receiver)} {
        for (Station& s : stations_) {
            s.deaf_after = dice_.below(50'000);
            s.batches = 1 + static_cast<int>(dice_.below(4));
            s.unsent = s.batches;
        }
        --stations_[0].batches;  // the call's first transfer
        stations_[0].bursts = kBatchBursts;
    }

    Outcome run() {
        for (now_ = 0; now_ < last_key_ + kQuiet; now_ += kStep) {
            for (std::size_t me = 0; me < 2; ++me) {
                land(me);
                decide(me);
                if (!stations_[me].ended && !stations_[me].on_air) act(me);
            }
            if (stations_[0].keeper.holds() && stations_[1].keeper.holds()) ++outcome_.two_holders;
        }
        outcome_.batches_left = stations_[0].unsent + stations_[1].unsent;
        outcome_.turns = std::max(stations_[0].keeper.turn(), stations_[1].keeper.turn());
        return outcome_;
    }

   private:
    SampleTime lateness() { return dice_.below(wire::kMaxAnswerLateness - 2 * kStep); }

    // The peer of `me` as the one that grants or is granted to.
    link::GrantTiming timing(std::size_t granter) const {
        return {.granter_deaf_after = stations_[granter].deaf_after,
                .grantee_deaf_after = stations_[1 - granter].deaf_after,
                .burst = kBurstSamples,
                .answer = kAnswerSamples,
                .grant = kWordSamples};
    }

    void key(std::size_t me, KeyDown key_down, SampleTime samples) {
        const Station& peer = stations_[1 - me];
        key_down.start = now_;
        key_down.end = now_ + samples;
        // It would meet the peer's own, or start before the peer hears again.
        if (peer.on_air || now_ + path_ < peer.hears_at) ++outcome_.overlaps;
        stations_[me].on_air = key_down;
        last_key_ = now_;
    }

    // This station's key-down is over: its report here, and the frame at the peer.
    void land(std::size_t me) {
        Station& self = stations_[me];
        if (!self.on_air || now_ < self.on_air->end) return;
        const KeyDown sent = *self.on_air;
        self.on_air.reset();
        self.hears_at = sent.end + self.deaf_after;
        if (sent.kind == Kind::Disconnect) self.ended = true;
        if (sent.kind == Kind::Word && sent.word.word == wire::TurnWord::Grant)
            self.keeper.grantSent(sent.end, timing(me));
        if (sent.kind == Kind::Burst)
            self.waits =
                link::replyWindow(sent.end, self.deaf_after).latest + kAnswerSamples + kDecodeLag;
        Station& peer = stations_[1 - me];
        if (peer.ended || peer.on_air || dice_.percent(loss_)) return;
        peer.arriving = sent;
        peer.decided_at = now_ + path_ + dice_.below(kDecodeLag - path_);
    }

    void decide(std::size_t me) {
        Station& self = stations_[me];
        if (!self.arriving || now_ < self.decided_at) return;
        const KeyDown sent = *self.arriving;
        self.arriving.reset();
        const SampleTime error = dice_.below(2 * wire::kReplyGuard + 1) - wire::kReplyGuard;
        hear(me, sent, sent.end + path_ + error);
    }

    void hear(std::size_t me, const KeyDown& sent, SampleTime end) {
        Station& self = stations_[me];
        const SampleTime free_at = link::replyNotBefore(end, stations_[1 - me].deaf_after);
        const TurnState state = self.keeper.state();
        switch (sent.kind) {
            case Kind::Disconnect:
                self.ended = true;
                return;
            case Kind::Word:
                if (!self.keeper.heard(sent.word, end, timing(1 - me))) return;
                self.waits.reset();
                self.tries = 0;
                self.ready = free_at + (state == TurnState::Granting ? 0 : lateness());
                return;
            case Kind::Burst:
                if (state == TurnState::Waiting ? sent.turn != self.keeper.turn() + 1
                                                : sent.turn != self.keeper.turn())
                    return;
                if (self.keeper.holds() && state != TurnState::Granting) return;
                self.keeper.burstHeard();
                self.owes = free_at + lateness();
                return;
            case Kind::Answer:
                if (!self.waits || sent.turn != self.keeper.turn()) return;
                self.keeper.acknowledged();
                self.waits.reset();
                self.tries = 0;
                self.ready = free_at;
                if (--self.bursts > 0) return;
                self.keeper.batchDone();
                --self.unsent;
                return;
        }
    }

    void act(std::size_t me) {
        Station& self = stations_[me];
        self.keeper.advance(now_ - kDecodeLag);
        if (self.owes && now_ >= *self.owes) {
            self.owes.reset();
            key(me, {Kind::Answer, self.keeper.turn()}, kAnswerSamples);
            return;
        }
        if (self.waits) {
            if (now_ <= *self.waits) return;
            self.waits.reset();
            self.ready = link::replyNotBefore(now_, stations_[1 - me].deaf_after);
        }
        if (now_ < self.ready) return;
        switch (self.keeper.state()) {
            case TurnState::Sending:
                if (++self.tries > kSenderTries)
                    key(me, {Kind::Disconnect, self.keeper.turn()}, kWordSamples);
                else
                    key(me, {Kind::Burst, self.keeper.turn()}, kBurstSamples);
                return;
            case TurnState::Granted:
                actGranted(me);
                return;
            case TurnState::Holding:
            case TurnState::Granting:
                actHolder(me);
                return;
            case TurnState::Receiving:
            case TurnState::Silent:
            case TurnState::Waiting:
                return;
        }
    }

    void actGranted(std::size_t me) {
        Station& self = stations_[me];
        const bool sends = self.bursts > 0 || self.batches > 0;
        if (sends && self.keeper.mayBurst(now_ + kBurstSamples)) {
            if (self.bursts == 0) {
                --self.batches;
                self.bursts = kBatchBursts;
            }
            self.keeper.burstTaken();
            key(me, {Kind::Burst, self.keeper.turn()}, kBurstSamples);
        } else if (!sends && self.keeper.mayDecline(now_)) {
            word(me, wire::TurnWord::Empty);
            self.keeper.emptyTaken();
        }
    }

    void actHolder(std::size_t me) {
        Station& self = stations_[me];
        const bool idle = self.batches == 0 && stations_[1 - me].batches == 0;
        if (self.keeper.maySendNext() && self.batches > 0 && dice_.percent(50)) {
            --self.batches;
            self.bursts = kBatchBursts;
            self.keeper.sendNext();
        } else if (self.keeper.mayGrant(now_ - kDecodeLag) &&
                   !(idle && self.keeper.state() == TurnState::Holding)) {
            self.keeper.grantTaken();
            word(me, wire::TurnWord::Grant);
        } else if (self.keeper.mayStart(now_ - kDecodeLag)) {
            key(me, {Kind::Disconnect, self.keeper.turn()}, kWordSamples);
        }
    }

    void word(std::size_t me, wire::TurnWord what) {
        const TurnKeeper& keeper = stations_[me].keeper;
        key(me,
            {Kind::Word, keeper.turn(), {what, keeper.turn(), keeper.attempt(), RungCode{1}, 0}},
            kWordSamples);
    }

    Dice dice_;
    int loss_;
    SampleTime path_;
    std::array<Station, 2> stations_;
    SampleTime now_ = 0;
    SampleTime last_key_ = 0;
    Outcome outcome_;
};

}  // namespace

ULTRA_TEST(aCleanChannelCarriesEveryBatchBothWays) {
    constexpr std::uint64_t kCalls = 40;
    for (std::uint64_t seed = 1; seed <= kCalls; ++seed) {
        const Outcome outcome = Exchange(seed, 0).run();
        CHECK(outcome.batches_left == 0 && outcome.turns > 0);
        CHECK(outcome.overlaps == 0 && outcome.two_holders == 0);
    }
}

ULTRA_TEST(noLossMakesTwoStationsKeyAtOnce) {
    constexpr std::uint64_t kCalls = 400;
    int overlaps = 0;
    int two_holders = 0;
    int turns = 0;
    for (std::uint64_t seed = 1; seed <= kCalls; ++seed) {
        const auto loss = static_cast<int>(10 + seed % 60);
        const Outcome outcome = Exchange(seed, loss).run();
        overlaps += outcome.overlaps;
        two_holders += outcome.two_holders;
        turns += outcome.turns;
    }
    CHECK(overlaps == 0);
    CHECK(two_holders == 0);
    CHECK(turns > static_cast<int>(kCalls) / 2);  // the calls did hand the turn over
}

}  // namespace ultra::session
