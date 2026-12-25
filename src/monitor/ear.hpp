#pragma once

// A listener's receivers on one band (docs/design/monitor.md, What it reads): the frames and bursts
// of any station, and the tone ACK after a burst whose two ends are known.

#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/turn_timing.hpp"
#include "monitor/block_judge.hpp"
#include "monitor/explained.hpp"
#include "monitor/key_ring.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

// A burst as its answer's window needs it: its end as the sender rendered it, and what of the
// sender is known.
struct HeardBurst {
    RungCode rung;
    std::size_t members;
    SampleTime end;
    bool opens_call;  // a CallBurst: a callee that lost its head does not answer
    std::optional<std::size_t> payload{};  // the stream's announced bytes, once known
    std::optional<SampleTime> deaf_after{};
};

class Ear {
   public:
    Ear(Band band, const KeyRing& keys);
    Ear(const Ear&) = delete;  // the receiver's acceptances point at judge_
    Ear& operator=(const Ear&) = delete;

    Band band() const { return band_; }
    void push(std::span<const float> audio, std::vector<rx::RxEvent>& frames,
              std::vector<rx::AckEvent>& acks);
    // Every frame that starts before it had its events.
    SampleTime decidedThrough() const { return receiver_.decidedThrough(); }
    bool frameUnderWay() const { return receiver_.frameUnderWay(0); }
    std::vector<std::vector<std::uint8_t>> takeSettled() { return judge_.takeSettled(); }

    // DATA from `sender` in a burst whose chirp starts at `start`: another sender's sound card is
    // another, so the clock model starts again with it.
    void noteSender(wire::StationHash sender, SampleTime start);
    // Where the answer to `burst` lies: from the first moment it may start to the last it may end.
    AirSpan answerSlot(const HeardBurst& burst) const;
    // Listens for the answer to `burst`, sealed under one of `keys`, at the answerer's CFO.
    void expectAck(const HeardBurst& burst, std::vector<std::uint32_t> keys, double cfo_hz);

   private:
    // The windows the burst's own sender searches (engine::DataSender), except that an unknown
    // deaf-after leaves every one a station may announce. `late`: where a receiver that lost a
    // short tail's head answers.
    struct AnswerWindows {
        link::ReplyWindow first;
        std::optional<link::ReplyWindow> late;
    };
    AnswerWindows answerWindows(const HeardBurst& burst) const;

    Band band_;
    BlockJudge judge_;
    rx::RobustReceiver receiver_;
    rx::AckReceiver acks_;
    wire::StationHash sender_ = wire::kNoStation;
};

}  // namespace ultra::monitor
