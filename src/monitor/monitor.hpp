#pragma once

// A station that only listens (docs/design/monitor.md): it reads the calls between other stations
// from the received audio. It holds no transmit code, no clock, no thread and no file; what it says
// does not depend on how the audio is cut into pushes.

#include <array>
#include <cstddef>
#include <deque>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "monitor/block_judge.hpp"
#include "monitor/call_book.hpp"
#include "monitor/ear.hpp"
#include "monitor/heard.hpp"
#include "monitor/key_ring.hpp"

namespace ultra::monitor {

class Monitor {
   public:
    // Listens on both bands at once.
    Monitor();

    // The next received audio at 48 kHz; appends what it told to `heard`.
    void push(std::span<const float> audio, std::vector<Heard>& heard);
    // The stream ended: decides what is still pending.
    void finish(std::vector<Heard>& heard);

    // The calls, in the order they were first heard.
    const std::deque<Call>& calls() const { return book_.calls(); }

   private:
    // The burst being read on a band, by its chirp: a chirp before it can be decided within it.
    struct Burst {
        std::optional<SampleTime> start{};
        wire::StationHash from = wire::kNoStation;
        wire::StationHash to = wire::kNoStation;
        std::optional<RungCode> rung{};
        std::size_t members = 0;
        CallNumber call = kNoCall;
        bool opens_call = false;
    };
    struct Side {
        std::unique_ptr<Ear> ear;
        UnopenedBlocks unopened;
        Burst burst;
    };
    struct SenderCfo {
        wire::StationHash station;
        double cfo_hz;
    };

    void step(std::span<const float> audio, std::vector<Heard>& heard);
    void takeFrames(Side& side, std::span<const rx::RxEvent> frames, std::vector<Heard>& heard);
    void takeFrame(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard);
    void takeHead(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard);
    void takeControl(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard);
    void takeData(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard);
    void takeUnread(Side& side, const rx::RxEvent& event, std::vector<Heard>& heard);
    void takeAck(Side& side, const rx::AckEvent& event, std::vector<Heard>& heard);
    void endBurst(Side& side, const rx::RxEvent& last);
    // A DATA block sealed under `key`, heard as `base` says.
    void deliver(PathKey key, std::span<const std::uint8_t> info, bool late, Heard base,
                 std::vector<Heard>& heard);
    // The blocks set aside that a key now held opens.
    void openLate(Side& side, std::vector<Heard>& heard);
    void end(Call& call, CallEnd how, Heard base, std::vector<Heard>& heard);
    void noteNames(const wire::ControlFrame& frame);
    void noteCfo(wire::StationHash station, double cfo_hz);
    std::optional<double> cfoOf(wire::StationHash station) const;

    KeyRing keys_;
    CallBook book_;
    std::array<Side, kBands.size()> sides_;
    std::vector<SenderCfo> cfos_;  // the latest heard last
    SampleTime now_ = 0;
    std::vector<rx::RxEvent> frames_;
    std::vector<rx::AckEvent> acks_;
};

}  // namespace ultra::monitor
