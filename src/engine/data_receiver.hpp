#pragma once

// The answerer's side of a transfer (docs/design/engine.md, The receiver's turn): one burst at a
// time from rx's events, its DATA members into link's ArqReceiver and FileAssembler, link's
// RungCommander and rate's RobustRate once per closed burst, then the ACK's word and its time. No
// audio and no threads: the engine's control step drives it.

#include <cstdint>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/rung_command.hpp"
#include "link/turns.hpp"
#include "rate/decode_odds.hpp"
#include "rate/robust_rate.hpp"
#include "rx/data_reducer.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "wire/ack_word.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// A closed burst's answer: the word and when it may start on the air, sealed with `key`.
struct AckJob {
    wire::AckWord word;
    std::uint32_t key;
    SampleTime not_before;
    std::uint32_t rx_burst = 0;  // the burst it answers (the call trace's)
};

// A burst the receiver closed, answered or not (the call trace's Settled): its descriptor lost
// or not, its members read at `read_rung` (none when only a descriptor came).
struct BurstSettled {
    std::uint32_t rx_burst;
    SampleTime chirp_at;  // the anchor's sync, in air time
    std::optional<RungCode> read_rung;
    std::optional<RungCode> descriptor_rung;
    std::optional<std::uint8_t> descriptor_epoch;
    std::uint16_t decoded;  // members decoded and accepted by wire
    std::uint16_t failed;   // the other members
    std::uint16_t reread;   // members rx read again from the decoder's soft output
    std::uint16_t rescued;  // of those, the decoded (within `decoded`)
};

// What one event did.
struct DataOutcome {
    // A DATA member of this call and epoch decoded: the link-lost timer's evidence.
    bool evidence = false;
    std::optional<AckJob> ack;  // the burst closed with an end to answer from
    // Which rung each mark names changed: the engine installs the new expectation.
    bool expectation_changed = false;
    std::uint32_t rx_burst = 0;           // the burst this event is read in (the trace's)
    std::optional<BurstSettled> settled;  // the burst this event closed
    // Stream intervals ARQ delivered on this event, in order.
    std::vector<link::ArqSender::Interval> covered;
};

class DataReceiver {
   public:
    // `setup`: the answerer's DataSetup; `me`: this station; `reducer`: the station's for the
    // data geometry, borrowed into every OFDM burst expected (null: no readings).
    DataReceiver(const session::DataSetup& setup, wire::StationHash me,
                 const rx::DataReducer* reducer = nullptr);
    // The commander's BurstLength reads this receiver: it stays where it was built.
    DataReceiver(const DataReceiver&) = delete;
    DataReceiver& operator=(const DataReceiver&) = delete;
    DataReceiver(DataReceiver&&) = delete;
    DataReceiver& operator=(DataReceiver&&) = delete;
    ~DataReceiver() = default;

    // Whether rx's event is a data frame of this call (a data block, decoded or not): a control
    // frame is session's.
    static bool isData(const rx::RxEvent& event);
    // One data event of the call, in rx's order; `input_latency` converts its stream positions to
    // the air.
    DataOutcome event(const rx::RxEvent& event, SampleTime input_latency);

    // What rx should expect now: the call's control frames and its data frames (each under its
    // key), the burst each mark names, and every robust shape for a sender that stepped down.
    rx::Expectation expectation() const;

    // A burst being read (its chirp heard, not yet closed): when its sender surely hears again,
    // from its start plus the longest robust burst, its deaf-after and the guard; else 0. For a
    // hang-up that cannot wait for the burst to close (Codex on f6541dd6).
    SampleTime openBurstAnswerBound(SampleTime input_latency) const;

    // The call is ended here (the operator hung up): every later burst's answer is a Close, timed
    // as its ACK would be (docs/design/link.md, Close).
    void closeCall() { closing_ = true; }
    const link::PeerTiming& timing() const { return timing_; }

    link::FileAssembler::Status status() const { return file_.status(); }
    std::span<const std::uint8_t> file() const { return file_.file(); }

   private:
    std::optional<AckJob> close(SampleTime input_latency, DataOutcome& outcome);
    std::pair<std::optional<RungCode>, std::optional<RungCode>> marks() const;

    wire::StationHash me_;
    wire::StationHash peer_;
    std::uint32_t control_key_;
    std::uint32_t data_key_;
    std::uint32_t ack_key_;
    link::PeerTiming timing_;
    link::ArqReceiver arq_;
    link::FileAssembler file_;
    link::RungCommander commander_;
    // Robust rate control, on a robust call. An OFDM call holds its first rung until M5 S5.
    std::optional<rate::RobustRate> rate_;
    const rx::DataReducer* reducer_;
    bool closing_ = false;
    double burst_clock_ratio_ = 1.0;
    std::uint32_t bursts_closed_ = 0;  // the call trace's rx_burst  // the closing burst's, read by
                                       // the commander's BurstLength
    // The burst being read: its events (rx reports them in order, all at one shape), and whether a
    // member decoded but wire refused it (rate then counts it as not decoded).
    std::vector<rx::RxEvent> burst_;
    std::vector<bool> refused_;
};

}  // namespace ultra::engine
