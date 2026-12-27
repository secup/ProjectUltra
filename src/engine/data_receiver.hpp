#pragma once

// The answerer's side of a transfer (docs/design/engine.md, The receiver's turn): one burst at a
// time from rx's events, its DATA members into link's ArqReceiver and FileAssembler, link's
// RungCommander and rate's RobustRate once per closed burst, then the ACK's word and its time. No
// audio and no threads: the engine's control step drives it.

#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "engine/controller_side.hpp"
#include "engine/data_geometry.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/open_bursts.hpp"
#include "engine/receiver_request.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/rung_command.hpp"
#include "link/turns.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/decode_odds.hpp"
#include "rate/ofdm_controller.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rate/robust_rate.hpp"
#include "rx/data_reducer.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/read_budget.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "wire/ack_word.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

struct ClosedBurst;  // closed_burst.hpp

// A closed burst's answer: the word and when it may start on the air, sealed with `key`.
struct AckJob {
    wire::AckWord word;
    std::uint32_t key;
    const tx::AckShape* shape;  // the acknowledged burst's (tx::ackShapeFor its proven rung)
    SampleTime not_before;
    std::uint32_t rx_burst = 0;  // the burst it answers (the call trace's)
    SampleTime burst_at = 0;     // that burst's anchor, in air time
    // The word names the next burst's anchor Short (next_short): the burst's last decoded frame,
    // whose CFO the receiver reads that chirp at once this ACK is on the air (namedChirpPrior).
    std::optional<HeardChirp> named_from = std::nullopt;
    bool again = false;  // the first burst's, asked for again: dropped once the caller goes on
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
};

// What one event did.
// How one DATA member of a burst was read (the trace's): Refused is an FEC-decoded block wire
// would not parse or ARQ cannot place, a stale or foreign frame or a bug, never a channel loss.
enum class MemberReading : std::uint8_t { Failed, Decoded, Refused };

struct MemberRead {
    std::uint16_t slot = 0;  // its place among the burst's members, the descriptor not counted
    MemberReading reading = MemberReading::Failed;
    std::uint8_t epoch = 0;                // Decoded: its header's
    std::uint16_t seq = 0;                 // Decoded: as on the wire
    std::size_t copies = 1;                // Decoded: the receptions joined to decode it
    phy::MemberInformation information{};  // what it read (an OFDM member's), decoded or not
};

struct DataOutcome {
    // A DATA member of this call or a descriptor from its peer decoded: the link-lost timer's
    // evidence.
    bool evidence = false;
    std::optional<AckJob> ack;  // the burst closed with an end to answer from
    // Which rung each mark names changed: the engine installs the new expectation.
    bool expectation_changed = false;
    std::uint32_t rx_burst = 0;           // the burst this event is read in (the trace's)
    std::optional<BurstSettled> settled;  // the burst this event closed
    // Stream intervals ARQ delivered on this event, in order.
    std::vector<link::ArqSender::Interval> covered;
    // Frames ARQ newly held on this event, in order or ahead of a gap (the trace's).
    std::vector<link::ArqReceiver::Accepted> accepted;
    // The member this event read, if it was one (the trace's).
    std::optional<MemberRead> read;
    // The scripted wishes the burst this event closed triggered or resolved (the trace's).
    std::vector<ScriptedEvent> scripted;
};

// The station's rung command (StationSettings::receiver_commands, ofdm_rate,
// scripted_ofdm_wishes): without commands neither side's controller wishes, and without a policy
// the OFDM one does not; scripted wishes are a harness's, sent either way.
struct RateSetup {
    bool commands = true;
    std::optional<rate::OfdmRatePolicy> policy;
    std::vector<ScriptedWish> scripted;
};

class DataReceiver {
   public:
    // `setup`: the answerer's DataSetup; `me`: this station; `reducer`: the station's for the
    // data geometry, borrowed into every OFDM burst expected (null: no readings, and no
    // controller); `command`: the rung command; `read_budget`: the station's
    // (readBudget), on every expectation, robust or OFDM (none: every read runs).
    DataReceiver(const session::DataSetup& setup, wire::StationHash me,
                 const rate::OfdmReducer* reducer = nullptr, RateSetup command = {},
                 std::optional<rx::ReadBudget> read_budget = std::nullopt);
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
    // hang-up that cannot wait for the burst to close.
    SampleTime openBurstAnswerBound(SampleTime input_latency) const;

    // The stream goes on with what an earlier call left of it. Before the first event.
    void goOn(link::FileAssembler stream) { file_ = std::move(stream); }

    // A local hang-up or a rejected file makes this burst's answer and every retry a Close,
    // timed as its ACK would be (docs/design/link.md, Close).
    void closeCall() { closing_ = true; }
    // The assembler's terminal verdict is available before this burst's ACK is planned,
    // including a file whose last missing piece arrives before the last slot.
    bool mustClose() const { return closing_ || status() == link::FileAssembler::Status::Corrupt; }
    // DATA of a burst after the first: the caller had an answer.
    bool callerWentOn() const { return caller_went_on_; }
    const link::PeerTiming& timing() const { return timing_; }

    // The ACK this station sent ended at `ack_end` (its announced end, air): the next OFDM burst's
    // expectation searches its reply window for the burst without its anchor (chirplessWindow;
    // rx.md, OFDM bursts without the anchor), until a burst closes.
    void ackSent(SampleTime ack_end, SampleTime input_latency) {
        reply_window_ = chirplessWindow(band_, ack_end, timing_.my_deaf_after, input_latency);
    }
    // The ACK's anchor_optional (link.md, The anchor): whether the next burst, as the commander
    // now expects it, may come without its anchor after an ACK ending at `ack_end`, judged at the
    // tracker the call's latest OFDM burst left (rx::chirplessEligible). None yet, or a Close: no.
    bool anchorOptional(SampleTime ack_end, SampleTime input_latency) const {
        if (mustClose() || !path_cfo_) return false;
        rx::Expectation next = expectation();
        if (!next.ofdm_burst) return false;
        next.ofdm_burst->reply_window =
            chirplessWindow(band_, ack_end, timing_.my_deaf_after, input_latency);
        return rx::chirplessEligible(next, *path_cfo_);
    }

    link::FileAssembler::Status status() const { return file_.status(); }
    std::uint32_t heldBytes() const { return file_.heldBytes(); }
    std::optional<std::uint32_t> streamBytes() const { return file_.streamBytes(); }
    std::optional<wire::Callsign> caller() const { return file_.caller(); }
    bool namesCaller() const { return file_.namesCaller(); }
    std::vector<link::DeliveredItem> finishBurst() { return file_.finishBurst(); }
    std::span<const std::uint8_t> file() const { return file_.file(); }
    std::optional<link::KeptStream> kept() const { return file_.kept(); }

   private:
    MemberRead readMember(const rx::RxEvent& event);
    std::optional<AckJob> close(const OpenBurst& burst, SampleTime input_latency,
                                DataOutcome& outcome);
    // close() of a burst with no member event: its decoded descriptor alone, if any.
    void closeOnDescriptor(const rx::RxEvent& head, SampleTime input_latency, DataOutcome& outcome);
    // rate's wish from the closed burst, robust or OFDM, into the commander.
    void wish(const std::vector<rx::RxEvent>& events, const std::vector<bool>& refused,
              RungCode read_at, std::optional<RungCode> proven, DataOutcome& outcome);
    std::pair<std::optional<RungCode>, std::optional<RungCode>> marks() const;
    // A closed burst proved `rung` (`accepted`: a DATA member of it taken): a rung of the other
    // side hands the call over to that side's controller (rate.md, The crossing and the connect
    // pick).
    void settle(RungCode rung, bool accepted);
    // The last burst answered: its answer's AckJob::not_before, and whether it proved a rung.
    struct Answered {
        SampleTime from;
        bool proven;
        // Whether a burst is that transmission read again (its chirp found twice), neither answered
        // nor weighed again. The peer sends its next only after the answer, so any burst that
        // starts sooner is, even one timed too long because its descriptor was lost. An unproven
        // answer may be to a false chirp: a burst still on the air at `from` heard nothing.
        bool covers(SampleTime start, SampleTime end) const {
            return (proven ? start : end) <= from;
        }
    };
    AckJob answer(const tx::AckShape& shape, SampleTime end, ClosedBurst closed, RungCode own_rung);

    wire::StationHash me_;
    wire::StationHash peer_;
    Band band_;                    // the call's (session::DataSetup::band)
    std::uint16_t payload_bytes_;  // the call's announced stream (streamWindow)
    // A call its caller's first burst made: frame 3's code, until DATA of a second burst shows
    // the caller had its answer.
    std::optional<wire::ControlCode> asked_code_;
    bool caller_went_on_ = false;
    session::ControlCheck control_;
    std::uint32_t data_key_;
    std::uint32_t ack_key_;
    link::PeerTiming timing_;
    link::ArqReceiver arq_;
    link::FileAssembler file_;
    link::RungCommander commander_;
    // Both controllers live for the call; the active one is the settled rung's side. A call has no
    // type: its first rung only says which side starts.
    ControllerSide side_;
    rate::RobustRate rate_;
    bool commands_;  // RateSetup::commands: the controllers' wishes reach the ACK
    OfdmWishes wishes_;
    const rate::OfdmReducer* reducer_;
    std::optional<rx::ReadBudget> read_budget_;
    bool closing_ = false;
    double burst_clock_ratio_ = 1.0;  // the closing burst's, read by the commander's BurstLength
    // with the chirp length rx found it behind (a structure-acquired burst's reads Full: its end
    // comes from the anchor it would have had, anchorStart),
    // and its members, when a decoded descriptor announced them (fewer than W on a tail burst);
    // a full burst otherwise: a receiver that lost the descriptor answers from the W end.
    std::optional<std::size_t> burst_members_;
    sync::ChirpLength burst_chirp_ = sync::ChirpLength::Full;
    bool burst_closed_ = false;  // one has, answered or not
    std::optional<Answered> answered_;
    std::optional<rx::ReplyWindow> reply_window_;  // the last ACK's, until a burst closes
    std::optional<sync::CfoTracker> path_cfo_;     // the latest OFDM burst's (RxEvent::path_cfo)
    OpenBursts open_;                              // the bursts being read
};

}  // namespace ultra::engine
