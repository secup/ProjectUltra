#pragma once

// What a frontend shows of a station while it runs (docs/design/engine.md, Status): one
// consistent copy of the call, and the level heard. Showing it decides nothing.

#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "rx/channel_sense.hpp"
#include "session/call_control.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

struct StationEvent;

// In bytes of the encoded stream: compressed, item headers included.
struct TransferProgress {
    bool sending = false;
    std::uint32_t done = 0;  // acknowledged without a gap (sending), or held (receiving)
    // None at a receiver whose caller named no size, or one past the field's reach.
    std::optional<std::uint32_t> total{};
    friend bool operator==(const TransferProgress&, const TransferProgress&) = default;
};

// What the station hears of others on its frequency. Clear means that nothing was heard: some
// signals the sensor cannot hear (rx.md, Is the frequency in use).
struct FrequencyStatus {
    rx::ChannelReading reading;
    std::optional<SampleTime> waiting_since;  // a call or an Ident waits for it to be clear
};

// A call that cannot key yet, however clear the frequency: the station keeps off air that others
// were left (docs/design/session.md).
struct CallWait {
    enum class Why : std::uint8_t {
        PeerMayAnswer,  // the last call's peer may still answer it, or name itself
        CallClosing,    // the last call's end still waits for the peer's turn to be over
    } why = Why::PeerMayAnswer;
    std::optional<SampleTime> until{};  // on the station's clock; unknown while the call closes
    friend bool operator==(const CallWait&, const CallWait&) = default;
};

struct StationStatus {
    session::CallState call = session::CallState::Idle;
    // A frame's chirp was heard and the frame is not decided yet, in a call or out of one.
    bool receiving = false;
    // What an incoming call gets now: the settings' until takeCalls(), Off after abort().
    session::Answering answering = session::Answering::Off;
    std::optional<FrequencyStatus> frequency;  // of a station that listens first
    std::optional<CallWait> call_waits;        // of the call being placed, nothing of it sent
    // This station keyed without its callsign, and nothing will name it by itself: after abort(),
    // or a closing Ident that missed its place. sendOwedIdent(), or the operator by voice.
    bool ident_owed = false;
    // Only in a call, from here on.
    wire::StationHash peer = wire::kNoStation;
    std::optional<wire::Callsign> callsign;  // the peer's: as dialled, or as it named itself
    std::uint16_t seq = 0;
    std::optional<Band> band;
    RungCode rung = kNoRung;             // the latest DATA burst's, sent or heard
    std::optional<double> heard_snr_db;  // the peer's latest decoded chirp as heard here (the
                                         // channel scale), not how the peer hears this station
    // While the call is up. The receipt of a sender's last byte ends its call in the same step:
    // FileSent tells that one.
    std::optional<TransferProgress> transfer;
};

// The status between control and its readers, and the peak between the callback and its one.
class StatusKeeper {
   public:
    // Control thread: the rung and the reading an event carries.
    void note(const StationEvent& event);
    RungCode rung() const { return rung_; }
    std::optional<double> heardSnrDb() const { return heard_snr_db_; }

    // Control thread: `next` replaces the copy, unless a reader holds it at this instant; the
    // next step, a period later, then does. Control never waits.
    void publish(const StationStatus& next);
    StationStatus read() const;  // any thread

    // The audio callback: samples as the receiver gets them.
    void noteHeard(std::span<const float> samples);
    float takePeak() { return peak_.exchange(0.0F, std::memory_order_relaxed); }

   private:
    RungCode rung_ = kNoRung;
    std::optional<double> heard_snr_db_;
    mutable std::mutex mutex_;
    StationStatus published_;
    std::atomic<float> peak_{0.0F};
};

}  // namespace ultra::engine
