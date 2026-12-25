#pragma once

// What control asks of the receiver side (station_impl.hpp's threadings): the call's acceptance,
// a data expectation or an ACK window, applied in order before the receiver's next push.

#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/band_receiver.hpp"
#include "rx/read_budget.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "session/control_check.hpp"
#include "sync/cfo_tracker.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// A peer's frame as rx measured its chirp (FrameEvidence): its band, air start, CFO and span.
struct HeardChirp {
    Band band;
    SampleTime start;
    double cfo_hz;
    double span_hz;  // NaN when rx reported none (a join's)
};

// The prior a chirp this station named Short is read at (rx::Expectation::short_chirp): the CFO of
// the peer frame it was named from, that frame's span (the full acquisition range,
// sync::kMaxChirpCfoHz, without one) grown by the dial's drift up to the latest the named frame
// can start after `from`: this station's own frame on its band, its deaf-after and the protocol's
// answer envelope past it.
sync::CfoPrior namedChirpPrior(const HeardChirp& frame, SampleTime from);

// What session accepts now, for the receiver thread to apply at its next push.
struct AcceptanceRequest {
    session::Acceptance kind = session::Acceptance::None;
    wire::StationHash peer = wire::kNoStation;
    SampleTime from = 0;         // the stream sample from which it holds
    std::uint16_t call_seq = 0;  // FromPeer: the call's seq, with the peer its identity
    // The short call's frame awaited, at its code (session::CallControl::acceptanceCode).
    std::optional<wire::ControlCode> short_code = std::nullopt;
    // The short call's signatures awaited (session::SignatureCheck): a call to this station, and
    // the callee whose answer is awaited (kNoStation: none).
    bool signature_calls = false;
    wire::StationHash answer_from = wire::kNoStation;
    wire::StationHash ident_from = wire::kNoStation;  // an ended call's peer, still to name itself
    session::CallKeys keys{};  // the station's and its call's (session::CallControl::keys)
    // That frame's chirp named Short (session::CallControl::acceptanceChirp): read at this prior,
    // the CFO of the peer frame it was named from (StationCore::Impl::shortChirpPrior).
    std::optional<sync::CfoPrior> short_chirp = std::nullopt;
    // This station's answer signature named a cap (session::CallControl::offeredBurst): a burst
    // from a caller unknown until its header is read is expected too.
    std::optional<RungCode> first_burst = std::nullopt;
};

// Anything else control asks of the receiver side, applied in order before its next push: a call's
// data expectation (from a stream sample), the short chirp its ACK named for the peer's next burst
// (from a stream sample, under the expectation in force: rx::RobustReceiver::nameShortChirp, no
// new epoch) or an ACK window.
struct ReceiverRequest {
    enum class Kind : std::uint8_t { Acceptance, Expectation, ShortChirp, AckWindow };
    Kind kind = Kind::Acceptance;
    std::optional<Band> band = std::nullopt;  // the call's, to follow; none outside a call
    AcceptanceRequest acceptance{};
    rx::Expectation expectation{};
    std::optional<sync::CfoPrior> short_chirp = std::nullopt;  // ShortChirp's (none: Full alone)
    SampleTime from = 0;
    // An Expectation's: the first burst that made its call, whose session starts with it.
    rx::FirstBurstId first_burst = rx::kNoFirstBurst;
    rx::AckWindow window{};
    std::uint32_t turn = 0;  // the window's: its one event answers this turn alone
};

// The station whose receiver applies a request: who it is, and its time to read (readBudget; rx.md,
// Read budget).
struct ReadingStation {
    wire::StationHash me;
    rx::ReadBudget budget{};
    Band band = Band::Wide;
    const rate::OfdmReducer* reducer = nullptr;
};
// The control codes a session::ControlCheck at `short_code` can pass: the ordinary two, and the
// short call's frame it awaits, at its code.
std::vector<fec::CodeSpec> controlCodes(std::optional<wire::ControlCode> short_code);
// Outside DATA, the acceptance judges each frame. A signature can name an expected station.
// Only a caller awaiting the short answer knows its header and padding at the selected code.
// It uses one constrained read within the same budget as the ordinary read.
rx::Expectation callExpectation(const AcceptanceRequest& request, const ReadingStation& station);
// Sets the request's expectation (callExpectation) on the receiver from its `from`. A FromPeer
// request opens a session (control sends one only on a change: a call begun, a call answered,
// another peer), so the receiver's drift model starts again there: the peer's sound card is
// another, and no burst whose chirp starts before `from` (the previous acceptance's) teaches it
// (rx::newSession). The receiver is a station's BandReceiver following the request's band, or one
// band's RobustReceiver.
template <typename Receiver>
void applyAcceptance(Receiver& receiver, const AcceptanceRequest& request,
                     const ReadingStation& station) {
    receiver.setExpectation(callExpectation(request, station), request.from);
    if (request.kind == session::Acceptance::FromPeer) receiver.newSession(request.from);
}
// Applies `request` on the receiver side, whose stream has reached `consumed`: the receiver follows
// its band first. Returns false for an ACK window the stream already passed by more than
// AckReceiver::kIdleHistory, which is not set: it could not be searched whole, and its burst's
// answer is a miss.
bool applyRequest(rx::BandReceiver& receiver, rx::AckReceiver& acks, const ReceiverRequest& request,
                  const ReadingStation& station, SampleTime consumed);

}  // namespace ultra::engine
