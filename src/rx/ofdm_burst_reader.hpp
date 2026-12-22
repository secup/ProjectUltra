#pragma once

// One OFDM burst, found by its anchor or (S7) by its descriptor's LTS pair. The descriptor and
// each member have independent LTS pairs and decisions. All places share the clock captured at
// acquisition.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "rx/acceptance.hpp"
#include "rx/data_reducer.hpp"
#include "rx/ofdm_frame_reader.hpp"
#include "rx/prior_pool.hpp"
#include "rx/read_budget.hpp"
#include "rx/rx_event.hpp"
#include "sync/burst_line.hpp"
#include "sync/burst_places.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/lts_placement.hpp"
#include "sync/lts_search.hpp"
#include "wire/control_frame.hpp"
#include "wire/known_block.hpp"
#include "wire/station.hpp"

namespace ultra::rx {

// The reply window of the ACK the station just sent (link::replyWindow), in stream samples: a
// chirpless burst's descriptor starts in [from, to], `to` its latest start under the whole answer
// envelope (rx.md, OFDM bursts without the anchor).
struct ReplyWindow {
    SampleTime from;
    SampleTime to;
};

// A burst from a caller this station does not know yet (session.md, A short call): what its
// descriptor opened to, and the acceptance of the members after it.
struct FirstBurst {
    wire::StationHash from;  // the caller
    wire::Descriptor descriptor;
    Acceptance accepts;
};
// Opens a descriptor's block, its CRC and its parties checked, to that; nothing: not one.
using FirstContact = std::function<std::optional<FirstBurst>(std::span<const std::uint8_t> info)>;

// The header of the first burst that made the call, which its caller sends again until it is
// answered: its known bits and its opener.
struct RepeatedHead {
    wire::KnownBits known;
    FirstContact opens;
};

struct OfdmBurstExpectation {
    const phy::OfdmGeometry* geometry;
    phy::OfdmShape descriptor_shape;  // the engine supplies the same shape as TX
    fec::CodeSpec descriptor_code;
    RungCode settled_rung;  // the only DATA hypothesis on descriptor loss
    std::size_t window;     // W for this geometry, including repeated slots
    wire::StationHash from;
    wire::StationHash to;
    sync::ChirpOrder order;
    // DATA under the call key, at any announced OFDM rung. Empty under first_contact.
    Acceptance accepts;
    const DataReducer* reducer = nullptr;  // alive until the last pending reader is gone
    // Set: the window is also searched for a chirpless burst, at the call's CFO on this path
    // (PriorPool::cfo). The chirp detector runs either way: a sender that missed the ACK anchors
    // its next burst, at its own retry time.
    std::optional<ReplyWindow> reply_window = std::nullopt;
    // In place of `from` and `accepts` (rx.md, A burst from a new caller): the descriptor is read
    // with nothing known, and one lost opens no member.
    FirstContact first_contact{};
    // Beside `from` and `accepts`: a chirp's descriptor no read accepted is decoded once more as
    // this, on its first read's soft bits, so the call's own descriptors lose no read to it.
    std::optional<RepeatedHead> repeated = std::nullopt;
};

// An expectation's decoder: its places, its search and the rungs' tables and codes, the last from
// the receiver's formats. The receiver uses them serially, including when two pending detections
// overlap.
struct OfdmBurstDecoder;
class FormatCache;
// pool: the call's prior evidence on this path (prior_pool.hpp), shared by every burst of the
// call; none reads each frame alone. budget: the station's time to read (rx.md, Read budget);
// none: every read runs. formats: the receiver's built formats (ofdm_burst_decoder.hpp); none:
// the decoder builds its own.
// The expectation's own checks, which prepareOfdmBurst makes before building anything: a geometry
// with a DATA shape at the settled rung, a DATA acceptance or a first contact (never both, and no
// reply window with the latter: that caller sends a chirp), 1..kMaxMembers members, the
// descriptor's shape and code, and a reply window, if any, not inverted. prepareOfdmBurst adds
// that the receiver's chirp is the geometry's.
bool isPreparable(const OfdmBurstExpectation& expected);
std::shared_ptr<OfdmBurstDecoder> prepareOfdmBurst(
    const std::optional<OfdmBurstExpectation>& expected, const sync::ChirpGeometry& chirp,
    std::shared_ptr<PriorPool> pool = nullptr, std::optional<ReadBudget> budget = std::nullopt,
    FormatCache* formats = nullptr);

// The drift model's clock when the anchor was found: its ratio, and whether it is significant
// (each symbol's window then centred).
struct AnchorClock {
    double ratio = 1.0;
    bool significant = false;
};

// What a chirpless burst's search needs of a prepared expectation: the decoder its readers share,
// its reply window, the search over it (one per window: its threshold is the window's union
// bound), the burst's places without the anchor, and the path's pool, whose CFO tracker it is read
// at. None without a reply window.
struct ChirplessPlan {
    std::shared_ptr<OfdmBurstDecoder> decoder;
    const phy::OfdmGeometry* geometry;
    ReplyWindow window;
    const sync::LtsSearch* search;
    sync::OfdmBurstPlaces places;
    std::shared_ptr<PriorPool> pool;
};
std::optional<ChirplessPlan> chirplessPlan(const std::shared_ptr<OfdmBurstDecoder>& decoder);

// A chirpless burst found by its structure (rx.md, OFDM bursts without the anchor). `first`, a
// candidate's first arrival (sync::LtsCandidate::origin, analytic stream samples), is the
// descriptor's first LTS CP start; with `member_zero` it is member 0's instead (the descriptor
// lost with its LTS: the second hypothesis). Every frame is read at the prior's CFO, its bound in
// place of a chirp's phantom bound.
struct StructureOrigin {
    SampleTime first;
    sync::CfoPrior prior;
    bool member_zero = false;
};

// An anchor and how it is read: its chirp, that chirp's length, and the CFO span its frames are
// read over (none: the chirp's phantom bound). A short anchor's CFO is the call's prior
// (Expectation::short_chirp), so it teaches the path's tracker no chirp; its frames' CRCs still
// certify.
struct OfdmAnchor {
    sync::ChirpDetection chirp;
    sync::ChirpLength length = sync::ChirpLength::Full;
    std::optional<double> cfo_span_hz{};
};

class OfdmBurstReader {
   public:
    // ledger: the candidate's, timing every read beside its robust reads (rx.md, Read budget);
    // none without a budget.
    OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder, const OfdmAnchor& anchor,
                    AnchorClock clock, std::size_t filter_delay,
                    std::shared_ptr<ReadLedger> ledger = nullptr);
    // A structure-acquired burst: a descriptor read must say full_anchor false (one that says
    // true has a chirp, which heads it), and its events say Acquired::Structure.
    OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder, const StructureOrigin& origin,
                    AnchorClock clock, std::size_t filter_delay,
                    std::shared_ptr<ReadLedger> ledger = nullptr);

    // The samples are analytic, in the same absolute coordinates as OfdmFrameReader.
    // The descriptor comes first, then members numbered from zero. Each call returns
    // at most one event. On finish, missing samples carry no evidence.
    std::optional<RxEvent> next(std::span<const dsp::Complex> stream, std::size_t offset,
                                bool finish);
    std::size_t member() const { return member_; }
    // The FEC decodes the last decided frame ran: 0 when refused before one, else the primary and
    // any retries (the alternate CFO, the soft re-read).
    std::size_t lastAttempts() const { return last_attempts_; }
    bool done() const;
    SampleTime keepFrom() const;
    // The primaries still to run, the frame being read's included until its own has run: what a
    // further read beside the burst must leave on time (rx.md, Read budget).
    Reservation pending() const;
    // Its events' evidence.start (the anchor's first sample, or a chirpless burst's descriptor's)
    // and burst_end: its last member's end, the decoded descriptor's count or else the window's.
    SampleTime burstStart() const;
    SampleTime burstEnd() const;
    // Once done, and only the reading of the burst that won: what it leaves the path. Its failed
    // members wait for their resends (MemberCopies::close). Its CFO teaches the tracker (sync.md,
    // the CFO tracker): an anchored burst with a frame decoded from its own samples sets the
    // chirp's prior first, and the decoded frames' LTS readings then certify. A burst that decoded
    // nothing, or only by joining earlier copies, teaches it nothing.
    void close();
    // The path's CFO tracker as it stands (after close: as the burst left it); none without a
    // path pool.
    std::optional<sync::CfoTracker> pathCfo() const;
    // The pool a new caller's burst opened, once: the receiver keeps it for the call.
    std::shared_ptr<PriorPool> takeFirstPool() { return std::move(first_pool_); }

   private:
    void startFrame();
    // Reads the frame's first arrival once the stream holds its LTS pair (sync::LtsPlacement):
    // the descriptor's moves the burst, and on an unmeasured clock every frame's joins the
    // burst's line. Then starts the frame. False: more samples are needed.
    bool settlePlace(const sync::LtsPlacement& placement, std::span<const dsp::Complex> stream,
                     std::size_t offset, bool finish);
    double place(std::size_t samples) const;
    // The frame being read, in sender samples after the burst's first, and where its first LTS
    // symbol lies in the stream: its place, moved by the burst's line.
    std::size_t frameFirst() const;
    double heardFirst() const;
    // When the stream holds the burst's first `samples` sender samples: their nominal place's end,
    // later by the line where the sender is slow. When a read there can start.
    SampleTime heardBy(std::size_t samples) const;
    // That for the frame being read: its reads' ready time, and what their budget counts from.
    SampleTime frameHeard() const;
    SampleTime frameEnd() const;
    std::optional<SampleTime> readBudget() const;
    Reservation primariesFrom(std::size_t frame) const;
    RxEvent takeDecision(OfdmDecision decision);
    void commitPrior(const OfdmDecision& decision, bool accepted) const;
    void keepCopy(OfdmDecision& decision, std::span<const std::uint8_t> info);
    void teachCfo() const;
    void noteCfo(const OfdmDecision& decision);
    const sync::ChirpGeometry& anchorChirp() const;  // the anchor's chirp at its length

    std::shared_ptr<OfdmBurstDecoder> decoder_;
    std::shared_ptr<PriorPool> pool_;             // the path's; none: each frame alone
    const sync::OfdmBurstPlaces* layout_;         // the decoder's anchored or chirpless places
    std::optional<sync::ChirpDetection> anchor_;  // none: found by its structure
    sync::ChirpLength anchor_length_ = sync::ChirpLength::Full;
    sync::CfoPrior prior_;    // what every frame is read at
    sync::ChirpOrder order_;  // the anchor's, else the expectation's
    double start_;  // the burst's first sample (anchor or descriptor), without the filter delay
    double ratio_;
    std::size_t advance_;
    std::size_t delay_;
    std::optional<RungCode> rung_;           // unset while reading the descriptor
    std::optional<std::uint8_t> epoch_;      // the descriptor's move epoch, once it decoded
    std::shared_ptr<PriorPool> first_pool_;  // a new caller's pool_, until taken
    Acceptance accepts_;  // the members', once the descriptor is decided; none: none opens
    std::size_t member_ = 0;
    std::size_t sent_ = 0;  // the members the decoded descriptor announced; 0 without one
    // The members the burst holds: its decoded descriptor's count (a short transfer's tail sends
    // fewer than the window, link.md), else the expectation's window, whose end a sender of a
    // short burst also listens at (rx.md, OFDM bursts: the burst's length).
    std::size_t members_ = layout_->members;
    double frame_start_ = 0.0;  // the frame being read's first sample, for the pool
    double channel_snr_db_ = kOfdmNaN;
    bool placed_ = true;  // false: the frame waits for settlePlace
    // The burst's drift while the call's clock is unmeasured. It moves only where frames are read:
    // the events' starts, ends and ratio stay the burst's nominal ones, the answer's reference.
    std::optional<sync::BurstLine> line_;
    std::optional<OfdmFrameReader> reader_;
    std::optional<OfdmDecision> decision_;
    std::shared_ptr<ReadLedger> ledger_;
    bool first_access_ = false;                // advance the ledger once when reading this frame
    std::vector<sync::CfoReading> cfo_reads_;  // the decoded frames' own LTS readings
    bool decided_any_ = false;                 // a frame decoded from its own samples alone
    // This reading's own copies, none without a path pool. On the heap: the frame reader borrows
    // it, and the burst reader moves.
    std::unique_ptr<BurstCopies> copies_;
    bool proven_ = false;  // the descriptor or a member decoded
    std::size_t last_attempts_ = 0;
};

}  // namespace ultra::rx
