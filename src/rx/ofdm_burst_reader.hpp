#pragma once

// One anchored burst. The descriptor and each member have independent LTS pairs and
// decisions. All places share the clock captured at acquisition.

#include <cstddef>
#include <memory>
#include <optional>
#include <span>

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
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "wire/station.hpp"

namespace ultra::rx {

struct OfdmBurstExpectation {
    const phy::OfdmGeometry* geometry;
    phy::OfdmShape descriptor_shape;  // the engine supplies the same shape as TX
    fec::CodeSpec descriptor_code;
    RungCode settled_rung;  // the only DATA hypothesis on descriptor loss
    std::size_t window;     // W for this geometry, including repeated slots
    wire::StationHash from;
    wire::StationHash to;
    sync::ChirpOrder order;
    Acceptance accepts;                    // DATA under the call key, at any announced OFDM rung
    const DataReducer* reducer = nullptr;  // alive until the last pending reader is gone
};

// Tables and decoder workspace belong to an expectation. The receiver uses them serially,
// including when two pending detections overlap.
struct OfdmBurstDecoder;
// pool: the call's prior evidence on this path (prior_pool.hpp), shared by every burst of the
// call; none reads each frame alone. budget: the station's time to read (rx.md, Read budget);
// none: every read runs.
std::shared_ptr<OfdmBurstDecoder> prepareOfdmBurst(
    const std::optional<OfdmBurstExpectation>& expected, const sync::ChirpGeometry& chirp,
    std::shared_ptr<PriorPool> pool = nullptr, std::optional<ReadBudget> budget = std::nullopt);

// The drift model's clock when the anchor was found: its ratio, and whether it is significant
// (each symbol's window then centred).
struct AnchorClock {
    double ratio = 1.0;
    bool significant = false;
};

class OfdmBurstReader {
   public:
    // ledger: the candidate's, timing every read beside its robust reads (rx.md, Read budget);
    // none without a budget.
    OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder, const sync::ChirpDetection& anchor,
                    AnchorClock clock, std::size_t filter_delay,
                    std::shared_ptr<ReadLedger> ledger = nullptr);

    // The samples are analytic, in the same absolute coordinates as OfdmFrameReader.
    // The descriptor comes first, then members numbered from zero. Each call returns
    // at most one event. On finish, missing samples carry no evidence.
    std::optional<RxEvent> next(std::span<const dsp::Complex> stream, std::size_t offset,
                                bool finish);
    std::size_t member() const { return member_; }
    bool done() const;
    SampleTime keepFrom() const;
    // The primaries still to run, the frame being read's included until its own has run: what a
    // further read beside the burst must leave on time (rx.md, Read budget).
    Reservation pending() const;

   private:
    void startFrame();
    double place(std::size_t samples) const;
    SampleTime frameEnd() const;
    std::optional<SampleTime> readBudget() const;
    Reservation primariesFrom(std::size_t frame) const;
    RxEvent takeDecision(OfdmDecision decision);
    void commitPrior(const OfdmDecision& decision, bool accepted) const;

    std::shared_ptr<OfdmBurstDecoder> decoder_;
    sync::ChirpDetection anchor_;
    double start_;  // corrected anchor, without the analytic filter delay
    double ratio_;
    std::size_t advance_;
    std::size_t delay_;
    std::optional<RungCode> rung_;  // unset while reading the descriptor
    std::size_t member_ = 0;
    std::size_t sent_ = 0;      // the members the decoded descriptor announced; 0 without one
    double frame_start_ = 0.0;  // the frame being read's first sample, for the pool
    double channel_snr_db_ = kOfdmNaN;
    std::optional<OfdmFrameReader> reader_;
    std::optional<OfdmDecision> decision_;
    std::shared_ptr<ReadLedger> ledger_;
};

}  // namespace ultra::rx
