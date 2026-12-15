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
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "wire/station.hpp"

namespace ultra::rx {

// The station's time to read the burst (engine.md, Decode costs; rx.md, Read budget):
// decode_bound after the burst's last sample before the answer needs its reads, and what each
// read costs. Both in samples of real time.
struct OfdmReadBudget {
    SampleTime decode_bound;
    OfdmReadCosts costs;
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
    Acceptance accepts;                    // DATA under the call key, at any announced OFDM rung
    const DataReducer* reducer = nullptr;  // alive until the last pending reader is gone
    std::optional<OfdmReadBudget> read_budget = std::nullopt;  // none: every read runs
};

// Tables and decoder workspace belong to an expectation. The receiver uses them serially,
// including when two pending detections overlap.
struct OfdmBurstDecoder;
// pool: the call's prior evidence on this path (prior_pool.hpp), shared by every burst of the
// call; none reads each frame alone.
std::shared_ptr<OfdmBurstDecoder> prepareOfdmBurst(
    const std::optional<OfdmBurstExpectation>& expected, const sync::ChirpGeometry& chirp,
    std::shared_ptr<PriorPool> pool = nullptr);

class OfdmBurstReader {
   public:
    OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder, const sync::ChirpDetection& anchor,
                    double clock_ratio, bool clock_significant, std::size_t filter_delay);

    // The samples are analytic, in the same absolute coordinates as OfdmFrameReader.
    // The descriptor comes first, then members numbered from zero. Each call returns
    // at most one event. On finish, missing samples carry no evidence.
    std::optional<RxEvent> next(std::span<const dsp::Complex> stream, std::size_t offset,
                                bool finish);
    std::size_t member() const { return member_; }
    bool done() const;
    SampleTime keepFrom() const;

   private:
    void startFrame();
    double place(std::size_t samples) const;
    SampleTime frameEnd() const;
    std::optional<SampleTime> readBudget() const;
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
};

}  // namespace ultra::rx
