#pragma once

// A fixed-rung OFDM burst headed by a dual chirp. Each member has its own LTS and
// decision. All member places use the session clock as it was at acquisition.

#include <cstddef>
#include <memory>
#include <optional>
#include <span>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "phy/ofdm.hpp"
#include "rx/acceptance.hpp"
#include "rx/ofdm_frame_reader.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::rx {

struct OfdmBurstExpectation {
    const phy::OfdmGeometry* geometry;
    RungCode rung;
    std::size_t members;
    sync::ChirpOrder order;
    Acceptance accepts;
};

// Tables and decoder workspace belong to an expectation. The receiver uses them serially,
// including when two pending detections overlap.
struct OfdmBurstDecoder;
std::shared_ptr<OfdmBurstDecoder> prepareOfdmBurst(
    const std::optional<OfdmBurstExpectation>& expected, const sync::ChirpGeometry& chirp);

class OfdmBurstReader {
   public:
    OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder, const sync::ChirpDetection& anchor,
                    double clock_ratio, bool clock_significant, std::size_t filter_delay);

    // The samples are analytic, in the same absolute coordinates as OfdmFrameReader.
    // Each call returns at most one member. On finish, missing samples carry no evidence.
    std::optional<RxEvent> next(std::span<const dsp::Complex> stream, std::size_t offset,
                                bool finish);
    std::size_t member() const { return member_; }
    bool done() const;
    SampleTime keepFrom() const;

   private:
    void startMember();
    double place(std::size_t member) const;

    std::shared_ptr<OfdmBurstDecoder> decoder_;
    sync::ChirpDetection anchor_;
    double start_;  // corrected anchor, without the analytic filter delay
    double ratio_;
    std::size_t advance_;
    std::size_t delay_;
    std::size_t member_ = 0;
    double channel_snr_db_ = kOfdmNaN;
    std::optional<OfdmFrameReader> reader_;
    std::optional<OfdmDecision> decision_;
};

}  // namespace ultra::rx
