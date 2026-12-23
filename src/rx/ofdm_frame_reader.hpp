#pragma once

// One OFDM frame read from its origin (docs/design/rx.md, OFDM frames, steps 3-6): the LTS probe
// at the chirp's CFO, the primary CFO its reading allows, each candidate decoded in airtime order
// as soon as its last symbol has arrived, then, every candidate refused, each once more at the
// other CFO, and last a refused DATA member once more with its own decode's extrinsic information
// as soft data symbols (rx.md, Soft re-read). Acquisition and slicing (steps 1-2) are the
// caller's: the reader takes the origin, so a burst's members (M5) and the sync cost's handed arm
// read frames alike. It keeps no stream: each call is handed the samples the caller keeps, in the
// stream's coordinates.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "dsp/fft.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "phy/ofdm_prior_choice.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/acceptance.hpp"
#include "rx/data_reducer.hpp"
#include "rx/member_copies.hpp"
#include "rx/read_budget.hpp"

namespace ultra::rx {

// A frame the reader may meet: its tables (phy::ofdmTables of a validated shape) and its code
// (air bits the shape's), both the caller's, built once per session configuration. The codec's
// workspace is used by one decode at a time.
struct OfdmCandidate {
    const phy::OfdmTables* tables;
    fec::Codec* codec;
    fec::KnownBits known{};            // the caller keeps these bits alive with the tables
    fec::KnownBits otherwise_known{};  // not empty: once every read is refused, the primary's soft
                                       // bits are decoded with these (the named candidate's only)
    RungCode data_rung = kNoRung;      // no DATA evidence on other frames
    const DataReducer* reducer = nullptr;
};

// Where the frame lies and what it was acquired at.
struct OfdmOrigin {
    double first;         // the first LTS symbol's CP start, in stream samples
    double stride;        // the symbol, CP included, at the clock ratio
    double chirp_cfo_hz;  // the chirp's reading: a fresh, uncertified prior
    // sync::phantomBoundHz of the chirp that found the frame: how far its reading can stray.
    double phantom_bound_hz;
    // Samples before each body. Omit for phy::defaultOfdmAdvance, pass zero for the body.
    std::optional<double> advance = std::nullopt;
};

// Which decode a decision reports: the accepted one, else the primary. Reread: the named DATA
// member's soft re-read (rx.md, Soft re-read), Joined: its primary's soft bits plus its earlier
// copies' (rx.md, An OFDM member's copies). Otherwise: the primary's soft bits at the candidate's
// other known bits. All three keep the primary's measurements.
enum class OfdmDecode : std::uint8_t { None, Primary, Alternate, Reread, Joined, Otherwise };

inline constexpr double kOfdmNaN = std::numeric_limits<double>::quiet_NaN();

// The frame's outcome and its measurements (rx.md, OFDM step 4). A value that cannot exist is NaN,
// or -inf for an SNR with nothing heard, never 0. The chirp CFO and the probe's residual and
// error describe acquisition. The read CFO, carrier SNR and bit information describe the
// accepted decode, else the reported candidate's primary.
struct OfdmDecision {
    std::optional<std::size_t> accepted;  // the candidate decoded (the reader's index), if any
    std::size_t reported = 0;             // the candidate the evidence is of
    std::vector<std::uint8_t> info;       // the accepted block
    OfdmDecode decode = OfdmDecode::None;
    double end = 0.0;  // one past the reported candidate's last symbol, in stream samples
    double chirp_cfo_hz = kOfdmNaN;
    double lts_residual_hz = kOfdmNaN;  // the probe's r: NaN without a valid rotation
    double lts_residual_sigma_hz = kOfdmNaN;
    double read_cfo_hz = kOfdmNaN;  // the reported decode's CFO: NaN when nothing was decoded
    // The LTS meter: the band's signal per bin over its noise per bin; -inf with an LTS symbol
    // unheard or nothing above the noise.
    double carrier_snr_db = -std::numeric_limits<double>::infinity();
    double bit_information = kOfdmNaN;  // the reported decode's LLRs (phy::bitInformation)
    std::size_t fec_attempts = 0;
    std::size_t ffts = 0;                                            // the reader's symbol FFTs
    fec::DecodeOutcome outcome{fec::DecodeStop::NoEnergy, 0, 0.0F};  // the reported attempt
    phy::OfdmDataEvidence data_evidence{};
    // The named candidate's soft re-read (rx.md, Soft re-read): whether it ran (every ordinary
    // attempt refused, the decoder reached with energy) and whether its block was accepted.
    bool reread_attempted = false;
    bool reread_accepted = false;
    std::size_t copies = 1;  // the receptions the accepted block was decoded from
    // The named DATA member's primary soft bits, for its copies; empty without a decode.
    std::vector<float> member_llrs;
    // Use the accepted read's prior and evidence, or the named primary's on refusal.
    // The wrong CFO can look like Doppler. No value if the selected read had no prior.
    std::optional<phy::PriorChoice> prior;
};

// What a caller may add to a frame's read.
struct OfdmReaderOptions {
    // The candidate the caller expects there (link's member shape), reported when all are refused;
    // none: the longest.
    std::optional<std::size_t> named = std::nullopt;
    // The call's evidence on this path before the frame (PriorPool::before), which each read's
    // prior choice draws on; the decision returns the frame's own, and the caller decides whether
    // it joins the pool. None: each read's evidence alone.
    std::optional<phy::PriorEvidence> pooled = std::nullopt;
    // What the frame's reads may spend after its last sample (rx.md, Read budget); none:
    // unbounded. The primary always runs; the alternate and the re-read only while what was
    // spent plus their own cost fits.
    std::optional<SampleTime> budget = std::nullopt;
    OfdmReadCosts costs{};
    // The failed members this burst's reading may join, borrowed: a refused primary joined with its
    // copies is decoded before any other retry, at a read's cost, in the soft re-read's place.
    // None: no join.
    const BurstCopies* copies = nullptr;
    // Under a candidate's ledger (rx.md, Read budget): every read is timed on it.
    std::optional<LedgerEntry> ledger = std::nullopt;
};

class OfdmFrameReader {
   public:
    // candidates: any order (they are read in airtime order); each of `front_end`'s geometry.
    // The front end is borrowed and must outlive the reader.
    OfdmFrameReader(phy::OfdmFrontEnd& front_end, std::span<const OfdmCandidate> candidates,
                    const OfdmOrigin& origin, Acceptance accepts, OfdmReaderOptions options = {});

    // `stream` holds stream samples [offset, offset + stream.size()), what the caller keeps so
    // far. Reads and decodes as far as they allow: the decision once every candidate it needs has
    // arrived (a primary success by its own end, a retry or a refusal by the longest's), once.
    std::optional<OfdmDecision> advance(std::span<const dsp::Complex> stream, std::size_t offset);
    // No more samples come: decides on what arrived (every symbol not yet read unheard).
    OfdmDecision finish(std::span<const dsp::Complex> stream, std::size_t offset);

    // Keep stream samples from this absolute index through the next advance or finish. Trim
    // only to min(available end, earliestNeeded()) after each call. A deferred retry may
    // still need LTS1. No value means no more audio is needed, though a refusal may still
    // await the longest end. Keep advancing the stream clock until decided.
    std::optional<std::size_t> earliestNeeded() const;

    bool decided() const { return phase_ == Phase::Done; }
    // The primary has not run yet (rx.md, Read budget: a reserved read).
    bool awaitingPrimary() const { return phase_ == Phase::Probe || phase_ == Phase::Primary; }

   private:
    enum class Phase : std::uint8_t { Probe, Primary, Alternate, Done };

    struct Grid {
        double cfo_hz;
        phy::OfdmGridReader reader;
        std::optional<double> carrier_snr_db = std::nullopt;
    };

    std::size_t symbolsOf(std::size_t candidate) const;
    double endOf(std::size_t candidate) const;
    Grid makeGrid(double cfo_hz);
    Grid& otherGrid();
    bool readThrough(Grid& grid, std::span<const dsp::Complex> stream, std::size_t offset,
                     std::size_t symbols);
    void probe();
    bool readSoftCells(Grid& grid, std::size_t candidate, OfdmDecode which,
                       phy::OfdmSoftCells& soft);
    bool decodeAt(Grid& grid, std::size_t candidate, OfdmDecode which);
    bool rereadable(std::size_t candidate, OfdmDecode which) const;
    std::optional<JoinedMember> soleDecodesCopies(std::size_t candidate, OfdmDecode which,
                                                  std::span<const float> llrs) const;
    bool decodeNamed(OfdmDecode which, std::span<const float> llrs, const fec::KnownBits& known);
    bool joinCopies();
    SampleTime joinCost() const;
    bool reread();
    bool decodeOtherwise();
    void acceptAsPrimary(OfdmDecode decode, std::vector<std::uint8_t> info,
                         const fec::DecodeOutcome& outcome);
    SampleTime pass() const;
    OfdmDecision conclude(bool accepted);
    std::optional<OfdmDecision> step(std::span<const dsp::Complex> stream, std::size_t offset);

    phy::OfdmFrontEnd* front_end_;
    std::vector<std::size_t> index_;         // in airtime order, each one's index as given
    std::vector<OfdmCandidate> candidates_;  // in airtime order
    OfdmOrigin origin_;
    Acceptance accepts_;
    std::size_t named_;  // the reader's index of the candidate reported on refusal
    std::size_t transforms_at_start_;
    Grid chirp_;
    std::optional<Grid> other_;  // at chirp + r, made when a read needs it
    bool lts_heard_ = false;     // the probe's pair: without it no floor, nothing decoded
    bool primary_is_other_ = false;
    bool alternate_ = false;  // r valid and distinct: the other CFO is worth a read
    bool finishing_ = false;
    Phase phase_ = Phase::Probe;
    std::size_t next_ = 0;
    OfdmDecision decision_;
    std::vector<double> primary_bits_;  // each candidate's primary bit information
    phy::PriorEvidence pooled_;
    bool join_refused_ = false;
    FrameAllowance allowance_;  // the reads' cost so far, against the frame's budget
    OfdmReadCosts costs_;
    const BurstCopies* copies_;
    std::optional<phy::PriorChoice> primary_prior_;  // the named primary read's choice
    std::optional<phy::PriorChoice> last_prior_;     // the latest read's
    // The named DATA member's primary decode, kept for its soft re-read: its noise per carrier,
    // the soft bits the decoder was given and its posterior of every air bit (empty: no decode).
    std::vector<double> named_noise_;
    std::vector<float> named_llrs_;
    std::vector<float> named_posterior_;
};

}  // namespace ultra::rx
