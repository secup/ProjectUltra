#include "rx/ofdm_frame_reader.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

#include "phy/ofdm_soft_data.hpp"
#include "phy/soft_bits.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::rx {

namespace {

// The soft re-read's extrinsic scale A (rx.md, Soft re-read): one global value, picked on held-out
// seeds by the predeclared calibration (ofdm_fer --extrinsic-scale; phy.md, The choice).
constexpr double kRereadExtrinsicScale = 1.0;

// What a frame's soft cells tell rate; nothing for a frame that is no DATA member.
phy::OfdmDataEvidence evidenceOf(const OfdmCandidate& frame, const phy::OfdmSoftCells& soft) {
    if (frame.data_rung == kNoRung) return {};
    phy::OfdmDataEvidence evidence = phy::ofdmDataEvidence(*frame.tables, soft);
    if (frame.reducer != nullptr && evidence.carriers != 0)
        evidence.information = frame.reducer->reduce(frame.tables->shape.geometry, frame.data_rung,
                                                     *frame.tables, soft);
    return evidence;
}

// The candidates' indices, shortest first (ties in the caller's order): the airtime order.
std::vector<std::size_t> airtimeOrder(std::span<const OfdmCandidate> candidates) {
    std::vector<std::size_t> order(candidates.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return phy::dataSymbols(candidates[a].tables->shape) <
               phy::dataSymbols(candidates[b].tables->shape);
    });
    return order;
}

std::vector<OfdmCandidate> inOrder(std::span<const OfdmCandidate> candidates,
                                   std::span<const std::size_t> order) {
    std::vector<OfdmCandidate> out;
    out.reserve(order.size());
    for (const std::size_t i : order)
        out.push_back(candidates[i]);
    return out;
}

}  // namespace

OfdmFrameReader::OfdmFrameReader(phy::OfdmFrontEnd& front_end,
                                 std::span<const OfdmCandidate> candidates,
                                 const OfdmOrigin& origin, Acceptance accepts,
                                 OfdmReaderOptions options)
    : front_end_(&front_end),
      index_(airtimeOrder(candidates)),
      candidates_(inOrder(candidates, index_)),
      origin_(origin),
      accepts_(std::move(accepts)),
      named_(candidates.empty() ? 0 : candidates.size() - 1),
      transforms_at_start_(front_end.transforms()),
      chirp_(makeGrid(origin.chirp_cfo_hz)),
      primary_bits_(candidates.size(), kOfdmNaN),
      pooled_(std::move(options.pooled).value_or(phy::PriorEvidence{})),
      allowance_(options.budget, std::move(options.ledger)),
      costs_(options.costs),
      copies_(options.copies) {
    const std::optional<std::size_t> named = options.named;
    if (named && *named < candidates.size())
        named_ = static_cast<std::size_t>(std::find(index_.begin(), index_.end(), *named) -
                                          index_.begin());
    decision_.chirp_cfo_hz = origin.chirp_cfo_hz;
}

std::size_t OfdmFrameReader::symbolsOf(std::size_t candidate) const {
    return phy::kLtsSymbols + phy::dataSymbols(candidates_[candidate].tables->shape);
}

double OfdmFrameReader::endOf(std::size_t candidate) const {
    return origin_.first + static_cast<double>(symbolsOf(candidate)) * origin_.stride;
}

std::optional<std::size_t> OfdmFrameReader::earliestNeeded() const {
    if (decided() || candidates_.empty()) return std::nullopt;
    if (phase_ != Phase::Probe && !lts_heard_) return std::nullopt;
    // Both grids use the same windows. Before the probe resolves, the corrected grid
    // might still need symbol zero. Once a retry is possible, keep the slower grid.
    const std::size_t raw = chirp_.reader.decided();
    const std::size_t corrected = other_ ? other_->reader.decided() : 0;
    std::size_t symbol = primary_is_other_ ? corrected : raw;
    if (phase_ == Phase::Probe || alternate_) symbol = std::min(raw, corrected);
    const double start = front_end_->windowStart(chirp_.reader.grid(), symbol);
    return static_cast<std::size_t>(std::max(0.0, start));
}

OfdmFrameReader::Grid OfdmFrameReader::makeGrid(double cfo_hz) {
    const std::size_t longest =
        candidates_.empty() ? phy::kLtsSymbols : symbolsOf(candidates_.size() - 1);
    return {.cfo_hz = cfo_hz,
            .reader = phy::OfdmGridReader(*front_end_,
                                          {.first = origin_.first,
                                           .stride = origin_.stride,
                                           .cfo_hz = cfo_hz,
                                           .backoff = origin_.advance.value_or(static_cast<double>(
                                               phy::defaultOfdmAdvance(front_end_->geometry())))},
                                          longest)};
}

// The grid at the chirp's CFO plus r, made when a read first needs it (r is valid then).
OfdmFrameReader::Grid& OfdmFrameReader::otherGrid() {
    if (!other_) return other_.emplace(makeGrid(origin_.chirp_cfo_hz + decision_.lts_residual_hz));
    return *other_;
}

bool OfdmFrameReader::readThrough(Grid& grid, std::span<const dsp::Complex> stream,
                                  std::size_t offset, std::size_t symbols) {
    grid.reader.extend(stream, offset, symbols);
    if (grid.reader.decided() < symbols && finishing_) grid.reader.finish();
    return grid.reader.decided() >= symbols;
}

void OfdmFrameReader::probe() {
    const phy::LtsReading lts = phy::readLts(chirp_.reader.prefix(phy::kLtsSymbols),
                                             candidates_.front().tables->lts, origin_.stride);
    lts_heard_ = lts.heard;
    if (lts.rotation_valid) {
        decision_.lts_residual_hz = lts.residual_hz;
        decision_.lts_residual_sigma_hz = lts.residual_sigma_hz;
    }
    // SPEC, CFO tracking: r is applied when significant and within the phantom bound; the other
    // CFO is a retry's when r is valid and the reading can tell it from 0 (an error of 0 tells
    // any nonzero r).
    const double r = lts.residual_hz;
    primary_is_other_ =
        lts.rotation_valid && lts.significant && std::abs(r) <= origin_.phantom_bound_hz;
    alternate_ = lts.rotation_valid && std::abs(r) > lts.residual_sigma_hz;
    phase_ = Phase::Primary;
}

bool OfdmFrameReader::readSoftCells(Grid& grid, std::size_t candidate, OfdmDecode which,
                                    phy::OfdmSoftCells& soft) {
    const phy::OfdmTables& tables = *candidates_[candidate].tables;
    const phy::OfdmCells cells = grid.reader.prefix(symbolsOf(candidate));
    const phy::LtsReading lts = phy::readLts(cells, tables.lts, origin_.stride);
    std::vector<double> noise = phy::noisePerCarrier(lts);
    // No floor (an LTS symbol unheard, or no reading): no LLR can be scaled.
    const std::size_t carriers = tables.shape.geometry.carriers;
    if (!lts.heard || noise.size() != carriers) return false;
    // The LTS floor belongs to this grid. Data residuals below are candidate-specific.
    if (!grid.carrier_snr_db) grid.carrier_snr_db = phy::ltsCarrierSnrDb(lts, noise);
    if (which == OfdmDecode::Primary && candidate == named_)
        decision_.carrier_snr_db = *grid.carrier_snr_db;
    // Each read uses the same snapshot. Keep the named primary for a refusal and
    // the latest choice for an accepted attempt. Only the caller commits the evidence.
    phy::ChannelPrior prior = phy::kDesignChannel;
    phy::ChannelPrior fit = phy::kDesignChannel;
    const auto inputs = [&] {
        return phy::ChannelInputs{
            .lts = &lts, .noise = noise, .prior = prior, .stride = origin_.stride, .fit = fit};
    };
    const phy::PriorChoice choice = phy::choosePrior(tables, cells, inputs(), pooled_);
    last_prior_ = choice;
    if (which == OfdmDecode::Primary && candidate == named_) primary_prior_ = choice;
    prior = choice.chosen;
    fit = choice.fit;
    phy::ResidualNoise residual = phy::residualNoise(tables, cells, inputs());
    if (phy::coverageOf(residual, carriers) != phy::ResidualCoverage::None)
        noise = std::move(residual.noise);
    if (rereadable(candidate, which)) named_noise_ = noise;
    phy::ChannelEstimate estimate;
    if (!phy::estimateChannel(tables, cells, inputs(), estimate)) return false;
    phy::ofdmSoftCells(tables, cells, estimate, {.per_carrier = noise}, soft);
    return true;
}

// With time for one decode, the primary's is of the frame's copies together where any are held, not
// of this one alone (rx.md, An OFDM member's copies).
std::optional<JoinedMember> OfdmFrameReader::soleDecodesCopies(std::size_t candidate,
                                                               OfdmDecode which,
                                                               std::span<const float> llrs) const {
    if (which != OfdmDecode::Primary || candidate != named_ || copies_ == nullptr ||
        allowance_.affords(pass() + joinCost()))
        return std::nullopt;
    return copies_->join(llrs);
}

bool OfdmFrameReader::decodeAt(Grid& grid, std::size_t candidate, OfdmDecode which) {
    phy::OfdmSoftCells soft;
    if (!readSoftCells(grid, candidate, which, soft) || !grid.carrier_snr_db) return false;
    const phy::OfdmTables& tables = *candidates_[candidate].tables;
    std::vector<float> llrs(tables.shape.air_bits);
    phy::ofdmLlrs(tables, soft, llrs);
    fec::Codec& codec = *candidates_[candidate].codec;
    std::vector<std::uint8_t> info(fec::infoBytes(codec.spec()));
    ++decision_.fec_attempts;
    // The named DATA member's primary keeps its decoder's posterior for a soft re-read.
    std::vector<float> posterior(rereadable(candidate, which) ? llrs.size() : 0);
    const std::optional<JoinedMember> joined = soleDecodesCopies(candidate, which, llrs);
    const fec::DecodeOutcome outcome =
        CheckedDecoder{codec, accepts_}.decode(joined ? std::span<const float>(joined->llrs) : llrs,
                                               info, candidates_[candidate].known, posterior);
    if (!posterior.empty() || (which == OfdmDecode::Primary && candidate == named_ &&
                               !candidates_[candidate].otherwise_known.mask.empty()))
        named_llrs_ = llrs;
    if (!posterior.empty()) named_posterior_ = std::move(posterior);
    const double bits = phy::bitInformation(llrs);
    if (which == OfdmDecode::Primary) primary_bits_[candidate] = bits;
    // Retain the named primary on total failure. Only an accepted attempt
    // may replace it, including a different candidate with no DATA reading.
    if ((which == OfdmDecode::Primary && candidate == named_) ||
        outcome.stop == fec::DecodeStop::Accepted) {
        decision_.outcome = outcome;
        decision_.data_evidence = evidenceOf(candidates_[candidate], soft);
    }
    if (outcome.stop != fec::DecodeStop::Accepted) return false;
    if (joined) {
        decision_.copies = joined->copies;
        acceptAsPrimary(OfdmDecode::Joined, std::move(info), outcome);
        return true;
    }
    decision_.accepted = index_[candidate];
    decision_.reported = index_[candidate];
    decision_.info = std::move(info);
    decision_.decode = which;
    decision_.end = endOf(candidate);
    decision_.read_cfo_hz = grid.cfo_hz;
    decision_.carrier_snr_db = *grid.carrier_snr_db;
    decision_.bit_information = bits;
    return true;
}

// One pass over the candidates on one grid: the primary's, or the alternate's.
SampleTime OfdmFrameReader::pass() const {
    return costs_.read * static_cast<SampleTime>(candidates_.size());
}

// One decode of soft bits at hand: a part of a read and of a re-read, so no dearer than either.
SampleTime OfdmFrameReader::joinCost() const {
    return std::min(costs_.read, costs_.reread);
}

// The named candidate's primary decode of a DATA member: the one a soft re-read may follow.
bool OfdmFrameReader::rereadable(std::size_t candidate, OfdmDecode which) const {
    return which == OfdmDecode::Primary && candidate == named_ &&
           candidates_[candidate].data_rung != kNoRung;
}

// rx.md, Soft re-read: every ordinary attempt refused, the named DATA member read once more on
// its primary's grid, prior and noise, with that decode's extrinsic information (A (posterior -
// input)) as soft data symbols. Never after NoEnergy; the same acceptance; true when accepted.
// The measurements and the evidence stay the primary's (conclude).
bool OfdmFrameReader::reread() {
    // Three attempts a member (rx.md, Read budget): a refused join and an alternate leave none.
    if (join_refused_ && alternate_) return false;
    if (named_posterior_.empty() || !primary_prior_ ||
        decision_.outcome.stop == fec::DecodeStop::NoEnergy)
        return false;
    const phy::PriorChoice prior = *primary_prior_;
    if (!allowance_.trySpend(costs_.reread)) return false;
    decision_.reread_attempted = true;
    const OfdmCandidate& frame = candidates_[named_];
    const phy::OfdmTables& tables = *frame.tables;
    const std::vector<phy::DataSymbol> data =
        phy::extrinsicSymbols(tables, named_llrs_, named_posterior_, kRereadExtrinsicScale);
    const Grid& grid = primary_is_other_ ? otherGrid() : chirp_;
    const phy::OfdmCells cells = grid.reader.prefix(symbolsOf(named_));
    const phy::LtsReading lts = phy::readLts(cells, tables.lts, origin_.stride);
    const phy::ChannelInputs inputs{.lts = &lts,
                                    .noise = named_noise_,
                                    .prior = prior.chosen,
                                    .stride = origin_.stride,
                                    .fit = prior.fit,
                                    .data = data};
    phy::ChannelEstimate estimate;
    if (data.empty() || !phy::estimateChannel(tables, cells, inputs, estimate)) return false;
    phy::OfdmSoftCells soft;
    phy::ofdmSoftCells(tables, cells, estimate, {.per_carrier = named_noise_}, soft);
    std::vector<float> llrs(tables.shape.air_bits);
    phy::ofdmLlrs(tables, soft, llrs);
    decision_.reread_accepted = decodeNamed(OfdmDecode::Reread, llrs, frame.known);
    return decision_.reread_accepted;
}

// The named candidate's further decode of `llrs`, no reading of its own.
bool OfdmFrameReader::decodeNamed(OfdmDecode which, std::span<const float> llrs,
                                  const fec::KnownBits& known) {
    fec::Codec& codec = *candidates_[named_].codec;
    std::vector<std::uint8_t> info(fec::infoBytes(codec.spec()));
    ++decision_.fec_attempts;
    const fec::DecodeOutcome outcome = CheckedDecoder{codec, accepts_}.decode(llrs, info, known);
    if (outcome.stop != fec::DecodeStop::Accepted) return false;
    acceptAsPrimary(which, std::move(info), outcome);
    return true;
}

// A further decode of the named member's primary reading accepted: conclude keeps the primary's
// measurements.
void OfdmFrameReader::acceptAsPrimary(OfdmDecode decode, std::vector<std::uint8_t> info,
                                      const fec::DecodeOutcome& outcome) {
    decision_.accepted = index_[named_];
    decision_.info = std::move(info);
    decision_.decode = decode;
    decision_.outcome = outcome;
}

// rx.md, An OFDM member's copies: the named DATA member's refused primary, decoded once more with
// the soft bits of its earlier sends.
bool OfdmFrameReader::joinCopies() {
    if (copies_ == nullptr || named_llrs_.empty()) return false;
    if (!allowance_.affords(joinCost())) return false;  // not searched for when it could not run
    const std::optional<JoinedMember> joined = copies_->join(named_llrs_);
    if (!joined || !allowance_.trySpend(joinCost())) return false;
    join_refused_ = !decodeNamed(OfdmDecode::Joined, joined->llrs, candidates_[named_].known);
    if (!join_refused_) decision_.copies = joined->copies;
    return !join_refused_;
}

// The named candidate's refused primary decoded once more as its other known bits say: soft bits at
// hand, so no dearer than a read or a re-read.
bool OfdmFrameReader::decodeOtherwise() {
    const OfdmCandidate& frame = candidates_[named_];
    if (frame.otherwise_known.mask.empty() || named_llrs_.empty()) return false;
    if (!allowance_.trySpend(joinCost())) return false;
    return decodeNamed(OfdmDecode::Otherwise, named_llrs_, frame.otherwise_known);
}

OfdmDecision OfdmFrameReader::conclude(bool accepted) {
    phase_ = Phase::Done;
    decision_.ffts = front_end_->transforms() - transforms_at_start_;
    // A re-read's or a join's block is accepted on the primary's reading: its prior and
    // measurements.
    const bool ordinary = accepted && (decision_.decode == OfdmDecode::Primary ||
                                       decision_.decode == OfdmDecode::Alternate);
    decision_.member_llrs = std::move(named_llrs_);
    decision_.prior = ordinary ? last_prior_ : primary_prior_;
    if (!ordinary && !candidates_.empty()) {
        // The named candidate's primary decode, if it had one.
        decision_.reported = index_[named_];
        decision_.end = endOf(named_);
        decision_.bit_information = primary_bits_[named_];
        if (!std::isnan(decision_.bit_information)) {
            if (!accepted) decision_.decode = OfdmDecode::Primary;
            decision_.read_cfo_hz = primary_is_other_ ? otherGrid().cfo_hz : chirp_.cfo_hz;
        }
    }
    return decision_;
}

std::optional<OfdmDecision> OfdmFrameReader::step(std::span<const dsp::Complex> stream,
                                                  std::size_t offset) {
    if (phase_ == Phase::Done) return std::nullopt;
    if (candidates_.empty()) return conclude(false);
    if (phase_ == Phase::Probe) {
        if (!readThrough(chirp_, stream, offset, phy::kLtsSymbols)) return std::nullopt;
        probe();
    }
    const std::size_t last = candidates_.size() - 1;
    if (phase_ == Phase::Primary) {
        if (!lts_heard_) {
            // Refused before decoding, decided when the longest candidate would have been.
            const double have = static_cast<double>(offset + stream.size());
            if (!finishing_ && have < endOf(last)) return std::nullopt;
            return conclude(false);
        }
        Grid& grid = primary_is_other_ ? otherGrid() : chirp_;
        for (; next_ < candidates_.size(); ++next_) {
            if (!readThrough(grid, stream, offset, symbolsOf(next_))) return std::nullopt;
            if (decodeAt(grid, next_, OfdmDecode::Primary)) {
                allowance_.charge(pass());  // its time, for the candidate's ledger
                return conclude(true);
            }
        }
        phase_ = Phase::Alternate;
        next_ = 0;
        allowance_.charge(pass());  // rx.md, Read budget: the primary always runs
        if (joinCopies()) return conclude(true);
        alternate_ = alternate_ && allowance_.trySpend(pass());
    }
    if (!alternate_) return conclude(reread() || decodeOtherwise());
    Grid& grid = primary_is_other_ ? chirp_ : otherGrid();
    for (; next_ < candidates_.size(); ++next_) {
        if (!readThrough(grid, stream, offset, symbolsOf(next_))) return std::nullopt;
        if (decodeAt(grid, next_, OfdmDecode::Alternate)) return conclude(true);
    }
    return conclude(reread() || decodeOtherwise());
}

std::optional<OfdmDecision> OfdmFrameReader::advance(std::span<const dsp::Complex> stream,
                                                     std::size_t offset) {
    return step(stream, offset);
}

OfdmDecision OfdmFrameReader::finish(std::span<const dsp::Complex> stream, std::size_t offset) {
    finishing_ = true;
    const std::optional<OfdmDecision> decision = step(stream, offset);
    return decision ? *decision : decision_;
}

}  // namespace ultra::rx
