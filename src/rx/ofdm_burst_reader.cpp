#include "rx/ofdm_burst_reader.hpp"

#include <cmath>
#include <limits>
#include <utility>

#include "base/units.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/data_shape.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp_level.hpp"

namespace ultra::rx {

namespace {

constexpr std::size_t kMaxMembers = 16;  // slots in the ACK mask

bool sameChirp(const sync::ChirpGeometry& a, const sync::ChirpGeometry& b) {
    return a.low_hz == b.low_hz && a.high_hz == b.high_hz && a.sweep_s == b.sweep_s &&
           a.gap_s == b.gap_s && a.ramp_s == b.ramp_s;
}

double anchorSnr(std::span<const dsp::Complex> stream, const sync::ChirpGeometry& chirp,
                 const sync::ChirpPlace& place) {
    const double noise = sync::chirpGapNoise(stream, place, chirp);
    const double power = sync::chirpPower(stream, place, chirp, noise);
    if (!(power > 0.0)) return -std::numeric_limits<double>::infinity();
    if (noise == 0.0) return std::numeric_limits<double>::infinity();
    return dbFromPowerRatio(power / (noise * kSnrNoiseBandwidthHz / kSampleRateHz));
}

}  // namespace

struct OfdmBurstDecoder {
    phy::OfdmTables tables;
    fec::Codec codec;
    phy::OfdmFrontEnd front;
    sync::OfdmBurstPlaces places;
    Acceptance accepts;

    OfdmBurstDecoder(const phy::OfdmShape& shape, fec::CodeSpec code,
                     const OfdmBurstExpectation& expected)
        : tables(phy::ofdmTables(shape)),
          codec(code),
          front(shape.geometry),
          places(sync::ofdmBurstPlaces(shape, expected.members, 0)),
          accepts(expected.accepts) {}
};

std::shared_ptr<OfdmBurstDecoder> prepareOfdmBurst(
    const std::optional<OfdmBurstExpectation>& expected, const sync::ChirpGeometry& chirp) {
    if (!expected || !expected->geometry || !expected->accepts || expected->members == 0 ||
        expected->members > kMaxMembers)
        return {};
    const auto data = ofdmDataShape(*expected->geometry, expected->rung);
    if (!data || !sameChirp(chirp, sync::ofdmChirp(data->shape.geometry))) return {};
    return std::make_shared<OfdmBurstDecoder>(data->shape, data->code, *expected);
}

OfdmBurstReader::OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder,
                                 const sync::ChirpDetection& anchor, double clock_ratio,
                                 bool clock_significant, std::size_t filter_delay)
    : decoder_(std::move(decoder)),
      anchor_(anchor),
      start_(sync::chirpStartAtRatio(anchor, sync::ofdmChirp(decoder_->tables.shape.geometry),
                                     clock_ratio)),
      ratio_(clock_ratio),
      advance_(clock_significant ? phy::centredAdvance(decoder_->tables.shape.geometry)
                                 : phy::defaultOfdmAdvance(decoder_->tables.shape.geometry)),
      delay_(filter_delay) {
    startMember();
}

bool OfdmBurstReader::done() const {
    return member_ == decoder_->places.members;
}

double OfdmBurstReader::place(std::size_t member) const {
    // No accumulation of rounded spans. The end is the next slot's start, even after loss.
    return start_ + ratio_ * static_cast<double>(decoder_->places.memberStart(member));
}

void OfdmBurstReader::startMember() {
    const auto& g = decoder_->tables.shape.geometry;
    const OfdmOrigin origin{.first = place(member_) + static_cast<double>(delay_),
                            .stride = ratio_ * static_cast<double>(phy::symbolSamples(g)),
                            .chirp_cfo_hz = anchor_.cfo_hz,
                            .phantom_bound_hz = sync::phantomBoundHz(sync::ofdmChirp(g)),
                            .advance = static_cast<double>(advance_)};
    const OfdmCandidate candidate{.tables = &decoder_->tables, .codec = &decoder_->codec};
    reader_.emplace(decoder_->front, std::span(&candidate, 1), origin, decoder_->accepts);
}

SampleTime OfdmBurstReader::keepFrom() const {
    // Keep the anchor for its level reading and a possible change of expectation until
    // the first event. After it the active reader alone can require a retry.
    if (member_ == 0) return anchor_.start;
    if (reader_) {
        if (const auto first = reader_->earliestNeeded()) return static_cast<SampleTime>(*first);
    }
    return static_cast<SampleTime>(std::floor(place(member_ + 1)));
}

std::optional<RxEvent> OfdmBurstReader::next(std::span<const dsp::Complex> stream,
                                             std::size_t offset, bool finish) {
    if (done()) return std::nullopt;
    if (reader_) {
        if (finish)
            decision_ = reader_->finish(stream, offset);
        else
            decision_ = reader_->advance(stream, offset);
        if (!decision_) return std::nullopt;
        reader_.reset();
    }
    if (!decision_) return std::nullopt;
    const auto end = static_cast<SampleTime>(std::ceil(place(member_ + 1)));
    if (!finish && static_cast<SampleTime>(offset + stream.size()) < end) return std::nullopt;
    const auto& shape = decoder_->tables.shape;
    if (member_ == 0) {
        const sync::ChirpPlace anchor{.start = static_cast<double>(anchor_.start) -
                                               static_cast<double>(offset) +
                                               anchor_.start_fraction + static_cast<double>(delay_),
                                      .cfo_hz = anchor_.cfo_hz,
                                      .order = anchor_.order};
        channel_snr_db_ = anchorSnr(stream, sync::ofdmChirp(shape.geometry), anchor);
    }
    const FrameEvidence evidence{.start = static_cast<SampleTime>(std::floor(start_)),
                                 .end = end,
                                 .cfo_hz = decision_->read_cfo_hz,
                                 .channel_snr_db = channel_snr_db_,
                                 .carrier_snr_db = decision_->carrier_snr_db,
                                 .chirp_strength = anchor_.strength,
                                 .chirp_order = anchor_.order,
                                 .bit_information = decision_->bit_information,
                                 .clock_ratio = ratio_};
    RxEvent event{
        .kind = decision_->accepted ? RxEventKind::FrameDecoded : RxEventKind::FrameFailed,
        .modulation = shape.modulation,
        .code = decoder_->codec.spec(),
        .info = std::move(decision_->info),
        .evidence = evidence,
        .outcome = decision_->outcome,
        .member = member_};
    decision_.reset();
    ++member_;
    if (!done()) startMember();
    return event;
}

}  // namespace ultra::rx
