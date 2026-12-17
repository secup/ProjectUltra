#include "rx/ofdm_burst_reader.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <variant>
#include <vector>

#include "base/units.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/data_shape.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp_level.hpp"
#include "wire/control_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/known_block.hpp"

namespace ultra::rx {

namespace {

constexpr std::size_t kMaxMembers = wire::kAckMaskBits;  // slots in the ACK mask

bool sameChirp(const sync::ChirpGeometry& a, const sync::ChirpGeometry& b) {
    return a.low_hz == b.low_hz && a.high_hz == b.high_hz && a.sweep_s == b.sweep_s &&
           a.gap_s == b.gap_s && a.ramp_s == b.ramp_s;
}

wire::KnownBits descriptorHead(const OfdmBurstExpectation& expected) {
    // The kind, zero sequence and both addresses are invariant across all recuts.
    const wire::Descriptor body{.frames = static_cast<std::uint8_t>(expected.window),
                                .codewords = 0,
                                .rung = expected.settled_rung,
                                .full_anchor = true,
                                .window_base = 0,
                                .move_epoch = 0};
    std::array<std::uint8_t, wire::kShortContentBytes> content{};
    wire::packControl({0, expected.from, expected.to, body}, content);
    std::array<std::uint8_t, wire::kShortContentBytes> mask{};
    std::fill_n(mask.begin(), wire::kHeadBytes, std::uint8_t{0xFF});
    return wire::knownBlock(content, mask, wire::pairKey(expected.from, expected.to));
}

struct Format {
    RungCode rung;
    phy::OfdmTables tables;
    fec::Codec codec;

    Format(RungCode code, const phy::OfdmShape& shape, fec::CodeSpec spec)
        : rung(code), tables(phy::ofdmTables(shape)), codec(spec) {}
};

}  // namespace

struct OfdmBurstDecoder {
    phy::OfdmFrontEnd front;
    sync::OfdmBurstPlaces places;
    OfdmBurstExpectation expected;
    std::optional<ReadBudget> budget;  // the station's (rx.md, Read budget); none: every read runs
    Format descriptor;
    wire::KnownBits head;
    std::vector<Format> data;
    std::shared_ptr<PriorPool> pool;

    OfdmBurstDecoder(const phy::OfdmShape& settled, const OfdmBurstExpectation& burst,
                     std::optional<ReadBudget> read_budget, std::shared_ptr<PriorPool> path_pool)
        : front(settled.geometry),
          places(sync::ofdmBurstPlaces(settled, burst.window,
                                       phy::frameSamples(burst.descriptor_shape))),
          expected(burst),
          budget(read_budget),
          descriptor(kNoRung, burst.descriptor_shape, burst.descriptor_code),
          head(descriptorHead(burst)),
          pool(std::move(path_pool)) {
        // Build tables outside the stream loop. Only the active reader selects a rung,
        // since other detections under this expectation can still be in flight.
        data.reserve(kRungs.size());
        for (const auto& rung : kRungs) {
            const auto member = ofdmDataShape(settled.geometry, rung.code);
            if (member && phy::frameSamples(member->shape) == places.member_samples)
                data.emplace_back(rung.code, member->shape, member->code);
        }
    }

    Format& format(std::optional<RungCode> rung) {
        if (!rung) return descriptor;
        const auto it = std::ranges::find(data, *rung, &Format::rung);
        assert(it != data.end());
        return *it;
    }

    std::optional<wire::Descriptor> parse(std::span<const std::uint8_t> info) const {
        const auto key = wire::pairKey(expected.from, expected.to);
        if (info.size() != fec::infoBytes(expected.descriptor_code) ||
            !wire::infoBlockAccepts(info, &key))
            return std::nullopt;
        std::array<std::uint8_t, wire::kShortContentBytes> content{};
        wire::openInfoBlock(info, content);
        const auto frame = wire::parseControl(content);
        if (!frame || frame->from != expected.from || frame->to != expected.to) return std::nullopt;
        const auto* body = std::get_if<wire::Descriptor>(&frame->body);
        if (!body || !body->full_anchor || body->frames != places.members) return std::nullopt;
        // Count short blocks of coded air bits, independent of the DATA code rate.
        const auto it = std::ranges::find(data, body->rung, &Format::rung);
        if (it == data.end() ||
            body->codewords * expected.descriptor_code.air_bits != it->codec.spec().air_bits)
            return std::nullopt;
        return *body;
    }
};

std::shared_ptr<OfdmBurstDecoder> prepareOfdmBurst(
    const std::optional<OfdmBurstExpectation>& expected, const sync::ChirpGeometry& chirp,
    std::shared_ptr<PriorPool> pool, std::optional<ReadBudget> budget) {
    if (!expected || !expected->geometry || !expected->accepts || expected->window == 0 ||
        expected->window > kMaxMembers)
        return {};
    const auto& g = *expected->geometry;
    const auto data = ofdmDataShape(g, expected->settled_rung);
    const auto& shape = expected->descriptor_shape;
    const auto& code = expected->descriptor_code;
    if (!data || !sameChirp(chirp, sync::ofdmChirp(g)) || shape.geometry != g ||
        !phy::isValid(shape) || shape.modulation != Modulation::Qpsk ||
        code.info_bits != 8 * wire::kShortBlockBytes || code.air_bits != shape.air_bits ||
        !fec::isValid(code))
        return {};
    auto decoder =
        std::make_shared<OfdmBurstDecoder>(data->shape, *expected, budget, std::move(pool));
    // rx.md, Read budget: a member's three reads fit its own airtime, so none waits on another.
    assert(!budget || 2 * budget->ofdm.read + budget->ofdm.reread <=
                          static_cast<SampleTime>(decoder->places.member_samples));
    return decoder;
}

OfdmBurstReader::OfdmBurstReader(std::shared_ptr<OfdmBurstDecoder> decoder,
                                 const sync::ChirpDetection& anchor, AnchorClock clock,
                                 std::size_t filter_delay, std::shared_ptr<ReadLedger> ledger)
    : decoder_(std::move(decoder)),
      anchor_(anchor),
      start_(sync::chirpStartAtRatio(anchor, sync::ofdmChirp(decoder_->front.geometry()),
                                     clock.ratio)),
      ratio_(clock.ratio),
      advance_(clock.significant ? phy::centredAdvance(decoder_->front.geometry())
                                 : phy::defaultOfdmAdvance(decoder_->front.geometry())),
      delay_(filter_delay),
      ledger_(decoder_->budget ? std::move(ledger) : nullptr) {
    startFrame();
}

bool OfdmBurstReader::done() const {
    return member_ == decoder_->places.members;
}

double OfdmBurstReader::place(std::size_t samples) const {
    // Convert each absolute place once. A lost frame cannot move later slots.
    return start_ + ratio_ * static_cast<double>(samples);
}

SampleTime OfdmBurstReader::frameEnd() const {
    return static_cast<SampleTime>(
        std::ceil(place(decoder_->places.memberStart(rung_ ? member_ + 1 : 0))));
}

// rx.md, Read budget: what this frame's reads may spend after its last sample, when the answer
// needs the burst's last member read by its end + decode_bound. A burst fills every place (parse
// accepts a descriptor only for frames == places.members; a short transfer repeats to W), so its
// last member is the last place, the descriptor decoded or not.
std::optional<SampleTime> OfdmBurstReader::readBudget() const {
    const std::optional<ReadBudget>& budget = decoder_->budget;
    if (!budget) return std::nullopt;
    const auto last_end = static_cast<SampleTime>(std::ceil(place(decoder_->places.end())));
    return frameBudget(*budget, last_end - frameEnd());
}

// The primaries of frame `frame` on (0 the descriptor, k + 1 member k), each one read at its
// frame's end, and the burst's deadline: its last place's end plus decode_bound.
Reservation OfdmBurstReader::primariesFrom(std::size_t frame) const {
    const std::optional<ReadBudget>& budget = decoder_->budget;
    if (!budget) return {};
    const auto& layout = decoder_->places;
    Reservation reserved{.deadline = static_cast<SampleTime>(std::ceil(place(layout.end()))) +
                                     budget->decode_bound};
    for (std::size_t k = frame; k <= layout.members; ++k)
        reserved.reads.push_back(
            {.ready = static_cast<SampleTime>(std::ceil(place(layout.memberStart(k)))),
             .cost = budget->ofdm.read});
    return reserved;
}

Reservation OfdmBurstReader::pending() const {
    if (!ledger_ || done()) return {};
    const std::size_t frame = rung_ ? member_ + 1 : 0;
    return primariesFrom(reader_ && reader_->awaitingPrimary() ? frame : frame + 1);
}

void OfdmBurstReader::startFrame() {
    const auto& g = decoder_->front.geometry();
    const auto& layout = decoder_->places;
    const auto first = rung_ ? layout.memberStart(member_) : layout.anchor_samples;
    const OfdmOrigin origin{.first = place(first) + static_cast<double>(delay_),
                            .stride = ratio_ * static_cast<double>(phy::symbolSamples(g)),
                            .chirp_cfo_hz = anchor_.cfo_hz,
                            .phantom_bound_hz = sync::phantomBoundHz(sync::ofdmChirp(g)),
                            .advance = static_cast<double>(advance_)};
    auto& format = decoder_->format(rung_);
    OfdmCandidate candidate{.tables = &format.tables,
                            .codec = &format.codec,
                            .data_rung = format.rung,
                            .reducer = decoder_->expected.reducer};
    frame_start_ = origin.first;
    const OfdmReadCosts costs = decoder_->budget ? decoder_->budget->ofdm : OfdmReadCosts{};
    const std::optional<phy::PriorEvidence> pooled =
        decoder_->pool ? std::optional(decoder_->pool->before(origin.first)) : std::nullopt;
    std::optional<LedgerEntry> entry;
    if (ledger_)
        entry = LedgerEntry{.ledger = ledger_,
                            .ready = frameEnd(),
                            .reserved = primariesFrom(rung_ ? member_ + 2 : 1)};
    if (rung_) {
        reader_.emplace(
            decoder_->front, std::span(&candidate, 1), origin, decoder_->expected.accepts,
            OfdmReaderOptions{
                .pooled = pooled, .budget = readBudget(), .costs = costs, .ledger = entry});
    } else {
        candidate.known = {.values = decoder_->head.values, .mask = decoder_->head.mask};
        const auto accepts = [burst = decoder_.get()](std::span<const std::uint8_t> info,
                                                      const fec::CodeSpec&) {
            return burst->parse(info).has_value();
        };
        reader_.emplace(
            decoder_->front, std::span(&candidate, 1), origin, accepts,
            OfdmReaderOptions{
                .pooled = pooled, .budget = readBudget(), .costs = costs, .ledger = entry});
    }
}

SampleTime OfdmBurstReader::keepFrom() const {
    if (!rung_) return anchor_.start;  // the descriptor's meter needs the raw anchor
    if (reader_) {
        if (const auto first = reader_->earliestNeeded()) return static_cast<SampleTime>(*first);
    }
    return frameEnd();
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
    if (!finish &&
        static_cast<SampleTime>(offset) + static_cast<SampleTime>(stream.size()) < frameEnd())
        return std::nullopt;
    if (!rung_) {
        const sync::ChirpPlace anchor{.start = static_cast<double>(anchor_.start) -
                                               static_cast<double>(offset) +
                                               anchor_.start_fraction + static_cast<double>(delay_),
                                      .cfo_hz = anchor_.cfo_hz,
                                      .order = anchor_.order};
        channel_snr_db_ =
            sync::chirpChannelSnrDb(stream, anchor, sync::ofdmChirp(decoder_->front.geometry()));
    }
    auto event = takeDecision(std::move(*decision_));
    decision_.reset();
    if (!done()) startFrame();
    return event;
}

void OfdmBurstReader::commitPrior(const OfdmDecision& decision, bool accepted) const {
    // A frame's evidence joins the call's pool when the frame was on the air: decoded, or a
    // member the decoded descriptor announced. A failed one counts (left out, the frames a too
    // narrow prior lost could never refute it); a read nothing shows was sent does not (a slot
    // past the burst's end, a chirp that headed another frame: its cells are not this path's).
    if (!decoder_->pool || !decision.prior) return;
    if (!accepted && !(rung_ && member_ < sent_)) return;
    decoder_->pool->add(frame_start_, decision.prior->evidence);
}

RxEvent OfdmBurstReader::takeDecision(OfdmDecision decision) {
    const auto& format = decoder_->format(rung_);
    const FrameEvidence evidence{.start = static_cast<SampleTime>(std::floor(start_)),
                                 .end = frameEnd(),
                                 .cfo_hz = decision.read_cfo_hz,
                                 .channel_snr_db = channel_snr_db_,
                                 .carrier_snr_db = decision.carrier_snr_db,
                                 .chirp_strength = anchor_.strength,
                                 .chirp_order = anchor_.order,
                                 .bit_information = decision.bit_information,
                                 .clock_ratio = ratio_,
                                 .data_evidence = decision.data_evidence,
                                 .reread_attempted = rung_ && decision.reread_attempted,
                                 .reread_accepted = rung_ && decision.reread_accepted};
    RxEvent event{.kind = decision.accepted ? RxEventKind::FrameDecoded : RxEventKind::FrameFailed,
                  .modulation = format.tables.shape.modulation,
                  .code = format.codec.spec(),
                  .info = std::move(decision.info),
                  .evidence = evidence,
                  .outcome = decision.outcome,
                  .member = member_};
    if (rung_) {
        commitPrior(decision, decision.accepted.has_value());
        ++member_;
    } else {
        if (decision.accepted) event.descriptor = decoder_->parse(event.info);
        commitPrior(decision, event.descriptor.has_value());
        sent_ = event.descriptor ? event.descriptor->frames : 0;
        event.kind =
            event.descriptor ? RxEventKind::DescriptorDecoded : RxEventKind::DescriptorLost;
        event.burst_end = static_cast<SampleTime>(std::ceil(place(decoder_->places.end())));
        rung_ = event.descriptor ? event.descriptor->rung : decoder_->expected.settled_rung;
    }
    return event;
}

}  // namespace ultra::rx
