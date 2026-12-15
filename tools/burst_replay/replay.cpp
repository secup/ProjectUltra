#include "burst_replay/replay.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_reducers.hpp"
#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_anchors.hpp"
#include "rate/ofdm_controller.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rx/analytic_design.hpp"
#include "rx/data_shape.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "rx/prior_pool.hpp"
#include "rx/rx_event.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sim/transmitter.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/clock_tracker.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::replay {

std::size_t payloadBytes(RungCode rung) {
    return wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(rung)));
}

namespace {

using Bytes = std::vector<std::uint8_t>;
constexpr auto& kGeometry = engine::kDataOfdmGeometry;
constexpr auto kOrder = sync::ChirpOrder::UpDown;
// Fixed identities and call sequence from the rx burst fixture.
constexpr wire::StationHash kFrom{1};
constexpr wire::StationHash kTo{2};
constexpr std::uint16_t kCall = 11;

struct Arm {
    RungCode rung;
    std::size_t slots;
    std::uint32_t key;
    const rate::OfdmReducer& reducer;
    const rate::OfdmAnchors& anchors;
};

struct Sent {
    wire::Descriptor descriptor;
    std::vector<Bytes> blocks;
    tx::OfdmBurst burst;
};

Bytes makeBlock(const Arm& arm, std::size_t index, sim::Random& data) {
    Bytes block(engine::dataBlockBytes(arm.rung));
    Bytes content(wire::contentBytes(block.size()));
    Bytes payload(payloadBytes(arm.rung));
    for (auto& byte : payload)
        byte = static_cast<std::uint8_t>(data.next() >> 56);
    const wire::DataHeader header{.seq = static_cast<std::uint16_t>(index),
                                  .offset = static_cast<std::uint32_t>(index * payload.size()),
                                  .epoch_rebase = false,
                                  .move_epoch = 0};
    wire::packData(header, payload, content);
    wire::sealInfoBlock(content, arm.key, block);
    return block;
}

Sent render(const Arm& arm, const phy::OfdmTables& tables, const fec::Codec& codec,
            std::size_t first, sim::Random& data) {
    const auto bits = codec.spec().air_bits;
    const wire::Descriptor descriptor{
        .frames = static_cast<std::uint8_t>(arm.slots),
        .codewords = static_cast<std::uint8_t>(bits / tx::kDescriptorAirBits),
        .rung = arm.rung,
        .full_anchor = true,
        .window_base = static_cast<std::uint16_t>(first % 8192),  // descriptor's 13-bit base
        .move_epoch = 0};
    const auto head = tx::ofdmDescriptorAir({0, kFrom, kTo, descriptor});
    std::vector<Bytes> blocks;
    std::vector<Bytes> members(arm.slots, Bytes((bits + 7) / 8));
    for (std::size_t i = 0; i < arm.slots; ++i) {
        blocks.push_back(makeBlock(arm, first + i, data));
        codec.encode(blocks.back(), members[i]);
    }
    return {
        descriptor, std::move(blocks),
        tx::ofdmBurst(tables, arm.rung, tx::OfdmBurstAirs{head, members}, kOrder, sweep::kPeak)};
}

std::shared_ptr<rx::OfdmBurstDecoder> prepare(const Arm& arm) {
    const auto head = tx::ofdmDescriptorShape(kGeometry);
    const rx::OfdmBurstExpectation expected{
        .geometry = &kGeometry,
        .descriptor_shape = head.shape,
        .descriptor_code = head.code,
        .settled_rung = arm.rung,
        .window = arm.slots,
        .from = kFrom,
        .to = kTo,
        .order = kOrder,
        .accepts =
            [key = arm.key](std::span<const std::uint8_t> bytes) {
                return wire::infoBlockAccepts(bytes, &key);
            },
        .reducer = &arm.reducer};
    const rx::PriorPath path{kFrom, kTo, kGeometry.carriers};
    auto decoder =
        rx::prepareOfdmBurst(expected, sync::kWideChirp, std::make_shared<rx::PriorPool>(path));
    if (!decoder) throw std::logic_error("invalid burst expectation");
    return decoder;
}

// Compare the actual channel streams, independent of the arm's transmitted samples.
// At each level tick, two adjacent bins distinguish the two fading taps.
class StreamDigest {
   public:
    void observe(double noise, const sim::Path& path, std::size_t sample) {
        append(noise);
        if (sample % sim::Path::kLevelStepSamples != 0) return;
        append(path.levelDb());
        for (const double hz :
             {phy::kOfdmCentreHz, phy::kOfdmCentreHz + phy::carrierSpacingHz(kGeometry)}) {
            const auto h = path.frequencyResponse(hz);
            append(h.real());
            append(h.imag());
        }
    }

    std::uint64_t value() const { return hash_; }

   private:
    // FNV-1a (64 bit), low byte first regardless of host byte order.
    void append(double value) {
        auto word = std::bit_cast<std::uint64_t>(value);
        for (std::size_t i = 0; i < sizeof(word); ++i) {
            hash_ ^= word & 0xffU;
            hash_ *= 0x100000001b3ULL;
            word >>= 8;
        }
    }

    std::uint64_t hash_ = 0xcbf29ce484222325ULL;
};

// A private, continuous receiver and one-way path per arm. Same random
// children as sim::Air, including during turnaround and the silent reply.
class Channel {
   public:
    explicit Channel(const sweep::Plan& plan)
        : path_({.gain = sim::pathGainForSnr(plan.cell.snr_db, tx_.outputPepAmplitude(),
                                             sweep::kNoiseSigma),
                 .level = plan.cell.level,
                 .fading = plan.cell.fading,
                 .dial_offset_hz = -plan.cell.radios.dial_hz},
                sim::Random(plan.first_seed).child("path 0->1")),
          receiver_({.noise_sigma = sweep::kNoiseSigma},
                    sim::Random(plan.first_seed).child("station 1")) {}

    std::optional<sync::ChirpDetection> listen(tx::OfdmBurst& burst, std::size_t start,
                                               std::size_t turn) {
        auto& samples = burst.samples;
        if (samples.size() != burst.layout.total || samples.size() >= turn)
            throw std::logic_error("bad rendered duration");
        samples.resize(turn);
        stream = {};
        for (std::size_t i = 0; i < samples.size(); ++i) {
            double noise = 0.0;
            samples[i] = receiver_.step(path_.step(tx_.step(samples[i])), false, noise);
            stream.observe(noise, path_, start + i);
        }
        std::vector<sync::ChirpDetection> found;
        detector_.push(samples, found);
        analytic.resize(turn);
        filter.process(samples, analytic);

        // Truth associates detections only. Never correct the observed timing or CFO.
        const auto expected = static_cast<SampleTime>(
            start + burst.layout.lead + tx_.latencySamples() + receiver_.latencySamples());
        std::optional<sync::ChirpDetection> anchor;
        for (const auto& hit : found) {
            const double delta = static_cast<double>(hit.start - expected) + hit.start_fraction;
            if (hit.order != kOrder || std::abs(delta) > static_cast<double>(kGeometry.cp_samples))
                continue;
            if (anchor) throw std::runtime_error("ambiguous burst anchor");
            anchor = hit;
        }
        return anchor;
    }

    dsp::AnalyticFilter filter{rx::kReceiverAnalytic, kSampleRateHz};
    std::vector<dsp::Complex> analytic;
    StreamDigest stream;

   private:
    sim::Transmitter tx_{{.pep_amplitude = sweep::kPeak}};
    sim::Path path_;
    sim::Receiver receiver_;
    sync::ChirpDetector detector_{sync::kWideChirp, 1.0};  // rx's one false sweep/hour
};

struct Slot {
    phy::MemberInformation info{};
    bool reported = false;
    bool accepted = false;
    bool reread = false;
    bool rescued = false;
};

struct Observation {
    bool anchor = false;
    bool descriptor = false;
    std::vector<Slot> slots;
};

void verify(const wire::Descriptor& read, const wire::Descriptor& sent) {
    if (read.rung != sent.rung || read.frames != sent.frames || read.codewords != sent.codewords ||
        read.full_anchor != sent.full_anchor || read.window_base != sent.window_base ||
        read.move_epoch != sent.move_epoch)
        throw std::runtime_error("wrong descriptor accepted");
}

bool accepted(const rx::RxEvent& event, const Bytes& sent) {
    if (event.kind == rx::RxEventKind::FrameFailed) return false;
    if (event.kind != rx::RxEventKind::FrameDecoded || event.info != sent)
        throw std::runtime_error("wrong DATA accepted");
    Bytes content(wire::contentBytes(event.info.size()));
    wire::openInfoBlock(event.info, content);
    return wire::parseData(content).has_value();
}

void read(Observation& result, rx::OfdmBurstReader& reader, const Sent& sent,
          std::span<const dsp::Complex> samples, std::size_t start) {
    const auto head = reader.next(samples, start, false);
    if (!head || (head->kind != rx::RxEventKind::DescriptorDecoded &&
                  head->kind != rx::RxEventKind::DescriptorLost))
        throw std::logic_error("missing descriptor verdict");
    result.anchor = true;
    result.descriptor = head->descriptor.has_value();
    if (head->descriptor) verify(*head->descriptor, sent.descriptor);
    while (!reader.done()) {
        const auto event = reader.next(samples, start, false);
        if (!event || event->member >= result.slots.size() || result.slots[event->member].reported)
            throw std::logic_error("invalid or incomplete burst read");
        const auto& evidence = event->evidence;
        result.slots[event->member] = {.info = evidence.data_evidence.information,
                                       .reported = true,
                                       .accepted = accepted(*event, sent.blocks[event->member]),
                                       .reread = evidence.reread_attempted,
                                       .rescued = evidence.reread_accepted};
    }
}

void columns(const std::optional<rate::PerOfdmRung>& values) {
    for (std::size_t j = 0; j < rate::kOfdmRungs; ++j) {
        std::cout << ',';
        if (values) std::cout << (*values)[j];
    }
}

void write(const Schedule& schedule, const Arm& arm, std::size_t index, const Observation& result,
           std::uint64_t digest) {
    const auto& plan = schedule.plan;
    for (std::size_t i = 0; i < result.slots.size(); ++i) {
        const auto& slot = result.slots[i];
        const auto odds = result.descriptor ? rate::memberOdds(arm.reducer, arm.anchors, slot.info)
                                            : std::nullopt;
        const auto logits = result.descriptor
                                ? rate::memberLogits(arm.reducer, arm.anchors, slot.info)
                                : std::nullopt;
        if (odds.has_value() != logits.has_value()) throw std::logic_error("inconsistent odds");
        std::cout << plan.first_seed << ',' << plan.fading_name << ',' << plan.cell.snr_db << ','
                  << plan.cell.radios.dial_hz << ',' << schedule.bursts << ','
                  << schedule.turn_samples << ',' << index << ',' << index * schedule.turn_samples
                  << ',' << digest << ',' << +arm.rung.value << ',' << arm.slots << ','
                  << payloadBytes(arm.rung) << ',' << result.anchor << ',' << result.descriptor
                  << ',';
        // The only fallback on a lost descriptor is this arm's settled rung.
        if (slot.reported) std::cout << +arm.rung.value;
        std::cout << ',' << i << ',' << slot.reported << ',' << slot.accepted << ','
                  << (result.descriptor && slot.accepted) << ',' << slot.reread << ','
                  << slot.rescued << ',' << odds.has_value() << ',' << slot.info.censored_cells;
        for (const double value : slot.info.per_bit) {
            std::cout << ',';
            if (std::isfinite(value)) std::cout << value;
        }
        columns(odds);
        columns(logits);
        std::cout << '\n';
    }
}

void run(const Schedule& schedule, const Arm& arm) {
    const auto format = rx::ofdmDataShape(kGeometry, arm.rung);
    if (!format) throw std::logic_error("missing DATA shape");
    const auto tables = phy::ofdmTables(format->shape);
    const fec::Codec codec(format->code);
    auto data = sim::Random(schedule.plan.first_seed).child("burst_replay:payload");
    Channel channel(schedule.plan);
    // Only robust members train this tracker in rx. A DATA-only arm starts and stays cold.
    const sync::ClockTracker clock;
    const auto decoder = prepare(arm);
    for (std::size_t b = 0; b < schedule.bursts; ++b) {
        const auto start = b * schedule.turn_samples;
        auto sent = render(arm, tables, codec, b * arm.slots, data);
        const auto anchor = channel.listen(sent.burst, start, schedule.turn_samples);
        Observation result{.slots = std::vector<Slot>(arm.slots)};
        if (anchor) {
            rx::OfdmBurstReader reader(decoder, *anchor, clock.ratio(), clock.significant(),
                                       channel.filter.delaySamples());
            read(result, reader, sent, channel.analytic, start);
        }
        write(schedule, arm, b, result, channel.stream.value());
    }
}

}  // namespace

void replay(const Schedule& schedule) {
    const auto* reducer = dynamic_cast<const rate::OfdmReducer*>(
        engine::DataReducers::shared().reducerFor(kGeometry));
    const auto anchors = rate::ofdmAnchors(kGeometry);
    if (!reducer || !anchors) throw std::logic_error("missing wide DATA reducer or anchors");
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10)
              << "seed,channel,snr_db,dial_hz,bursts,turn_samples,burst,air_start,stream_digest,"
                 "rung,slots,"
                 "payload_bytes,anchor,descriptor,read_rung,slot,reported,accepted,service,"
                 "reread_attempted,reread_accepted,valid,censored_cells";
    for (const auto rung : phy::kOfdmDataRungs)
        std::cout << ",i" << +rung.value;
    for (const auto rung : phy::kOfdmDataRungs)
        std::cout << ",p" << +rung.value;
    for (const auto rung : phy::kOfdmDataRungs)
        std::cout << ",z" << +rung.value;
    std::cout << '\n';
    const auto key = wire::dataKey(wire::pairKey(kFrom, kTo), kCall);
    for (const auto rung : phy::kOfdmDataRungs)
        if (schedule.only == kNoRung || schedule.only == rung)
            run(schedule, {rung, engine::dataWindow(rung), key, *reducer, *anchors});
}

}  // namespace ultra::replay
