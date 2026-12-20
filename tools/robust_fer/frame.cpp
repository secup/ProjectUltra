#include "robust_fer/frame.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/data_receiver.hpp"
#include "engine/station_impl.hpp"
#include "robust_fer/control.hpp"
#include "robust_fer/reception.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "session/call_control.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "sim/random.hpp"
#include "sweep_common/stations.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {

namespace {

// Keyed silence before the burst: the PTT's command latency and T/R time (65 ms) inside it, and
// noise for the receiver before the chirp, as a station hears between turns.
constexpr SampleTime kLeadSamples = 48000;
// Air after the burst: the transmitter's and both cards' latencies and rx's decision lag fit in it.
constexpr SampleTime kTrailSamples = 48000;
// DATA belongs to the pair's first call.
constexpr std::uint16_t kCallSeq = 1;

// A full DATA frame of random payload at a random seq, stream offset, epoch and rebase flag, packed
// and sealed with the call's key as engine's DataSender packs and seals one: every header field
// and reserved bit legal, so the wire accepts it as sent.
std::vector<std::uint8_t> drawBlock(std::uint64_t seed, std::uint32_t key) {
    sim::Random random = sim::Random(seed).child("information");
    std::vector<std::uint8_t> content(wire::contentBytes(rx::kDataInfoBits / 8));
    std::vector<std::uint8_t> payload(wire::dataCapacityBytes(content.size()));
    const wire::DataHeader header{.seq = static_cast<std::uint16_t>(random.next() >> 48U),
                                  .offset = static_cast<std::uint32_t>(
                                      random.next() % (wire::kStreamLimit - payload.size() + 1)),
                                  .epoch_rebase = (random.next() >> 63U) != 0,
                                  .move_epoch = static_cast<std::uint8_t>(random.next() >> 62U)};
    for (std::uint8_t& byte : payload)
        byte = static_cast<std::uint8_t>(random.next() >> 56U);
    wire::packData(header, payload, content);
    std::vector<std::uint8_t> block(rx::kDataInfoBits / 8);
    wire::sealInfoBlock(content, key, block);
    return block;
}

// The sending station's card: PTT keyed from its first period, its audio after kLeadSamples, the
// key held the modem's PTT tail past the last sample.
class Player : public sim::CardClient {
   public:
    explicit Player(std::span<const float> audio) : audio_(audio) {}
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        for (float& sample : played) {
            const SampleTime k = next_++ - kLeadSamples;
            const bool inside = k >= 0 && k < static_cast<SampleTime>(audio_.size());
            sample = inside ? audio_[static_cast<std::size_t>(k)] : 0.0F;
        }
        return !audio_.empty() &&
               next_ - kLeadSamples < static_cast<SampleTime>(audio_.size()) + sweep::kPttTail;
    }

   private:
    std::span<const float> audio_;
    SampleTime next_ = 0;
};

// The receiving station's card: every period's audio pushed into rx as it arrives, each push
// timed (a tool's wall clock, never the modem's).
class Listener : public sim::CardClient {
   public:
    explicit Listener(rx::RobustReceiver& receiver, const AirHooks& hooks = {})
        : receiver_(receiver), on_events_(hooks.on_events), keyed_(hooks.keyed) {}
    // Begin on the first whole period past the virtual card's silent input buffer. At zero
    // clock error a minute of air must supply exactly a minute of live receiver audio.
    void listenForMinute(sim::Air& air, std::size_t period_samples) {
        const auto latency = air.card(1).inputLatencySamples();
        const auto periods = (latency + period_samples - 1) / period_samples;
        priming_ = true;
        air.run(static_cast<SampleTime>(periods) * static_cast<SampleTime>(period_samples));
        priming_ = false;
        const SampleTime minute = samplesFromSeconds(60.0);
        air.run(minute);
        if (consumed_ != minute) throw std::runtime_error("incomplete noise window");
    }
    bool period(std::span<const float> heard, std::span<float> played) override {
        std::ranges::fill(played, 0.0F);
        if (priming_) return false;
        const bool ptt = keyed_ && keyed_(consumed_);
        const std::size_t before = result.events.size();
        const double elapsed = timed([&] { receiver_.push(heard, result.events); });
        consumed_ += static_cast<SampleTime>(heard.size());
        result.notePush({consumed_, elapsed, receiver_.work()});
        if (on_events_ && result.events.size() > before)
            on_events_(std::span<const rx::RxEvent>(result.events).subspan(before), consumed_);
        return ptt;
    }
    void finish() {
        result.finish_s = timed([&] { receiver_.finish(result.events); });
        result.finish_work = receiver_.work();
    }
    Reception result;

   private:
    template <typename Call>
    double timed(const Call& call) {
        const auto begin = std::chrono::steady_clock::now();
        call();
        const std::chrono::duration<double> took = std::chrono::steady_clock::now() - begin;
        result.rx_s += took.count();
        return took.count();
    }

    rx::RobustReceiver& receiver_;
    std::function<void(std::span<const rx::RxEvent>, SampleTime)> on_events_;
    std::function<bool(SampleTime)> keyed_;
    SampleTime consumed_ = 0;
    bool priming_ = false;
};

}  // namespace

// A refused short shape can cost a read long before the last shape yields a verdict.
// Conversely, one push can announce several events. Time and count that push only once.
void Reception::notePush(const LiveReport& report) {
    longest_push_s = std::max(longest_push_s, report.push_s);
    live_work += report.work;
    if (report.work != rx::DecodeWork{}) work_pushes.push_back(report);
    if (events.size() > live.size()) live.resize(events.size(), report);
}

wire::Callsign stationCall(const char* text) {
    const auto call = wire::makeCallsign(text);
    if (!call) throw std::runtime_error("invalid station callsign");
    return *call;
}

DataCall dataCall(RungCode rung) {
    const auto sender = wire::hashCallsign(stationCall(kSender));
    const auto receiver = wire::hashCallsign(stationCall(kReceiver));
    const std::uint32_t callee = calleeKey();
    const std::uint32_t pair = wire::callPairKey(sender, receiver, callee);
    // Only the station's code check is needed. This single frame has no prior turns or timing.
    session::DataSetup setup{};
    setup.role = session::CallRole::Answerer;
    setup.peer = sender;
    setup.seq = kCallSeq;
    setup.first_rung = rung;
    setup.keys = {.own = callee, .callee = callee};
    const engine::DataReceiver listener(setup, receiver);
    return {.data = wire::dataKey(pair, kCallSeq), .accepts = listener.expectation().accepts};
}

bool wireAccepts(std::span<const std::uint8_t> info, const rx::RobustShape& shape,
                 const DataCall& call) {
    if (info.size() != fec::infoBytes(shape.code) || !call.accepts(info, shape.code)) return false;
    if (!rx::isDataCode(shape.code)) return shape.modulation == tx::kControlModulation;
    if (!rx::isDataShape(shape.modulation, shape.code)) return false;
    std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
    wire::openInfoBlock(info, content);
    return wire::parseData(content).has_value();
}

FrameResult judge(std::span<const rx::RxEvent> events, std::span<const std::uint8_t> block,
                  double chirp_start, const DataCall& call, const rx::RobustShape& shape) {
    const auto at_chirp = [chirp_start](const rx::RxEvent& event) {
        return event.member == 0 && std::abs(static_cast<double>(event.evidence.start) -
                                             chirp_start) <= kFoundToleranceSamples;
    };
    FrameResult result;
    const rx::RxEvent* own = nullptr;
    bool first = true;
    for (const rx::RxEvent& event : events) {
        if (event.kind != rx::RxEventKind::FrameDecoded) continue;
        const rx::RobustShape actual{event.modulation, event.code};
        if (!wireAccepts(event.info, actual, call)) continue;
        const bool sent = rx::sameShape(actual, shape) && std::ranges::equal(event.info, block);
        result.wrong_accepts += sent ? 0 : 1;
        result.decoded = result.decoded || (first && sent);
        own = first && sent ? &event : own;
        first = false;
    }
    if (own == nullptr) {
        const auto found = std::ranges::find_if(events, at_chirp);
        own = found == events.end() ? nullptr : &*found;
    }
    if (own == nullptr) return result;
    result.found = true;
    result.iterations = own->outcome.iterations;
    result.snr_read_db = own->evidence.channel_snr_db;
    if (rx::sameShape({.modulation = own->modulation, .code = own->code}, shape))
        result.reading = sweep::FrameReading{.bit_information = own->evidence.bit_information,
                                             .carrier_snr_db = own->evidence.carrier_snr_db,
                                             .chirp_snr_db = own->evidence.channel_snr_db};
    return result;
}

FrameRunner::FrameRunner(const FrameSetup& setup)
    : setup_(setup),
      call_(dataCall(setup.rung)),
      shape_(rx::robustDataShape(*rungOfCode(setup.rung))),
      codec_(shape_.code),
      shapes_(engine::stationShapes()) {}

std::vector<float> FrameRunner::dataAudio(std::uint64_t seed, std::uint32_t key) const {
    return burstAudio(drawBlock(seed, key));
}

// The burst a station keys for one DATA frame (tx::renderJob, a RobustBurst under PTT: no lead-in),
// its chirp UpDown (link's mark before any rung change), at the stations' peak.
std::vector<float> FrameRunner::burstAudio(std::span<const std::uint8_t> block) const {
    tx::TxFrame frame{.modulation = shape_.modulation,
                      .air = std::vector<std::uint8_t>(shape_.code.air_bits / 8),
                      .air_bits = shape_.code.air_bits};
    codec_.encode(block, frame.air);
    tx::TxJob job;
    job.frames.push_back(std::move(frame));
    job.shape = tx::TxShape::RobustBurst;
    job.order = sync::ChirpOrder::UpDown;
    job.chirp = setup_.chirp;
    return tx::renderJob(job, sweep::kPeak, 0);
}

std::array<sim::StationConfig, 2> stationConfigs(const FrameSetup& setup) {
    const sweep::Radios radios{.dial_hz = setup.dial_hz, .clock_ppm = setup.clock_ppm};
    std::array<sim::StationConfig, 2> configs{sweep::stationConfig(radios, -1.0),
                                              sweep::stationConfig(radios, 1.0)};
    configs[1].receiver.if_filter = setup.if_filter;
    return configs;
}

Reception throughAir(const FrameSetup& setup, std::uint64_t seed, std::span<const float> audio,
                     rx::RobustReceiver& receiver,
                     const std::function<void(const sim::LinkTruth&)>& on_link) {
    return throughAir(setup, seed, audio, receiver, AirHooks{.on_link = on_link, .on_events = {}, .keyed = {}});
}

double heardAt(const sim::LinkTruth& truth, SampleTime k) {
    return truth.clock_ratio * static_cast<double>(kLeadSamples + k) + truth.offset_samples;
}

Reception throughAir(const FrameSetup& setup, std::uint64_t seed, std::span<const float> audio,
                     rx::RobustReceiver& receiver, const AirHooks& hooks) {
    const auto configs = stationConfigs(setup);
    const std::array<sim::PairConfig, 1> pairs{
        {{.from = 0, .to = 1, .snr_db = setup.snr_db, .fading = setup.fading}}};
    Player player(audio);
    Listener listener(receiver, hooks);
    const std::array<sim::CardClient*, 2> clients{&player, &listener};
    sim::Air air(configs, pairs, clients, seed);
    if (hooks.on_link) hooks.on_link(air.truth(0, 1));
    if (audio.empty())
        listener.listenForMinute(air, configs[1].card.period_samples);
    else
        air.run(kLeadSamples + static_cast<SampleTime>(audio.size()) + kTrailSamples);
    listener.finish();
    const sim::LinkTruth truth = air.truth(0, 1);
    listener.result.chirp_start = heardAt(truth, 0);
    return std::move(listener.result);
}

FrameResult FrameRunner::run(std::uint64_t seed) const {
    const std::vector<std::uint8_t> block = drawBlock(seed, call_.data);
    const std::vector<float> audio = burstAudio(block);
    // The sweep sends one member. Keep its window and read budget independent of the code
    // rx tries on the chirp, including the shorter control candidates.
    rx::Expectation expected;
    expected.accepts = call_.accepts;
    expected.burst = rx::BurstExpectation{.member = shape_, .members = 1};
    expected.read_budget = setup_.read_budget;
    // The station's receiver, both chirp lengths (sync::chirpOf): a full chirp is read anywhere.
    rx::RobustReceiver receiver(sync::kWideChirp, shapes_, expected.accepts, std::nullopt,
                                sync::chirpOf(Band::Wide, sync::ChirpLength::Short));
    receiver.setExpectation(expected, 0);
    const auto name_short = [&](const sim::LinkTruth& link) {
        expected.short_chirp = sync::CfoPrior{.hz = link.dial_offset_hz + setup_.prior_error_hz,
                                              .bound_hz = kShortPriorBoundHz,
                                              .certified = false};
        receiver.setExpectation(expected, 0);
    };
    const Reception heard = setup_.chirp == sync::ChirpLength::Short
                                ? throughAir(setup_, seed, audio, receiver, name_short)
                                : throughAir(setup_, seed, audio, receiver);
    FrameResult result = judge(heard.events, block, heard.chirp_start, call_, shape_);
    result.rx_s = heard.rx_s;
    result.longest_push_s = std::max(heard.longest_push_s, heard.finish_s);
    return result;
}

}  // namespace ultra::robustfer
