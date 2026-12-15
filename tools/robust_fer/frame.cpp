#include "robust_fer/frame.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/station_impl.hpp"
#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "sim/random.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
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
// The call the frames belong to: the sweeps' callsigns, its first call.
constexpr const char* kSender = "VE2ABC";
constexpr const char* kReceiver = "W1AW";
constexpr std::uint16_t kCallSeq = 1;

// The receiver's expectation in a data session sending `shape`, as engine's DataReceiver sets it:
// DATA blocks under the call's key, anything else under the pair's, the burst of that shape
// (engine::burstExpectation's at a rung), its window the one frame sent, and the station's read
// budget if it has one.
rx::Expectation expectationOf(const rx::RobustShape& shape, const CallKeys& keys,
                              const std::optional<rx::ReadBudget>& read_budget) {
    rx::Expectation expected;
    expected.accepts = [keys](std::span<const std::uint8_t> info) {
        const std::uint32_t key = info.size() * 8 == rx::kDataInfoBits ? keys.data : keys.control;
        return wire::infoBlockAccepts(info, &key);
    };
    expected.burst = rx::BurstExpectation{.member = shape, .members = 1};
    expected.read_budget = read_budget;
    return expected;
}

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
        return next_ - kLeadSamples < static_cast<SampleTime>(audio_.size()) + sweep::kPttTail;
    }

   private:
    std::span<const float> audio_;
    SampleTime next_ = 0;
};

// The receiving station's card: every period's audio pushed into rx as it arrives, each push
// timed (a tool's wall clock, never the modem's).
class Listener : public sim::CardClient {
   public:
    explicit Listener(rx::RobustReceiver& receiver) : receiver_(receiver) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        timed([&] { receiver_.push(heard, events); });
        std::ranges::fill(played, 0.0F);
        return false;
    }
    void finish() {
        timed([&] { receiver_.finish(events); });
    }
    std::vector<rx::RxEvent> events;
    double rx_s = 0.0;
    double longest_push_s = 0.0;

   private:
    template <typename Call>
    void timed(const Call& call) {
        const auto begin = std::chrono::steady_clock::now();
        call();
        const std::chrono::duration<double> took = std::chrono::steady_clock::now() - begin;
        rx_s += took.count();
        longest_push_s = std::max(longest_push_s, took.count());
    }

    rx::RobustReceiver& receiver_;
};

}  // namespace

rx::RobustShape dataShapeOn(RungCode rung, Modulation modem) {
    const rx::RobustShape own = rx::robustDataShape(*rungOfCode(rung));
    if (modem == own.modulation) return own;
    const phy::RobustModem& entry = phy::robustModem(modem);
    const std::size_t airtime = phy::robustModem(own.modulation).frame_samples(own.code.air_bits);
    const std::size_t step = entry.air_bits(1);
    std::size_t air_bits = 0;
    while (entry.frame_samples(air_bits + step) <= airtime)
        air_bits += step;
    return {.modulation = modem, .code = {.info_bits = own.code.info_bits, .air_bits = air_bits}};
}

CallKeys callKeys() {
    const auto hash = [](const char* call) {
        return wire::hashCallsign(wire::makeCallsign(call).value_or(wire::Callsign{}));
    };
    const std::uint32_t pair = wire::pairKey(hash(kSender), hash(kReceiver));
    return {.control = pair, .data = wire::dataKey(pair, kCallSeq)};
}

bool wireAccepts(std::span<const std::uint8_t> info, const CallKeys& keys) {
    if (info.size() <= wire::kCrcBytes) return false;
    const bool data = info.size() * 8 == rx::kDataInfoBits;
    const std::uint32_t key = data ? keys.data : keys.control;
    if (!wire::infoBlockAccepts(info, &key)) return false;
    std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
    wire::openInfoBlock(info, content);
    return data ? wire::parseData(content).has_value() : wire::parseControl(content).has_value();
}

std::vector<rx::RobustShape> receiverShapes(RungCode rung, const rx::RobustShape& shape) {
    std::vector<rx::RobustShape> shapes = engine::stationShapes();
    const rx::RobustShape slot = rx::robustDataShape(*rungOfCode(rung));
    std::ranges::replace_if(
        shapes, [&slot](const rx::RobustShape& s) { return rx::sameShape(s, slot); }, shape);
    return shapes;
}

FrameResult judge(std::span<const rx::RxEvent> events, std::span<const std::uint8_t> block,
                  double chirp_start, const CallKeys& keys) {
    const auto at_chirp = [chirp_start](const rx::RxEvent& event) {
        return event.member == 0 && std::abs(static_cast<double>(event.evidence.start) -
                                             chirp_start) <= kFoundToleranceSamples;
    };
    FrameResult result;
    const rx::RxEvent* own = nullptr;
    bool first = true;
    for (const rx::RxEvent& event : events) {
        if (event.kind != rx::RxEventKind::FrameDecoded || !wireAccepts(event.info, keys)) continue;
        const bool sent = std::ranges::equal(event.info, block);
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
    return result;
}

FrameRunner::FrameRunner(const FrameSetup& setup)
    : setup_(setup),
      shape_(dataShapeOn(setup.rung, setup.modem)),
      codec_(shape_.code),
      shapes_(receiverShapes(setup.rung, shape_)) {}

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
    return tx::renderJob(job, sweep::kPeak, 0);
}

std::array<sim::StationConfig, 2> stationConfigs(const FrameSetup& setup) {
    const sweep::Radios radios{.dial_hz = setup.dial_hz, .clock_ppm = setup.clock_ppm};
    std::array<sim::StationConfig, 2> configs{sweep::stationConfig(radios, -1.0),
                                              sweep::stationConfig(radios, 1.0)};
    configs[1].receiver.if_filter = setup.if_filter;
    return configs;
}

FrameResult FrameRunner::run(std::uint64_t seed) const {
    const CallKeys keys = callKeys();
    const std::vector<std::uint8_t> block = drawBlock(seed, keys.data);
    const std::vector<float> audio = burstAudio(block);
    const std::array<sim::StationConfig, 2> configs = stationConfigs(setup_);
    const std::array<sim::PairConfig, 1> pairs{
        {{.from = 0, .to = 1, .snr_db = setup_.snr_db, .fading = setup_.fading}}};
    const rx::Expectation expected = expectationOf(shape_, keys, setup_.read_budget);
    rx::RobustReceiver receiver(sync::kWideChirp, shapes_, expected.accepts);
    receiver.setExpectation(expected, 0);
    Player player(audio);
    Listener listener(receiver);
    const std::array<sim::CardClient*, 2> clients{&player, &listener};
    sim::Air air(configs, pairs, clients, seed);
    air.run(kLeadSamples + static_cast<SampleTime>(audio.size()) + kTrailSamples);
    listener.finish();
    // The sender's software sample k is heard at clock_ratio k + offset_samples.
    const sim::LinkTruth truth = air.truth(0, 1);
    const double chirp_start =
        truth.clock_ratio * static_cast<double>(kLeadSamples) + truth.offset_samples;
    FrameResult result = judge(listener.events, block, chirp_start, keys);
    result.rx_s = listener.rx_s;
    result.longest_push_s = listener.longest_push_s;
    return result;
}

}  // namespace ultra::robustfer
