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
#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "rx/data_shape.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "sim/random.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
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
// The call the frames belong to: the sweeps' callsigns, its first call.
constexpr const char* kSender = "VE2ABC";
constexpr const char* kReceiver = "W1AW";
constexpr std::uint16_t kCallSeq = 1;

struct Keys {
    std::uint32_t control;  // the pair's: every frame but DATA
    std::uint32_t data;     // the call's DATA key
};

Keys callKeys() {
    const auto hash = [](const char* call) {
        return wire::hashCallsign(wire::makeCallsign(call).value_or(wire::Callsign{}));
    };
    const std::uint32_t pair = wire::pairKey(hash(kSender), hash(kReceiver));
    return {.control = pair, .data = wire::dataKey(pair, kCallSeq)};
}

// The receiver's expectation in a data session at `rung`, as engine's DataReceiver sets it: DATA
// blocks under the call's key, anything else under the pair's, and the burst at the rung, its
// window the one frame sent.
rx::Expectation expectationOf(RungCode rung, const Keys& keys) {
    rx::Expectation expected;
    expected.accepts = [keys](std::span<const std::uint8_t> info) {
        const std::uint32_t key = info.size() * 8 == rx::kDataInfoBits ? keys.data : keys.control;
        return wire::infoBlockAccepts(info, &key);
    };
    rx::BurstExpectation burst = engine::burstExpectation(rung);
    burst.members = 1;
    expected.burst = burst;
    return expected;
}

// A DATA block of random content, sealed with the call's key as a station seals one.
std::vector<std::uint8_t> drawBlock(std::uint64_t seed, std::uint32_t key) {
    sim::Random random = sim::Random(seed).child("information");
    std::vector<std::uint8_t> content(wire::contentBytes(rx::kDataInfoBits / 8));
    for (std::uint8_t& byte : content)
        byte = static_cast<std::uint8_t>(random.next() >> 56U);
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

FrameResult judge(std::span<const rx::RxEvent> events, std::span<const std::uint8_t> block,
                  double chirp_start) {
    const auto carries = [&block](const rx::RxEvent& event) {
        return event.kind == rx::RxEventKind::FrameDecoded && event.member == 0 &&
               std::ranges::equal(event.info, block);
    };
    const auto at_chirp = [chirp_start](const rx::RxEvent& event) {
        return event.member == 0 && std::abs(static_cast<double>(event.evidence.start) -
                                             chirp_start) <= kFoundToleranceSamples;
    };
    auto own = std::ranges::find_if(events, carries);
    FrameResult result;
    result.decoded = own != events.end();
    result.false_decodes = static_cast<int>(std::ranges::count_if(events, [&](const auto& event) {
        return event.kind == rx::RxEventKind::FrameDecoded && !carries(event);
    }));
    if (!result.decoded) own = std::ranges::find_if(events, at_chirp);
    if (own == events.end()) return result;
    result.found = true;
    result.iterations = own->outcome.iterations;
    result.snr_read_db = own->evidence.channel_snr_db;
    return result;
}

FrameRunner::FrameRunner(const FrameSetup& setup)
    : setup_(setup),
      shape_(rx::robustDataShape(*rungOfCode(setup.rung))),
      codec_(shape_.code),
      shapes_(engine::stationShapes()) {}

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

FrameResult FrameRunner::run(std::uint64_t seed) const {
    const Keys keys = callKeys();
    const std::vector<std::uint8_t> block = drawBlock(seed, keys.data);
    const std::vector<float> audio = burstAudio(block);
    // The sweeps' radios: A sends (its dial and card off by half one way), B receives.
    const sweep::Radios radios{.dial_hz = setup_.dial_hz, .clock_ppm = setup_.clock_ppm};
    const std::array<sim::StationConfig, 2> configs{sweep::stationConfig(radios, -1.0),
                                                    sweep::stationConfig(radios, 1.0)};
    const std::array<sim::PairConfig, 1> pairs{
        {{.from = 0, .to = 1, .snr_db = setup_.snr_db, .fading = setup_.fading}}};
    const rx::Expectation expected = expectationOf(setup_.rung, keys);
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
    FrameResult result = judge(listener.events, block, chirp_start);
    result.rx_s = listener.rx_s;
    result.longest_push_s = listener.longest_push_s;
    return result;
}

}  // namespace ultra::robustfer
