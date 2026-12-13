#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "dsp/resampler.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/path.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

constexpr RobustShape kMember{.modulation = Modulation::Dqpsk,
                              .code = {.info_bits = 480, .air_bits = 1296}};

// `bursts` bursts of three DQPSK members, a second apart.
test::Transmission burstsOf(std::size_t bursts) {
    test::Transmission sent;
    for (std::size_t b = 0; b < bursts; ++b) {
        std::vector<std::vector<std::uint8_t>> infos;
        infos.reserve(3);
        for (std::size_t k = 0; k < 3; ++k)
            infos.push_back(test::randomInfo(kMember.code.info_bits / 8, 900 + 10 * b + k));
        test::appendBurst(sent, kMember.modulation, kMember.code, 1.0, infos);
    }
    sent.audio.resize(sent.audio.size() + 2 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

// What a receiving card `ppm` fast records.
std::vector<float> throughCard(const std::vector<float>& audio, double ppm) {
    dsp::Resampler card({.passband_hz = 3000.0, .error_db = 60.0}, kSampleRateHz,
                        1.0 / (1.0 + ppm * 1e-6));
    std::vector<float> out;
    card.process(audio, out);
    return out;
}

struct Session {
    double ratio;
    std::size_t decoded;
};

Session listen(RobustReceiver& receiver, const test::Transmission& sent,
               std::span<const float> audio) {
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = BurstExpectation{.member = kMember, .members = 3}},
                            0);
    std::vector<RxEvent> events;
    receiver.push(audio, events);
    receiver.finish(events);
    std::size_t decoded = 0;
    for (const RxEvent& event : events)
        decoded += event.kind == RxEventKind::FrameDecoded ? 1 : 0;
    return {.ratio = receiver.clockRatio(), .decoded = decoded};
}

}  // namespace

// Through a card 200 ppm fast, the receiver learns the ratio from its own decoded members: one
// burst is never trusted, three give it within 3 ppm. A new session forgets it.
ULTRA_TEST(aReceiverLearnsItsPeersCardFromBursts) {
    const std::array<RobustShape, 1> shapes{kMember};
    const test::Transmission one = burstsOf(1);
    RobustReceiver first(sync::kWideChirp, shapes, test::sentBlocks(one.infos));
    const Session alone =
        listen(first, one,
               throughCard(test::overTheAir(one.audio, {.snr_db = 10.0, .seed = 21}).audio, 200.0));
    CHECK(alone.decoded == 3 && alone.ratio == 1.0);

    const test::Transmission sent = burstsOf(3);
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    const Session three = listen(
        receiver, sent,
        throughCard(test::overTheAir(sent.audio, {.snr_db = 10.0, .seed = 22}).audio, 200.0));
    CHECK(three.decoded == 9);
    CHECK(std::abs(three.ratio - (1.0 + 200e-6)) < 3e-6);
    receiver.newSession();
    CHECK(receiver.clockRatio() == 1.0);
}

// On ITU Good the paths' mean delay wanders within a burst like a slope, but not alike from burst
// to burst: four bursts through a card on the sender's clock leave the ratio at exactly 1.
ULTRA_TEST(aFadingChannelIsNotTakenForDrift) {
    const std::array<RobustShape, 1> shapes{kMember};
    const test::Transmission sent = burstsOf(4);
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    const test::Heard heard =
        test::overTheAir(sent.audio, {.snr_db = 15.0, .fading = sim::kItuGood, .seed = 23});
    const Session session = listen(receiver, sent, heard.audio);
    CHECK(session.decoded >= 8);
    CHECK(session.ratio == 1.0);
}

}  // namespace ultra::rx
