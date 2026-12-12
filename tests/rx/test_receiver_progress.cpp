#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "rx/robust_receiver.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr std::array<RobustShape, 2> kShapes{
    {{.modulation = Modulation::Fsk16, .code = {.info_bits = 160, .air_bits = 648}},
     {.modulation = Modulation::Dbpsk, .code = {.info_bits = 160, .air_bits = 648}}}};

// Two 16-FSK frames, A then B, a second apart.
Transmission twoFrames() {
    Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, kShapes[0].code, 1.0, 50);
    test::appendFrame(sent, Modulation::Fsk16, kShapes[0].code, 1.0, 51);
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(2.0 * kSampleRateHz), 0.0F);
    return sent;
}

Acceptance only(const std::vector<std::uint8_t>& block) {
    return [&block](std::span<const std::uint8_t> info) {
        return std::equal(info.begin(), info.end(), block.begin(), block.end());
    };
}

// The stream through a receiver accepting A only, with B's acceptance set to start at `from`
// once `set_at` samples have been pushed.
std::vector<RxEvent> receive(const Transmission& sent, const Heard& heard, SampleTime from,
                             std::size_t set_at) {
    RobustReceiver receiver(sync::kWideChirp, kShapes, only(sent.infos[0]));
    std::vector<RxEvent> events;
    const std::span<const float> audio(heard.audio);
    receiver.push(audio.first(set_at), events);
    receiver.setAcceptance(only(sent.infos[1]), from);
    receiver.push(audio.subspan(set_at), events);
    receiver.finish(events);
    return events;
}

// The information blocks decoded, in order.
std::vector<std::vector<std::uint8_t>> decoded(const std::vector<RxEvent>& events) {
    std::vector<std::vector<std::uint8_t>> blocks;
    for (const RxEvent& event : events) {
        if (event.kind == RxEventKind::FrameDecoded) blocks.push_back(event.info);
    }
    return blocks;
}

}  // namespace

// A frame is judged by the acceptance in force at its chirp's start, whether it was set before
// the chirp arrived or after its detection, as long as before its frame could be tried.
ULTRA_TEST(aFrameIsJudgedByTheAcceptanceAtItsChirp) {
    const Transmission sent = twoFrames();
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const SampleTime b_start =
        static_cast<SampleTime>(sent.frame_starts[1]) + static_cast<SampleTime>(heard.delay);
    const std::size_t chirp = sync::dualChirp(sync::kWideChirp, 1.0).size();
    // Set before anything arrives, and once B's chirp has been detected (a dual chirp after its
    // end) but before its first frame has arrived.
    for (const std::size_t set_at :
         {std::size_t{0}, static_cast<std::size_t>(b_start) + 2 * chirp + 4096}) {
        CHECK(decoded(receive(sent, heard, b_start - 100, set_at)) == sent.infos);
        // From just after B's chirp start, B is judged by A's acceptance: refused.
        CHECK(decoded(receive(sent, heard, b_start + 100, set_at)) ==
              std::vector<std::vector<std::uint8_t>>{sent.infos[0]});
    }
}

// Every event is for a chirp at or after what decidedThrough() said before it came, whatever the
// push sizes; it never decreases; and once the stream has gone on a few seconds past the last
// frame, every frame is behind it.
ULTRA_TEST(decidedThroughNeverPromisesAFrameThatComesLater) {
    Transmission sent;
    for (std::size_t i = 0; i < 4; ++i)
        test::appendFrame(sent, kShapes[i % 2].modulation, kShapes[i % 2].code, 0.7, 60 + i);
    sent.audio.resize(sent.audio.size() + static_cast<std::size_t>(5.0 * kSampleRateHz), 0.0F);
    for (const double snr_db : {-6.0, 10.0}) {
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = snr_db, .seed = 3});
        sim::Random random(7);
        RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
        std::vector<RxEvent> events;
        SampleTime promised = receiver.decidedThrough();
        std::size_t at = 0;
        while (at < heard.audio.size()) {
            const auto chunk = std::min(heard.audio.size() - at,
                                        1 + static_cast<std::size_t>(random.uniform() * 6000.0));
            events.clear();
            receiver.push(std::span(heard.audio).subspan(at, chunk), events);
            at += chunk;
            for (const RxEvent& event : events)
                CHECK(event.evidence.start >= promised);
            const SampleTime now = receiver.decidedThrough();
            CHECK(now >= promised);
            promised = now;
        }
        CHECK(promised > static_cast<SampleTime>(sent.frame_starts.back() + heard.delay));
    }
}

}  // namespace ultra::rx
