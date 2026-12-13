// A burst's last event by its end plus closureLag, whatever the session's clock (Codex on #144):
// rx lays a burst's members from the chirp's nominal span, so through a slow card the last place
// ends C (1 - ratio) later than s + (C + W m) ratio, and an event decided on the step just past it
// came after the promised bound.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/rung.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/resampler.hpp"
#include "phy/robust.hpp"
#include "phy/symbol_grid.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

namespace {

using test::Transmission;

constexpr SampleTime kStep = 1024;  // the receiver's decision step

RobustShape shapeOf(std::uint8_t code) {
    return robustDataShape(*rungOfCode(RungCode{code}));
}

// What a receiving card `ppm` fast records.
std::vector<float> throughCard(const std::vector<float>& audio, double ppm) {
    dsp::Resampler card({.passband_hz = 3000.0, .error_db = 60.0}, kSampleRateHz,
                        1.0 / (1.0 + ppm * 1e-6));
    std::vector<float> out;
    card.process(audio, out);
    return out;
}

struct Case {
    double ppm;           // the receiving card against the sender's
    std::uint8_t rung;    // the erased burst's rung
    std::size_t members;  // its window
};

// Three bursts of three DQPSK members teach the receiver the card; then, `gap` air samples on, a
// burst of `erased.rung` whose members never reached the air.
Transmission sentFor(const Case& erased, std::size_t gap) {
    const RobustShape dqpsk = shapeOf(3);
    Transmission sent;
    for (std::size_t b = 0; b < 3; ++b) {
        std::vector<std::vector<std::uint8_t>> infos;
        infos.reserve(3);
        for (std::size_t k = 0; k < 3; ++k)
            infos.push_back(test::randomInfo(dqpsk.code.info_bits / 8, 700 + 10 * b + k));
        test::appendMarkedBurst(sent, dqpsk, 1.0, infos, sync::ChirpOrder::UpDown);
    }
    const RobustShape shape = shapeOf(erased.rung);
    std::vector<std::vector<std::uint8_t>> infos;
    infos.reserve(erased.members);
    for (std::size_t k = 0; k < erased.members; ++k)
        infos.push_back(test::randomInfo(shape.code.info_bits / 8, 800 + k));
    sent.audio.resize(sent.audio.size() + gap, 0.0F);
    test::appendMarkedBurst(sent, shape, 1.0, infos, sync::ChirpOrder::UpDown);
    const auto chirp = static_cast<std::size_t>(2 * sync::sweepSpacingSamples(sync::kWideChirp));
    const auto members = static_cast<std::size_t>(frameSamples(shape)) * erased.members;
    std::fill_n(sent.audio.begin() + static_cast<std::ptrdiff_t>(sent.frame_starts.back() + chirp),
                members, 0.0F);
    sent.audio.resize(sent.audio.size() + 14 * static_cast<std::size_t>(kSampleRateHz), 0.0F);
    return sent;
}

struct Closure {
    std::size_t lasts = 0;    // events marked last of the erased burst, in all
    SampleTime decided = -1;  // the stream's end at the push that gave its last event
    SampleTime promised = 0;  // its end, s + (C + W m) ratio, plus closureLag
    SampleTime needed = 0;    // the last sample its last place needs, as rx reads it (estimate)
    double ratio = 1.0;       // the clock ratio its places were laid with
};

// The erased burst's last event, decided at stream sample `decided`: its promised bound and the
// last sample its last place needs.
void noteLast(const RobustReceiver& receiver, const BurstExpectation& named, const RxEvent& event,
              SampleTime decided, Closure& closure) {
    ++closure.lasts;
    if (closure.decided >= 0) return;
    closure.decided = decided;
    closure.ratio = event.evidence.clock_ratio;
    const SampleTime chirp = 2 * sync::sweepSpacingSamples(sync::kWideChirp);
    const SampleTime members = static_cast<SampleTime>(named.members) * frameSamples(named.member);
    const auto heard = [&closure](SampleTime samples) {
        return static_cast<SampleTime>(std::ceil(static_cast<double>(samples) * closure.ratio));
    };
    closure.promised = event.evidence.start + heard(chirp + members) + receiver.closureLag(named);
    const SampleTime analytic = receiver.decisionLag() - kStep - 1;
    closure.needed = event.evidence.start + chirp + analytic + heard(members) + 2;
}

// The run, pushed one decision step at a time from the stream's first sample.
Closure closureOf(const Case& erased, std::size_t gap) {
    const Transmission sent = sentFor(erased, gap);
    const std::vector<float> audio =
        throughCard(test::overTheAir(sent.audio, {.snr_db = 10.0, .seed = 31}).audio, erased.ppm);
    RobustReceiver receiver(sync::kWideChirp, std::vector{shapeOf(1), shapeOf(2), shapeOf(3)},
                            test::sentBlocks(sent.infos));
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos),
                             .known = {},
                             .burst = BurstExpectation{.member = shapeOf(3), .members = 3}},
                            0);
    // The erased burst's expectation from the middle of the gap before it (on the card's clock
    // within 0.02 %, far inside the gap).
    const BurstExpectation named{.member = shapeOf(erased.rung), .members = erased.members};
    const auto before = static_cast<SampleTime>(sent.frame_starts[9]) -
                        (static_cast<SampleTime>(gap) + static_cast<SampleTime>(kSampleRateHz)) / 2;
    receiver.setExpectation({.accepts = test::sentBlocks(sent.infos), .known = {}, .burst = named},
                            before);
    Closure closure;
    std::vector<RxEvent> events;
    const std::span<const float> heard(audio);
    const auto step = static_cast<std::size_t>(kStep);
    for (std::size_t at = 0; at < heard.size(); at += step) {
        events.clear();
        const std::size_t take = std::min(step, heard.size() - at);
        receiver.push(heard.subspan(at, take), events);
        for (const RxEvent& event : events)
            if (event.evidence.start >= before && event.last)
                noteLast(receiver, named, event,
                         static_cast<SampleTime>(at) + static_cast<SampleTime>(take), closure);
    }
    events.clear();
    receiver.finish(events);
    for (const RxEvent& event : events)
        closure.lasts += event.evidence.start >= before && event.last ? 1 : 0;
    return closure;
}

}  // namespace

// Codex's regression on #144. The receiver learns a card 200 ppm slow (or fast) from three bursts;
// an erased rung-1 burst of one member (or rung-2 of three) is placed so the last sample its last
// place needs falls just past a decision step: its event then comes a whole step later, the most
// the timing allows. One refused event marked last, decided by the promised bound, nothing after.
// With the chirp's stretch left out of closureLag, the slow card's case was decided 9-10 samples
// past it.
ULTRA_TEST(aBurstsLastEventComesByItsEndPlusClosureLagOnAnyClock) {
    for (const Case erased :
         {Case{.ppm = -200.0, .rung = 1, .members = 1}, Case{.ppm = 200.0, .rung = 1, .members = 1},
          Case{.ppm = -200.0, .rung = 2, .members = 3}}) {
        constexpr std::size_t kGap = 48000;
        const Closure first = closureOf(erased, kGap);
        CHECK(first.lasts == 1 && first.decided >= 0 && first.decided <= first.promised);
        CHECK(std::abs(first.ratio - (1.0 + erased.ppm * 1e-6)) < 5e-6);  // the card was learned
        // Move the burst so its last needed sample lands 4 samples past a step.
        const SampleTime past = ((first.needed % kStep) + kStep) % kStep;
        const auto shift = static_cast<std::size_t>((4 - past + 2 * kStep) % kStep);
        const Closure worst = closureOf(erased, kGap + shift);
        CHECK(worst.lasts == 1 && worst.decided >= 0);
        CHECK(worst.decided <= worst.promised);
        CHECK(((worst.needed % kStep) + kStep) % kStep <= 8);  // the case aimed at was reached
    }
}

}  // namespace ultra::rx
