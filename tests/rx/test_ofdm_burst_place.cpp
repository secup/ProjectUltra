// An anchored burst's place against its reader's window (docs/design/sync.md, The burst's place).
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include "check.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "sync/lts_placement.hpp"

namespace ultra::rx {

// A burst found `late` samples after its place keeps the chirp's while the window it is read with
// absorbs that, and starts at its first arrival past it: the nominal stride's 24 samples, a
// tracked clock's 16.
ULTRA_TEST(aBurstMovesOnlyPastTheAdvanceItIsReadWith) {
    const auto& g = phy::kWideOfdm;
    const auto order = sync::ChirpOrder::UpDown;
    const auto sent = burst_test::render(g, order, 2);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 30.0, .dial_offset_hz = 7.3, .seed = 52011});
    std::vector<dsp::Complex> analytic(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, analytic);
    const auto decoder =
        prepareOfdmBurst(burst_test::expect(g, order, 2).ofdm_burst, sync::ofdmChirp(g));
    CHECK(decoder != nullptr);
    if (!decoder) return;
    const auto truth = static_cast<SampleTime>(sent.anchor) + static_cast<SampleTime>(heard.delay);
    const auto start_of = [&](SampleTime late, bool significant) {
        const sync::ChirpDetection chirp{.start = truth + late,
                                         .start_fraction = 0.0,
                                         .cfo_hz = 7.3,
                                         .strength = 1.0,
                                         .order = order};
        OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = chirp},
                               {.ratio = 1.0, .significant = significant}, filter.delaySamples());
        const auto event = reader.next(analytic, 0, true);
        CHECK(event && event->kind == RxEventKind::DescriptorDecoded);
        return event ? event->evidence.start - truth : late;
    };
    for (const bool significant : {false, true}) {
        const auto advance = static_cast<SampleTime>(significant ? phy::centredAdvance(g)
                                                                 : phy::defaultOfdmAdvance(g));
        for (const SampleTime late : {SampleTime{0}, advance - 1, advance})
            CHECK(start_of(late, significant) == late);
        for (const SampleTime late : {advance + 1, SampleTime{48}, SampleTime{96}})
            CHECK(start_of(late, significant) == 0);
    }
}

}  // namespace ultra::rx
