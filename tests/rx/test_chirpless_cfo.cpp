// S7: what a structure-acquired burst teaches the path's CFO tracker (docs/design/sync.md,
// CfoTracker): the grid its frames' CRCs passed on, bounded by its distance from what they
// measured, so a common offset is never averaged away and the next burst does not latch on it.

#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "chirpless_turns.hpp"
#include "dsp/analytic.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/analytic_design.hpp"
#include "rx/prior_pool.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/cfo_tracker.hpp"

namespace ultra::rx::burst_test {

namespace {

// A chirpless burst of `members` at the dial, 30 dB, as the receiver's analytic filter has it.
struct Analytic {
    std::size_t members;
    std::vector<dsp::Complex> samples;
    SampleTime origin;  // its descriptor's, in analytic samples
    std::size_t delay;  // the filter's
};

Analytic heardBurst(std::size_t members) {
    const Burst sent = render(phy::kWideOfdm, kOrder, members, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 30.0, .dial_offset_hz = kDialHz, .seed = 57901});
    Analytic out{.members = members, .samples = {}, .origin = 0, .delay = 0};
    out.samples.resize(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, out.samples);
    out.delay = filter.delaySamples();
    out.origin = heardAt(sent.descriptor, heard) + static_cast<SampleTime>(out.delay);
    return out;
}

// The path's pool with a prior certified at `held` (0.003 Hz).
std::shared_ptr<PriorPool> heldAt(double held, std::size_t members) {
    const Expectation expected = expect(phy::kWideOfdm, kOrder, members);
    if (!expected.ofdm_burst) return nullptr;
    auto pool = std::make_shared<PriorPool>(PriorPath{.from = expected.ofdm_burst->from,
                                                      .to = expected.ofdm_burst->to,
                                                      .carriers = phy::kWideOfdm.carriers});
    pool->cfo().chirp(held, 0.01, 0);
    const std::vector<sync::CfoReading> exact{
        {.read_hz = held, .measured_hz = held, .sigma_hz = 0.003}};
    pool->cfo().accepted(exact, 0);
    return pool;
}

// One read of the burst structure-acquired at the pool's prior: its decoded frames, those decoded
// at the prior, those decoded elsewhere off the dial by more than 0.2 Hz, and what it taught.
struct Taught {
    double prior_hz = 0.0;
    std::size_t decoded = 0;
    std::size_t at_prior = 0;
    std::size_t off_dial = 0;
    std::optional<sync::CfoPrior> taught;
};

Taught readAtPrior(const Analytic& burst, const std::shared_ptr<PriorPool>& pool) {
    const Expectation expected = expect(phy::kWideOfdm, kOrder, burst.members);
    Taught out;
    const auto prior = pool ? pool->cfo().prior(burst.origin) : std::nullopt;
    if (!expected.ofdm_burst || !prior) return out;
    out.prior_hz = prior->hz;
    OfdmBurstReader reader(
        prepareOfdmBurst(expected.ofdm_burst, sync::ofdmChirp(phy::kWideOfdm), pool),
        StructureOrigin{.first = burst.origin, .prior = *prior, .member_zero = false},
        {.ratio = 1.0, .significant = false}, burst.delay);
    while (!reader.done()) {
        const auto event = reader.next(burst.samples, 0, true);
        if (!event) break;
        if (event->kind != RxEventKind::FrameDecoded &&
            event->kind != RxEventKind::DescriptorDecoded)
            continue;
        ++out.decoded;
        if (event->evidence.cfo_hz == prior->hz)
            ++out.at_prior;
        else if (std::abs(event->evidence.cfo_hz - kDialHz) >= 0.2)
            ++out.off_dial;
    }
    reader.teachCfo();
    out.taught = pool->cfo().prior(burst.origin);
    return out;
}

struct Case {
    double held;
    std::size_t at_prior;  // frames whose CRC passed at the prior; the rest at the LTS's value
};

// The case's two bursts: the first taught from the held prior, the next read at what it taught.
void checkTeaching(const Analytic& burst, const Case& c) {
    const auto pool = heldAt(c.held, burst.members);
    const Taught read = readAtPrior(burst, pool);
    CHECK(read.decoded == burst.members + 1);
    CHECK(read.at_prior == c.at_prior);
    CHECK(read.off_dial == 0);
    CHECK(read.taught.has_value());
    if (!read.taught) return;
    if (read.at_prior < read.decoded) {
        CHECK(std::abs(read.taught->hz - kDialHz) < 0.2);
        return;
    }
    // Every frame passed at the prior: it stays, loose by its distance from what they measured
    // (Codex's criterion, 0.9 of the offset).
    CHECK(std::abs(read.taught->hz - read.prior_hz) < 1e-9);
    CHECK(read.taught->bound_hz >= 0.9 * std::abs(kDialHz - c.held));
    // The next burst reads at prior + r first (the offset is inside the bound) and moves the
    // tracker to the dial: no latch.
    const Taught next = readAtPrior(burst, pool);
    CHECK(next.decoded == burst.members + 1 && next.off_dial == 0);
    CHECK(next.taught.has_value() && std::abs(next.taught->hz - kDialHz) < 0.2);
}

}  // namespace

// A burst teaches its path the CFO grid its frames passed their CRC on, never the prior plus a
// residual no CRC tested (Codex on #360: frames decoded at 7.3 Hz certified 7.333). Held 4 Hz low,
// the descriptor still passes at the prior and the members only at the LTS's value: the grid
// nearest what they measured, never a value between. Held 3 Hz low, every frame passes at the
// prior: it stays, its offset in the bound.
ULTRA_TEST(aBurstTeachesTheGridItsFramesDecodedOn) {
    const Analytic burst = heardBurst(kMembers);
    for (const Case c :
         {Case{kDialHz, kMembers + 1}, Case{kDialHz - 0.3, kMembers + 1},
          Case{kDialHz - 3.0, kMembers + 1}, Case{kDialHz - 4.0, 1}, Case{kDialHz - 6.0, 0}})
        checkTeaching(burst, c);
}

// Codex's W13 replay on #360: a descriptor and 13 members, every one passing at a prior 3 Hz low.
// As independent errors, the 14 readings certified 4.30 +- 2.41 against the true 3 Hz offset (and
// at 0.3 Hz low, 7.00 +- 0.24); the common offset stays in the bound however many frames passed.
ULTRA_TEST(fourteenFramesAtOneOffsetGridStillBoundTheOffset) {
    constexpr std::size_t kW13 = 13;
    const Analytic burst = heardBurst(kW13);
    for (const Case c : {Case{kDialHz - 3.0, kW13 + 1}, Case{kDialHz - 0.3, kW13 + 1}})
        checkTeaching(burst, c);
}

}  // namespace ultra::rx::burst_test
