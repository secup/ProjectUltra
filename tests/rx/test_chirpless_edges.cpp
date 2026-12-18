// S7's chirpless window at its edges (Codex on #360): a call cut inside it, audio outside it on
// either side, descriptors whose anchor flag contradicts the air, a window opening after the
// descriptor, a delayed stronger echo at its end, and the CFO a burst teaches.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <span>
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

constexpr std::uint16_t kOtherCall = 77;

std::vector<RxEvent> secondTurnOf(const Received& received) {
    const auto second = secondTurn(received);
    return {second.begin(), second.end()};
}

// The turns heard `pad` samples later on the air.
Turns padded(Turns sent, std::size_t pad) {
    sent.audio.insert(sent.audio.begin(), pad, 0.0F);
    for (Burst* burst : {&sent.first, &sent.second}) {
        burst->anchor += pad;
        burst->descriptor += pad;
        for (std::size_t& boundary : burst->boundaries)
            boundary += pad;
    }
    return sent;
}

}  // namespace

// A new call (or a new key) from a tick inside the window, before the burst: the old window keeps
// only what came before, so the old call's burst is read by no one, or once under the new
// acceptance's own window.
ULTRA_TEST(aCallCutInsideTheWindowEndsItsSearch) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57907});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const SampleTime cut_at = window.from + 2048;
    const auto descriptor = heardAt(sent.second.descriptor, heard);
    CHECK(cut_at + 1024 < descriptor);
    const Received renewed = receiveTurns(
        heard.audio, g, window,
        {.piece = 1024, .cut_at = cut_at, .cut = [&](RobustReceiver& receiver, SampleTime at) {
             receiver.newSession(at);
             receiver.setExpectation(expect(g, kOrder, kMembers, kOtherCall), at);
         }});
    CHECK(secondTurn(renewed).empty());
    const Received rekeyed = receiveTurns(
        heard.audio, g, window,
        {.piece = 1024, .cut_at = cut_at, .cut = [&](RobustReceiver& receiver, SampleTime at) {
             Expectation other = expect(g, kOrder, kMembers, kOtherCall);
             if (other.ofdm_burst) other.ofdm_burst->reply_window = ReplyWindow{at, window.to};
             receiver.setExpectation(other, at);
         }});
    const std::vector<RxEvent> second = secondTurnOf(rekeyed);
    CHECK(second.size() == kMembers + 1);
    for (const RxEvent& e : second) {
        CHECK(e.kind != RxEventKind::FrameDecoded);
        CHECK(e.evidence.acquired == Acquired::Structure);
    }
}

// A cut after the descriptor's start: the burst is in flight under the old call, read once by its
// window with the old key, whether the new acceptance has a window (from the cut on) or none.
ULTRA_TEST(aBurstInFlightAtACutStaysTheOldCalls) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57913});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const SampleTime cut_at = heardAt(sent.second.descriptor, heard) + 2048;
    const std::function<void(RobustReceiver&, SampleTime)> cuts[] = {
        [&](RobustReceiver& receiver, SampleTime at) {
            receiver.newSession(at);
            receiver.setExpectation(expect(g, kOrder, kMembers, kOtherCall), at);
        },
        [&](RobustReceiver& receiver, SampleTime at) {
            Expectation other = expect(g, kOrder, kMembers, kOtherCall);
            if (other.ofdm_burst) other.ofdm_burst->reply_window = window;
            receiver.setExpectation(other, at);
        }};
    for (const auto& cut : cuts) {
        const Received received =
            receiveTurns(heard.audio, g, window, {.piece = 1024, .cut_at = cut_at, .cut = cut});
        checkStructureBurst(secondTurn(received), sent, heard, RxEventKind::DescriptorDecoded);
    }
}

// A burst that started before an acceptance is never its burst, even when its window reaches back
// past the cut: the old acceptance (here with no window) had it. The new window holds only the
// members' pairs, after the cut: read as a burst whose descriptor was lost, never dated before the
// cut, and nothing of the old call decodes under the new key.
ULTRA_TEST(aBurstStartedBeforeAnAcceptanceIsNotItsBurst) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57914});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const SampleTime cut_at = heardAt(sent.second.descriptor, heard) + 2048;
    SampleTime cut = 0;
    const Received received = receiveTurns(
        heard.audio, g, std::nullopt,
        {.piece = 1024, .cut_at = cut_at, .cut = [&](RobustReceiver& receiver, SampleTime at) {
             Expectation other = expect(g, kOrder, kMembers, kOtherCall);
             if (other.ofdm_burst) other.ofdm_burst->reply_window = window;
             receiver.setExpectation(other, at);
             cut = at;
         }});
    CHECK(cut >= cut_at);
    for (const RxEvent& e : secondTurn(received)) {
        CHECK(e.evidence.start >= cut);
        CHECK(e.kind != RxEventKind::FrameDecoded && e.kind != RxEventKind::DescriptorDecoded);
    }
}

// The descriptor and both members wholly before the window, or wholly after it: not its burst. The
// windows end 8 samples before the descriptor's pair and start 8 after the last member's, inside
// the search's context, so only the origin limits keep them out.
ULTRA_TEST(aBurstOutsideTheWindowIsNotItsBurst) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true}, 48000);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57908});
    const auto delay = static_cast<SampleTime>(heard.delay);
    const SampleTime at = static_cast<SampleTime>(sent.second.descriptor) + delay;
    const SampleTime last = static_cast<SampleTime>(sent.second.boundaries[kMembers - 1]) + delay;
    for (const ReplyWindow window : {ReplyWindow{.from = at - 30000, .to = at - 8},
                                     ReplyWindow{.from = last + 8, .to = last + 30000}})
        CHECK(secondTurnOf(receiveTurns(heard.audio, g, window, {.piece = 1024})).empty());
}

// A chirpless burst whose descriptor says an anchor heads it: refused, its members read from its
// LTS pair under the first hypothesis.
ULTRA_TEST(aChirplessDescriptorClaimingAnAnchorIsRefused) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.descriptor = announce(kMembers, kRung, true), .chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57909});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, {.piece = 1024});
    checkStructureBurst(secondTurn(received), sent, heard, RxEventKind::DescriptorLost);
}

// An anchored burst whose descriptor says it has none: its chirp found it, so it is the chirp's
// alone, read once (Codex on #360: six events, its members twice).
ULTRA_TEST(anAnchoredDescriptorDenyingItsAnchorIsReadOnceByTheChirp) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.descriptor = announce(kMembers, kRung, false)});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57910});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    const Received received = receiveTurns(heard.audio, g, window, {.piece = 1024});
    const std::vector<RxEvent> second = secondTurnOf(received);
    CHECK(second.size() == kMembers + 1);
    for (std::size_t k = 0; k < second.size(); ++k) {
        CHECK(second[k].evidence.acquired == Acquired::Chirp);
        CHECK(second[k].kind == (k == 0 ? RxEventKind::DescriptorLost : RxEventKind::FrameDecoded));
    }
    CHECK(received.work.structure_reads <= received.work.structure_candidates);
}

// A window opening after the descriptor's start: member 0's pair is in it, but a descriptor before
// the window is not this window's, so no event is dated before it (Codex on #360).
ULTRA_TEST(aWindowOpeningAfterTheDescriptorNeverBackdatesTheBurst) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57911});
    const auto delay = static_cast<SampleTime>(heard.delay);
    const SampleTime at = static_cast<SampleTime>(sent.second.descriptor) + delay;
    const auto half =
        static_cast<SampleTime>((sent.second.boundaries.front() - sent.second.descriptor) / 2);
    const ReplyWindow window{.from = at + half, .to = at + half + 72000};
    const std::vector<RxEvent> second =
        secondTurnOf(receiveTurns(heard.audio, g, window, {.piece = 1024}));
    CHECK(!second.empty());
    for (const RxEvent& e : second)
        CHECK(e.evidence.start >= window.from);
}

// The second turn over two paths, the later the design delay after and 3 dB stronger, its first
// arrival at the window's last start: read whole, whichever block decides the stronger path's peak
// (Codex on #357 and #360).
ULTRA_TEST(aDelayedStrongerEchoAtTheWindowsEndIsFound) {
    const auto& g = phy::kWideOfdm;
    Turns base = turns(g, {.chirpless = true});
    const std::size_t d = phy::kDesignDelaySamples;
    std::vector<float> echoed(base.audio);
    for (std::size_t n = base.second.anchor; n < echoed.size(); ++n)
        echoed[n] = 0.45F * base.audio[n] +
                    (n >= base.second.anchor + d ? 0.636F * base.audio[n - d] : 0.0F);
    base.audio = std::move(echoed);
    // The pad that ends a 1024-sample step with the search's peaks decided half a design delay
    // past the window's end (sync.md, Block by block: a span decides its peaks a pair and a
    // symbol plus the design delay before its end).
    const auto symbol = static_cast<SampleTime>(phy::symbolSamples(g));
    const auto design = static_cast<SampleTime>(d);
    const SampleTime lag = 3 * symbol + design + design / 2;
    const SampleTime filter = static_cast<SampleTime>(
        dsp::AnalyticFilter(kReceiverAnalytic, kSampleRateHz).delaySamples());
    const SampleTime step = RobustReceiver::kStepSamples;
    const auto air = static_cast<SampleTime>(test::overTheAir(std::vector<float>(64), {}).delay);
    const SampleTime to0 = static_cast<SampleTime>(base.second.descriptor) + air;
    for (const bool aligned : {false, true}) {
        const auto pad =
            aligned ? static_cast<std::size_t>((step - (to0 + filter + lag) % step) % step) : 0;
        const Turns sent = padded(base, pad);
        const auto heard = test::overTheAir(
            sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57912});
        const SampleTime to = heardAt(sent.second.descriptor, heard);
        const ReplyWindow window{.from = to - 72000, .to = to};
        const std::vector<RxEvent> second =
            secondTurnOf(receiveTurns(heard.audio, g, window, {.piece = 1024}));
        CHECK(second.size() == kMembers + 1);
        CHECK(!second.empty() && second.front().kind == RxEventKind::DescriptorDecoded);
        for (const RxEvent& e : second)
            CHECK(e.evidence.acquired == Acquired::Structure);
    }
}

namespace {

// One burst read structure-acquired at a prior held at `held` (certified, 0.003 Hz): its decoded
// frames, those decoded at the prior, those decoded elsewhere off the dial by more than 0.2 Hz,
// and what the path is taught.
struct Taught {
    double prior_hz = 0.0;
    std::size_t decoded = 0;
    std::size_t at_prior = 0;
    std::size_t off_dial = 0;
    std::optional<sync::CfoPrior> taught;
};

Taught readAtPrior(std::span<const dsp::Complex> analytic, SampleTime origin, std::size_t delay,
                   double held) {
    const auto& g = phy::kWideOfdm;
    const Expectation expected = expect(g, kOrder, kMembers);
    Taught out;
    if (!expected.ofdm_burst) return out;
    auto pool = std::make_shared<PriorPool>(PriorPath{
        .from = expected.ofdm_burst->from, .to = expected.ofdm_burst->to, .carriers = g.carriers});
    pool->cfo().chirp(held, 0.01, 0);
    const std::vector<sync::CfoReading> exact{{.read_hz = held, .sigma_hz = 0.003}};
    pool->cfo().accepted(exact, 0);
    const auto prior = pool->cfo().prior(origin);
    if (!prior) return out;
    out.prior_hz = prior->hz;
    OfdmBurstReader reader(prepareOfdmBurst(expected.ofdm_burst, sync::ofdmChirp(g), pool),
                           StructureOrigin{.first = origin, .prior = *prior, .member_zero = false},
                           {.ratio = 1.0, .significant = false}, delay);
    while (!reader.done()) {
        const auto event = reader.next(analytic, 0, true);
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
    out.taught = pool->cfo().prior(origin);
    return out;
}

}  // namespace

// A burst teaches its path the CFO grid its frames passed their CRC on, never the prior plus a
// residual no CRC tested (Codex on #360: frames decoded at 7.3 Hz certified 7.333), each grid as
// loosely as its frame's own LTS reading puts it from the truth. Held 4 Hz low, the descriptor
// still passes at the prior and the members only at the LTS's value: the two never average into a
// value no frame was read at with a tight bound. Held 3 Hz low, every frame passes at the prior:
// it stays, loose enough that the next burst reads at the LTS's value first (no latch).
ULTRA_TEST(aBurstTeachesTheGridItsFramesDecodedOn) {
    const auto& g = phy::kWideOfdm;
    const Burst sent = render(g, kOrder, kMembers, {.chirpless = true});
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 30.0, .dial_offset_hz = kDialHz, .seed = 57901});
    std::vector<dsp::Complex> analytic(heard.audio.size());
    dsp::AnalyticFilter filter(kReceiverAnalytic, kSampleRateHz);
    filter.process(heard.audio, analytic);
    const SampleTime origin =
        heardAt(sent.descriptor, heard) + static_cast<SampleTime>(filter.delaySamples());
    struct Case {
        double held;
        std::size_t at_prior;  // frames whose CRC passed at the prior; the rest at the LTS's value
    };
    for (const Case c :
         {Case{kDialHz, kMembers + 1}, Case{kDialHz - 0.3, kMembers + 1},
          Case{kDialHz - 3.0, kMembers + 1}, Case{kDialHz - 4.0, 1}, Case{kDialHz - 6.0, 0}}) {
        const Taught read = readAtPrior(analytic, origin, filter.delaySamples(), c.held);
        CHECK(read.decoded == kMembers + 1);
        CHECK(read.at_prior == c.at_prior);
        CHECK(read.off_dial == 0);
        CHECK(read.taught.has_value());
        if (!read.taught) continue;
        if (read.at_prior == read.decoded) {
            CHECK(std::abs(read.taught->hz - read.prior_hz) < 1e-9);
            // Loose by the frames' own readings: the next burst's LTS value is inside the bound.
            CHECK(read.taught->bound_hz >= 0.9 * std::abs(kDialHz - c.held));
        } else {
            CHECK(std::abs(read.taught->hz - kDialHz) < 0.2);
        }
    }
}

}  // namespace ultra::rx::burst_test
