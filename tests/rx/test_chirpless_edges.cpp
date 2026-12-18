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
#include <utility>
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
#include "sync/lts_search.hpp"
#include "wire/reply_timing.hpp"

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

namespace {

// The eligibility tests' call: the two turns at 20 dB and the second turn's reply window.
struct EligibilityCall {
    test::Heard heard;
    ReplyWindow window;
};

EligibilityCall eligibilityCall() {
    const Turns sent = turns(phy::kWideOfdm, {.chirpless = true});
    auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57913});
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    return {.heard = std::move(heard), .window = window};
}

// The call's expectation for a burst in `reply`.
Expectation under(std::optional<ReplyWindow> reply) {
    Expectation expected = expect(phy::kWideOfdm, kOrder, kMembers);
    if (expected.ofdm_burst) expected.ofdm_burst->reply_window = reply;
    return expected;
}

// The same window `seconds` later.
ReplyWindow later(ReplyWindow window, double seconds) {
    const auto shift = static_cast<SampleTime>(seconds * kSampleRateHz);
    return {.from = window.from + shift, .to = window.to + shift};
}

}  // namespace

// The ACK's anchor_optional (link.md, The anchor): a reply window is eligible once a burst has
// taught the path its CFO and the tracker's bound at the window's last start is within the cost
// study's 4 Hz. Before any burst, with no window, or a window far enough out for the drift
// allowance alone to pass 4 Hz, the sender keeps the anchor. Each burst's last event carries the
// tracker it left (the ACK is decided on the engine's control thread), and it judges alike.
ULTRA_TEST(aWindowIsChirplessOnlyWithinTheStudiedCfoBound) {
    const auto& g = phy::kWideOfdm;
    const EligibilityCall call = eligibilityCall();
    const double drifted_s = sync::kChirplessPriorBoundHz / sync::kDialDriftHzPerS;
    const RobustReceiver fresh(sync::ofdmChirp(g), kShapes, under(call.window).accepts);
    CHECK(!fresh.chirplessEligible(under(call.window)));
    bool asked = false;
    const Received received =
        receiveTurns(call.heard.audio, g, call.window,
                     {.piece = 1024, .cut_at = 0, .cut = [&](RobustReceiver& receiver, SampleTime) {
                          asked = true;
                          CHECK(receiver.chirplessEligible(under(call.window)));
                          CHECK(!receiver.chirplessEligible(under(std::nullopt)));
                          CHECK(!receiver.chirplessEligible(under(later(call.window, drifted_s))));
                      }});
    CHECK(asked);
    std::size_t lasts = 0;
    for (const RxEvent& event : received.events) {
        CHECK(event.last == event.path_cfo.has_value());
        if (!event.path_cfo) continue;
        ++lasts;
        CHECK(chirplessEligible(under(call.window), *event.path_cfo));
        CHECK(!chirplessEligible(under(later(call.window, drifted_s)), *event.path_cfo));
    }
    CHECK(lasts == 2);
}

// Only a window the receiver would search (Codex on #360): a one-sample window qualifies, one
// inverted by a sample does not, nor an expectation with no DATA acceptance or no members.
ULTRA_TEST(aWindowTheReceiverWouldNotSearchIsNeverChirpless) {
    const EligibilityCall call = eligibilityCall();
    const Received received = receiveTurns(call.heard.audio, phy::kWideOfdm, call.window, {});
    const auto first = std::ranges::find_if(
        received.events, [](const RxEvent& event) { return event.path_cfo.has_value(); });
    const std::optional<sync::CfoTracker> snapshot =
        first == received.events.end() ? std::nullopt : first->path_cfo;
    CHECK(snapshot.has_value());
    if (!snapshot) return;
    const sync::CfoTracker& taught = *snapshot;
    const ReplyWindow& window = call.window;
    CHECK(chirplessEligible(under(ReplyWindow{.from = window.to, .to = window.to}), taught));
    CHECK(!chirplessEligible(under(ReplyWindow{.from = window.to + 1, .to = window.to}), taught));
    Expectation unaccepted = under(window);
    if (unaccepted.ofdm_burst) unaccepted.ofdm_burst->accepts = nullptr;
    CHECK(!chirplessEligible(unaccepted, taught));
    Expectation empty = under(window);
    if (empty.ofdm_burst) empty.ofdm_burst->window = 0;
    CHECK(!chirplessEligible(empty, taught));
    CHECK(chirplessEligible(under(window), taught));
}

// The descriptor starts one sample past the last legal start. Without a cut its peak can place
// it at the window's end. A new acceptance starting at the peak keeps it out of the old call,
// even when scheduled before any part of the descriptor arrives.
ULTRA_TEST(aScheduledCutJustPastTheWindowExcludesTheNextBurst) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true}, static_cast<std::size_t>(kSampleRateHz));
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 25.0, .dial_offset_hz = kDialHz, .seed = 57912});
    const SampleTime at = heardAt(sent.second.descriptor, heard);
    constexpr SampleTime kSpan = wire::kMaxAnswerLateness + 2 * wire::kReplyGuard;
    const ReplyWindow window{.from = at - 1 - kSpan, .to = at - 1};
    constexpr std::size_t kPiece = 1024;
    const Received uncut = receiveTurns(heard.audio, g, window, {.piece = kPiece});
    checkStructureBurst(secondTurn(uncut), sent, heard, RxEventKind::DescriptorDecoded);

    bool scheduled = false;
    const Received cut =
        receiveTurns(heard.audio, g, window,
                     {.piece = kPiece,
                      .cut_at = at - 8 * static_cast<SampleTime>(kPiece),
                      .cut = [&](RobustReceiver& receiver, SampleTime pushed) {
                          CHECK(pushed < at);
                          receiver.setExpectation(expect(g, kOrder, kMembers, kOtherCall), at);
                          scheduled = true;
                      }});
    CHECK(scheduled);
    CHECK(cut.work.structure_reads == 0);
    CHECK(secondTurn(cut).empty());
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
// windows end beyond the design delay and the late lobe's shoulder, and start 8 after the
// last member's, inside the search's context, so only the origin limits keep them out. A window
// ending only 8 samples before the pair reads it: a peak up to the design delay past a window's end
// is placed at the end, since its first path may have faded.
ULTRA_TEST(aBurstOutsideTheWindowIsNotItsBurst) {
    const auto& g = phy::kWideOfdm;
    const Turns sent = turns(g, {.chirpless = true}, 48000);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 20.0, .dial_offset_hz = kDialHz, .seed = 57908});
    const auto delay = static_cast<SampleTime>(heard.delay);
    const SampleTime at = static_cast<SampleTime>(sent.second.descriptor) + delay;
    const SampleTime last = static_cast<SampleTime>(sent.second.boundaries[kMembers - 1]) + delay;
    const auto design = static_cast<SampleTime>(phy::kDesignDelaySamples);
    const auto lobe = static_cast<SampleTime>((g.fft_size + g.carriers - 1) / g.carriers);
    for (const ReplyWindow window : {ReplyWindow{.from = at - 30000, .to = at - design - lobe - 1},
                                     ReplyWindow{.from = last + 8, .to = last + 30000}})
        CHECK(secondTurnOf(receiveTurns(heard.audio, g, window, {.piece = 1024})).empty());
    const std::vector<RxEvent> late = secondTurnOf(receiveTurns(
        heard.audio, g, ReplyWindow{.from = at - 30000, .to = at - 8}, {.piece = 1024}));
    CHECK(std::ranges::any_of(
        late, [](const RxEvent& e) { return e.kind == RxEventKind::FrameDecoded; }));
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

namespace {

// The second turn over two paths, the later the design delay after and 3 dB stronger.
void addStrongerEcho(Turns& base) {
    const std::size_t d = phy::kDesignDelaySamples;
    std::vector<float> echoed(base.audio);
    for (std::size_t n = base.second.anchor; n < echoed.size(); ++n)
        echoed[n] = 0.45F * base.audio[n] +
                    (n >= base.second.anchor + d ? 0.636F * base.audio[n - d] : 0.0F);
    base.audio = std::move(echoed);
}

}  // namespace

// The first path arrives before the change of key, the stronger echo at or beyond it. The
// old window owns the whole burst, even if another window could read its members.
ULTRA_TEST(aResolvedFirstPathKeepsTheBurstAcrossACut) {
    const auto& g = phy::kWideOfdm;
    Turns sent = turns(g, {.chirpless = true}, static_cast<std::size_t>(kSampleRateHz));
    addStrongerEcho(sent);
    const auto heard =
        test::overTheAir(sent.audio, {.snr_db = 25.0, .dial_offset_hz = kDialHz, .seed = 57912});
    const SampleTime first = heardAt(sent.second.descriptor, heard);
    const ReplyWindow window = windowAround(sent.second.descriptor, heard);
    constexpr auto kDelay = static_cast<SampleTime>(phy::kDesignDelaySamples);
    // Eight steps after the origin the pair is decided but the descriptor is still arriving.
    constexpr SampleTime kLead = 8 * RobustReceiver::kStepSamples;
    const auto check = [&](SampleTime boundary, SampleTime announce, bool replace) {
        bool applied = false;
        const auto cut = [&](RobustReceiver& receiver, SampleTime pushed) {
            CHECK(announce < first ? pushed < first : pushed > boundary);
            Expectation other = expect(g, kOrder, kMembers, kOtherCall);
            if (replace && other.ofdm_burst) other.ofdm_burst->reply_window = window;
            receiver.setExpectation(other, boundary);
            applied = true;
        };
        const Received result =
            receiveTurns(heard.audio, g, window, {.cut_at = announce, .cut = cut});
        CHECK(applied);
        checkStructureBurst(secondTurn(result), sent, heard, RxEventKind::DescriptorDecoded);
    };
    for (const auto offset : {kDelay / 3, kDelay})
        for (const bool replace : {false, true}) {
            check(first + offset, first - kLead, replace);
            check(first + offset, first + kLead, replace);
        }
}

// A first arrival at the window's last start is read whole whichever block decides the peak.
ULTRA_TEST(aDelayedStrongerEchoAtTheWindowsEndIsFound) {
    const auto& g = phy::kWideOfdm;
    Turns base = turns(g, {.chirpless = true});
    addStrongerEcho(base);
    // The pad that ends a 1024-sample step with the search's peaks decided half a design delay
    // past the window's end. Read the decision lag from the scan so it includes all the
    // context needed for the raw maximum and its ghosts (sync.md, Block by block).
    const sync::LtsSearch search(g, 1);
    const std::vector<dsp::Complex> probe(4 * search.pairSamples());
    const auto end = static_cast<SampleTime>(probe.size());
    const auto decided = search.find(probe, 0, 0.0, 0, end).peaks_through;
    const auto design = static_cast<SampleTime>(phy::kDesignDelaySamples);
    const SampleTime lag = end - decided + design / 2;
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

}  // namespace ultra::rx::burst_test
