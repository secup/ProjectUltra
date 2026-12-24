// The call's data geometry (docs/design/engine.md, One length function, one window rule).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/turn_timing.hpp"
#include "link/turns.hpp"
#include "phy/robust.hpp"
#include "rx/data_shape.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "tx/ack_tx.hpp"
#include "tx/robust_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/reply_timing.hpp"

using namespace ultra;

namespace {

constexpr RungCode kRung1{1};
constexpr RungCode kRung2{2};
constexpr RungCode kRung3{3};

}  // namespace

ULTRA_TEST(theRobustDataRungsAreTheCatalogsThree) {
    CHECK((kRobustRungCodes == std::array{kRung1, kRung2, kRung3}));
}

ULTRA_TEST(aShortStreamsWindowIsWhatItNeedsAtTheLowestOfdmRung) {
    const RungCode lowest = kOfdmRungCodes.front();
    const std::size_t each = engine::senderRungs(Band::Wide, lowest).capacity(lowest);
    const std::size_t full = engine::dataWindow(Band::Wide, lowest);
    for (const RungCode rung : kOfdmRungCodes) {
        CHECK(engine::streamWindow(Band::Wide, rung, 1) == engine::kWideOfdmLastFrameFloor);
        CHECK(engine::streamWindow(Band::Wide, rung, each) == engine::kWideOfdmLastFrameFloor);
        CHECK(engine::streamWindow(Band::Wide, rung, each + 1) == engine::kWideOfdmTailFloor);
        CHECK(engine::streamWindow(Band::Wide, rung, 7 * each) == 7);
        CHECK(engine::streamWindow(Band::Wide, rung, 7 * each + 1) == 8);
        for (const std::size_t bytes : {std::size_t{0}, full * each, std::size_t{65535}})
            CHECK(engine::streamWindow(Band::Wide, rung, bytes) == full);
    }
    for (const RungCode rung : kRobustRungCodes)
        CHECK(engine::streamWindow(Band::Wide, rung, 1) == engine::dataWindow(Band::Wide, rung));
    CHECK(engine::streamWindow(Band::Narrow, lowest, 1) ==
          engine::dataWindow(Band::Narrow, lowest));
}

// A lone frame sent twice waits for a late answer as any short burst does (DataSender::lateBy). A
// Connect at once would be read before that answer, and save the wait, only past what the largest
// such stream takes: between stations that hear again at once, both as late as they may be.
ULTRA_TEST(aConnectNeverBeatsALoneFramesLateAnswer) {
    const auto burst = [](RungCode rung, std::size_t slots) {
        return engine::dataBurstSamples(Band::Wide, rung, slots);
    };
    for (const RungCode rung : kOfdmRungCodes) {
        const std::size_t lone = engine::senderRungs(Band::Wide, rung).capacity(rung);
        const std::size_t w = engine::streamWindow(Band::Wide, rung, lone);
        const SampleTime late = burst(rung, w) - burst(rung, engine::kWideOfdmLastFrameFloor);
        const SampleTime keyed = link::afterLatestAnswer(
            link::replyWindow(0, 0), tx::ackShapeFor(Band::Wide, rung).rendered_samples, 0);
        const SampleTime read = keyed + session::CallControl::longFrameSamples(Band::Wide) +
                                2 * wire::kMaxAnswerLateness;
        CHECK(read > link::replyNotBefore(late, 0));
    }
}

ULTRA_TEST(eachRungsWindowIsTheLargestWithin19Seconds) {
    // The nominal burst sets W at both stations, independent of either station's lead.
    constexpr SampleTime kNominal = samplesFromMs(19'000);
    static_assert(engine::kMaxBurstSamples == kNominal);
    // W 1, 3, 6 and the full bursts' lengths.
    CHECK(engine::dataWindow(Band::Wide, kRung1) == 1 &&
          engine::dataWindow(Band::Wide, kRung2) == 3 &&
          engine::dataWindow(Band::Wide, kRung3) == 6);
    CHECK(engine::fullBurstSamples(Band::Wide, kRung1) == 550144);
    CHECK(engine::fullBurstSamples(Band::Wide, kRung2) == 795904);
    CHECK(engine::fullBurstSamples(Band::Wide, kRung3) == 802048);
    // At 500 Hz a rung's frame lasts 4/3 of the wideband one, behind the longer chirp.
    CHECK(engine::fullBurstSamples(Band::Narrow, kRung1) == 105'600 + 655'360 + 1'024);
    CHECK(engine::fullBurstSamples(Band::Narrow, kRung2) == 105'600 + 2 * 327'680 + 1'024);
    for (const Band band : kBands)
        for (const Rung& rung : kRungs) {
            if (!carries(band, rung)) continue;
            const auto w = engine::dataWindow(band, rung.code);
            CHECK(w >= 1 && w <= link::kMaxWindow);
            if (w == 0 || w > link::kMaxWindow) continue;
            const auto full = engine::dataBurstSamples(band, rung.code, w);
            CHECK(engine::fullBurstSamples(band, rung.code) == full);
            CHECK(full <= kNominal);
            if (w < link::kMaxWindow)
                CHECK(engine::dataBurstSamples(band, rung.code, w + 1) > kNominal);
        }
}

// link.md, Window: the anchor, descriptor and filter support occur once per burst.
// Check both sides of the boundary independently of the engine's choice of W.
ULTRA_TEST(theOfdmWindowCountsTheFilterSupportOnceOnEachBand) {
    constexpr SampleTime kWideOverhead = 57'600 + 10'368 + 1'772;
    constexpr SampleTime kNarrowOverhead = 105'600 + 47'040 + 3'536;
    constexpr SampleTime kWideMember = 61'056;
    constexpr SampleTime kNarrowMember = 338'240;
    for (const RungCode rung : kOfdmRungCodes) {
        CHECK(engine::dataBurstSamples(Band::Wide, rung, 13) == kWideOverhead + 13 * kWideMember);
        CHECK(engine::dataBurstSamples(Band::Wide, rung, 14) == kWideOverhead + 14 * kWideMember);
        CHECK(engine::dataBurstSamples(Band::Narrow, rung, 2) ==
              kNarrowOverhead + 2 * kNarrowMember);
        CHECK(engine::dataBurstSamples(Band::Narrow, rung, 3) ==
              kNarrowOverhead + 3 * kNarrowMember);
    }
}

// A Short chirp shortens a wideband burst by the two dual chirps' difference alone, an OFDM
// anchor's and a robust head's alike: 57,600 samples against 18,144 (two 0.125 s sweeps, a 64 ms
// gap after each: sync.md, Short chirps). An unanchored OFDM burst has no chirp to shorten, and
// Full is the default every window and reservation sizes.
ULTRA_TEST(aShortChirpShortensAWidebandBurstByTheChirpsAlone) {
    constexpr SampleTime kSaved = 57'600 - 18'144;
    for (const Rung& rung : kRungs) {
        for (const std::size_t members : {std::size_t{1}, std::size_t{5}}) {
            const SampleTime full = engine::dataBurstSamples(Band::Wide, rung.code, members, true);
            CHECK(engine::dataBurstSamples(Band::Wide, rung.code, members) == full);
            CHECK(engine::dataBurstSamples(Band::Wide, rung.code, members, true,
                                           sync::ChirpLength::Full) == full);
            CHECK(engine::dataBurstSamples(Band::Wide, rung.code, members, true,
                                           sync::ChirpLength::Short) == full - kSaved);
            // Heard from its chirp to its end, the receiver's reply timing (rx reports the length).
            const SampleTime heard = engine::chirpToEndSamples(Band::Wide, rung.code, members);
            CHECK(engine::chirpToEndSamples(Band::Wide, rung.code, members,
                                            sync::ChirpLength::Short) == heard - kSaved);
            CHECK(engine::heardChirpToEnd(Band::Wide, rung.code, members, 1.0,
                                          sync::ChirpLength::Short) == heard - kSaved);
            if (!isOfdm(rung)) continue;
            const SampleTime bare = engine::dataBurstSamples(Band::Wide, rung.code, members, false);
            CHECK(engine::dataBurstSamples(Band::Wide, rung.code, members, false,
                                           sync::ChirpLength::Short) == bare);
        }
    }
}

// The catalog's word on a band is phy's: a robust rung is carried where its modem exists.
ULTRA_TEST(aBandCarriesTheRobustRungsItHasModemsFor) {
    for (const Band band : kBands)
        for (const RungCode code : kRobustRungCodes) {
            const auto modems = phy::robustModems(band);
            const bool held = std::ranges::any_of(modems, [&](const phy::RobustModem& modem) {
                return modem.modulation == rungOfCode(code)->modulation;
            });
            CHECK(carries(band, code) == held);
        }
}

// Every rung a band carries keys one member within the longest burst, so its window is at least
// 1: at 500 Hz 1 on rung 1 and 2 on every other (link.md, Window).
ULTRA_TEST(everyRungABandCarriesFitsOneMember) {
    for (const Band band : kBands)
        for (const Rung& rung : kRungs) {
            if (!carries(band, rung)) continue;
            CHECK(engine::dataBurstSamples(band, rung.code, 1) <= engine::kMaxBurstSamples);
            const auto window = engine::dataWindow(band, rung.code);
            CHECK(window >= 1);
            if (band == Band::Narrow) CHECK(window == (rung.code == kRung1 ? 1U : 2U));
        }
}

// Only OFDM may send fewer slots than the window: wideband its two floors, at 500 Hz as few as are
// due.
ULTRA_TEST(aTailMayBeShorterThanItsWindowOnOfdmOnly) {
    const auto expected = [](Band band, const Rung& rung, std::size_t due, bool brief) {
        if (!isOfdm(rung)) return engine::dataWindow(band, rung.code);
        if (band == Band::Narrow) return due;
        if (due > 1) return engine::kWideOfdmTailFloor;
        return brief ? std::size_t{1} : engine::kWideOfdmLastFrameFloor;
    };
    for (const Band band : kBands)
        for (const Rung& rung : kRungs) {
            if (!carries(band, rung)) continue;
            const auto floor = engine::senderRungs(band, rung.code).tail.floor;
            for (std::size_t due = 1; due <= engine::dataWindow(band, rung.code); ++due)
                for (const bool brief : {false, true})
                    CHECK(floor(rung.code, due, brief) == expected(band, rung, due, brief));
        }
    CHECK(engine::kWideOfdmTailFloor < engine::dataWindow(Band::Wide, kOfdmRungCodes.front()));
}

ULTRA_TEST(theLengthIsTheRenderedBurstsLength) {
    // One length function: what tx renders for the shape at W members.
    for (const RungCode rung : kRobustRungCodes) {
        const rx::BurstExpectation e = engine::burstExpectation(Band::Wide, rung);
        CHECK(e.members == engine::dataWindow(Band::Wide, rung));
        const std::vector<std::vector<std::uint8_t>> members(
            e.members, std::vector<std::uint8_t>(e.member.code.air_bits / 8, 0x5A));
        const std::vector<float> audio = tx::robustBurst(e.member.modulation, members,
                                                         e.member.code.air_bits, 0.5, {Band::Wide});
        CHECK(static_cast<SampleTime>(audio.size()) == engine::fullBurstSamples(Band::Wide, rung));
    }
}

ULTRA_TEST(aTurnWaitsForTheLaterOfTheAckersReadinessAndTheSendersDecision) {
    // The sender cannot key its next burst before it has decided the ACK, and an ACK's sync may
    // start as late as its window allows. The two waits overlap.
    constexpr SampleTime kSender = 4800;
    constexpr SampleTime kAcker = 9600;
    const SampleTime ready =
        kSender + 480 + tx::ackShapeFor(Band::Wide, kRung1).rendered_samples + kAcker + 480;
    const SampleTime decided = kSender + SampleTime{2} * 480 + 72000 + link::kRoundTrip +
                               static_cast<SampleTime>(tx::kAckLeadSamples) +
                               tx::ackShapeFor(Band::Wide, kRung1).sync_to_end;
    CHECK(ready == 91136 && decided == 166880);
    CHECK(engine::turnSamples(Band::Wide, kRung1, kSender, kAcker) == 550144 + decided);
    // Reversed, the sender's longer deaf-after delays both.
    CHECK(engine::turnSamples(Band::Wide, kRung1, kAcker, kSender) ==
          550144 + decided + kAcker - kSender);
    const double rate = engine::fullRate(Band::Wide, kRung1, kSender, kAcker);
    CHECK(std::abs(rate - 50 * kSampleRateHz / static_cast<double>(550144 + decided)) < 1e-9);
    CHECK(engine::fullRate(Band::Wide, kRung3, kSender, kAcker) >
          engine::fullRate(Band::Wide, kRung2, kSender, kAcker));
    CHECK(engine::fullRate(Band::Wide, kRung2, kSender, kAcker) > rate);
}

// One scale on both sides of the crossing (rate.md): at rung 3, the last robust rung, and rung 4,
// the first OFDM one, the full rate times the physical turn is exactly the stream bytes one full
// burst carries, whichever end has the longer deaf-after.
ULTRA_TEST(theFullRateIsTheBytesOfAFullBurstOverItsTurnOnBothSides) {
    for (const RungCode rung : {RungCode{3}, RungCode{4}}) {
        const std::size_t frame_bytes =
            wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(Band::Wide, rung)));
        const double burst_bytes =
            static_cast<double>(engine::dataWindow(Band::Wide, rung) * frame_bytes);
        for (const auto& [sender, acker] : {std::pair<SampleTime, SampleTime>{4800, 9600},
                                            std::pair<SampleTime, SampleTime>{9600, 4800}}) {
            const SampleTime turn = engine::turnSamples(Band::Wide, rung, sender, acker);
            const double rate = engine::fullRate(Band::Wide, rung, sender, acker);
            const double turn_s = static_cast<double>(turn) / kSampleRateHz;
            CHECK(std::abs(rate * turn_s - burst_bytes) < 1e-6);
        }
    }
}

// A full wideband window fits exactly. One more byte costs another burst.
ULTRA_TEST(theSenderReceiverAndRateUseTheSameFullOfdmWindow) {
    for (const RungCode rung : kOfdmRungCodes) {
        const auto caller = call_fixture::setupAt(session::CallRole::Caller, rung);
        auto peer = call_fixture::setupAt(session::CallRole::Answerer, rung);
        std::swap(peer.deaf_after, peer.peer_deaf_after);
        const auto window = engine::dataWindow(caller.band, rung);
        const auto payload =
            wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(caller.band, rung)));
        const auto stream = call_fixture::streamOf(window * payload - link::kFileHeaderBytes);
        engine::DataSender sender(caller, call_fixture::kA, stream);
        const engine::DataReceiver receiver(peer, call_fixture::kB);
        const auto job = sender.nextJob(0);
        const auto expected = receiver.expectation().ofdm_burst;
        CHECK(job && job->frames.size() == window);
        CHECK(expected && expected->window == window && expected->settled_rung == rung);
        const auto turn =
            engine::turnSamples(caller.band, rung, caller.deaf_after, caller.peer_deaf_after);
        const auto rate = engine::fullRate(peer.band, rung, peer.peer_deaf_after, peer.deaf_after);
        CHECK(std::abs(rate * secondsFromSamples(turn) - static_cast<double>(stream.bytes.size())) <
              1e-6);
        const auto price = [&](std::size_t bytes) {
            return link::deliveryCost(bytes, engine::senderRungs(peer.band, rung), window,
                                      {peer.peer_deaf_after, peer.deaf_after},
                                      {.full_turn = turn, .member_loss = 0.0});
        };
        const auto full = price(stream.bytes.size());
        CHECK(full.rounds == 1 && full.last_slots == window);
        CHECK(full.samples == static_cast<double>(engine::fullBurstSamples(peer.band, rung)));
        const auto extra = price(stream.bytes.size() + 1);
        CHECK(extra.rounds == 2 && extra.last_slots == engine::kWideOfdmLastFrameFloor);
    }
}

// A burst with no proven rung is answered only where every rung its sender can be on (the one
// named or below) ends alike and takes one ACK shape: at the floor alone, as the catalog stands.
ULTRA_TEST(anUnprovenBurstIsAnsweredOnlyWhereEveryLowerRungEndsAlike) {
    CHECK(engine::unprovenAckShape(Band::Wide, kNoRung) == nullptr);
    CHECK(engine::unprovenAckShape(Band::Wide, kRung1) == &tx::ackShapeFor(Band::Wide, kRung1));
    for (const Rung& rung : kRungs)
        if (rung.code != kRung1) CHECK(engine::unprovenAckShape(Band::Wide, rung.code) == nullptr);
    // At 500 Hz rungs 1 and 2 end alike, their full bursts as long; an OFDM burst ends elsewhere.
    CHECK(engine::unprovenAckShape(Band::Narrow, kRung2) == &tx::ackShapeFor(Band::Narrow, kRung2));
    CHECK(engine::unprovenAckShape(Band::Narrow, RungCode{4}) == nullptr);
}
