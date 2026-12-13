#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "air.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"

namespace ultra::rx {

namespace {

using test::Air;
using test::Heard;
using test::Transmission;

constexpr fec::CodeSpec kShort{.info_bits = 160, .air_bits = 648};
constexpr fec::CodeSpec kShortDqpsk{.info_bits = 160, .air_bits = 656};

constexpr std::array<RobustShape, 3> kShapes{
    {{.modulation = Modulation::Fsk16, .code = kShort},
     {.modulation = Modulation::Dbpsk, .code = kShort},
     {.modulation = Modulation::Dqpsk, .code = kShortDqpsk}}};

// The two long Connect shapes (docs/design/session.md): what an idle station listens for.
constexpr fec::CodeSpec kLong{.info_bits = 320, .air_bits = 1296};
constexpr std::array<RobustShape, 2> kConnectShapes{
    {{.modulation = Modulation::Fsk16, .code = kLong},
     {.modulation = Modulation::Dbpsk, .code = kLong}}};

// A frame's channel SNR reading spreads by its noise reading's: 4 blocks of 51 bins in the chirp's
// gaps, 204 complex degrees of freedom, 1 / sqrt(204) = 7 %, 0.3 dB (docs/design/sync.md). One
// frame's reading is checked within 4 of that; a scale error (an offset) would be several dB.
constexpr double kSnrReadingToleranceDb = 4.0 * 0.3;

std::size_t samples(double seconds) {
    return static_cast<std::size_t>(seconds * kSampleRateHz);
}

// One frame of each robust modulation, a second of silence before each.
Transmission everyModulation() {
    Transmission transmission;
    for (std::size_t i = 0; i < kShapes.size(); ++i)
        test::appendFrame(transmission, kShapes[i].modulation, kShapes[i].code, 1.0, 10 + i);
    return transmission;
}

std::vector<RxEvent> receive(const Transmission& sent, const Heard& heard, std::size_t chunk,
                             std::span<const RobustShape> shapes = kShapes) {
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    for (std::size_t at = 0; at < heard.audio.size(); at += chunk) {
        const std::size_t size = std::min(chunk, heard.audio.size() - at);
        receiver.push(std::span(heard.audio).subspan(at, size), events);
    }
    receiver.finish(events);
    return events;
}

}  // namespace

ULTRA_TEST(decodesEveryRobustModulation) {
    const Transmission sent = everyModulation();
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<RxEvent> events = receive(sent, heard, 4096);
    CHECK(events.size() == kShapes.size());
    for (std::size_t i = 0; i < events.size() && i < kShapes.size(); ++i) {
        CHECK(events[i].kind == RxEventKind::FrameDecoded);
        CHECK(events[i].modulation == kShapes[i].modulation);
        CHECK(events[i].info == sent.infos[i]);
        const auto truth = static_cast<double>(sent.frame_starts[i] + heard.delay);
        CHECK_NEAR(static_cast<double>(events[i].evidence.start), truth, 2.0);
        CHECK_NEAR(events[i].evidence.cfo_hz, 37.0, 0.1);
        CHECK_NEAR(events[i].evidence.channel_snr_db, 10.0, kSnrReadingToleranceDb);
    }
}

// The long Connect shapes give the same truth: each decodes, at its start, CFO and channel SNR.
ULTRA_TEST(readsTheTruthOfTheConnectShapes) {
    Transmission sent;
    for (std::size_t i = 0; i < kConnectShapes.size(); ++i)
        test::appendFrame(sent, kConnectShapes[i].modulation, kConnectShapes[i].code, 1.0, 20 + i);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<RxEvent> events = receive(sent, heard, 4096, kConnectShapes);
    CHECK(events.size() == kConnectShapes.size());
    for (std::size_t i = 0; i < events.size() && i < kConnectShapes.size(); ++i) {
        CHECK(events[i].kind == RxEventKind::FrameDecoded);
        CHECK(events[i].modulation == kConnectShapes[i].modulation);
        CHECK(events[i].info == sent.infos[i]);
        const auto truth = static_cast<double>(sent.frame_starts[i] + heard.delay);
        CHECK_NEAR(static_cast<double>(events[i].evidence.start), truth, 2.0);
        CHECK_NEAR(events[i].evidence.cfo_hz, 37.0, 0.1);
        CHECK_NEAR(events[i].evidence.channel_snr_db, 10.0, kSnrReadingToleranceDb);
    }
}

// A receiver fed zeros from halfway through a frame (its own station keyed) reads the frame's
// carrier ratio from what it heard, as the whole frame's within the reading's spread: silence never
// counts as a quiet channel.
ULTRA_TEST(aFrameCutBySilenceReadsItsHeardPart) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 30);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    Heard cut = heard;
    const std::size_t payload =
        sent.frame_starts[0] + heard.delay + sync::dualChirp(sync::kWideChirp, 1.0).size();
    std::fill(cut.audio.begin() + static_cast<std::ptrdiff_t>(payload + samples(0.85)),
              cut.audio.end(), 0.0F);
    const std::vector<RxEvent> whole = receive(sent, heard, 4096);
    const std::vector<RxEvent> part = receive(sent, cut, 4096);
    CHECK(whole.size() == 1 && part.size() == 1);
    if (whole.size() == 1 && part.size() == 1)
        CHECK_NEAR(part[0].evidence.carrier_snr_db, whole[0].evidence.carrier_snr_db, 1.0);
}

// A receiver fed zeros from the end of the chirp's noise reading on hears no payload symbol at all:
// the frame is reported failed with no carrier (-inf, never 0 / 0) and the chirp's channel SNR.
ULTRA_TEST(aSilentPayloadReadsNoCarrier) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 31);
    Heard heard = test::overTheAir(sent.audio, Air{});
    const std::size_t payload =
        sent.frame_starts[0] + heard.delay + sync::dualChirp(sync::kWideChirp, 1.0).size();
    std::fill(heard.audio.begin() + static_cast<std::ptrdiff_t>(payload - sync::kGapGuardSamples),
              heard.audio.end(), 0.0F);
    const std::vector<RxEvent> events = receive(sent, heard, 4096);
    CHECK(events.size() == 1);
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameFailed);
        CHECK(std::isinf(event.evidence.carrier_snr_db) && event.evidence.carrier_snr_db < 0.0);
        CHECK_NEAR(event.evidence.channel_snr_db, 10.0, kSnrReadingToleranceDb);
    }
}

// A strong 16-FSK payload passes the chirp detector's noise threshold now and then (its statistic
// is not noise's): these two frames at 10 dB hold one such chirp, inside the first. A chirp inside
// a decoded frame is its payload and gives no event.
ULTRA_TEST(aChirpInsideADecodedFrameIsItsPayload) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 50);
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 51);
    sent.audio.resize(sent.audio.size() + samples(2.0), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<RxEvent> events = receive(sent, heard, 4096);
    CHECK(events.size() == 2);
    for (std::size_t i = 0; i < events.size() && i < 2; ++i)
        CHECK(events[i].info == sent.infos[i]);
}

// A job's frames go back to back: the second chirp starts where the first frame ends.
ULTRA_TEST(framesBackToBackBothDecode) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 52);
    test::appendFrame(sent, Modulation::Dbpsk, kShort, 0.0, 53);
    sent.audio.resize(sent.audio.size() + samples(2.0), 0.0F);
    const Heard heard = test::overTheAir(sent.audio, Air{});
    const std::vector<RxEvent> events = receive(sent, heard, 4096);
    CHECK(events.size() == 2);
    for (std::size_t i = 0; i < events.size() && i < 2; ++i)
        CHECK(events[i].info == sent.infos[i]);
}

// The chirp's level is the channel SNR whatever follows it, decoded or not.
ULTRA_TEST(readsTheChannelSnrOnTheOneScale) {
    const Transmission sent = everyModulation();
    for (const double snr_db : {-10.0, 0.0, 20.0, 40.0}) {
        const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = snr_db});
        const std::vector<RxEvent> events = receive(sent, heard, 4096);
        CHECK(events.size() == kShapes.size());
        for (const RxEvent& event : events)
            CHECK_NEAR(event.evidence.channel_snr_db, snr_db, kSnrReadingToleranceDb);
    }
}

// The channel's noise is read where nothing was sent: a frame whose own distortion fills the bins
// between its carriers (a transmitter clipping hard) still reads the channel's SNR. The clipped
// frames stay under PEP, so the radio's ALC leaves the next chirp's level alone.
ULTRA_TEST(theFramesOwnDistortionIsNotChannelNoise) {
    Transmission sent = everyModulation();
    for (std::size_t i = 1; i < sent.frame_starts.size(); ++i) {
        const std::size_t first = sent.frame_starts[i] + samples(1.2);
        const std::size_t end =
            i + 1 < sent.frame_starts.size() ? sent.frame_starts[i + 1] : sent.audio.size();
        for (std::size_t n = first; n < end; ++n)
            sent.audio[n] = std::clamp(sent.audio[n], -0.1F, 0.1F) * 3.0F;
    }
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 30.0});
    const std::vector<RxEvent> events = receive(sent, heard, 4096);
    CHECK(events.size() == kShapes.size());
    for (const RxEvent& event : events) {
        CHECK(event.kind == RxEventKind::FrameDecoded);
        CHECK_NEAR(event.evidence.channel_snr_db, 30.0, kSnrReadingToleranceDb);
    }
}

// At a low SNR DQPSK's residual-CFO reading is noise anywhere in +-5.9 Hz; a frame refused after
// removing it is read once more at the chirp's CFO (through sim::Air at 0 dB: 9/20 -> 17/20).
ULTRA_TEST(aDpskFrameRefusedAtItsResidualIsReadAtTheChirpsCfo) {
    Transmission sent;
    for (std::size_t i = 0; i < 10; ++i)
        test::appendFrame(sent, Modulation::Dqpsk, kShortDqpsk, 1.0, 40 + i);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 0.0, .seed = 4});
    std::size_t decoded = 0;
    for (const RxEvent& event : receive(sent, heard, 4096))
        decoded += event.kind == RxEventKind::FrameDecoded ? 1 : 0;
    CHECK(decoded >= 8);
}

// One 16-FSK frame sent three times unchanged at -15 dB, under its single-reception floor: the
// refused receptions join, and the frame decodes from more than one.
ULTRA_TEST(refusedReceptionsOfOneFrameJoin) {
    Transmission sent;
    for (int copy = 0; copy < 3; ++copy)
        test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 77);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -15.0, .seed = 6});
    std::size_t alone = 0;
    std::size_t joined = 0;
    for (const RxEvent& event : receive(sent, heard, 4096)) {
        if (event.kind != RxEventKind::FrameDecoded) continue;
        (event.copies > 1 ? joined : alone) += 1;
    }
    CHECK(alone == 0);
    CHECK(joined >= 1);
}

// A chirp's own frame that no shape decodes reports each shape's reading, once each. A DQPSK frame
// at 10 dB, which the acceptance refuses, so every shape is tried on a clean reading: its own
// shape's soft bits carry nearly a bit each, the others' far less (measured 0.997, against 0.60 as
// DBPSK, whose carrier SNR reads as high on the same carriers, and 0.27 as 16-FSK). A decoded
// frame reports none.
ULTRA_TEST(aFailedFrameCarriesEveryShapesReading) {
    Transmission sent;
    test::appendFrame(sent, Modulation::Dqpsk, kShortDqpsk, 1.0, 41);
    test::appendFrame(sent, Modulation::Fsk16, kShort, 1.0, 42);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 10.0, .seed = 3});
    const std::vector<std::vector<std::uint8_t>> accepted{sent.infos[1]};
    RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(accepted));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == 2);
    if (events.size() != 2) return;
    const RxEvent& failed = events[0];
    CHECK(failed.kind == RxEventKind::FrameFailed && failed.modulation == Modulation::Dqpsk);
    CHECK(failed.tried.size() == kShapes.size());
    for (const RobustShape& shape : kShapes) {
        const auto read =
            std::count_if(failed.tried.begin(), failed.tried.end(), [&](const auto& r) {
                return r.modulation == shape.modulation && r.code.air_bits == shape.code.air_bits;
            });
        CHECK(read == 1);
    }
    for (const ShapeReading& reading : failed.tried) {
        if (reading.modulation == Modulation::Dqpsk) {
            CHECK(reading.carrier_snr_db == failed.evidence.carrier_snr_db);
            CHECK(reading.bit_information == failed.evidence.bit_information);
            CHECK(reading.bit_information > 0.95);
        } else {
            CHECK(reading.bit_information < 0.75);
        }
    }
    CHECK(events[1].kind == RxEventKind::FrameDecoded && events[1].tried.empty());
}

// A frame that decodes leaves none of its other shapes' misreadings among the held receptions. A
// DBPSK control frame at -8 dB, refused alone, is sent again after three long 16-FSK frames that
// decode: each was first tried as short DBPSK and refused, and held, those three misreadings would
// push the first copy out. The second copy decodes joined with the first.
ULTRA_TEST(aDecodedFrameHoldsNoMisreadings) {
    const std::array<RobustShape, 2> shapes{{{.modulation = Modulation::Dbpsk, .code = kShort},
                                             {.modulation = Modulation::Fsk16, .code = kLong}}};
    Transmission sent;
    test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 90);
    for (std::uint64_t i = 0; i < 3; ++i)
        test::appendFrame(sent, Modulation::Fsk16, kLong, 1.0, 91 + i);
    test::appendFrame(sent, Modulation::Dbpsk, kShort, 1.0, 90);
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = -8.0, .seed = 1});
    RobustReceiver receiver(sync::kWideChirp, shapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    receiver.finish(events);
    CHECK(events.size() == 5);
    if (events.size() != 5) return;
    CHECK(events[0].kind == RxEventKind::FrameFailed);
    for (std::size_t i = 1; i < 4; ++i)
        CHECK(events[i].kind == RxEventKind::FrameDecoded && events[i].copies == 1);
    CHECK(events[4].kind == RxEventKind::FrameDecoded && events[4].copies == 2);
}

ULTRA_TEST(eventsDoNotDependOnPushSizes) {
    const Transmission sent = everyModulation();
    const Heard heard = test::overTheAir(sent.audio, Air{.snr_db = 0.0});
    const std::vector<RxEvent> whole = receive(sent, heard, heard.audio.size());
    for (const std::size_t chunk : {std::size_t{1}, std::size_t{777}}) {
        const std::vector<RxEvent> pieces = receive(sent, heard, chunk);
        CHECK(pieces.size() == whole.size());
        for (std::size_t i = 0; i < pieces.size() && i < whole.size(); ++i) {
            CHECK(pieces[i].kind == whole[i].kind);
            CHECK(pieces[i].info == whole[i].info);
            CHECK(pieces[i].evidence.start == whole[i].evidence.start);
            CHECK(pieces[i].evidence.cfo_hz == whole[i].evidence.cfo_hz);
        }
    }
}

// The receiver reads no absolute level: a station hears its peer at whatever level its operator
// set.
ULTRA_TEST(hearsAnyLevel) {
    const Transmission sent = everyModulation();
    for (const double gain_db : {-40.0, 10.0}) {
        const Heard heard = test::overTheAir(sent.audio, Air{.rx_gain_db = gain_db});
        const std::vector<RxEvent> events = receive(sent, heard, 4096);
        CHECK(events.size() == kShapes.size());
        for (const RxEvent& event : events) {
            CHECK(event.kind == RxEventKind::FrameDecoded);
            CHECK_NEAR(event.evidence.channel_snr_db, 10.0, kSnrReadingToleranceDb);
        }
    }
}

// A recording may stop before a frame's longer shapes could arrive: the frame is decided on what
// did.
ULTRA_TEST(aRecordingThatStopsDecidesItsLastFrame) {
    const Transmission sent = everyModulation();
    Heard heard = test::overTheAir(sent.audio, Air{});
    // The dual chirp and the DQPSK frame (2.1 s) arrive; DBPSK's 1.75 s frame would end later.
    heard.audio.resize(sent.frame_starts.back() + heard.delay + samples(2.4));
    const std::vector<RxEvent> events = receive(sent, heard, 4096);
    CHECK(events.size() == kShapes.size());
    if (events.size() == kShapes.size()) CHECK(events.back().info == sent.infos.back());
}

ULTRA_TEST(noiseAloneGivesNoEvent) {
    const Transmission silence{
        .audio = std::vector<float>(samples(20.0)), .frame_starts = {}, .infos = {}, .shapes = {}};
    const Heard heard = test::overTheAir(silence.audio, Air{});
    CHECK(receive(silence, heard, 4096).empty());
}

// The receiver keeps the last chirp and the longest frame, however long the stream runs.
ULTRA_TEST(memoryStaysBounded) {
    Transmission sent = everyModulation();
    sent.audio.resize(samples(40.0));
    const Heard heard = test::overTheAir(sent.audio, Air{});
    RobustReceiver receiver(sync::kWideChirp, kShapes, test::sentBlocks(sent.infos));
    std::vector<RxEvent> events;
    receiver.push(heard.audio, events);
    CHECK(events.size() == kShapes.size());
    CHECK(receiver.bufferedSamples() < samples(20.0));
}

}  // namespace ultra::rx
