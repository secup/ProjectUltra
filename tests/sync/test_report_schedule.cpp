// A detector held to a report bound decides a pair before every rival is known. Where no frame
// needs the bound it waits for them (docs/design/sync.md).

#include <algorithm>
#include <complex>
#include <cstddef>
#include <span>
#include <vector>

#include "check.hpp"
#include "chirp_air.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/report_schedule.hpp"

namespace ultra::sync {

using test::kAmplitude;
using test::kLead;
using test::kNoiseSigma;

namespace {

constexpr SampleTime kSpacing = 52'800;
constexpr SampleTime kChirpStart = kLead + kSpacing;

// A 500 Hz chirp of `order` at 10 dB, one spacing after a stray sweep at a third of its amplitude
// that pairs with its first sweep.
std::vector<float> behindAStray(ChirpOrder order) {
    CHECK(sweepSpacingSamples(kNarrowChirp) == kSpacing);
    const bool up_first = order == ChirpOrder::UpDown;
    std::vector<std::complex<double>> sent(static_cast<std::size_t>(kLead + 9 * kSpacing));
    const auto add = [&sent](SampleTime at, bool up, double level) {
        for (const dsp::Complex& sample : chirpSweep(kNarrowChirp, up))
            sent[static_cast<std::size_t>(at++)] = level * std::complex<double>(sample);
    };
    add(kLead, !up_first, kAmplitude / 3.0);
    add(kChirpStart, up_first, kAmplitude);
    add(kChirpStart + kSpacing, !up_first, kAmplitude);
    const sim::Random random(5);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(10.0, kAmplitude, kNoiseSigma);
    sim::Path path(path_config, random);
    std::vector<float> audio(sent.size());
    path.process(sent, audio);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    return audio;
}

// The one chirp a bounded detector reports, freed of the bound from `free_from`.
void checkFound(const std::vector<float>& audio, SampleTime free_from, SampleTime start,
                ChirpOrder order) {
    ChirpDetector detector(kNarrowChirp, 1.0, test::kNarrowCallBound);
    detector.holdToBound(false, free_from);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    CHECK(found.size() == 1);
    if (found.empty()) return;
    CHECK(found.front().order == order);
    CHECK_NEAR(test::startOf(found.front()), static_cast<double>(start), 5.0);
}

}  // namespace

// The false pair starts at the stray. Freed there, the detector knows the chirp's own second sweep
// before it decides; freed later, the pair is decided at the bound, and the chirp is lost to it.
ULTRA_TEST(aChirpBehindAStraySweepIsFoundWhereNoBoundHolds) {
    for (const ChirpOrder order : test::kOrders) {
        const std::vector<float> audio = behindAStray(order);
        const ChirpOrder other =
            order == ChirpOrder::UpDown ? ChirpOrder::DownUp : ChirpOrder::UpDown;
        checkFound(audio, 0, kChirpStart, order);
        checkFound(audio, kLead + kSpacing / 2, kLead, other);
    }
}

// Whatever is set and whenever, a start is decided once: undecidedFrom never decreases, and passes
// a start only when its lag has.
ULTRA_TEST(aStartIsDecidedOnceHoweverTheBoundChanges) {
    constexpr SampleTime kBounded = 100;
    constexpr SampleTime kFull = 150;
    ReportSchedule schedule(kBounded, kFull);
    CHECK(schedule.lagAt(0) == kBounded);
    SampleTime before = schedule.undecidedFrom(0);
    const auto passes = [&](SampleTime heard, SampleTime expected) {
        const SampleTime from = schedule.undecidedFrom(heard);
        CHECK(from == expected && from >= before);
        before = from;
    };
    passes(1000, 900);
    schedule.setBounded(false, 1000, 1000);
    CHECK(schedule.lagAt(999) == kBounded && schedule.lagAt(1000) == kFull);
    passes(1050, 950);
    passes(1120, 1000);  // the bounded ones are decided, the first free one is not
    passes(1200, 1050);
    schedule.setBounded(true, 1200, 1200);
    passes(1300, 1150);
    passes(1351, 1251);  // the last free one is decided
    // Set in the past: what is decided stays decided.
    schedule.setBounded(false, 0, 1351);
    passes(1351, 1251);
    CHECK(schedule.lagAt(1251) == kFull);
    // A later span replaced before it begins.
    schedule.setBounded(true, 1500, 1351);
    schedule.setBounded(false, 1400, 1351);
    CHECK(schedule.lagAt(1600) == kFull);
}

// Held to the bound again from a time already past: a start whose new deadline is gone keeps the
// longer lag, the later ones take the bound.
ULTRA_TEST(aStartPastItsNewDeadlineKeepsTheLagItHad) {
    ReportSchedule schedule(100, 150);
    schedule.setBounded(false, 0, 0);
    schedule.setBounded(true, 0, 1000);
    CHECK(schedule.lagAt(899) == 150 && schedule.lagAt(900) == 100);
    CHECK(schedule.undecidedFrom(1000) == 850);
    CHECK(schedule.undecidedFrom(1049) == 899);
    CHECK(schedule.undecidedFrom(1050) == 950);
}

// A chirp found and still waiting for its rivals when the bound returns: the detector says it is
// undecided until it is reported.
ULTRA_TEST(aWaitingChirpIsUndecidedUntilItIsReported) {
    const std::vector<float> audio = behindAStray(ChirpOrder::UpDown);
    ChirpDetector detector(kNarrowChirp, 1.0, test::kNarrowCallBound);
    detector.holdToBound(false, 0);
    std::vector<ChirpDetection> found;
    constexpr SampleTime kHeard = kChirpStart + 180'000;
    const std::span<const float> all(audio);
    detector.push(all.first(kHeard), found);
    CHECK(found.empty());
    detector.holdToBound(true, 0);
    for (SampleTime heard = kHeard; heard < static_cast<SampleTime>(audio.size()); ++heard) {
        if (!found.empty()) break;
        CHECK(detector.undecidedFrom(heard) <= kChirpStart + 5);
        detector.push(all.subspan(static_cast<std::size_t>(heard), 1), found);
    }
    CHECK(found.size() == 1);
    if (!found.empty())
        CHECK_NEAR(test::startOf(found.front()), static_cast<double>(kChirpStart), 5.0);
}

// No bound at or before the chirp's start can be met.
ULTRA_TEST(aBoundThatIsNoTimeIsUnreachable) {
    for (const SampleTime bound : {SampleTime{0}, SampleTime{-1}})
        CHECK(!ChirpDetector::reportLagWithin(kNarrowChirp, bound));
}

}  // namespace ultra::sync
