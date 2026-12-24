// The slowest supported station's reply budget (docs/design/engine.md).
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust_family.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_lag.hpp"
#include "rx/read_budget.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/tx_job.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

// Two card periods cover the control and output steps.
constexpr SampleTime kCardPeriod = 2048;

// Whether all three checks agree that `station` answers within the envelope.
bool admitted(const StationSettings& station) {
    const bool within = withinAnswerEnvelope(station, kCardPeriod);
    CHECK(validStationSettings(station, kCardPeriod) == within);
    CHECK((answerLateness(station, kCardPeriod) <= session::kMaxAnswerLateness) == within);
    return within;
}

void checkEnvelope(StationSettings station, const char* method, SampleTime key_up) {
    const SampleTime buffers = station.keying.input_latency + station.keying.output_latency;
    const SampleTime receive = answeredFrameLag(station) + station.decode_bound;
    const SampleTime common = buffers + receive + 2 * kCardPeriod;
    const SampleTime used = common + key_up;
    const SampleTime spare = session::kMaxAnswerLateness - used;
    std::printf("%s answer headroom: %lld samples\n", method, static_cast<long long>(spare));
    CHECK(answerLateness(station, kCardPeriod) == used);
    CHECK(spare >= 0);
    CHECK(admitted(station));

    // A render shorter than the key-up, or as long, costs nothing: it overlaps the key-up.
    for (const SampleTime render : {SampleTime{0}, key_up - 1, key_up}) {
        StationSettings rendering = station;
        rendering.render_bound = render;
        CHECK(answerLateness(rendering, kCardPeriod) == used);
    }
    // A longer one replaces it, up to exactly the envelope (engine.md, Turn timing).
    StationSettings rendering = station;
    rendering.render_bound = session::kMaxAnswerLateness - common;
    std::printf("%s render bound at most: %lld samples\n", method,
                static_cast<long long>(rendering.render_bound));
    CHECK(answerLateness(rendering, kCardPeriod) == session::kMaxAnswerLateness);
    CHECK(admitted(rendering));
    ++rendering.render_bound;
    CHECK(answerLateness(rendering, kCardPeriod) == session::kMaxAnswerLateness + 1);
    CHECK(!admitted(rendering));

    // Spend the remaining time on decoding. The last sample is still inside the envelope.
    station.decode_bound += spare;
    CHECK(answerLateness(station, kCardPeriod) == session::kMaxAnswerLateness);
    CHECK(admitted(station));
    ++station.decode_bound;
    CHECK(answerLateness(station, kCardPeriod) == session::kMaxAnswerLateness + 1);
    CHECK(!admitted(station));
}

}  // namespace

// What rx needs past the last sample of a frame a station answers: its filter and step, then the
// longest read's tail. A rung-1 DATA frame's is the longest on either band. At 500 Hz its longer
// chips reach further, and a station that hears both bands answers either in time.
ULTRA_TEST(theAnswerChargesTheLongestReadsTail) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    const auto lag = [&station](Band band, bool both) {
        station.band = band;
        station.answers_both_bands = both;
        return answeredFrameLag(station);
    };
    const auto frame = [](Band band, RungCode rung, std::size_t members) {
        const rx::BurstExpectation burst{.member = rx::robustDataShape(*rungOfCode(rung)),
                                         .members = members};
        return rx::frameDecisionLag(band, std::array{burst});
    };
    const SampleTime wide = lag(Band::Wide, false);
    const SampleTime narrow = lag(Band::Narrow, false);
    std::printf("answered frame lag: %lld samples wideband, %lld at 500 Hz\n",
                static_cast<long long>(wide), static_cast<long long>(narrow));
    CHECK(wide == std::max(frame(Band::Wide, RungCode{1}, 1), frame(Band::Wide, RungCode{2}, 3)));
    CHECK(narrow ==
          std::max(frame(Band::Narrow, RungCode{1}, 1), frame(Band::Narrow, RungCode{2}, 2)));
    CHECK(wide > rx::receiverDecisionLag() && narrow > wide);
    CHECK(lag(Band::Wide, true) == narrow && lag(Band::Narrow, true) == narrow);
    // The band alone moves the answer's bound, by exactly the difference.
    station.band = Band::Wide;
    station.answers_both_bands = false;
    const SampleTime wide_late = answerLateness(station, kCardPeriod);
    station.band = Band::Narrow;
    CHECK(answerLateness(station, kCardPeriod) - wide_late == narrow - wide);
}

// The operator's data rung is the pick or a rung of the catalog: an unknown code would reach the
// call's setup, where no rung's geometry holds it.
ULTRA_TEST(aDataRungIsThePickOrARungOfTheCatalog) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    station.data_rung = kNoRung;
    CHECK(validStationSettings(station) && validStationSettings(station, kCardPeriod));
    for (const Rung& rung : kRungs) {
        station.data_rung = rung.code;
        CHECK(validStationSettings(station) && validStationSettings(station, kCardPeriod));
    }
    for (const RungCode code : {RungCode{14}, RungCode{31}, RungCode{255}}) {
        station.data_rung = code;
        CHECK(!validStationSettings(station) && !validStationSettings(station, kCardPeriod));
    }
}

// A 500 Hz station is a valid one, but not forced to the rung its band lacks.
ULTRA_TEST(aNarrowStationTakesTheRungsItsBandCarries) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    CHECK(station.band == Band::Wide && validStationSettings(station));
    station.band = Band::Narrow;
    for (const Rung& rung : kRungs) {
        station.data_rung = rung.code;
        const bool carried = carries(Band::Narrow, rung);
        CHECK(validStationSettings(station) == carried);
        CHECK(validStationSettings(station, kCardPeriod) == carried);
    }
}

ULTRA_TEST(aBandOutsideTheCatalogIsRefused) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    for (const RungCode rung : {kNoRung, RungCode{1}}) {
        station.data_rung = rung;
        for (const std::uint8_t value : {std::uint8_t{2}, std::uint8_t{255}}) {
            station.band = static_cast<Band>(value);
            CHECK(!validStationSettings(station) && !validStationSettings(station, kCardPeriod));
        }
        for (const Band band : kBands) {
            station.band = band;
            CHECK(validStationSettings(station));
        }
    }
}

ULTRA_TEST(decodeCostsAreCheckedAgainstTheDecodeBound) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    CHECK(validStationSettings(station));  // the simulator's: costs nothing
    station.decode_costs = kSlowestStationDecodeCosts;
    station.decode_bound = kSlowestStationDecodeCosts.ofdm.read - 1;
    CHECK(!validStationSettings(station));  // its last member's primary would answer late
    ++station.decode_bound;
    CHECK(validStationSettings(station));
    station.decode_costs.ofdm.reread = -1;
    CHECK(!validStationSettings(station));
    // A negative cost in any modem's row is refused.
    for (std::size_t row = 0; row < phy::kRobustModulations.size(); ++row) {
        station.decode_costs = kSlowestStationDecodeCosts;
        station.decode_costs.robust.at(row).pass = -1;
        CHECK(!validStationSettings(station));
    }
}

// A member's worst chain of reads must fit in its own air, which rx asserts of every burst it
// prepares: a station past it is refused, not built.
ULTRA_TEST(aMembersReadsMustFitInItsOwnAir) {
    const RungCode rung = kOfdmRungCodes.front();
    const SampleTime air =
        dataBurstSamples(Band::Wide, rung, 2) - dataBurstSamples(Band::Wide, rung, 1);
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    constexpr SampleTime kRead = 18'144;
    station.decode_costs.ofdm = {.read = kRead, .reread = air - 2 * kRead};
    station.decode_bound = kRead;
    CHECK(validStationSettings(station));
    ++station.decode_costs.ofdm.reread;
    CHECK(!validStationSettings(station));
    station.decode_costs.ofdm = {.read = air / 2 + 1, .reread = 0};
    station.decode_bound = station.decode_costs.ofdm.read;
    CHECK(!validStationSettings(station));
}

// Each robust modem's first read is a read the bound covers: the slowest one sets it when the
// OFDM read costs nothing, whichever row it is in.
ULTRA_TEST(theSlowestRobustReadSetsTheDecodeBound) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    const std::optional<rx::RobustReadCosts> spread =
        rx::robustCosts(kSlowestStationDecodeCosts.robust, Modulation::Spread);
    CHECK(spread.has_value());
    if (!spread) return;
    station.decode_costs = DecodeCosts{.robust = kSlowestStationDecodeCosts.robust};
    station.decode_bound = spread->read - 1;
    CHECK(!validStationSettings(station));  // a spread frame's first decode would answer late
    ++station.decode_bound;
    CHECK(validStationSettings(station));
    // The same read in another row sets the bound alike.
    station.decode_costs = DecodeCosts{};
    station.decode_costs.robust.front() = *spread;
    station.decode_bound = spread->read - 1;
    CHECK(!validStationSettings(station));
    ++station.decode_bound;
    CHECK(validStationSettings(station));
}

// The budget a station gives its data frames is its decode bound and both modems' costs; the
// simulator's costs nothing, so it reads everything.
ULTRA_TEST(aStationsReadBudgetIsItsDecodeBoundAndCosts) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    const rx::ReadBudget free = readBudget(station);
    CHECK(free.decode_bound == station.decode_bound);
    CHECK(free.ofdm.read == 0 && free.ofdm.reread == 0);
    for (const rx::RobustReadCosts& row : free.robust)
        CHECK(row.read == 0 && row.pass == 0);
    station.decode_costs = kSlowestStationDecodeCosts;
    station.decode_bound = kSlowestStationDecodeCosts.ofdm.read;
    const rx::ReadBudget slow = readBudget(station);
    const DecodeCosts& c = kSlowestStationDecodeCosts;
    CHECK(slow.decode_bound == c.ofdm.read);
    CHECK(slow.ofdm.read == c.ofdm.read && slow.ofdm.reread == c.ofdm.reread);
    // Every modem's own row, the measured ones by value (engine.md, Decode costs).
    for (std::size_t row = 0; row < phy::kRobustModulations.size(); ++row)
        CHECK(slow.robust.at(row).read == c.robust.at(row).read &&
              slow.robust.at(row).pass == c.robust.at(row).pass);
    const auto spread = rx::robustCosts(slow.robust, Modulation::Spread);
    CHECK(spread && spread->read == 13'838 && spread->pass == 785);
    const auto dqpsk = rx::robustCosts(slow.robust, Modulation::Dqpsk);
    CHECK(dqpsk && dqpsk->read == 2'816 && dqpsk->pass == 963);
    CHECK(!rx::robustCosts(slow.robust, Modulation::Qpsk));  // an OFDM modulation has no row
}

ULTRA_TEST(theSlowestSupportedStationAnswersWithinTheEnvelope) {
    // 200 ms card buffers each way and a 500 ms CAT command with a 30 ms T/R switch.
    StationSettings ptt = station_pair::settingsFor("W1AW", 1);
    ptt.keying.input_latency = 9600;
    ptt.keying.output_latency = 9600;
    ptt.keying.command_latency = 24000;
    ptt.keying.tx_delay = 1440;
    // It declares its decode costs, and a decode bound that covers one read of its last member
    // (its alternate and re-read do not fit; rx skips them there).
    ptt.decode_costs = kSlowestStationDecodeCosts;
    ptt.decode_bound = kSlowestStationDecodeCosts.ofdm.read;
    CHECK(validStationSettings(ptt));
    checkEnvelope(ptt, "PTT", ptt.keying.command_latency + ptt.keying.tx_delay);

    // A 500 ms VOX attack plus the lead-in margin replaces the PTT key-up.
    StationSettings vox = ptt;
    vox.keying.method = audio::KeyingMethod::Vox;
    vox.keying.vox_attack = 24000;
    checkEnvelope(vox, "VOX", tx::voxLeadInSamples(vox.keying.vox_attack));

    // 500 Hz reads reach further past a frame: there the same radio is late with PTT, by less than
    // a T/R switch, and in time with VOX.
    ptt.band = Band::Narrow;
    vox.band = Band::Narrow;
    CHECK(answerLateness(ptt, kCardPeriod) == session::kMaxAnswerLateness + 340);
    CHECK(!admitted(ptt));
    CHECK(admitted(vox));
    ptt.band = Band::Wide;

    // A second of capture delay alone leaves the envelope.
    StationSettings beyond = ptt;
    beyond.keying.input_latency = samplesFromMs(1000);
    CHECK(answerLateness(beyond, kCardPeriod) > session::kMaxAnswerLateness);
    CHECK(!admitted(beyond));
}

// The samples left when the slowest full-call-only station starts its answer to an anchored burst
// of `members` at zero deaf-after; negative past the envelope. One CPU does `head_reads` reads of
// the descriptor, then each member's first read, from the chirp's report at the latest: a read can
// start at its frame's last symbol, the answer is due from the rendered end.
SampleTime answerMargin(const StationSettings& station, std::size_t members, int head_reads,
                        sync::ChirpLength chirp) {
    const SampleTime read = station.decode_costs.ofdm.read;
    const SampleTime path = answerLateness(station, kCardPeriod) - station.decode_bound;
    const RungCode rung = kOfdmRungCodes.front();
    const auto shape = rx::ofdmDataShape(phy::ofdmOf(station.band), rung);
    CHECK(shape.has_value());
    if (!shape) return 0;
    const auto places = tx::ofdmBurstLayout(shape->shape, members, true, true, chirp).places;
    const auto symbols = [&places](std::size_t n) {
        return static_cast<SampleTime>(places.memberStart(n));
    };
    SampleTime busy = std::max(
        sync::ChirpDetector(sync::chirpOf(station.band, chirp), 1.0).reportLag(), symbols(0));
    busy += head_reads * read;
    for (std::size_t n = 1; n <= members; ++n)
        busy = std::max(busy, symbols(n)) + read;
    const SampleTime end = heardChirpToEnd(station.band, rung, members, 1.0, chirp);
    return end + wire::kReplyGuard + session::kMaxAnswerLateness - (busy + path);
}

// A Full chirp's report can come after a one-member tail has ended, and the reads queue behind it.
// With two members, or one behind a Short chirp, even a second read of the descriptor leaves the
// last read its own time.
ULTRA_TEST(theSlowestFullCallOnlyStationAnswersAShortTailInTime) {
    using enum sync::ChirpLength;
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    station.keying.input_latency = 9600;
    station.keying.output_latency = 9600;
    station.keying.command_latency = 24000;
    station.keying.tx_delay = 1440;
    station.decode_costs = kSlowestStationDecodeCosts;
    station.decode_bound = kSlowestStationDecodeCosts.ofdm.read;
    for (const int head_reads : {1, 2}) {
        const SampleTime one = answerMargin(station, 1, head_reads, Full);
        std::printf("one member, %d head reads: %lld samples\n", head_reads,
                    static_cast<long long>(one));
        CHECK(one < 0);
        CHECK(answerMargin(station, 1, head_reads, Short) == 2636);
        for (std::size_t n = kWideOfdmLastFrameFloor; n <= kWideOfdmTailFloor; ++n) {
            const SampleTime margin = answerMargin(station, n, head_reads, Full);
            std::printf("%zu members: %lld samples\n", n, static_cast<long long>(margin));
            CHECK(margin == 2636);
        }
    }
    // A 500 Hz member outlasts the chirp's report, so one goes alone behind either chirp. This
    // radio is 340 samples late there (above): the slowest the band admits keys that much sooner.
    station.band = Band::Narrow;
    station.keying.command_latency -= 340;
    CHECK(answerLateness(station, kCardPeriod) == session::kMaxAnswerLateness);
    for (const auto chirp : {Full, Short})
        for (std::size_t n = 1; n <= dataWindow(Band::Narrow, kOfdmRungCodes.front()); ++n)
            CHECK(answerMargin(station, n, 2, chirp) == 2248);
}

// What the period-aware check refuses besides a late answer: a negative render bound, a period
// that is not one, and settings so far beyond the envelope that their sum would wrap.
ULTRA_TEST(thePeriodAwareCheckRefusesWhatCannotBeTimed) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    CHECK(validStationSettings(station, kCardPeriod));
    station.render_bound = -1;
    CHECK(!validStationSettings(station));
    CHECK(!validStationSettings(station, kCardPeriod));
    station.render_bound = 0;
    CHECK(!validStationSettings(station, 0));
    for (const auto member : {&StationSettings::render_bound, &StationSettings::decode_bound}) {
        StationSettings huge = station;
        huge.*member = std::numeric_limits<SampleTime>::max();
        CHECK(!validStationSettings(huge, kCardPeriod));
    }
    for (const auto member :
         {&audio::KeyingTiming::input_latency, &audio::KeyingTiming::command_latency,
          &audio::KeyingTiming::tx_delay}) {
        StationSettings huge = station;
        huge.keying.*member = std::numeric_limits<SampleTime>::max();
        CHECK(!validStationSettings(huge, kCardPeriod));
        // Nor does a negative term buy back the envelope.
        huge.keying.*member = -samplesFromMs(1000);
        CHECK(!validStationSettings(huge, kCardPeriod));
    }
    CHECK(!validStationSettings(station, std::numeric_limits<SampleTime>::max()));
    // The frontend's check is the same checked sum: it neither wraps nor admits a negative term.
    for (const SampleTime render : {std::numeric_limits<SampleTime>::max(), SampleTime{-1}}) {
        StationSettings odd = station;
        odd.render_bound = render;
        CHECK(!withinAnswerEnvelope(odd, kCardPeriod));
    }
    // frame_render_bound divides what rendering ahead may spend.
    station.frame_render_bound = 0;
    CHECK(!validStationSettings(station));
}

// The deaf-after a station announces must be one a frame can carry, from spans a radio has.
ULTRA_TEST(thePeriodAwareCheckRefusesADeafAfterNoFrameCanAnnounce) {
    StationSettings vox = station_pair::settingsFor("W1AW", 1);
    vox.keying.method = audio::KeyingMethod::Vox;
    vox.keying.vox_hang = session::kMaxDeafAfter - vox.keying.rx_recovery;
    CHECK(validStationSettings(vox, kCardPeriod));
    vox.keying.rx_recovery += 1;
    CHECK(!validStationSettings(vox, kCardPeriod));
    vox.keying.vox_hang = std::numeric_limits<SampleTime>::max();
    CHECK(!validStationSettings(vox, kCardPeriod));

    StationSettings ptt = station_pair::settingsFor("W1AW", 1);
    ptt.keying.ptt_tail = session::kMaxDeafAfter - (kCardPeriod - 1) - ptt.keying.rx_recovery;
    CHECK(validStationSettings(ptt, kCardPeriod));
    ptt.keying.ptt_tail += 1;
    CHECK(!validStationSettings(ptt, kCardPeriod));
    for (const auto member :
         {&audio::KeyingTiming::ptt_tail, &audio::KeyingTiming::vox_hang,
          &audio::KeyingTiming::rx_recovery, &audio::KeyingTiming::vox_attack}) {
        StationSettings negative = station_pair::settingsFor("W1AW", 1);
        negative.keying.*member = -1;
        CHECK(!validStationSettings(negative, kCardPeriod));
    }
}

}  // namespace ultra::engine
