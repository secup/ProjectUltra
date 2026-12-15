// The slowest supported station's reply budget (docs/design/engine.md).
#include <cstdio>

#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "rx/read_budget.hpp"
#include "session/call_control.hpp"

namespace ultra::engine {

namespace {

// Two card periods cover the control and output steps.
constexpr SampleTime kCardPeriod = 2048;

void checkEnvelope(StationSettings station, const char* method, SampleTime key_up) {
    const SampleTime buffers = station.keying.input_latency + station.keying.output_latency;
    const SampleTime receive = kReceiverStep + kAnalyticDelayBound + station.decode_bound;
    const SampleTime used = buffers + receive + 2 * kCardPeriod + key_up;
    const SampleTime spare = session::kMaxAnswerLateness - used;
    std::printf("%s answer headroom: %lld samples\n", method, static_cast<long long>(spare));
    CHECK(answerLateness(station, kCardPeriod) == used);
    CHECK(spare >= 0);
    CHECK(withinAnswerEnvelope(station, kCardPeriod));

    // Spend the remaining time on decoding. The last sample is still inside the envelope.
    station.decode_bound += spare;
    CHECK(answerLateness(station, kCardPeriod) == session::kMaxAnswerLateness);
    CHECK(withinAnswerEnvelope(station, kCardPeriod));
    ++station.decode_bound;
    CHECK(answerLateness(station, kCardPeriod) == session::kMaxAnswerLateness + 1);
    CHECK(!withinAnswerEnvelope(station, kCardPeriod));
}

}  // namespace

ULTRA_TEST(decodeCostsAreCheckedAgainstTheDecodeBound) {
    StationSettings station = station_pair::settingsFor("W1AW", 1);
    CHECK(validStationSettings(station));  // the simulator's: costs nothing
    station.decode_costs = kSlowestStationDecodeCosts;
    station.decode_bound = kSlowestStationDecodeCosts.read_bound - 1;
    CHECK(!validStationSettings(station));  // its last member's primary would answer late
    ++station.decode_bound;
    CHECK(validStationSettings(station));
    station.decode_costs.reread_bound = -1;
    CHECK(!validStationSettings(station));
    station.decode_costs = kSlowestStationDecodeCosts;
    station.decode_costs.robust_pass_bound = -1;
    CHECK(!validStationSettings(station));
    // A robust read longer than the OFDM read sets the bound instead.
    station.decode_costs = DecodeCosts{.robust_read_bound = 3'541};
    station.decode_bound = 3'540;
    CHECK(!validStationSettings(station));  // its robust frame's first decode would answer late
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
    CHECK(free.robust.read == 0 && free.robust.pass == 0);
    station.decode_costs = kSlowestStationDecodeCosts;
    station.decode_bound = kSlowestStationDecodeCosts.read_bound;
    const rx::ReadBudget slow = readBudget(station);
    const DecodeCosts& c = kSlowestStationDecodeCosts;
    CHECK(slow.decode_bound == c.read_bound);
    CHECK(slow.ofdm.read == c.read_bound && slow.ofdm.reread == c.reread_bound);
    CHECK(slow.robust.read == c.robust_read_bound && slow.robust.pass == c.robust_pass_bound);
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
    ptt.decode_bound = kSlowestStationDecodeCosts.read_bound;
    CHECK(validStationSettings(ptt));
    checkEnvelope(ptt, "PTT", ptt.keying.command_latency + ptt.keying.tx_delay);

    // A 500 ms VOX attack plus the lead-in margin replaces the PTT key-up.
    StationSettings vox = ptt;
    vox.keying.method = audio::KeyingMethod::Vox;
    vox.keying.vox_attack = 24000;
    checkEnvelope(vox, "VOX", vox.keying.vox_attack + kVoxLeadInMargin);

    // A second of capture delay alone leaves the envelope.
    StationSettings beyond = ptt;
    beyond.keying.input_latency = 48000;
    CHECK(answerLateness(beyond, kCardPeriod) > session::kMaxAnswerLateness);
    CHECK(!withinAnswerEnvelope(beyond, kCardPeriod));
}

}  // namespace ultra::engine
