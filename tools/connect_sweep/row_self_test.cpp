// connect_sweep --self-test: the row logic and the strict parsing, without running a station.

#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "connect_sweep/row.hpp"
#include "connect_sweep/run.hpp"
#include "engine/station_core.hpp"
#include "sweep_common/stations.hpp"

namespace ultra::sweep {

namespace {

int failures = 0;

void expect(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    std::cerr << "self-test failed: " << what << "\n";
}

// A frame read on its truth, with -12 dB's law.
constexpr TruthReading kOnTruth{.snr_error_db = 0.0, .snr_sigma = 0.14, .cfo_error_hz = 0.0};

// A connected call: each end heard one frame, read on its truth.
RunResult good() {
    RunResult run;
    run.connected = true;
    run.connect_s = 17.0;
    run.attempts = 1;
    run.a_connects = 1;
    run.b_connects = 1;
    run.a_found = 1;
    run.b_found = 1;
    run.readings = {{{kOnTruth}, {kOnTruth}}};
    return run;
}

// Twenty runs, seeds 1..20, the last one changed by `spoil`.
template <typename Spoil>
RowSummary twenty(Spoil spoil) {
    std::vector<RunResult> runs(20, good());
    std::vector<std::uint64_t> seeds;
    for (std::uint64_t s = 1; s <= 20; ++s)
        seeds.push_back(s);
    spoil(runs.back());
    return summarize(runs, seeds, 300.0, truthBounds(std::nullopt));
}

bool oneFailedAt20(const RowSummary& row) {
    return row.passed == 19 && row.connect_s.size() == 19 &&
           row.failed_seeds == std::vector<std::uint64_t>{20};
}

void rows() {
    const RowSummary all = twenty([](RunResult& /*run*/) {});
    expect(all.passed == 20 && all.failed_seeds.empty() && all.connect_s.size() == 20,
           "20 good runs pass");
    expect(oneFailedAt20(twenty([](RunResult& r) { r.b_connects = 2; })), "B connected twice");
    expect(oneFailedAt20(twenty([](RunResult& r) { r.a_connects = 2; })), "A connected twice");
    expect(oneFailedAt20(twenty([](RunResult& r) { r.connected = false; })), "one end down");
    expect(oneFailedAt20(twenty([](RunResult& r) { r.connect_s = 300.5; })), "past the timeout");
    const RowSummary tries = twenty([](RunResult& r) {
        r.connected = false;
        r.attempts = 6;
    });
    expect(tries.attempts_max == 6 && tries.attempts_mean == 25.0 / 20.0,
           "attempts count every run");
}

void clocks() {
    // A's card at -50 ppm reports its Connected at its position 816,000: 17.000850 s on the air,
    // late for a 17 s timeout; at +50 ppm, 16.999150 s, on time; at 0 ppm exactly 17 s, on time.
    RunResult run = good();
    run.connect_s = airSeconds(816000, -50.0);
    expect(!passed(run, 17.0) && passed(run, 17.001), "a slow card's event, converted");
    run.connect_s = airSeconds(816000, 50.0);
    expect(passed(run, 17.0) && !passed(run, 16.999), "a fast card's event, converted");
    run.connect_s = airSeconds(816000, 0.0);
    expect(passed(run, 17.0) && !passed(run, 16.9999), "no offset: the boundary is inclusive");
}

// `count` readings, alternating `snr_db` and `snr_db_other`, every CFO error `cfo_hz`; the SNR
// law's sigma that of -12 dB.
std::vector<TruthReading> readings(int count, double snr_db, double snr_db_other, double cfo_hz) {
    std::vector<TruthReading> out;
    out.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i)
        out.push_back({.snr_error_db = i % 2 == 0 ? snr_db : snr_db_other,
                       .snr_sigma = 0.14,
                       .cfo_error_hz = cfo_hz});
    return out;
}

void truth() {
    // AWGN: 4 sigmas of 0.14 are a ratio of 1.56 (+1.93 dB) or 0.44 (-3.57 dB).
    const TruthBounds awgn = truthBounds(std::nullopt);
    expect(judgeTruth(readings(6, 1.9, -3.5, 0.3), awgn).within, "AWGN at its bounds");
    expect(!judgeTruth(readings(6, 2.0, 0.0, 0.0), awgn).within, "AWGN SNR 2 dB high");
    expect(!judgeTruth(readings(6, -3.7, 0.0, 0.0), awgn).within, "AWGN SNR 3.7 dB low");
    expect(!judgeTruth(readings(6, 0.0, 0.0, 0.31), awgn).within, "AWGN CFO 0.31 Hz off");
    const TruthBounds good = truthBounds(sim::kItuGood);
    // Good's CFO bound: 0.3 Hz noise + tau k / 2 = 0.5 ms * 4800 Hz/s / 2 = 1.2 Hz + 0.1 Hz.
    expect(judgeTruth(readings(40, 0.0, 0.0, 1.55), good).within, "Good CFO inside 1.6 Hz");
    expect(!judgeTruth(readings(40, 0.0, 0.0, 1.65), good).within, "Good CFO past 1.6 Hz");
    // Fading: +3 / -3 dB frames average 1.25 in power, 0.25 above the truth with a standard error
    // of 0.12 over 40: within 4. Every frame 2 dB high has no spread to excuse it.
    expect(judgeTruth(readings(40, 3.0, -3.0, 0.0), good).within, "fading spread around the truth");
    expect(!judgeTruth(readings(40, 2.0, 2.0, 0.0), good).within, "fading biased 2 dB");
    expect(!judgeTruth({}, awgn).within, "no readings prove nothing");
    const TruthSummary few = judgeTruth(readings(10, 2.0, 2.0, 0.0), good);
    expect(!few.snr_judged && few.within, "fading SNR not judged on 10 frames");
    expect(judgeTruth(readings(10, 2.0, 2.0, 0.0), awgn).snr_judged,
           "AWGN SNR judged on any count");
}

// The gate needs every seed's truth, from both ends, valid and judged: a reading missing or NaN
// must fail it, never pass by having nothing to compare.
void coverage() {
    expect(meets(twenty([](RunResult& /*run*/) {}), {.required = 20}),
           "20 covered runs meet the gate");
    const RowSummary deaf_a = twenty([](RunResult& r) { r.readings[0].clear(); });
    expect(!meets(deaf_a, {.required = 19}) &&
               deaf_a.uncovered_seeds == std::vector<std::uint64_t>{20},
           "an end's readings dropped");
    expect(!meets(twenty([](RunResult& r) { r.b_found = 2; }), {.required = 19}),
           "a frame without its reading");
    const RowSummary unheard = twenty([](RunResult& r) {
        r.readings = {};
        r.a_found = 0;
        r.b_found = 0;
    });
    expect(!meets(unheard, {.required = 19}), "a passed run in which neither end heard a frame");
    const std::vector<RunResult> nineteen(19, good());
    std::vector<std::uint64_t> seeds;
    for (std::uint64_t s = 1; s <= 20; ++s)
        seeds.push_back(s);
    expect(!meets(summarize(nineteen, seeds, 300.0, truthBounds(std::nullopt)), {.required = 19}),
           "a seed dropped");
    expect(!meets(summarize({}, {}, 300.0, truthBounds(std::nullopt)), {.required = 0}),
           "no runs at all");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    expect(!meets(twenty([nan](RunResult& r) { r.readings[1][0].cfo_error_hz = nan; }),
                  {.required = 19}),
           "a NaN CFO error");
    expect(!meets(twenty([nan](RunResult& r) { r.readings[0][0].snr_error_db = nan; }),
                  {.required = 19}),
           "a NaN SNR error");
    for (const double sigma : {0.0, -0.14, nan}) {
        const RowSummary row =
            twenty([sigma](RunResult& r) { r.readings[0][0].snr_sigma = sigma; });
        expect(!meets(row, {.required = 19}) && row.truth.invalid == 1,
               "a sigma not finite and positive");
    }
    const std::vector<std::uint64_t> five{1, 2, 3, 4, 5};
    const RowSummary few =
        summarize(std::vector<RunResult>(5, good()), five, 300.0, truthBounds(sim::kItuGood));
    expect(few.truth.within && !few.truth.snr_judged && meets(few, {.required = 5}) &&
               !meets(few, {.required = 5, .snr_judged = true}),
           "fading with 10 frames: meets a smoke check, never the sign-off");
    const std::vector<std::uint64_t> ten{1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    const RowSummary judged =
        summarize(std::vector<RunResult>(10, good()), ten, 300.0, truthBounds(sim::kItuGood));
    expect(judged.truth.frames == kMinFadingFrames && judged.truth.snr_judged &&
               meets(judged, {.required = 10, .snr_judged = true}),
           "fading with exactly 20 frames on the truth: the sign-off is met");
}

// The CI smoke cells: one seed, a call's few frames. Connecting with both ends' readings valid and
// within bounds passes; a failed call, a missing direction, a frame without its reading, an
// invalid or out-of-bound CFO fail it, judged SNR or not.
void smoke() {
    const auto one = [](const RunResult& run) {
        const std::vector<std::uint64_t> seed{1};
        return summarize(std::vector<RunResult>{run}, seed, 300.0, truthBounds(sim::kItuGood));
    };
    constexpr Gate kSmoke{.required = 1};
    expect(meets(one(good()), kSmoke), "a clean first-attempt call");
    RunResult failed = good();
    failed.connected = false;
    expect(!meets(one(failed), kSmoke), "a failed call");
    RunResult one_way = good();
    one_way.readings[1].clear();
    expect(!meets(one(one_way), kSmoke), "a missing direction");
    RunResult unread = good();
    unread.a_found = 2;
    expect(!meets(one(unread), kSmoke), "a frame without its reading");
    RunResult invalid = good();
    invalid.readings[0][0].cfo_error_hz = std::numeric_limits<double>::quiet_NaN();
    expect(!meets(one(invalid), kSmoke), "an invalid CFO");
    RunResult far = good();
    far.readings[0][0].cfo_error_hz = 1.7;
    expect(!meets(one(far), kSmoke), "a CFO past Good's bound");
}

// Both sweeps use the same station. Its event delay and the work the receiver can
// fit before that deadline must agree with the slowest supported station.
void stationBudget() {
    const auto& costs = engine::kSlowestStationDecodeCosts;
    for (const bool vox : {false, true}) {
        const auto config = stationConfig({.vox = vox}, vox ? 1.0 : -1.0);
        const auto settings = stationSettings(vox ? "W1AW" : "VE2ABC", config, 1);
        expect(engine::validStationSettings(settings), "station budget covers every first read");
        const auto budget = engine::readBudget(settings);
        expect(budget.decode_bound == costs.ofdm.read, "slowest station event delay");
        expect(budget.ofdm.read == costs.ofdm.read && budget.ofdm.reread == costs.ofdm.reread,
               "slowest station OFDM read and re-read");
        for (std::size_t row = 0; row < costs.robust.size(); ++row) {
            const auto& actual = budget.robust.at(row);
            const auto& expected = costs.robust.at(row);
            expect(actual.read == expected.read && actual.pass == expected.pass,
                   "slowest station robust read and pass per modem");
        }
    }
}

void parsing() {
    expect(!parseNumbers(""), "an empty SNR list");
    expect(!parseNumbers("-12,"), "a trailing comma");
    expect(!parseNumbers("-12,,-8"), "an empty item");
    expect(parseNumbers("-12,-8.5") == std::vector<double>{-12.0, -8.5}, "an SNR list");
    expect(!parseNumber("1e") && !parseNumber("7.3Hz") && !parseNumber(""), "partial numbers");
    expect(!parseNumber("nan") && !parseNumber("inf"), "non-finite numbers");
    expect(!parseNumber(" 7.3") && !parseNumber("1e999"), "a leading space, an overflow");
    expect(parseNumber("7.3") == 7.3 && parseNumber("-12") == -12.0, "plain numbers");
    expect(!parseCount("1.5") && !parseCount("-1") && !parseCount("20x"), "invalid counts");
    expect(parseCount("9007199254740992") == 9007199254740992ULL &&
               parseCount("9007199254740993") == 9007199254740993ULL,
           "seeds past 2^53 stay exact");
    const std::vector<std::string> misspelled{"--snr-db", "-12", "--requre", "20"};
    expect(!parseOptions(misspelled), "an unknown option");
    const std::vector<std::string> twice{"--seeds", "5", "--seeds", "6"};
    expect(!parseOptions(twice), "an option given twice");
    const std::vector<std::string> odd{"--snr-db"};
    expect(!parseOptions(odd), "an option with no value");
    const std::vector<std::string> fine{"--snr-db",         "-12", "--require", "1",
                                        "--require-judged", "1"};
    expect(parseOptions(fine).has_value(), "valid options");
    expect(clockFits(0.0) && clockFits(100.0) && clockFits(-100.0), "a real card's offsets");
    expect(clockFits(19800.0) && clockFits(-19800.0), "each card 0.99 % off, both steps inside");
    expect(!clockFits(19900.0) && !clockFits(-19900.0), "the slow card's inverse step outside");
}

}  // namespace

int selfTest() {
    failures = 0;
    rows();
    clocks();
    truth();
    coverage();
    smoke();
    stationBudget();
    parsing();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures;
}

}  // namespace ultra::sweep
