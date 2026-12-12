// connect_sweep --self-test: the row logic and the strict parsing, without running a station.

#include <cstdint>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "connect_sweep/row.hpp"
#include "connect_sweep/run.hpp"

namespace ultra::sweep {

namespace {

int failures = 0;

void expect(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    std::cerr << "self-test failed: " << what << "\n";
}

RunResult good() {
    RunResult run;
    run.connected = true;
    run.connect_s = 17.0;
    run.attempts = 1;
    run.a_connects = 1;
    run.b_connects = 1;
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
    return summarize(runs, seeds, 300.0);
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
    const std::vector<std::string> fine{"--snr-db", "-12", "--require", "1"};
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
    parsing();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures;
}

}  // namespace ultra::sweep
