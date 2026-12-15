// sweep::crossingDb on crossing_cases.csv, the curves paired_outcomes.py's mirror
// (sweep_statistics.py) is checked on too: one definition, pinned in both languages.
//   sweep_crossing_cases tools/sweep_common/crossing_cases.csv

#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <limits>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <vector>

#include "sweep_common/options.hpp"
#include "sweep_common/statistics.hpp"

namespace {

using ultra::sweep::FerPoint;

// "SNR:failures:frames"; none unless every field parses whole.
std::optional<FerPoint> pointOf(const std::string& text) {
    const std::size_t first = text.find(':');
    const std::size_t second = text.find(':', first == std::string::npos ? first : first + 1);
    if (second == std::string::npos) return std::nullopt;
    const auto snr = ultra::sweep::parseNumber(text.substr(0, first));
    const auto failures = ultra::sweep::parseCount(text.substr(first + 1, second - first - 1));
    const auto frames = ultra::sweep::parseCount(text.substr(second + 1));
    if (!snr || !failures || !frames) return std::nullopt;
    return FerPoint{.snr_db = *snr, .failures = *failures, .frames = *frames};
}

// The case's expected crossing: -inf, +inf or a number.
std::optional<double> expectedOf(const std::string& text) {
    if (text == "-inf") return -std::numeric_limits<double>::infinity();
    if (text == "+inf") return std::numeric_limits<double>::infinity();
    return ultra::sweep::parseNumber(text);
}

bool holds(double got, double want) {
    return std::isinf(want) ? got == want : std::abs(got - want) <= 1e-9;
}

// One line "fer,crossing,points": true when crossingDb gives the crossing; a line that does not
// parse fails.
bool caseHolds(const std::string& line) {
    std::stringstream fields(line);
    std::string fer_text;
    std::string crossing_text;
    std::string points_text;
    std::getline(fields, fer_text, ',');
    std::getline(fields, crossing_text, ',');
    std::getline(fields, points_text);
    const auto fer = ultra::sweep::parseNumber(fer_text);
    const auto want = expectedOf(crossing_text);
    std::vector<FerPoint> points;
    std::stringstream items(points_text);
    for (std::string item; items >> item;) {
        const auto point = pointOf(item);
        if (!point) return false;
        points.push_back(*point);
    }
    if (!fer || !want || points.empty()) return false;
    const double got = ultra::sweep::crossingDb(points, *fer);
    if (!holds(got, *want)) std::printf("%s: got %.17g\n", line.c_str(), got);
    return holds(got, *want);
}

// Every case of the file at `path`, then no points; 0 when all hold.
int run(const char* path) {
    std::ifstream file(path);
    int cases = 0;
    int failed = 0;
    for (std::string line; std::getline(file, line);) {
        if (line.empty() || line.front() == '#' || line.starts_with("fer,")) continue;
        ++cases;
        failed += caseHolds(line) ? 0 : 1;
    }
    // No points: no crossing.
    const bool empty_is_nan =
        std::isnan(ultra::sweep::crossingDb(std::span<const FerPoint>{}, 0.5));
    std::printf("%d cases, %d failed%s\n", cases, failed,
                empty_is_nan ? "" : "; no points not NaN");
    return cases > 0 && failed == 0 && empty_is_nan ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: sweep_crossing_cases CASES.csv\n");
        return 2;
    }
    try {
        return run(argv[1]);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "sweep_crossing_cases: %s\n", error.what());
    } catch (...) {
        std::fprintf(stderr, "sweep_crossing_cases: an unknown exception\n");
    }
    return 1;
}
