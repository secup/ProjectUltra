#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "case_contract.hpp"
#include "link/callsign_item.hpp"
#include "link/queued_content.hpp"
#include "payload.hpp"
#include "transfer_sweep/run.hpp"

namespace {

using namespace ultra::parity;  // NOLINT(google-build-using-namespace)

bool timeoutBounds() {
    return timeoutSamples(44'739) == 2'147'472'000LL && timeoutSamples(44'740) == 2'147'520'000LL &&
           timeoutSamples(86'400) == 4'147'200'000LL;
}

bool refused(std::string_view kind, std::size_t bytes) {
    try {
        (void)payloadFor(kind, bytes, 1);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

bool payloadBounds() {
    // Two eight-byte item headers and a type, length and ten-byte basename.
    constexpr std::size_t kLastFile = (1U << 24) - 28;
    constexpr struct {
        std::string_view kind;
        bool file;
    } profiles[]{{"message", false}, {"status", false}, {"file", true}, {"log", true}};
    for (const auto& [kind, file] : profiles) {
        const auto first = payloadFor(kind, 1, 1);
        if (first.file != file || first.bytes.size() != 1 || !refused(kind, 0) ||
            !refused(kind, file ? kLastFile + 1 : 257))
            return false;
    }
    if (!refused("other", 1)) return false;
    return !payloadFits(false, 0) && payloadFits(false, 256) && !payloadFits(false, 257) &&
           !payloadFits(true, 0) && payloadFits(true, 1) && payloadFits(true, kLastFile) &&
           !payloadFits(true, kLastFile + 1) && !payloadFits(true, 1U << 24);
}

bool originalContent() {
    const auto weather = payloadFor("message", 64, 1);
    constexpr std::string_view text =
        "WX CLEAR 18C WIND NW 10 KT. NEXT CHECK IN ONE HOUR. WX CLEAR 18C";
    const std::vector<std::uint8_t> sample{113, 217, 167, 78, 248, 127, 119, 162};
    return std::ranges::equal(weather.bytes, text) && payloadFor("file", 8, 1).bytes == sample &&
           payloadFor("file", 123, 42).bytes == ultra::sweep::callFile(123, 42, 0);
}

bool statusContent() {
    const auto full = payloadFor("status", 256, 1);
    constexpr std::string_view first = "Relay online at 18Z. Hill team checked in at 1810.";
    constexpr std::string_view last = "Send the latest roster before the 2000 net on 7105 kHz.";
    if (full.bytes.size() != 256 || !std::ranges::equal(payloadFor("status", 50, 1).bytes, first) ||
        !std::ranges::equal(std::span(full.bytes).last(last.size()), last) ||
        !std::ranges::all_of(full.bytes, [](auto c) { return c >= ' ' && c <= '~'; }))
        return false;
    for (std::size_t n = 1; n <= 256; ++n) {
        const auto prefix = payloadFor("status", n, 2);
        if (prefix.file || prefix.bytes.size() != n ||
            !std::ranges::equal(prefix.bytes, std::span(full.bytes).first(n)))
            return false;
    }
    return true;
}

bool logContent() {
    // Independent first two rows and an intentional cut through the third.
    constexpr std::string_view rows =
        "03:18Z,D1,RX05,7105kHz,11dB,-1Hz\n"
        "03:19Z,D1,RX06,7105kHz,-19dB,-17Hz\n"
        "03:20Z,D1,R";
    const auto log = payloadFor("log", 1024, 1);
    return log.file && log.bytes.size() == 1024 && log.bytes == payloadFor("log", 1024, 1).bytes &&
           log.bytes != payloadFor("log", 1024, 2).bytes &&
           std::ranges::equal(payloadFor("log", rows.size(), 1).bytes, rows) &&
           std::equal(rows.begin(), rows.end(), log.bytes.begin());
}

bool namedFileBoundary() {
    // A 123-byte uncompressed draw fits the 152-byte R4 slot with the short
    // caller or the name. With both it needs another piece.
    const auto data = ultra::sweep::callFile(123, 1, 0);
    const auto bare = ultra::link::encodeFile(data);
    const auto named =
        ultra::link::encodeItem({ultra::link::ContentType::File, "sample.bin"}, data);
    constexpr auto kPrefix = ultra::link::kCallsignItemBytes;
    return bare && named && bare->bytes.size() == 131 && bare->bytes.size() + kPrefix == 149 &&
           named->bytes.size() == 151 && named->bytes.size() + kPrefix == 169;
}

bool bands() {
    return bandOf("wide") == ultra::Band::Wide && bandOf("narrow") == ultra::Band::Narrow &&
           !bandOf("") && !bandOf("500") && !bandOf("Wide");
}

bool environment() {
    const char* clean[] = {"PATH=test", "OTHER=ULTRA_CFO=1", nullptr};
    const char* forced[] = {"PATH=test", "ULTRA_DIAG_FORCE_SYNC_CFO=12", nullptr};
    const char* mixed[] = {"ulTra_CUSTOM=1", nullptr};
    const char* empty[] = {"ULTRA_DIAG_FORCE_SYNC_CFO=", nullptr};
    return cleanEnvironment(clean) && !cleanEnvironment(forced) && !cleanEnvironment(mixed) &&
           !cleanEnvironment(empty) && !cleanEnvironment(nullptr);
}

}  // namespace

int main() {
    const bool time = timeoutBounds();
    const bool size = payloadBounds() && namedFileBoundary();
    const bool content = originalContent() && statusContent() && logContent();
    const bool settings = environment();
    const bool band = bands();
    if (!time) std::fputs("timeout conversion failed\n", stderr);
    if (!size) std::fputs("payload bounds failed\n", stderr);
    if (!content) std::fputs("payload fixtures failed\n", stderr);
    if (!settings) std::fputs("experiment environment failed\n", stderr);
    if (!band) std::fputs("band names failed\n", stderr);
    return time && size && content && settings && band ? 0 : 1;
}
