#include <cstdio>

#include "case_contract.hpp"
#include "link/callsign_item.hpp"
#include "link/queued_content.hpp"
#include "transfer_sweep/run.hpp"

namespace {

using namespace ultra::parity;  // NOLINT(google-build-using-namespace)

bool timeoutBounds() {
    return timeoutSamples(44'739) == 2'147'472'000LL && timeoutSamples(44'740) == 2'147'520'000LL &&
           timeoutSamples(86'400) == 4'147'200'000LL;
}

bool payloadBounds() {
    // Two eight-byte item headers and a type, length and ten-byte basename.
    constexpr std::size_t kLastFile = (1U << 24) - 28;
    return !payloadFits(false, 0) && payloadFits(false, 256) && !payloadFits(false, 257) &&
           !payloadFits(true, 0) && payloadFits(true, 1) && payloadFits(true, kLastFile) &&
           !payloadFits(true, kLastFile + 1) && !payloadFits(true, 1U << 24);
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
    const bool settings = environment();
    if (!time) std::fputs("timeout conversion failed\n", stderr);
    if (!size) std::fputs("payload bounds failed\n", stderr);
    if (!settings) std::fputs("experiment environment failed\n", stderr);
    return time && size && settings ? 0 : 1;
}
