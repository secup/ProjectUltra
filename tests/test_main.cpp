#include <charconv>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <span>
#include <string_view>
#include <system_error>
#include <utility>

#include "check.hpp"

#if defined(_MSC_VER)
#include <crtdbg.h>
#include <stdlib.h>
#endif

namespace {

// MSVC's debug runtime reports a failed assert(), a CRT check or abort() in a modal dialog that
// waits for someone at the screen: an unattended run hangs until its timeout. Every test binary
// writes them to stderr instead, and exits failing.
void reportFailuresToStderr() {
#if defined(_MSC_VER)
    _set_error_mode(_OUT_TO_STDERR);
#if defined(_DEBUG)  // the _Crt* reports exist in the debug runtime only
    for (const int type : {_CRT_WARN, _CRT_ERROR, _CRT_ASSERT}) {
        _CrtSetReportMode(type, _CRTDBG_MODE_FILE);
        _CrtSetReportFile(type, _CRTDBG_FILE_STDERR);
    }
#endif
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
}

// No arguments: every test. `--shard i/n`: the regular tests whose index among them is i modulo
// n (ctest's module jobs; `--shard 0/1` all of them). `--isolated N`: the isolated tests alone,
// failing unless there are N. `--only NAME`: the test NAME.
std::optional<std::pair<int, int>> shardOf(std::string_view text) {
    const std::size_t slash = text.find('/');
    if (slash == std::string_view::npos) return std::nullopt;
    int shard = -1;
    int shards = 0;
    std::string_view first = text;  // no substr: it may throw
    first.remove_suffix(text.size() - slash);
    std::string_view second = text;
    second.remove_prefix(slash + 1);
    const auto [end_first, error_first] =
        std::from_chars(first.data(), first.data() + first.size(), shard);
    const auto [end_second, error_second] =
        std::from_chars(second.data(), second.data() + second.size(), shards);
    if (error_first != std::errc{} || error_second != std::errc{} ||
        end_first != first.data() + first.size() || end_second != second.data() + second.size() ||
        shards < 1 || shard < 0 || shard >= shards)
        return std::nullopt;
    return std::pair{shard, shards};
}

// A count 0..9999, all digits.
std::optional<int> countOf(std::string_view text) {
    int n = -1;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), n);
    if (error != std::errc{} || end != text.data() + text.size() || n < 0 || n > 9999)
        return std::nullopt;
    return n;
}

int usage(const char* program) {
    std::fprintf(stderr, "usage: %s [--shard i/n | --isolated N | --only NAME]\n", program);
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    reportFailuresToStderr();
    const std::span<char*> args(argv, static_cast<std::size_t>(argc));
    using ultra::test::Select;
    if (args.size() == 1) return ultra::test::run(Select::All);
    if (args.size() != 3) return usage(args[0]);
    const std::string_view option(args[1]);
    if (option == "--only") return ultra::test::runNamed(args[2]);
    if (option == "--isolated") {
        const std::optional<int> expected = countOf(args[2]);
        return expected ? ultra::test::run(Select::Isolated, 0, 1, *expected) : usage(args[0]);
    }
    const std::optional<std::pair<int, int>> shard =
        option == "--shard" ? shardOf(args[2]) : std::nullopt;
    return shard ? ultra::test::run(Select::Regular, shard->first, shard->second) : usage(args[0]);
}
