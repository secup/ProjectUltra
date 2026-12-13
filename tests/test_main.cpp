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

// `--shard i/n`: run only the tests whose index is i modulo n. `--only NAME`: the test NAME.
// `--isolated`: the isolated tests alone.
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

}  // namespace

int main(int argc, char** argv) {
    reportFailuresToStderr();
    const std::span<char*> args(argv, static_cast<std::size_t>(argc));
    if (args.size() == 1) return ultra::test::runAll();
    if (args.size() == 2 && std::string_view(args[1]) == "--isolated")
        return ultra::test::runIsolated();
    if (args.size() == 3 && std::string_view(args[1]) == "--only")
        return ultra::test::runNamed(args[2]);
    const std::optional<std::pair<int, int>> shard =
        args.size() == 3 && std::string_view(args[1]) == "--shard" ? shardOf(args[2])
                                                                   : std::nullopt;
    if (!shard) {
        std::fprintf(stderr, "usage: %s [--shard i/n | --only NAME | --isolated]\n", args[0]);
        return 2;
    }
    return ultra::test::runAll(shard->first, shard->second);
}
