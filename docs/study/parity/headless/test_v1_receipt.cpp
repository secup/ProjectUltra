// Synthetic callback reports and identical files. No channel or station needed.
#include <array>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>

#include "v1_receipt.hpp"

namespace {

using namespace ultra::parity;
namespace fs = std::filesystem;

constexpr V1Report kCaller{.samples = 100, .connected = 10, .confirmed = 90, .confirmations = 1};
constexpr V1Report kPeer{.samples = 100, .connected = 20, .received = 70, .receipts = 1};

Verdict score(const V1Report& caller, const V1Report& peer, bool matches) {
    return decide(v1End(caller, true), v1End(peer, false), caller.samples, matches);
}

bool rejects(const V1Report& caller, const V1Report& peer, bool matches = true) {
    try {
        (void)score(caller, peer, matches);
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

bool reports() {
    auto caller = kCaller;
    auto peer = kPeer;
    ++caller.confirmations;
    ++peer.receipts;
    if (!rejects(caller, kPeer) || !rejects(kCaller, peer)) return false;
    caller = kCaller;
    peer = kPeer;
    caller.failed = 95;
    peer.failed = 60;
    if (!rejects(caller, kPeer) || !rejects(kCaller, peer)) return false;
    caller = kCaller;
    peer = kPeer;
    caller.received = 80;
    peer.confirmed = 80;
    if (!rejects(caller, kPeer) || !rejects(kCaller, peer)) return false;
    ++caller.receipts;
    ++peer.confirmations;
    if (!rejects(caller, kPeer) || !rejects(kCaller, peer)) return false;
    caller.received = -1;
    peer.confirmed = -1;
    return rejects(caller, kPeer) && rejects(kCaller, peer);
}

bool contents(const fs::path& folder) {
    constexpr std::array<std::uint8_t, 2> bytes{'W', 'X'};
    constexpr std::array<std::uint8_t, 2> different{'W', 'Y'};
    const std::string saved = (folder / "sample.bin").string();
    const std::string other = (folder / "other.bin").string();
    const auto matches = [&](V1Receipt item) { return v1Matches(item, true, bytes, folder); };
    const auto good = score(kCaller, kPeer, matches({saved, true}));
    if (!good.delivered || good.timeout || good.elapsed != kCaller.confirmed) return false;
    if (!rejects(kCaller, kPeer, matches({other, true}))) return false;
    if (v1Matches({saved, true}, true, bytes, folder.parent_path())) return false;
    if (v1Matches({saved, true}, true, different, folder)) return false;
    if (!v1Matches({"WX", false}, false, bytes, folder) ||
        v1Matches({"WX!", false}, false, bytes, folder) ||
        v1Matches({"WY", false}, false, bytes, folder))
        return false;
    try {
        (void)matches({"WX", false});
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2 || !contents(argv[1])) {
        std::fputs("v1 receipt content or filename check failed\n", stderr);
        return 1;
    }
    if (reports()) return 0;
    std::fputs("v1 application report check failed\n", stderr);
    return 1;
}
