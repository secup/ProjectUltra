// Vectors pinned from an independent Python implementation of the hash and the key.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

Callsign callsignOf(const char* text) {
    return makeCallsign(text).value_or(Callsign{});
}

StationHash hashOf(const char* text) {
    return hashCallsign(makeCallsign(text).value_or(Callsign{}));
}

}  // namespace

ULTRA_TEST(callsignsAreUpperCaseAndValidated) {
    CHECK(makeCallsign("ve2abc") == makeCallsign("VE2ABC"));
    CHECK(makeCallsign("K1ABC/P").has_value());
    CHECK(makeCallsign("VE2ABC/MM12").has_value());  // 11 characters
    CHECK(makeCallsign("K1A").has_value());
    CHECK(!makeCallsign("K1").has_value());
    CHECK(!makeCallsign("VE2ABC/MM123").has_value());  // 12
    CHECK(!makeCallsign("VE2 ABC").has_value());
    CHECK(!makeCallsign("").has_value());
}

ULTRA_TEST(anSsidRidesAfterADash) {
    const auto with_ssid = makeCallsign("k1abc-10");
    CHECK(with_ssid.has_value() && with_ssid->ssid == 10);
    CHECK(with_ssid.has_value() && with_ssid->chars == callsignOf("K1ABC").chars);
    CHECK(makeCallsign("K1ABC-15").has_value());
    CHECK(callsignOf("K1ABC").ssid == 0);
    CHECK(!makeCallsign("K1ABC-16").has_value());
    CHECK(!makeCallsign("K1ABC-0").has_value());  // SSID 0 has no suffix
    CHECK(!makeCallsign("K1ABC-05").has_value());
    CHECK(!makeCallsign("K1ABC-").has_value());
    CHECK(!makeCallsign("K1ABC-1-2").has_value());
    CHECK(!makeCallsign("-1").has_value());
}

ULTRA_TEST(hashesMatchThePinnedVectors) {
    CHECK(hashOf("VE2ABC").value == 0xB4DC2C);
    CHECK(hashOf("W1AW").value == 0xEFFAA8);
    CHECK(hashOf("K1ABC/P").value == 0x30FC0E);
    CHECK(hashOf("VE2ABC/MM12").value == 0x90F58D);
    CHECK(hashOf("K1ABC").value == 0x9371E5);
    CHECK(hashOf("K1ABC-10").value == 0xBE4B97);  // the SSID is a station of its own
    CHECK(hashOf("ve2abc") == hashOf("VE2ABC"));
}

ULTRA_TEST(hashesAvoidTheReservedValues) {
    // Every three-character callsign: 37^3 hashes, none reserved.
    const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/";
    bool clean = true;
    for (std::size_t a = 0; a + 1 < sizeof alphabet; ++a) {
        for (std::size_t b = 0; b + 1 < sizeof alphabet; ++b) {
            for (std::size_t c = 0; c + 1 < sizeof alphabet; ++c) {
                const char text[] = {alphabet[a], alphabet[b], alphabet[c], '\0'};
                const StationHash h = hashOf(text);
                clean = clean && h != kNoStation && h != kEveryStation;
            }
        }
    }
    CHECK(clean);
}

ULTRA_TEST(theKeyDependsOnTheDirection) {
    const StationHash a = hashOf("VE2ABC");
    const StationHash b = hashOf("W1AW");
    CHECK(pairKey(a, b) == 0x2DEDF5DBU);
    CHECK(pairKey(b, a) == 0xBA8D9B42U);
}

ULTRA_TEST(theCalleesKeyIsFoundFromAPairKey) {
    const StationHash a = hashOf("VE2ABC");
    const StationHash b = hashOf("W1AW");
    constexpr std::uint32_t kKey = 0xFFFFFFF0U;  // near the end of the range
    const std::uint32_t pair = callPairKey(a, b, kKey);
    constexpr std::uint64_t kAll = std::uint64_t{1} << 32;
    CHECK(calleeKeysOf(a, b, pair, kAll - 4096, 4096) == std::vector{kKey});
    CHECK(calleeKeysOf(b, a, pair, kAll - 4096, 4096).empty());
}

ULTRA_TEST(thePublicKeyIsTheReservedPairs) {
    // splitmix64 of kWireVersion << 48, its low 32 bits (whitening_reference.py's method).
    CHECK(publicKey() == 0xBAE97223U);
    CHECK(publicKey() != pairKey(hashOf("VE2ABC"), hashOf("W1AW")));
}

}  // namespace ultra::wire
