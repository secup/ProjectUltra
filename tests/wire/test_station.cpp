// Vectors pinned from an independent Python implementation of the hash and the key.

#include <cstdint>

#include "check.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

StationHash hashOf(const char* text) {
    return hashCallsign(makeCallsign(text).value_or(Callsign{}));
}

}  // namespace

ULTRA_TEST(callsignsAreUpperCaseAndValidated) {
    CHECK(makeCallsign("ve2abc") == makeCallsign("VE2ABC"));
    CHECK(makeCallsign("K1ABC/P").has_value());
    CHECK(makeCallsign("1234567890").has_value());
    CHECK(!makeCallsign("").has_value());
    CHECK(!makeCallsign("12345678901").has_value());  // 11 characters
    CHECK(!makeCallsign("VE2 ABC").has_value());
    CHECK(!makeCallsign("VE2-ABC").has_value());
}

ULTRA_TEST(hashesMatchThePinnedVectors) {
    CHECK(hashOf("VE2ABC").value == 0xFEDF5B);
    CHECK(hashOf("W1AW").value == 0x444DDD);
    CHECK(hashOf("K1ABC/P").value == 0x3600B9);
    CHECK(hashOf("ve2abc") == hashOf("VE2ABC"));
}

ULTRA_TEST(hashesAvoidTheReservedValues) {
    // Every one- and two-character callsign: 37 + 37^2 hashes, none reserved.
    const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/";
    bool clean = true;
    for (const char a : alphabet) {
        if (a == '\0') continue;
        const char one[] = {a, '\0'};
        const StationHash h1 = hashOf(one);
        clean = clean && h1 != kNoStation && h1 != kEveryStation;
        for (const char b : alphabet) {
            if (b == '\0') continue;
            const char two[] = {a, b, '\0'};
            const StationHash h2 = hashOf(two);
            clean = clean && h2 != kNoStation && h2 != kEveryStation;
        }
    }
    CHECK(clean);
}

ULTRA_TEST(theKeyDependsOnTheDirection) {
    const StationHash a = hashOf("VE2ABC");
    const StationHash b = hashOf("W1AW");
    CHECK(pairKey(a, b) == 0x893FFB49U);
    CHECK(pairKey(b, a) == 0x8174CF6DU);
}

}  // namespace ultra::wire
