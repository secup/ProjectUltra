// A frequency as it is shown and typed, and a mode in words.

#include "app/frequency.hpp"
#include "check.hpp"

namespace ultra::app {

ULTRA_TEST(aFrequencyReadsAsTheRadiosDial) {
    CHECK(frequencyText(7'102'000) == "7.102.000");
    CHECK(frequencyText(14'000'005) == "14.000.005");
    CHECK(frequencyText(475'060) == "0.475.060");
    for (const std::int64_t hz : {137'500, 7'102'000, 28'120'250, 1'296'100'000})
        CHECK(frequencyOf(frequencyText(hz)) == hz);
}

ULTRA_TEST(aFrequencyIsTypedInAnyUnit) {
    for (const char* text : {"7.102", "7,102", "7.102.000", "7102", "7102.0", "7102000", " 7.102 "})
        CHECK(frequencyOf(text) == 7'102'000);
    CHECK(frequencyOf("7") == 7'000'000 && frequencyOf("14.0705") == 14'070'500);
    CHECK(frequencyOf("7101.75") == 7'101'750 && frequencyOf("0.4756") == 475'600);
    for (const char* text : {"", ".", "7.", "7.1.2", "7.102.000.0", "seven", "-7.1", "999999999999",
                             "0.001", "7.1020000000000001"})
        CHECK(!frequencyOf(text));
}

ULTRA_TEST(aModeIsSaidInWordsAndOnlyAnotherSidebandIsWrong) {
    CHECK(modeText("PKTUSB") == "USB data" && modeText("USB") == "USB" && modeText("CW") == "CW");
    CHECK(isUpperSideband("USB") && isUpperSideband("PKTUSB") && isUpperSideband("USBD1"));
    CHECK(isUpperSideband("") && !isUpperSideband("LSB") && !isUpperSideband("PKTLSB"));
}

}  // namespace ultra::app
