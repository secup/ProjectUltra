// Text others sent, as it is shown: safe, and told apart from what is none.

#include <cstdint>
#include <string>
#include <vector>

#include "app/shown_text.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

std::vector<std::uint8_t> bytesOf(const std::string& text) {
    return {text.begin(), text.end()};
}

}  // namespace

ULTRA_TEST(whatAPersonWroteIsShownAsItIs) {
    const std::string text = "Caf\xC3\xA9 at 5\n\t73, \xF0\x9F\x93\xBB";
    CHECK(isText(bytesOf(text)) && shownText(bytesOf(text)) == text);
    CHECK(isText(bytesOf("a\r\nb")) && shownText(bytesOf("a\r\nb")) == "a\nb");
    CHECK(shownText({}).empty());
}

ULTRA_TEST(whatCouldDeceiveIsWrittenOut) {
    const auto shown = [](const std::string& text) {
        CHECK(!isText(bytesOf(text)));
        return shownText(bytesOf(text));
    };
    CHECK(shown("a\x1B[2Jb") == "a\\x1B[2Jb");
    CHECK(shown(std::string("a\0b", 3)) == "a\\x00b");
    CHECK(shown("a\rb") == "a\\x0Db");
    CHECK(shown("photo\xE2\x80\xAEgpj.exe") == "photo\\u202Egpj.exe");
    CHECK(shown("\xC2\x9B") == "\\x9B");                // a terminal's escape in one character
    CHECK(shown("\xC0\xAF") == "\\xC0\\xAF");           // an overlong "/"
    CHECK(shown("\xED\xA0\x80") == "\\xED\\xA0\\x80");  // half of a pair
    CHECK(shown("ab\xE2\x82") == "ab\\xE2\\x82");       // cut inside a character
}

ULTRA_TEST(aLongTextIsCutAndSaysSo) {
    const std::vector<std::uint8_t> text = bytesOf("aaa\xC3\xA9zz");
    CHECK(shownText(text, 4) == "aaa\n... the first 3 bytes of 7 bytes are shown");
    CHECK(shownText(text, 7) == "aaa\xC3\xA9zz");
}

}  // namespace ultra::app
